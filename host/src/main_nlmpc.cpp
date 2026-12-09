#define SPI_SPEED_HZ 30000000
#define PERIOD_US 5000          // must equal Ts of the MPC 
#define CURRENT_LIMIT_A 1.7f     
#define Trun 10.0
#define PRINT_EVERY 1
#define MODE 0                  

#include <algorithm>
#include <cmath>
#include <csignal>
#include <ctime>
#include <exception>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <vector>

#include "spi_nss.h"
#include "csv_utils_nl.hpp"
#include "mpc_solver_nl.hpp"
#include <Eigen/Dense>

namespace {
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }

protocol::Measurements read_measurements(NssSPI &spi)
{
    return protocol::decode(spi.transfer(protocol::frame(protocol::Read)));
}
protocol::Measurements send_command(NssSPI &spi, float setpoint, bool enable, int mode = MODE)
{
    return protocol::decode(spi.transfer(
        protocol::frame(protocol::Command, {setpoint, enable ? 1.0f : 0.0f, static_cast<float>(mode), 0.0f})));
}
void sleep_until(long long deadline)
{
    const timespec target{deadline / 1'000'000'000, deadline % 1'000'000'000};
    int error;
    do {
        if (stopped) return;
        error = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &target, nullptr);
    } while (error == EINTR && !stopped);
    if (error != 0 && error != EINTR)
        throw std::system_error(error, std::generic_category(), "clock_nanosleep");
}

struct Log {
    std::vector<double> dt, spi, time_s, voltage_V, current_A, motor_position_rad, motor_velocity_rad_s,
        sent_setpoint, sent_enable, u_mpc, xhat_speed, xhat_pose, xhat_dist, mpc_status, mpc_iters,
        mpc_fault, mpc_us, traj_idx;
    size_t count = 0;
    uint64_t skipped_releases = 0;
    Log()
    {
        const double n = std::floor(Trun * 1e6 / PERIOD_US + 0.5);
        if (!std::isfinite(n) || n < 1 || n >= dt.max_size()) throw std::invalid_argument("Invalid run sample count");
        dt.resize((size_t)n);
        for (auto *v : {&spi, &time_s, &voltage_V, &current_A, &motor_position_rad, &motor_velocity_rad_s,
                        &sent_setpoint, &sent_enable, &u_mpc, &xhat_speed, &xhat_pose, &xhat_dist,
                        &mpc_status, &mpc_iters, &mpc_fault, &mpc_us, &traj_idx})
            v->resize(dt.size());
    }
};

void run(NssSPI &spi, Log &log)
{
    const auto run_start = monotonic_ns();
    constexpr long long period_ns = PERIOD_US * 1000LL;
    auto next_release = run_start;
    long long previous = 0;
    bool enabled = false;

    const std::string dir = "/home/pi/MPC_Demonstrator/host/mpc_nl";
    Eigen::MatrixXd traj  = loadMatrixCSV(dir + "/traj.csv").cast<double>();
    Eigen::VectorXd Lgain = loadVectorCSV(dir + "/Lgain.csv").cast<double>();
    mpcnl::Params prm = mpcnl::Params::fromMeta(loadCsvTable(dir + "/meta.csv"));
    if (std::abs(prm.Ts * 1e6 - PERIOD_US) > 1.0)
        throw std::runtime_error("PERIOD_US does not match MPC Ts in meta.csv");

    mpcnl::MpcControllerNL ctrl(prm, traj, Lgain);

    double theta0 = 0.0;
    bool have_theta0 = false;

    while (!stopped && log.count < log.spi.size()) {
        const auto start = monotonic_ns();
        const auto measurements = read_measurements(spi);
        const auto read_end = monotonic_ns();
        if (stopped) break;

        // theta = 0 is the hanging position at start-up (rod at rest)
        if (!have_theta0) { theta0 = measurements[2]; have_theta0 = true; }
        const double position = measurements[2] - theta0;

        const auto mpc_t0 = monotonic_ns();
        mpcnl::MpcControllerNL::Result r = ctrl.step(position);
        const double mpc_us = (monotonic_ns() - mpc_t0) / 1e3;

        float setpoint = enabled ? static_cast<float>(r.u_apply) : 0.0f;
        if (!std::isfinite(setpoint)) throw std::runtime_error("Non-finite controller setpoint; stopping.");
        setpoint = std::clamp(setpoint, -CURRENT_LIMIT_A, CURRENT_LIMIT_A);

        const auto command_start = monotonic_ns();
        send_command(spi, setpoint, enabled, MODE);
        const auto now = monotonic_ns();

        const size_t i = log.count;
        log.dt[i] = previous ? (now - previous) / 1e6 : 0.0;
        log.spi[i] = (read_end - start + now - command_start) / 1e6;
        log.time_s[i] = (read_end - run_start) / 1e9;
        log.voltage_V[i] = measurements[0];
        log.current_A[i] = measurements[1];
        log.motor_position_rad[i] = measurements[2];
        log.motor_velocity_rad_s[i] = measurements[3];
        log.sent_setpoint[i] = setpoint;
        log.sent_enable[i] = enabled;
        log.u_mpc[i] = r.u_apply;
        log.xhat_speed[i] = r.xhat(0);
        log.xhat_pose[i]  = r.xhat(1);
        log.xhat_dist[i]  = r.xhat(2);
        log.mpc_status[i] = r.status;
        log.mpc_iters[i]  = r.iters;
        log.mpc_fault[i]  = r.fault;
        log.mpc_us[i]     = mpc_us;
        log.traj_idx[i]   = r.k_idx;
        ++log.count;
        previous = now;
        enabled = true;   // first exchange sends zero setpoint, disabled
        if (stopped || log.count == log.spi.size()) break;

        next_release += period_ns;
        const auto finished = monotonic_ns();
        if (finished >= next_release) {
            const auto missed = (finished - next_release) / period_ns + 1;
            log.skipped_releases += missed;
            next_release += missed * period_ns;
        }
        sleep_until(next_release);
        const auto missed = std::max(0LL, (monotonic_ns() - next_release) / period_ns);
        log.skipped_releases += missed;
        next_release += missed * period_ns;
    }
}

void report(const Log &log, double cpu_s, double wall_s)
{
    std::cerr << "skipped_releases=" << log.skipped_releases << '\n';
    std::cout << "cycle,dt_n,dt_min_ms,dt_mean_ms,dt_max_ms,spi_n,spi_min_ms,spi_mean_ms,spi_max_ms,cpu_s,wall_s,"
                 "time_s,voltage_V,current_A,motor_position_rad,motor_velocity_rad_s,sent_setpoint,sent_enable,"
                 "u_mpc,xhat_speed_rad_s,xhat_pose_rad,xhat_dist,mpc_status,mpc_iters,mpc_fault,mpc_us,traj_idx\n"
              << std::fixed << std::setprecision(4);

    const size_t window = PRINT_EVERY ? PRINT_EVERY : std::max(log.count, size_t{1});
    for (size_t first = 0; first < log.count; first += window) {
        const auto last = std::min(first + window, log.count);
        std::cout << std::setprecision(4) << last;
        const auto stats = [&](const std::vector<double> &data, size_t begin) {
            std::cout << ',' << last - begin;
            if (begin < last) {
                const auto a = data.begin() + begin, b = data.begin() + last;
                std::cout << ',' << *std::min_element(a, b) << ',' << std::accumulate(a, b, 0.0) / (last - begin)
                          << ',' << *std::max_element(a, b);
            } else {
                std::cout << ",0.0000,0.0000,0.0000";
            }
        };
        stats(log.dt, std::max(first, size_t{1}));
        stats(log.spi, first);
        const auto i = last - 1;
        std::cout << ',' << cpu_s << ',' << wall_s << std::setprecision(6) << ',' << log.time_s[i] << ','
                  << log.voltage_V[i] << ',' << log.current_A[i] << ',' << log.motor_position_rad[i] << ','
                  << log.motor_velocity_rad_s[i] << ',' << log.sent_setpoint[i] << ','
                  << static_cast<int>(log.sent_enable[i]) << ',' << log.u_mpc[i] << ',' << log.xhat_speed[i] << ','
                  << log.xhat_pose[i] << ',' << log.xhat_dist[i] << ',' << static_cast<int>(log.mpc_status[i]) << ','
                  << static_cast<int>(log.mpc_iters[i]) << ',' << static_cast<int>(log.mpc_fault[i]) << ','
                  << log.mpc_us[i] << ',' << static_cast<int>(log.traj_idx[i]) << '\n';
    }
}
} // namespace

int main(int argc, char **)
{
    if (argc != 1) { std::cerr << "No run options: edit main_nl.cpp and rebuild.\n"; return 1; }
    try {
        struct sigaction action{};
        action.sa_handler = stop;
        sigemptyset(&action.sa_mask);
        if (sigaction(SIGINT, &action, nullptr) || sigaction(SIGTERM, &action, nullptr))
            throw std::system_error(errno, std::generic_category(), "sigaction");
        Log log;
        int status = 0;
        double cpu_s, wall_s;
        std::exception_ptr failure;
        {
            NssSPI spi(SPI_SPEED_HZ);
            const auto wall_start = monotonic_ns();
            const auto cpu_start = std::clock();
            try { run(spi, log); } catch (...) { failure = std::current_exception(); status = 1; }
            cpu_s = double(std::clock() - cpu_start) / CLOCKS_PER_SEC;
            wall_s = (monotonic_ns() - wall_start) / 1e9;
            try { send_command(spi, 0.0f, false); }
            catch (const std::exception &e) { std::cerr << "Final disable unconfirmed: " << e.what() << '\n'; status = 1; }
        }
        if (failure) {
            try { std::rethrow_exception(failure); }
            catch (const std::exception &e) { std::cerr << e.what() << '\n'; }
            catch (...) { std::cerr << "Unknown control-loop error\n"; }
        }
        report(log, cpu_s, wall_s);
        std::cout.flush();
        return std::cout ? status : 1;
    } catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}


