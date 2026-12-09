#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "csv_utils_nl.hpp"

namespace mpcnl {

constexpr double PI = 3.14159265358979323846;

struct Params {
    double a, bj, gj, epsf, w02, w0, Ts, imx, wmx, Rw, Wslack;
    int k_back, k_fwd, k_hold;           
    Eigen::Matrix2d Qx, P;

    static Params fromMeta(const CsvTable& m) {
        auto v = [&](const char* n) { return (double)m.rows.at(0).at(colIndex(m, n)); };
        Params p;
        p.a = v("a");  p.bj = v("bj");  p.gj = v("gj");  p.epsf = v("epsf");
        p.w02 = v("w02");  p.w0 = v("w0");  p.Ts = v("Ts");
        p.imx = v("imx");  p.wmx = v("wmx");  p.Rw = v("Rw");  p.Wslack = v("Wslack");
        p.k_back = (int)std::lround(v("k_back"));
        p.k_fwd  = (int)std::lround(v("k_fwd"));
        p.k_hold = (int)std::lround(v("k_hold"));
        p.Qx << v("Qx11"), 0, 0, v("Qx22");
        p.P  << v("P11"), v("P12"), v("P12"), v("P22");
        return p;
    }
};

inline Eigen::Vector2d pend_f(const Eigen::Vector2d& x, double u, double d, const Params& p) {
    return Eigen::Vector2d(
        p.a * (u + d) - p.bj * x(0) - p.gj * std::tanh(x(0) / p.epsf) - p.w02 * std::sin(x(1)),
        x(0));
}

inline Eigen::Vector2d pend_step(const Eigen::Vector2d& x, double u, double d, const Params& p) {
    const double h = p.Ts;
    const Eigen::Vector2d k1 = pend_f(x, u, d, p);
    const Eigen::Vector2d k2 = pend_f(x + 0.5 * h * k1, u, d, p);
    const Eigen::Vector2d k3 = pend_f(x + 0.5 * h * k2, u, d, p);
    const Eigen::Vector2d k4 = pend_f(x + h * k3, u, d, p);
    return x + (h / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4);
}

inline void pend_lin(const Eigen::Vector2d& xb, const Params& p,
                     Eigen::Matrix2d& Ad, Eigen::Vector2d& Bd) {
    const double t = std::tanh(xb(0) / p.epsf);
    Eigen::Matrix2d Ac;
    Ac << -p.bj - (p.gj / p.epsf) * (1.0 - t * t), -p.w02 * std::cos(xb(1)),
           1.0,                                      0.0;
    Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
    M.topLeftCorner<2, 2>() = Ac * p.Ts;
    M(0, 2) = p.a * p.Ts;                 // Bc = [a; 0]
    Eigen::Matrix3d E = Eigen::Matrix3d::Identity(), T = Eigen::Matrix3d::Identity();
    for (int i = 1; i <= 8; ++i) { T = T * M / i; E += T; }
    Ad = E.topLeftCorner<2, 2>();
    Bd = E.topRightCorner<2, 1>();
}

inline double wrapPi(double x) { return std::remainder(x, 2.0 * PI); }

class MpcControllerNL {
public:
    static constexpr int Np = 50, Nc = 20;
    static constexpr int NN = 2 * Nc;               
    static constexpr int MM = 2 * Np + 3 * Nc;      

    using Vec3 = Eigen::Vector3d;
    using VecN = Eigen::Matrix<double, NN, 1>;
    using VecM = Eigen::Matrix<double, MM, 1>;
    using MatH = Eigen::Matrix<double, NN, NN>;
    using MatA = Eigen::Matrix<double, MM, NN>;
    using MatLc = Eigen::Matrix<double, Nc, Nc>;
    using MatTu = Eigen::Matrix<double, Np, Nc>;

    static constexpr int    MAX_IT = 50;
    static constexpr double TOL = 1e-4, TAU = 0.995, W_INIT_MIN = 1e-1, W_INIT_MU = 1e-1, REG = 1e-6;
    static constexpr int    MAX_CONSEC_FAIL = 5;
    static constexpr double SAFE_U = 0.0;

    struct Result {
        double u_apply = 0; Vec3 xhat = Vec3::Zero();
        int status = 0, iters = 0, fault = 0, k_idx = 0;
    };

    MpcControllerNL(const Params& p, const Eigen::MatrixXd& traj, const Eigen::VectorXd& L)
        : P(p) {
        if (traj.cols() != 3 || traj.rows() < Np + 2)
            throw std::invalid_argument("traj.csv must be Ntr x 3 [theta omega u]");
        if (L.size() != 3) throw std::invalid_argument("Lgain must have 3 entries");
        th = traj.col(0); w = traj.col(1); ur = traj.col(2);
        Ntr = (int)traj.rows();
        Lgain = L;
        khold0 = P.k_hold - 1;
        slackScale = std::sqrt(P.Wslack);

        Lc = MatLc::Zero();
        for (int i = 0; i < Nc; ++i) for (int j = 0; j <= i; ++j) Lc(i, j) = 1.0;
        MatTu Tu = MatTu::Zero();
        Tu.topRows<Nc>().setIdentity();
        for (int i = Nc; i < Np; ++i) Tu(i, Nc - 1) = 1.0;
        Tdu = Tu * Lc;
        Tu0 = Tu * Eigen::Matrix<double, Nc, 1>::Ones();

        xhat.setZero(); z_prev.setZero();
    }

    Result step(double ymeas) {
        Result out;
        if (!xhat.allFinite()) xhat.setZero();
        if (!z_prev.allFinite()) z_prev.setZero();
        const double u_old = u_prev, d = xhat(2);
        const Eigen::Vector2d x0 = pend_step(xhat.head<2>(), u_old, d, P);   // one-step prediction

        if (!std::isfinite(ymeas)) {
            fallback(out);
            xhat << x0, d;                       
            out.xhat = xhat; out.k_idx = k_prev;
            return out;
        }

        MatH H; VecN f; MatA A; VecM b;
        buildQP(x0, u_old, d, H, f, A, b);
        out.k_idx = k_prev;

        if (!f.allFinite() || !b.allFinite() || !H.allFinite() || !A.allFinite()) {
            fallback(out); xhat << x0, d; out.xhat = xhat; return out;
        }

        VecN z0;                                  // shifted warm start
        z0.head<Nc - 1>() = z_prev.segment<Nc - 1>(1);   z0(Nc - 1) = 0.0;
        z0.tail<Nc - 1>() = z_prev.segment<Nc - 1>(Nc + 1); z0(NN - 1) = z_prev(NN - 1);

        int status, iters;
        VecN z = solveQP(H, f, A, b, z0, status, iters);
        out.status = status; out.iters = iters;

        double u_apply;
        if (status == 1) {
            fail_count = 0; u_apply = u_old + z(0); z_prev = z;
        } else {
            ++fail_count;
            if (fail_count >= MAX_CONSEC_FAIL) { u_apply = SAFE_U; out.fault = 1; }
            else if (!z.allFinite())           { u_apply = u_prev; }
            else                               { u_apply = u_old + z(0); z_prev = z; }
        }
        u_apply = std::min(std::max(u_apply, -P.imx), P.imx);
        if (!std::isfinite(u_apply)) u_apply = u_prev;
        u_prev = u_apply;

        const double innov = wrapPi(ymeas - xhat(1));
        Vec3 xn; xn << x0, d; xn += Lgain * innov;
        if (xn.allFinite()) xhat = xn;

        out.u_apply = u_apply; out.xhat = xhat;
        return out;
    }

private:
    Params P;
    Eigen::VectorXd th, w, ur;
    int Ntr = 0, khold0 = 0, k_prev = 0, fail_count = 0;
    double slackScale = 1.0, u_prev = 0.0;
    Vec3 Lgain, xhat;
    MatLc Lc; MatTu Tdu; Eigen::Matrix<double, Np, 1> Tu0;
    VecN z_prev;

    void fallback(Result& out) {
        ++fail_count;
        if (fail_count >= MAX_CONSEC_FAIL) { u_prev = SAFE_U; out.fault = 1; }
        out.u_apply = u_prev; out.status = 0;
    }

    void buildQP(const Eigen::Vector2d& x0, double u0, double d,
                 MatH& H, VecN& f, MatA& A, VecM& b) {

        const int kmin = std::max(0, k_prev - P.k_back);
        const int kmax = std::min(Ntr - 1, k_prev + P.k_fwd);
        double best = 1e300; int kb = kmin;
        for (int k = kmin; k <= kmax; ++k) {
            const double dth = wrapPi(x0(1) - th(k));
            const double dw  = (x0(0) - w(k)) / P.w0;
            const double dist = dth * dth + dw * dw;
            if (dist < best) { best = dist; kb = k; }
        }
        k_prev = kb;
        const double shift = 2.0 * PI * std::round((x0(1) - th(kb)) / (2.0 * PI));

        Eigen::Matrix<double, 2 * Np, 2>  Sx = decltype(Sx)::Zero();
        Eigen::Matrix<double, 2 * Np, Np> Su = decltype(Su)::Zero();
        Eigen::Matrix<double, 2 * Np, 1>  Sd = decltype(Sd)::Zero(), Se = decltype(Se)::Zero(),
                                          Xref = decltype(Xref)::Zero();
        Eigen::Matrix2d Sxp = Eigen::Matrix2d::Identity();
        Eigen::Vector2d Sdp = Eigen::Vector2d::Zero(), Sep = Eigen::Vector2d::Zero();

        for (int i = 0; i < Np; ++i) {
            const int r  = 2 * i;
            const int kk = std::min(kb + i,     Ntr - 1);
            const int kn = std::min(kb + i + 1, Ntr - 1);
            const Eigen::Vector2d xb(w(kk), th(kk) + shift);
            Eigen::Matrix2d Ak; Eigen::Vector2d Bk;
            pend_lin(xb, P, Ak, Bk);
            const Eigen::Vector2d ek = pend_step(xb, ur(kk), 0.0, P) - Ak * xb - Bk * ur(kk);

            Sx.block<2, 2>(r, 0) = Ak * Sxp;
            if (i > 0) Su.block(r, 0, 2, Np) = Ak * Su.block(r - 2, 0, 2, Np);
            Su.block<2, 1>(r, i) = Bk;
            Sd.segment<2>(r) = Ak * Sdp + Bk;
            Se.segment<2>(r) = Ak * Sep + ek;
            Xref.segment<2>(r) << w(kn), th(kn) + shift;
            Sxp = Sx.block<2, 2>(r, 0);
            Sdp = Sd.segment<2>(r);
            Sep = Se.segment<2>(r);
        }

        const Eigen::Matrix<double, 2 * Np, Nc> Yu = Su * Tdu;
        const Eigen::Matrix<double, 2 * Np, 1>  Yuu = Su * Tu0;

        Eigen::Matrix<double, 2 * Np, 2 * Np> Qbar = decltype(Qbar)::Zero();
        for (int i = 0; i < Np; ++i) Qbar.block<2, 2>(2 * i, 2 * i) = P.Qx;
        if (kb + Np >= khold0) Qbar.block<2, 2>(2 * Np - 2, 2 * Np - 2) = P.P;
        const Eigen::Matrix<double, Nc, 2 * Np> YQ = 2.0 * Yu.transpose() * Qbar;

        H.setZero();
        Eigen::Matrix<double, Nc, Nc> Hu = 2.0 * (Yu.transpose() * Qbar * Yu)
                                         + 2.0 * P.Rw * Eigen::Matrix<double, Nc, Nc>::Identity();
        H.topLeftCorner<Nc, Nc>() = 0.5 * (Hu + Hu.transpose());
        H.bottomRightCorner<Nc, Nc>().setIdentity();
        H.bottomRightCorner<Nc, Nc>() *= 2.0;       

        f.setZero();
        f.head<Nc>() = YQ * (Sx * x0 + Yuu * u0 + Sd * d - (Xref - Se));

        A.setZero(); b.setZero();
        for (int i = 0; i < Np; ++i) {
            const double pred0 = Se(2 * i) + Sx.row(2 * i).dot(x0) + Yuu(2 * i) * u0 + Sd(2 * i) * d;
            A.block<1, Nc>(i, 0)      =  Yu.row(2 * i);
            A.block<1, Nc>(Np + i, 0) = -Yu.row(2 * i);
            b(i)      = P.wmx - pred0;                
            b(Np + i) = P.wmx + pred0;                
        }
        const int r0 = 2 * Np;
        A.block<Nc, Nc>(r0, 0)          =  Lc;
        A.block<Nc, Nc>(r0 + Nc, 0)     = -Lc;
        A.block<Nc, Nc>(r0, Nc)         = -Eigen::Matrix<double, Nc, Nc>::Identity() / slackScale;
        A.block<Nc, Nc>(r0 + Nc, Nc)    = -Eigen::Matrix<double, Nc, Nc>::Identity() / slackScale;
        A.block<Nc, Nc>(r0 + 2 * Nc, Nc) = -Eigen::Matrix<double, Nc, Nc>::Identity() / slackScale;
        b.segment<Nc>(r0)          = Eigen::Matrix<double, Nc, 1>::Constant(P.imx - u0);
        b.segment<Nc>(r0 + Nc)     = Eigen::Matrix<double, Nc, 1>::Constant(P.imx + u0);
        // last Nc entries stay 0:  -slack <= 0
    }

    static double stepToBoundary(const VecM& v, const VecM& dv, double tau) {
        double alpha = 1.0;
        for (int i = 0; i < MM; ++i)
            if (dv(i) < -1e-12) alpha = std::min(alpha, -v(i) / dv(i));
        return std::min(std::max(alpha * tau, 0.0), 1.0);
    }

    VecN solveQP(const MatH& H, const VecN& f, const MatA& A, const VecM& b,
                 const VecN& z0, int& status, int& iters) {
        VecN z = z0, zGood = z0;
        VecM w_ = (b - A * z).cwiseMax(W_INIT_MIN);
        VecM lam = (W_INIT_MU * w_.cwiseInverse()).cwiseMax(1e-6);
        const MatA& At_src = A;
        status = 0; iters = 0;

        for (int it = 1; it <= MAX_IT; ++it) {
            iters = it;
            const VecN rd = H * z + f + At_src.transpose() * lam;
            const VecM rp = A * z + w_ - b;
            const double mu = w_.dot(lam) / MM;
            if (rd.lpNorm<Eigen::Infinity>() < TOL && rp.lpNorm<Eigen::Infinity>() < TOL && mu < TOL) {
                status = 1; zGood = z; break;
            }
            const VecM wS = w_.cwiseMax(1e-12);
            const VecM D = lam.cwiseQuotient(wS);
            MatH K = H + A.transpose() * D.asDiagonal() * A + REG * MatH::Identity();
            Eigen::LDLT<MatH> ldlt(K);
            if (ldlt.info() != Eigen::Success) break;

            // predictor
            VecM rc_aff = w_.cwiseProduct(lam);
            VecN rhs = -rd - A.transpose() * ((lam.cwiseProduct(rp) - rc_aff).cwiseQuotient(wS));
            VecN dz_aff = ldlt.solve(rhs);
            if (!dz_aff.allFinite()) break;
            VecM dw_aff = -rp - A * dz_aff;
            VecM dlam_aff = (-rc_aff - lam.cwiseProduct(dw_aff)).cwiseQuotient(wS);
            if (!dw_aff.allFinite() || !dlam_aff.allFinite()) break;

            const double ap = stepToBoundary(w_, dw_aff, TAU), ad = stepToBoundary(lam, dlam_aff, TAU);
            const double mu_aff = std::max((w_ + ap * dw_aff).dot(lam + ad * dlam_aff) / MM, 0.0);
            double sigma = 0.0;
            if (mu > 1e-14) { const double r = mu_aff / mu; sigma = std::min(std::max(r * r * r, 0.0), 1.0); }

            // corrector
            VecM rc = w_.cwiseProduct(lam) + dw_aff.cwiseProduct(dlam_aff) - VecM::Constant(sigma * mu);
            rhs = -rd - A.transpose() * ((lam.cwiseProduct(rp) - rc).cwiseQuotient(wS));
            VecN dz = ldlt.solve(rhs);
            if (!dz.allFinite()) break;
            VecM dw = -rp - A * dz;
            VecM dlam = (-rc - lam.cwiseProduct(dw)).cwiseQuotient(wS);
            if (!dw.allFinite() || !dlam.allFinite()) break;

            const double alpha_p = stepToBoundary(w_, dw, TAU), alpha_d = stepToBoundary(lam, dlam, TAU);
            z += alpha_p * dz;
            w_ = (w_ + alpha_p * dw).cwiseMax(1e-12);
            lam = (lam + alpha_d * dlam).cwiseMax(1e-12);
            if (!z.allFinite() || !w_.allFinite() || !lam.allFinite()) break;
            zGood = z;
        }
        return zGood;
    }
};

} // namespace mpcnl

