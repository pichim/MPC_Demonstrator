#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <algorithm>

namespace mpc_current_ref_fixed {
    constexpr int Np  = 20;
    constexpr int Nc  = 5;
    constexpr int NXP = 2;            
    constexpr int ND  = 1;           
    constexpr int NX  = NXP + ND;    
    constexpr int NXA = NX + 1;      
    constexpr int NN  = 2 * Nc;
    constexpr int MM  = 2 * Np + 3 * Nc;
    constexpr int NR  = Np;
    static_assert(ND >= 0,  "Delay must be >= 0");
    static_assert(Nc <= Np, "Control horizon must be <= prediction horizon");
    static_assert(Nc >= 2,  "Warm-start shift requires Nc >= 2");
}

class MpcControllerCurr {
public:
    static constexpr int Np  = mpc_current_ref_fixed::Np;
    static constexpr int Nc  = mpc_current_ref_fixed::Nc;
    static constexpr int NXP = mpc_current_ref_fixed::NXP;
    static constexpr int ND  = mpc_current_ref_fixed::ND;
    static constexpr int NX  = mpc_current_ref_fixed::NX;
    static constexpr int NXA = mpc_current_ref_fixed::NXA;
    static constexpr int NN  = mpc_current_ref_fixed::NN;
    static constexpr int MM  = mpc_current_ref_fixed::MM;
    static constexpr int NR  = mpc_current_ref_fixed::NR;

    using MatU   = Eigen::Matrix<double, Nc, Nc>;
    using VecS   = Eigen::Matrix<double, Nc, 1>;
    using VecN   = Eigen::Matrix<double, NN, 1>;
    using VecM   = Eigen::Matrix<double, MM, 1>;
    using VecXA  = Eigen::Matrix<double, NXA, 1>;
    using VecX   = Eigen::Matrix<double, NX, 1>;
    using VecR   = Eigen::Matrix<double, NR, 1>;
    using VecP   = Eigen::Matrix<double, NX + 2, 1>;
    using MatFf  = Eigen::Matrix<double, Nc, NX + 2>;
    using MatFr  = Eigen::Matrix<double, Nc, NR>;
    using MatEb  = Eigen::Matrix<double, MM, NX + 2>;
    using MatAcl = Eigen::Matrix<double, NXA, NXA>;
    using MatLg  = Eigen::Matrix<double, NXA, 1>;

    static constexpr int    MAX_IT      = 50;
    static constexpr double TOL_FEAS    = 1e-4;
    static constexpr double TOL_MU      = 1e-4;
    static constexpr double TAU         = 0.995;
    static constexpr double W_INIT_MIN  = 1e-1;
    static constexpr double W_INIT_MU   = 1e-1;
    static constexpr double REG         = 1e-6;

    MpcControllerCurr(const Eigen::MatrixXd& H_, const Eigen::MatrixXd& Aineq_,
                  const Eigen::MatrixXd& Fx_, const Eigen::VectorXd& Fu0_,
                  const Eigen::VectorXd& Fd_, const Eigen::MatrixXd& Fr_,
                  const Eigen::MatrixXd& Ex_, const Eigen::VectorXd& Eu0_,
                  const Eigen::VectorXd& Ed_, const Eigen::VectorXd& bconst_,
                  double umx_,
                  const Eigen::MatrixXd& Aaug_, const Eigen::VectorXd& Baug_,
                  const Eigen::MatrixXd& Caug_, const Eigen::MatrixXd& Mgain_)
        : umx(umx_)
    {
        auto check = [](const char* name, int r, int c, int er, int ec) {
            if (r != er || c != ec)
                throw std::invalid_argument(std::string("MpcControllerCurr: ") + name +
                    " has dimension " + std::to_string(r) + "x" + std::to_string(c) +
                    " but expected " + std::to_string(er) + "x" + std::to_string(ec) +
                    " for compiled-in Np=" + std::to_string(Np) + ", Nc=" + std::to_string(Nc) +
                    ", ND=" + std::to_string(ND));
        };

        check("H", (int)H_.rows(), (int)H_.cols(), NN, NN);
        check("Aineq", (int)Aineq_.rows(), (int)Aineq_.cols(), MM, NN);
        check("Fx", (int)Fx_.rows(), (int)Fx_.cols(), Nc, NX);
        check("Fu0", (int)Fu0_.size(), 1, Nc, 1);
        check("Fd", (int)Fd_.size(), 1, Nc, 1);
        check("Fr", (int)Fr_.rows(), (int)Fr_.cols(), Nc, NR);
        check("Ex", (int)Ex_.rows(), (int)Ex_.cols(), MM, NX);
        check("Eu0", (int)Eu0_.size(), 1, MM, 1);
        check("Ed", (int)Ed_.size(), 1, MM, 1);
        check("bconst", (int)bconst_.size(), 1, MM, 1);
        check("Aaug", (int)Aaug_.rows(), (int)Aaug_.cols(), NXA, NXA);
        check("Baug", (int)Baug_.size(), 1, NXA, 1);
        check("Caug", (int)Caug_.rows(), (int)Caug_.cols(), 1, NXA);

        Eigen::MatrixXd H = H_, A = Aineq_;
        double twoWslack = H(Nc, Nc);
        if (twoWslack > 0.0) {
            double wslack = twoWslack / 2.0;
            double sscale = std::sqrt(wslack);
            H.block(Nc, Nc, Nc, Nc) /= wslack;
            A.block(0, Nc, MM, Nc) /= sscale;
        }

        const double eps = 1e-12;
        if (H.topRightCorner(Nc, Nc).cwiseAbs().maxCoeff() > eps)
            throw std::invalid_argument("MpcControllerCurr: H couples du and slack (unsupported)");
        Eigen::MatrixXd Hss = H.bottomRightCorner(Nc, Nc);
        Eigen::MatrixXd HssD = Hss.diagonal().asDiagonal();
        if ((Hss - HssD).cwiseAbs().maxCoeff() > eps)
            throw std::invalid_argument("MpcControllerCurr: slack block of H not diagonal (unsupported)");

        Eigen::MatrixXd Hu_ = H.topLeftCorner(Nc, Nc);
        Hu = 0.5 * (Hu_ + Hu_.transpose());
        hs = Hss.diagonal();
        HuReg = Hu + REG * MatU::Identity();
        hsReg = hs.array() + REG;

        rowPtr.assign(MM + 1, 0);
        sCol.assign(MM, -1);
        sVal.assign(MM, 0.0);
        for (int i = 0; i < MM; ++i) {
            rowPtr[i] = (int)uIdx.size();
            for (int j = 0; j < Nc; ++j)
                if (std::abs(A(i, j)) > eps) { uIdx.push_back(j); uVal.push_back(A(i, j)); }
            int ns = 0;
            for (int j = Nc; j < NN; ++j)
                if (std::abs(A(i, j)) > eps) {
                    if (++ns > 1)
                        throw std::invalid_argument("MpcControllerCurr: a constraint row has >1 slack entry");
                    sCol[i] = j - Nc; sVal[i] = A(i, j);
                }
        }
        rowPtr[MM] = (int)uIdx.size();

        Fr = Fr_;

        Ff.template leftCols<NX>() = Fx_;
        Ff.col(NX)     = Fu0_;
        Ff.col(NX + 1) = Fd_;

        Eb.template leftCols<NX>() = Ex_;
        Eb.col(NX)     = Eu0_;
        Eb.col(NX + 1) = Ed_;
        bconst = bconst_;

        if (Mgain_.rows() == 1 && Mgain_.cols() == NXA) {
            Mgain = Mgain_.transpose();
        } else if (Mgain_.rows() == NXA && Mgain_.cols() == 1) {
            Mgain = Mgain_;
        } else {
            throw std::invalid_argument("MpcControllerCurr: Mgain must be " + std::to_string(NXA) +
                                        "x1 or 1x" + std::to_string(NXA));
        }

        Caug = Caug_;
        Aaug = Aaug_;
        Baug = Baug_;

        xhat.setZero();
        uHist.setZero();
        z_prev.setZero();
        u_prev_valid = 0.0;
        fail_count = 0;
    }

    struct Result {
        double u_apply;
        VecXA xhat;        
        int status;
        int iters;
        int fault;
    };

    void setApplied(double u) {
        u_prev_valid = u;
        if (ND > 0) { uHist(ND - 1) = u; xhat(NX - 1) = u; }
    }

    Result step(double ymeas, const VecR& rref) {
        Result out;
        out.status = 0; out.iters = 0; out.fault = 0;

        if (!xhat.allFinite()) xhat.setZero();
        if (!z_prev.allFinite()) z_prev.setZero();
        if (!std::isfinite(u_prev_valid)) u_prev_valid = 0.0;

        // x(k|k-1) with the exactly known delay states
        VecXA xp = xhat;
        xp.template segment<ND>(NXP) = uHist;

        if (!(std::isfinite(ymeas) && rref.allFinite())) {
            fallback(out);
            xhat = Aaug * xp + Baug * out.u_apply;
            out.xhat = xp;
            return out;
        }

        const double u_old = u_prev_valid;

        VecXA xf = xp + Mgain * (ymeas - (Caug * xp)(0, 0));
        if (!xf.allFinite()) {
            fallback(out);
            xhat = Aaug * xp + Baug * out.u_apply;
            out.xhat = xp;
            return out;
        }
        xf.template segment<ND>(NXP) = uHist;

        VecP p;
        p << xf.template head<NX>(), u_old, xf(NX);

        VecN f;
        f.template head<Nc>() = Ff * p + Fr * rref;
        f.template tail<Nc>().setZero();
        VecM bineq = bconst + Eb * p;

        if (!f.allFinite() || !bineq.allFinite()) {
            fallback(out);
            xhat = Aaug * xf + Baug * out.u_apply;
            out.xhat = xf;
            return out;
        }

        VecN z0;
        z0.template head<Nc - 1>() = z_prev.template segment<Nc - 1>(1);
        z0(Nc - 1)                 = 0.0;
        z0.template segment<Nc - 1>(Nc) = z_prev.template segment<Nc - 1>(Nc + 1);
        z0(NN - 1)                      = z_prev(NN - 1);

        int status, iters;
        VecN z = qpSolveIPM(f, bineq, z0, status, iters);
        out.iters = iters;

        double u_apply;
        if (status == 1) {
            fail_count = 0;
            u_apply = u_old + z(0);
            z_prev = z;
        } else {
            fail_count++;
            if (fail_count >= MAX_CONSEC_FAIL) {
                u_apply = SAFE_U;
                out.fault = 1;
            } else if (!z.allFinite()) {
                u_apply = u_prev_valid;
            } else {
                u_apply = u_old + z(0);
                z_prev = z;
            }
        }
        out.status = status;

        u_apply = std::min(std::max(u_apply, -umx), umx);
        commit(u_apply);

        xhat = Aaug * xf + Baug * u_apply;

        out.u_apply = u_apply;
        out.xhat = xf;
        return out;
    }

    Result step(double ymeas, double theta_ref) {
        return step(ymeas, VecR::Constant(theta_ref));
    }

private:
    MatU   Hu, HuReg;
    VecS   hs, hsReg;
    MatFf  Ff;
    MatFr  Fr;
    MatEb  Eb;
    VecM   bconst;
    MatAcl Aaug;
    VecXA  Baug;
    MatLg  Mgain;
    Eigen::Matrix<double, 1, NXA> Caug;
    double umx;

    std::vector<int>    rowPtr, uIdx, sCol;
    std::vector<double> uVal, sVal;

    VecXA xhat;                              
    Eigen::Matrix<double, ND, 1> uHist;      
    VecN  z_prev;
    double u_prev_valid;
    int fail_count;

    MatU S, B;
    VecS D, Dinv;
    Eigen::LLT<MatU>  llt;
    Eigen::LDLT<MatU> ldlt;
    bool useLDLT = false;

    static constexpr int MAX_CONSEC_FAIL = 5;
    static constexpr double SAFE_U = 0.0;

    void commit(double u) {
        u_prev_valid = u;
        for (int i = 0; i + 1 < ND; ++i) uHist(i) = uHist(i + 1);
        if (ND > 0) uHist(ND - 1) = u;
    }

    void fallback(Result& out) {
        fail_count++;
        double u_apply;
        if (fail_count >= MAX_CONSEC_FAIL) { u_apply = SAFE_U; out.fault = 1; }
        else u_apply = u_prev_valid;
        u_apply = std::min(std::max(u_apply, -umx), umx);
        commit(u_apply);
        out.u_apply = u_apply;
        out.status = 0;
    }

    void mulA(const VecN& z, VecM& out) const {
        const double* zp = z.data();
        for (int i = 0; i < MM; ++i) {
            double acc = 0.0;
            for (int k = rowPtr[i]; k < rowPtr[i + 1]; ++k) acc += uVal[k] * zp[uIdx[k]];
            if (sCol[i] >= 0) acc += sVal[i] * zp[Nc + sCol[i]];
            out(i) = acc;
        }
    }
    void mulAT(const VecM& v, VecN& out) const {
        out.setZero();
        double* op = out.data();
        for (int i = 0; i < MM; ++i) {
            const double vi = v(i);
            for (int k = rowPtr[i]; k < rowPtr[i + 1]; ++k) op[uIdx[k]] += uVal[k] * vi;
            if (sCol[i] >= 0) op[Nc + sCol[i]] += sVal[i] * vi;
        }
    }

    void factorize(const VecM& Wm) {
        S = HuReg;
        D = hsReg;
        B.setZero();
        for (int i = 0; i < MM; ++i) {
            const double wi = Wm(i);
            const int k0 = rowPtr[i], k1 = rowPtr[i + 1];
            for (int a = k0; a < k1; ++a) {
                const int p = uIdx[a];
                const double wa = wi * uVal[a];
                for (int b = k0; b <= a; ++b) S(p, uIdx[b]) += wa * uVal[b];
            }
            const int q = sCol[i];
            if (q >= 0) {
                const double ws = wi * sVal[i];
                D(q) += ws * sVal[i];
                for (int a = k0; a < k1; ++a) B(uIdx[a], q) += ws * uVal[a];
            }
        }
        Dinv = D.cwiseInverse();
        MatU Bs = B * Dinv.cwiseSqrt().asDiagonal();
        S.template selfadjointView<Eigen::Lower>().rankUpdate(Bs, -1.0);

        llt.compute(S);
        useLDLT = (llt.info() != Eigen::Success);
        if (useLDLT) ldlt.compute(S);
    }

    VecN solveK(const VecN& r) const {
        const VecS rs = r.template tail<Nc>();
        const VecS rhs = r.template head<Nc>() - B * rs.cwiseProduct(Dinv);
        VecS xu = useLDLT ? VecS(ldlt.solve(rhs)) : VecS(llt.solve(rhs));
        VecS xs = (rs - B.transpose() * xu).cwiseProduct(Dinv);
        VecN x;
        x.template head<Nc>() = xu;
        x.template tail<Nc>() = xs;
        return x;
    }

    static double stepToBoundary(const VecM& v, const VecM& dv, double tau) {
        double alpha = 1.0;
        for (int i = 0; i < MM; ++i)
            if (dv(i) < -1e-12) { double r = -v(i) / dv(i); if (r < alpha) alpha = r; }
        alpha *= tau;
        return alpha < 0.0 ? 0.0 : (alpha > 1.0 ? 1.0 : alpha);
    }

    VecN qpSolveIPM(const VecN& f, const VecM& b, const VecN& z0, int& status, int& iters) {
        VecN z = z0, zGood = z0;
        VecM Az, rp, dw, dlam, dw_aff, dlam_aff, Adz, tmp;
        VecN rd, ATl, dz, dz_aff, rhs, tmpN;

        mulA(z, Az);
        VecM w   = (b - Az).cwiseMax(W_INIT_MIN);
        VecM lam = (W_INIT_MU * w.cwiseInverse()).cwiseMax(1e-6);

        status = 0; iters = 0;

        for (int it = 1; it <= MAX_IT; ++it) {
            iters = it;

            mulA(z, Az);
            mulAT(lam, ATl);
            rd.template head<Nc>() = Hu * z.template head<Nc>() + f.template head<Nc>() + ATl.template head<Nc>();
            rd.template tail<Nc>() = hs.cwiseProduct(z.template tail<Nc>()) + f.template tail<Nc>() + ATl.template tail<Nc>();
            rp = Az + w - b;
            const double mu = w.dot(lam) / MM;

            if (rd.template lpNorm<Eigen::Infinity>() < TOL_FEAS &&
                rp.template lpNorm<Eigen::Infinity>() < TOL_FEAS && mu < TOL_MU) {
                status = 1; zGood = z; break;
            }

            const VecM wSafe = w.cwiseMax(1e-12);
            factorize(lam.cwiseQuotient(wSafe));

            const VecM rc_aff = w.cwiseProduct(lam);
            tmp = (lam.cwiseProduct(rp) - rc_aff).cwiseQuotient(wSafe);
            mulAT(tmp, tmpN);
            rhs = -rd - tmpN;
            dz_aff = solveK(rhs);
            if (!dz_aff.allFinite()) break;
            mulA(dz_aff, Adz);
            dw_aff = -rp - Adz;
            dlam_aff = (-rc_aff - lam.cwiseProduct(dw_aff)).cwiseQuotient(wSafe);
            if (!dw_aff.allFinite() || !dlam_aff.allFinite()) break;

            const double ap_aff = stepToBoundary(w, dw_aff, TAU);
            const double ad_aff = stepToBoundary(lam, dlam_aff, TAU);
            const double mu_aff = std::max((w + ap_aff * dw_aff).dot(lam + ad_aff * dlam_aff) / MM, 0.0);

            double sigma = 0.0;
            if (mu > 1e-14) {
                const double ratio = mu_aff / mu;
                sigma = std::min(std::max(ratio * ratio * ratio, 0.0), 1.0);
            }

            const VecM rc = w.cwiseProduct(lam) + dw_aff.cwiseProduct(dlam_aff)
                          - VecM::Constant(sigma * mu);
            tmp = (lam.cwiseProduct(rp) - rc).cwiseQuotient(wSafe);
            mulAT(tmp, tmpN);
            rhs = -rd - tmpN;
            dz = solveK(rhs);
            if (!dz.allFinite()) break;
            mulA(dz, Adz);
            dw = -rp - Adz;
            dlam = (-rc - lam.cwiseProduct(dw)).cwiseQuotient(wSafe);
            if (!dw.allFinite() || !dlam.allFinite()) break;

            const double alpha_p = stepToBoundary(w, dw, TAU);
            const double alpha_d = stepToBoundary(lam, dlam, TAU);

            z += alpha_p * dz;
            w = (w + alpha_p * dw).cwiseMax(1e-12);
            lam = (lam + alpha_d * dlam).cwiseMax(1e-12);

            if (!z.allFinite() || !w.allFinite() || !lam.allFinite()) break;
            zGood = z;
        }
        return zGood;
    }
};

