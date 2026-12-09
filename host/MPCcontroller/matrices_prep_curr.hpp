#pragma once
#include "matrices_prep.hpp"
#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace mpc_prep_curr {

struct Params {
    double Ts = 1e-3;
    int Np = 20;
    int Nc = 5;
    int D  = 1;                

    double k_m = 97.5e-3;
    double i0 = 41.6e-3;
    double w0 = 2.0 * M_PI * 5840.0 / 60.0;
    double J_M = 71.7e-7;
    double J_L = 0.0;

    double Q = 100.0;
    double Rw = 10.0;
    Eigen::Vector3d Qndiag = Eigen::Vector3d(0.0211, 5.186e-05, 8.441e-06);
    double Rn = 1e-4;
    double Qdelay = 1e-9;

    double wmx = 100.0;
    double imx = 1.5;
    double Wslack = 1e6;
};

inline mpc_prep::Matrices compute(const Params &p)
{
    if (p.Nc < 1 || p.Np < p.Nc || p.D < 0 || p.Ts <= 0 || p.k_m == 0 || p.w0 <= 0 || p.i0 < 0 ||
        p.J_M + p.J_L <= 0 || p.Q <= 0 || p.Rw <= 0 || p.Rn <= 0 || p.Wslack <= 0 ||
        p.wmx <= 0 || p.imx <= 0 || p.Qdelay <= 0)
        throw std::invalid_argument("matrices_prep_curr: invalid parameter");

    using Eigen::MatrixXd;
    using Eigen::VectorXd;

    const int Np  = p.Np;
    const int Nc  = p.Nc;
    const int D   = p.D;
    const int nxp = 2;         
    const int n   = nxp + D;    
    const int na  = n + 1;      
    const double J = p.J_M + p.J_L;
    const double b = p.k_m * p.i0 / p.w0;

    MatrixXd Mc = MatrixXd::Zero(3, 3);
    Mc << -b / J, 0, p.k_m / J,
           1,     0, 0,
           0,     0, 0;
    const MatrixXd M0 = mpc_prep::expm(Mc * p.Ts);

    const MatrixXd A  = M0.topLeftCorner(nxp, nxp);
    const VectorXd B  = M0.block(0, nxp, nxp, 1);
    const VectorXd Bd = B;

    MatrixXd As = MatrixXd::Zero(n, n);
    VectorXd Bs = VectorXd::Zero(n), Bds = VectorXd::Zero(n);
    if (D == 0) {
        As = A;
        Bs = B;
        Bds = Bd;
    } else {
        As.topLeftCorner(nxp, nxp) = A;
        As.block(0, nxp, nxp, 1) = B;                                   
        for (int i = 0; i < D - 1; ++i) As(nxp + i, nxp + i + 1) = 1.0; 
        Bs(n - 1) = 1.0;                                                
        Bds.head(nxp) = Bd;
    }

    mpc_prep::Matrices m;
    m.umx = p.imx;

    m.Aaug = MatrixXd::Zero(na, na);
    m.Aaug.topLeftCorner(n, n) = As;
    m.Aaug.block(0, n, n, 1) = Bds;
    m.Aaug(n, n) = 1.0;
    m.Baug = VectorXd::Zero(na);
    m.Baug.head(n) = Bs;
    m.Caug = MatrixXd::Zero(1, na);
    m.Caug(0, 1) = 1.0;

    MatrixXd Qn = MatrixXd::Zero(na, na);
    Qn(0, 0) = p.Qndiag(0);
    Qn(1, 1) = p.Qndiag(1);
    for (int i = 0; i < D; ++i) Qn(nxp + i, nxp + i) = p.Qdelay;
    Qn(n, n) = p.Qndiag(2);
    MatrixXd Rn(1, 1);
    Rn(0, 0) = p.Rn;

    const MatrixXd P = mpc_prep::filterRiccati(m.Aaug, m.Caug, Qn, Rn);
    const MatrixXd S = m.Caug * P * m.Caug.transpose() + Rn;
    m.Mgain = P * m.Caug.transpose() * S.inverse();
    m.Lgain = m.Aaug * m.Mgain;

    std::vector<MatrixXd> pw(Np);
    std::vector<VectorXd> pwB(Np);       
    pw[0] = MatrixXd::Identity(n, n);
    for (int k = 1; k < Np; ++k) pw[k] = As * pw[k - 1];
    for (int k = 0; k < Np; ++k) {
        const VectorXd t = pw[k] * Bs;
        pwB[k] = t.head(nxp);
    }

    MatrixXd Sx(nxp * Np, n), Su = MatrixXd::Zero(nxp * Np, Np);
    VectorXd Sd(nxp * Np);
    MatrixXd Asum = MatrixXd::Zero(n, n);
    for (int kk = 1; kk <= Np; ++kk) {
        const int r = (kk - 1) * nxp;
        const MatrixXd Ak = As * pw[kk - 1];              
        Sx.block(r, 0, nxp, n) = Ak.topRows(nxp);
        Asum += pw[kk - 1];
        const VectorXd dd = Asum * Bds;
        Sd.segment(r, nxp) = dd.head(nxp);
        for (int mm = 0; mm < kk; ++mm) Su.block(r, mm, nxp, 1) = pwB[kk - 1 - mm];
    }

    MatrixXd Cpos = MatrixXd::Zero(Np, nxp * Np);
    MatrixXd Cvel = MatrixXd::Zero(Np, nxp * Np);
    for (int k = 0; k < Np; ++k) {
        Cvel(k, nxp * k) = 1.0;
        Cpos(k, nxp * k + 1) = 1.0;
    }

    const MatrixXd Yx = Cpos * Sx;
    const MatrixXd Yu_full = Cpos * Su;
    const VectorXd Yd = Cpos * Sd;
    const MatrixXd Vx = Cvel * Sx;
    const MatrixXd Vu_full = Cvel * Su;
    const VectorXd Vd = Cvel * Sd;

    MatrixXd Lc = MatrixXd::Zero(Nc, Nc);
    for (int i = 0; i < Nc; ++i)
        for (int j = 0; j <= i; ++j) Lc(i, j) = 1.0;

    MatrixXd Tu = MatrixXd::Zero(Np, Nc);
    Tu.topLeftCorner(Nc, Nc).setIdentity();
    for (int i = Nc; i < Np; ++i) Tu(i, Nc - 1) = 1.0;

    const MatrixXd Tdu = Tu * Lc;
    const VectorXd Tu0 = Tu * VectorXd::Ones(Nc);

    const MatrixXd Yu = Yu_full * Tdu;
    const VectorXd Yuu = Yu_full * Tu0;
    const MatrixXd Vu = Vu_full * Tdu;
    const VectorXd Vuu = Vu_full * Tu0;

    const MatrixXd Huu = 2.0 * (p.Q * Yu.transpose() * Yu + p.Rw * MatrixXd::Identity(Nc, Nc));
    m.H = MatrixXd::Zero(2 * Nc, 2 * Nc);
    m.H.topLeftCorner(Nc, Nc) = Huu;
    m.H.bottomRightCorner(Nc, Nc) = 2.0 * p.Wslack * MatrixXd::Identity(Nc, Nc);

    m.Fx  = 2.0 * p.Q * Yu.transpose() * Yx;       
    m.Fu0 = 2.0 * p.Q * Yu.transpose() * Yuu;
    m.Fd  = 2.0 * p.Q * Yu.transpose() * Yd;
    m.Fr  = -2.0 * p.Q * Yu.transpose();           

    const int MM = 2 * Np + 3 * Nc;
    const MatrixXd INc = MatrixXd::Identity(Nc, Nc);
    m.Aineq = MatrixXd::Zero(MM, 2 * Nc);
    m.Ex = MatrixXd::Zero(MM, n);
    m.Eu0 = VectorXd::Zero(MM);
    m.Ed = VectorXd::Zero(MM);
    m.bconst = VectorXd::Zero(MM);

    int r = 0;
    m.Aineq.block(r, 0, Np, Nc) = Vu;
    m.Ex.block(r, 0, Np, n) = -Vx;
    m.Eu0.segment(r, Np) = -Vuu;
    m.Ed.segment(r, Np) = -Vd;
    m.bconst.segment(r, Np).setConstant(p.wmx);
    r += Np;
    m.Aineq.block(r, 0, Np, Nc) = -Vu;
    m.Ex.block(r, 0, Np, n) = Vx;
    m.Eu0.segment(r, Np) = Vuu;
    m.Ed.segment(r, Np) = Vd;
    m.bconst.segment(r, Np).setConstant(p.wmx);
    r += Np;

    {
        const double wFree = 10.0 * p.wmx;
        for (int k = 0; k < D && k < Np; ++k) {
            for (int blk = 0; blk < 2; ++blk) {
                const int row = blk * Np + k;
                m.Aineq.row(row).setZero();
                m.Ex.row(row).setZero();
                m.Eu0(row) = 0.0;
                m.Ed(row) = 0.0;
                m.bconst(row) = wFree;
            }
        }
    }

    m.Aineq.block(r, 0, Nc, Nc) = Lc;
    m.Aineq.block(r, Nc, Nc, Nc) = -INc;
    m.Eu0.segment(r, Nc).setConstant(-1.0);
    m.bconst.segment(r, Nc).setConstant(p.imx);
    r += Nc;
    m.Aineq.block(r, 0, Nc, Nc) = -Lc;
    m.Aineq.block(r, Nc, Nc, Nc) = -INc;
    m.Eu0.segment(r, Nc).setConstant(1.0);
    m.bconst.segment(r, Nc).setConstant(p.imx);
    r += Nc;
    m.Aineq.block(r, Nc, Nc, Nc) = -INc;

    if (!m.H.allFinite() || !m.Mgain.allFinite() || !m.Aineq.allFinite())
        throw std::runtime_error("matrices_prep_curr: non-finite result");

    return m;
}

}

