#include "slam/graph_slam.h"
#include "slam/types.h"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <random>
#include <string>
#include <vector>

using namespace slam;

// ============================================================
// Mock test: batch graph optimization with Ceres
// ============================================================

struct GroundTruth {
    std::vector<SE3> T_cw_gt;
    std::vector<SE3> T_mw_gt;
    SE3 T_mc_gt;
};

SE3 rotY(double yaw) {
    Eigen::AngleAxisd aa(yaw, Eigen::Vector3d::UnitY());
    return SE3(SO3(Eigen::Matrix3d(aa)), Eigen::Vector3d::Zero());
}

GroundTruth generateGroundTruth(int N, double dt, double radius, double omega) {
    GroundTruth gt;
    gt.T_mc_gt = makeT(Matrix3::Identity(), Eigen::Vector3d(0.2, 0.5, 0.0));
    for (int i = 0; i < N; ++i) {
        const double t = i * dt;
        const double yaw = -omega * t;
        SE3 T_mw(rotY(yaw).rotationMatrix(),
                 Eigen::Vector3d(radius * std::cos(omega * t), 0.0,
                                 radius * std::sin(omega * t)));
        gt.T_mw_gt.push_back(T_mw);
        gt.T_cw_gt.push_back(T_mw * gt.T_mc_gt.inverse());
    }
    return gt;
}

SE3 addNoiseSE3(const SE3& T, double std_pos, double std_rot, std::mt19937& rng) {
    std::normal_distribution<double> dist(0.0, 1.0);
    Vector6 xi = Vector6::Zero();
    for (int i = 0; i < 3; ++i) xi(i) = dist(rng) * std_pos;
    for (int i = 3; i < 6; ++i) xi(i) = dist(rng) * std_rot;
    return T * SE3::exp(xi);
}

double computeATE(const std::vector<SE3>& est, const std::vector<SE3>& gt) {
    double sum = 0.0;
    const int n = (int)std::min(est.size(), gt.size());
    for (int i = 0; i < n; ++i) {
        const Eigen::Vector3d d = est[i].translation() - gt[i].translation();
        sum += d.dot(d);
    }
    return std::sqrt(sum / n);
}

double computeRotError(const SO3& R_est, const SO3& R_gt) {
    return (R_est * R_gt.inverse()).log().norm() * 180.0 / M_PI;
}

void infoToInfo6(Matrix6& info, const double p0, const double p1, const double p2,
                 const double r0, const double r1, const double r2) {
    info = Matrix6::Zero();
    info(0, 0) = p0; info(1, 1) = p1; info(2, 2) = p2;
    info(3, 3) = r0; info(4, 4) = r1; info(5, 5) = r2;
}

// ============================================================
// Handoff validation helpers (items 4-7)
// ============================================================

int g_failures = 0;

SE3 makePose(double rx, double ry, double rz, const Vector3& t) {
    const Eigen::Matrix3d R =
        Eigen::AngleAxisd(rx, Vector3::UnitX()).toRotationMatrix() *
        Eigen::AngleAxisd(ry, Vector3::UnitY()).toRotationMatrix() *
        Eigen::AngleAxisd(rz, Vector3::UnitZ()).toRotationMatrix();
    return makeT(R, t);
}

void check(bool ok, const std::string& name, const std::string& detail = "") {
    std::cout << "  [" << (ok ? "PASS" : "FAIL") << "] " << name;
    if (!detail.empty()) std::cout << " (" << detail << ")";
    std::cout << "\n";
    if (!ok) ++g_failures;
}

double matrixMaxDiff(const Eigen::MatrixXd& A, const Eigen::MatrixXd& B) {
    return (A - B).cwiseAbs().maxCoeff();
}

MapObs exactMapDelta(const SE3& Ti, const SE3& Tj, const SE3& Tmc) {
    const MapObs hi = observeMap(Ti * Tmc);
    const MapObs hj = observeMap(Tj * Tmc);
    MapObs delta;
    delta << hj(0) - hi(0), hj(1) - hi(1),
        std::atan2(std::sin(hj(2) - hi(2)), std::cos(hj(2) - hi(2)));
    return delta;
}

void runNoiselessFactorTests() {
    std::cout << "\n====================================================\n";
    std::cout << "  Noiseless single-factor residual tests\n";
    std::cout << "====================================================\n";

    const SE3 Ti = makePose(0.1, 0.4, -0.2, Vector3(1.0, -0.3, 2.0));
    const SE3 Tj = Ti * makePose(-0.15, -0.3, 0.1, Vector3(0.05, 0.1, 0.2));
    const SE3 Tmc = makePose(0.05, 0.2, -0.1, Vector3(0.2, 0.5, 0.1));
    const SE3 delta_T = Ti.inverse() * Tj;

    {
        GraphSLAM g;
        const int i = g.addNode(Ti);
        const int j = g.addNode(Tj);
        g.addVOFactor(i, j, delta_T, Matrix6::Identity());
        check(voResidual(Ti, Tj, delta_T).norm() < 1e-12,
              "VO raw residual at truth");
        check(g.getChi2() < 1e-18, "VO graph chi2 at truth");
    }
    {
        GraphSLAM g;
        const int cw = g.addNode(Ti);
        const int mc = g.addNode(Tmc);
        g.addMapFactor(cw, mc, observeMap(Ti * Tmc), Matrix3::Identity());
        check(g.getChi2() < 1e-18, "MAP graph chi2 at truth");
    }
    {
        GraphSLAM g;
        const int i = g.addNode(Ti);
        const int mc = g.addNode(Tmc);
        const int j = g.addNode(Tj);
        const MapObs delta = exactMapDelta(Ti, Tj, Tmc);
        g.addMinimapOdomFactor(i, mc, j, delta, Matrix3::Identity());
        check(g.getChi2() < 1e-18, "MAP_ODOM graph chi2 at truth");
    }
    {
        GraphSLAM g;
        const int p = g.addNode(Ti);
        g.addPriorFactor(p, Ti, Matrix6::Identity());
        check(g.getChi2() < 1e-18, "PRIOR graph chi2 at truth");
    }
    {
        // Regression: evaluate() must subtract the measured odometry delta.
        GraphSLAM g;
        const int i = g.addNode(Ti);
        const int mc = g.addNode(Tmc);
        const int j = g.addNode(Tj);
        const MapObs true_delta = exactMapDelta(Ti, Tj, Tmc);
        const MapObs bias(0.1, -0.05, 0.07);
        g.addMinimapOdomFactor(i, mc, j, true_delta + bias,
                               Matrix3::Identity());
        const double expected = bias.squaredNorm();
        check(std::abs(g.getChi2() - expected) < 1e-12,
              "MAP_ODOM chi2 includes measured delta",
              "chi2=" + std::to_string(g.getChi2()) +
                  " expected=" + std::to_string(expected));
    }
    {
        // Yaw wrap across +/-pi must not create a large residual.
        const SE3 Ta = makePose(0.0, M_PI - 0.01, 0.0, Vector3::Zero());
        const SE3 Tb = makePose(0.0, -M_PI + 0.01, 0.0, Vector3::Zero());
        GraphSLAM g;
        const int i = g.addNode(Ta);
        const int mc = g.addNode(SE3());
        const int j = g.addNode(Tb);
        g.addMinimapOdomFactor(i, mc, j, MapObs(0.0, 0.0, 0.02),
                               Matrix3::Identity());
        check(g.getChi2() < 1e-12, "MAP_ODOM yaw wrap across +/-pi");
    }
}

void runJacobianTests() {
    std::cout << "\n====================================================\n";
    std::cout << "  Analytic vs numerical Jacobian tests\n";
    std::cout << "====================================================\n";

    const double eps = 1e-6;
    const double tol = 1e-5;
    const SE3 Ti = makePose(0.2, 0.5, -0.3, Vector3(1.2, -0.4, 2.1));
    const SE3 Tj = Ti * makePose(-0.15, -0.4, 0.2, Vector3(0.12, 0.08, 0.25));
    const SE3 Tmc = makePose(0.1, 0.25, -0.15, Vector3(0.2, 0.5, 0.05));
    const SE3 delta_T =
        Ti.inverse() * Tj *
        makePose(0.02, -0.03, 0.01, Vector3(0.01, -0.02, 0.03));
    const MapObs obs = observeMap(Ti * Tmc) + MapObs(0.03, -0.02, 0.01);
    const MapObs delta = exactMapDelta(Ti, Tj, Tmc) + MapObs(-0.04, 0.02, 0.03);

    auto perturbation = [&](int k, double sign) {
        Vector6 d = Vector6::Zero();
        d(k) = sign * eps;
        return SE3::exp(d);
    };

    {
        Matrix6 Ji_a, Jj_a, Ji_n, Jj_n;
        voFactorJacobians(Ti, Tj, delta_T, Ji_a, Jj_a);
        for (int k = 0; k < 6; ++k) {
            const SE3 Ep = perturbation(k, +1.0);
            const SE3 Em = perturbation(k, -1.0);
            Ji_n.col(k) =
                (voResidual(Ti * Ep, Tj, delta_T) -
                 voResidual(Ti * Em, Tj, delta_T)) / (2.0 * eps);
            Jj_n.col(k) =
                (voResidual(Ti, Tj * Ep, delta_T) -
                 voResidual(Ti, Tj * Em, delta_T)) / (2.0 * eps);
        }
        const double err_i = (Ji_a - Ji_n).cwiseAbs().maxCoeff();
        const double err_j = (Jj_a - Jj_n).cwiseAbs().maxCoeff();
        check(err_i < tol && err_j < tol, "VO Jacobian",
              "err_i=" + std::to_string(err_i) +
                  " err_j=" + std::to_string(err_j));
    }
    {
        Eigen::Matrix<double, 3, 6> Hh_a, Hh_n;
        Hh_a = mapObsJacobian(Ti * Tmc);
        for (int k = 0; k < 6; ++k) {
            const SE3 Ep = perturbation(k, +1.0);
            const SE3 Em = perturbation(k, -1.0);
            const MapObs rp = observeMap(Ti * Tmc * Ep);
            const MapObs rm = observeMap(Ti * Tmc * Em);
            MapObs dr = rp - rm;
            dr(2) = std::atan2(std::sin(dr(2)), std::cos(dr(2)));
            Hh_n.col(k) = dr / (2.0 * eps);
        }
        const double err = (Hh_a - Hh_n).cwiseAbs().maxCoeff();
        check(err < tol, "MAP observation Jacobian",
              "err=" + std::to_string(err));
    }
    {
        Eigen::Matrix<double, 3, 6> Jcw_a, Jmc_a, Jcw_n, Jmc_n;
        mapFactorJacobians(Ti, Tmc, Jcw_a, Jmc_a);
        for (int k = 0; k < 6; ++k) {
            const SE3 Ep = perturbation(k, +1.0);
            const SE3 Em = perturbation(k, -1.0);
            Jcw_n.col(k) =
                (mapResidual(Ti * Ep, Tmc, obs) -
                 mapResidual(Ti * Em, Tmc, obs)) / (2.0 * eps);
            Jmc_n.col(k) =
                (mapResidual(Ti, Tmc * Ep, obs) -
                 mapResidual(Ti, Tmc * Em, obs)) / (2.0 * eps);
        }
        const double err_cw = (Jcw_a - Jcw_n).cwiseAbs().maxCoeff();
        const double err_mc = (Jmc_a - Jmc_n).cwiseAbs().maxCoeff();
        check(err_cw < tol && err_mc < tol, "MAP Jacobian",
              "err_cw=" + std::to_string(err_cw) +
                  " err_mc=" + std::to_string(err_mc));
    }
    {
        Eigen::Matrix<double, 3, 6> Ji_a, Jmc_a, Jj_a;
        Eigen::Matrix<double, 3, 6> Ji_n, Jmc_n, Jj_n;
        minimapOdomJacobians(Ti, Tj, Tmc, Ji_a, Jmc_a, Jj_a);
        auto residual = [&](const SE3& a, const SE3& b, const SE3& e) {
            return minimapOdomResidual(a, b, e, delta);
        };
        for (int k = 0; k < 6; ++k) {
            const SE3 Ep = perturbation(k, +1.0);
            const SE3 Em = perturbation(k, -1.0);
            Ji_n.col(k) =
                (residual(Ti * Ep, Tj, Tmc) -
                 residual(Ti * Em, Tj, Tmc)) / (2.0 * eps);
            Jmc_n.col(k) =
                (residual(Ti, Tj, Tmc * Ep) -
                 residual(Ti, Tj, Tmc * Em)) / (2.0 * eps);
            Jj_n.col(k) =
                (residual(Ti, Tj * Ep, Tmc) -
                 residual(Ti, Tj * Em, Tmc)) / (2.0 * eps);
        }
        const double err_i = (Ji_a - Ji_n).cwiseAbs().maxCoeff();
        const double err_mc = (Jmc_a - Jmc_n).cwiseAbs().maxCoeff();
        const double err_j = (Jj_a - Jj_n).cwiseAbs().maxCoeff();
        check(err_i < tol && err_mc < tol && err_j < tol,
              "MAP_ODOM Jacobian",
              "err_i=" + std::to_string(err_i) +
                  " err_mc=" + std::to_string(err_mc) +
                  " err_j=" + std::to_string(err_j));
    }
    {
        const SE3 T_prior = Ti * makePose(0.01, -0.02, 0.01,
                                          Vector3(0.02, -0.01, 0.03));
        const Matrix6 J_a = priorFactorJacobian(Ti, T_prior);
        Matrix6 J_n;
        for (int k = 0; k < 6; ++k) {
            const SE3 Ep = perturbation(k, +1.0);
            const SE3 Em = perturbation(k, -1.0);
            J_n.col(k) =
                (priorResidual(Ti * Ep, T_prior) -
                 priorResidual(Ti * Em, T_prior)) / (2.0 * eps);
        }
        const double err = (J_a - J_n).cwiseAbs().maxCoeff();
        check(err < tol, "PRIOR Jacobian",
              "err=" + std::to_string(err));
    }
    {
        // ES-EKF covariance reset identity:
        // log(exp(-dhat) * exp(dhat + eps)) ~= Jr(dhat) * eps,
        // where Jr(dhat) = Jl(-dhat) (used by EKFSLAM).
        Vector6 dhat;
        dhat << 0.05, -0.03, 0.02, 0.08, -0.06, 0.04;
        Vector6 eps;
        eps << 1e-4, -2e-4, 1.5e-4, -1e-4, 2e-4, -1.5e-4;
        const Vector6 dnew =
            (SE3::exp(-dhat) * SE3::exp(dhat + eps)).log();
        const Vector6 pred = SE3::leftJacobian(-dhat) * eps;
        const double err = (dnew - pred).norm();
        check(err < 1e-7, "EKF covariance reset Jacobian identity",
              "err=" + std::to_string(err));
    }
}

void runMarginalizationTests() {
    std::cout << "\n====================================================\n";
    std::cout << "  Schur marginalization tests\n";
    std::cout << "====================================================\n";

    const SE3 T0 = makePose(0.05, 0.3, -0.05, Vector3(0.5, -0.2, 1.0));
    const SE3 T1 = T0 * makePose(-0.02, -0.25, 0.03, Vector3(0.15, 0.05, 0.2));
    const SE3 Tmc = makePose(0.03, 0.15, -0.02, Vector3(0.2, 0.5, 0.0));
    const SE3 delta_T = T0.inverse() * T1;

    GraphSLAM exact;
    const int p0 = exact.addNode(T0);
    const int p1 = exact.addNode(T1);
    const int mc = exact.addNode(Tmc);
    exact.addVOFactor(p0, p1, delta_T, Matrix6::Identity());
    exact.addMapFactor(p0, mc, observeMap(T0 * Tmc), Matrix3::Identity());
    exact.addMinimapOdomFactor(p0, mc, p1, exactMapDelta(T0, T1, Tmc),
                               Matrix3::Identity());
    exact.addPriorFactor(p0, T0, Matrix6::Identity());
    const int old_factors = exact.numFactors();
    exact.marginalize(0);
    check(exact.numNodes() == 2, "marginalize removes oldest node");
    check(exact.numFactors() >= 1, "marginalize injects Schur prior");
    check(exact.numFactors() <= old_factors, "incident factors replaced");
    check(exact.getChi2() < 1e-18,
          "noiseless Schur prior is zero at ground truth");

    GraphSLAM reoptimized = exact;
    reoptimized.optimize(10, 1.0, false);
    check(reoptimized.getChi2() < 1e-18,
          "marginalized graph optimize keeps truth");
}

void analyzeHessian(const GraphSLAM& graph, const std::string& label,
                    bool include_priors, int ext_id) {
    const Eigen::MatrixXd H = graph.computeHessian(include_priors);
    const Eigen::MatrixXd Hsym = 0.5 * (H + H.transpose());
    const double sym_err = (H - H.transpose()).cwiseAbs().maxCoeff();
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(Hsym);
    const Eigen::VectorXd ev = eig.eigenvalues();
    const int dim = (int)ev.size();
    const double lambda_max = ev.maxCoeff();
    const double null_tol = 1e-6 * std::max(1.0, lambda_max);

    int nullity = 0;
    double lambda_min_pos = lambda_max;
    bool found_pos = false;
    for (int i = 0; i < dim; ++i) {
        if (std::abs(ev(i)) < null_tol) {
            ++nullity;
        } else if (!found_pos) {
            lambda_min_pos = ev(i);
            found_pos = true;
        }
    }

    std::cout << "\n--- Hessian observability: " << label << " ---\n";
    std::cout << "  dim=" << dim << " include_priors=" << include_priors
              << " symmetry_err=" << sym_err << "\n";
    std::cout << std::scientific << std::setprecision(3);
    std::cout << "  smallest " << std::min(dim, 8) << " Hessian eigenvalues:";
    for (int i = 0; i < std::min(dim, 8); ++i)
        std::cout << " " << ev(i);
    std::cout << "\n";
    std::cout << "  Jacobian singular values sqrt(max(lambda,0)):";
    for (int i = 0; i < std::min(dim, 8); ++i)
        std::cout << " " << std::sqrt(std::max(0.0, ev(i)));
    std::cout << "\n";
    std::cout << "  largest=" << lambda_max
              << " nullity(<" << null_tol << ")=" << nullity;
    if (found_pos && lambda_min_pos > 0.0) {
        const double cond_h = lambda_max / lambda_min_pos;
        std::cout << " cond(H,non-null)=" << cond_h
                  << " cond(J,non-null)=" << std::sqrt(cond_h);
    }
    std::cout << std::defaultfloat << "\n";

    const int show = std::min(dim, 8);
    for (int k = 0; k < show; ++k) {
        const Eigen::VectorXd v = eig.eigenvectors().col(k);
        int top_node = 0;
        double top_norm = -1.0;
        for (int n = 0; n < dim / 6; ++n) {
            const double nrm = v.segment(6 * n, 6).norm();
            if (nrm > top_norm) {
                top_norm = nrm;
                top_node = n;
            }
        }
        Eigen::VectorXd block = v.segment(6 * top_node, 6);
        if (block.norm() > 1e-12) block /= block.norm();
        std::cout << "    eig[" << k << "]=" << std::scientific
                  << std::setprecision(3) << ev(k) << std::defaultfloat
                  << " top_node=" << top_node
                  << (top_node == ext_id ? " (ext)" : " (pose)")
                  << " top_frac=" << std::fixed << std::setprecision(2) << top_norm
                  << " dir(tx,ty,tz,rx,ry,rz)=[" << block.transpose() << "]"
                  << std::defaultfloat << "\n";
    }
    check(sym_err < 1e-9, label + " Hessian symmetric");
}

int main() {
    std::cout << "====================================================\n";
    std::cout << "  Genshin SLAM - Graph Optimization Test (Ceres)\n";
    std::cout << "====================================================\n";

    runNoiselessFactorTests();
    runJacobianTests();
    runMarginalizationTests();

    const double radius = 5.0;
    const double omega = 0.3;
    const double dt = 0.1;
    const int N = 200;             // 20 s
    const int map_interval = 10;   // minimap every 1 s

    const double vo_pos_noise = 0.02;
    const double vo_rot_noise = 0.005;
    const double map_pos_noise = 0.15;
    const double map_rot_noise = 0.05;

    std::mt19937 rng(42);
    std::normal_distribution<double> nd(0.0, 1.0);

    std::cout << "Trajectory: circle r=" << radius << "m, " << N
              << " frames, minimap every " << map_interval << " frames\n";
    GroundTruth gt = generateGroundTruth(N, dt, radius, omega);
    std::cout << "True T_mc: t = [" << gt.T_mc_gt.translation().transpose()
              << "]^T\n\n";

    GraphSLAM graph;

    // --- Nodes: perturbed initial guesses ---
    Vector6 init_noise = Vector6::Zero();
    for (int i = 0; i < 3; ++i) init_noise(i) = nd(rng) * 0.05;
    for (int i = 3; i < 6; ++i) init_noise(i) = nd(rng) * 0.02;
    SE3 T_cw0_init = gt.T_cw_gt[0] * SE3::exp(init_noise);

    Vector6 mc_noise = Vector6::Zero();
    for (int i = 0; i < 6; ++i) mc_noise(i) = nd(rng) * 0.05;
    SE3 T_mc_init = gt.T_mc_gt * SE3::exp(mc_noise);

    std::vector<int> pose_ids(N);
    for (int i = 0; i < N; ++i) {
        if (i == 0) {
            pose_ids[i] = graph.addNode(T_cw0_init);
        } else {
            const SE3 delta_true = gt.T_cw_gt[i - 1].inverse() * gt.T_cw_gt[i];
            SE3 T_guess = graph.getNode(pose_ids[i - 1]) *
                          addNoiseSE3(delta_true, vo_pos_noise, vo_rot_noise, rng);
            // Small extra jitter to break exact VO consistency
            Vector6 jitter = Vector6::Zero();
            jitter(0) = nd(rng) * 0.01; jitter(1) = nd(rng) * 0.01;
            jitter(2) = nd(rng) * 0.01;
            jitter(3) = nd(rng) * 0.003; jitter(4) = nd(rng) * 0.003;
            jitter(5) = nd(rng) * 0.003;
            T_guess = T_guess * SE3::exp(jitter);
            pose_ids[i] = graph.addNode(T_guess);
        }
    }
    int ext_id = graph.addNode(T_mc_init);

    std::vector<SE3> init_poses(N);
    for (int i = 0; i < N; ++i) init_poses[i] = graph.getNode(pose_ids[i]);
    const double init_ate = computeATE(init_poses, gt.T_cw_gt);

    // --- Factors ---
    Matrix6 pri_info = Matrix6::Identity() * 1e4;
    graph.addPriorFactor(pose_ids[0], gt.T_cw_gt[0], pri_info);

// Prior on extrinsic: approximate calibration known at boot
    // (moderate weight; matches the EKF test's T_mc init uncertainty)
    Matrix6 ext_pri_info = Matrix6::Zero();
    for (int i = 0; i < 3; ++i) ext_pri_info(i, i) = 1.0 / (0.1 * 0.1);
    for (int i = 3; i < 6; ++i) ext_pri_info(i, i) = 1.0 / (0.05 * 0.05);
    graph.addPriorFactor(ext_id, T_mc_init, ext_pri_info);

    Matrix6 vo_info;
    infoToInfo6(vo_info, 1.0 / (vo_pos_noise * vo_pos_noise),
                1.0 / (vo_pos_noise * vo_pos_noise),
                1.0 / (vo_pos_noise * vo_pos_noise),
                1.0 / (vo_rot_noise * vo_rot_noise),
                1.0 / (vo_rot_noise * vo_rot_noise),
                1.0 / (vo_rot_noise * vo_rot_noise));
    for (int i = 1; i < N; ++i) {
        const SE3 delta_true = gt.T_cw_gt[i - 1].inverse() * gt.T_cw_gt[i];
        graph.addVOFactor(pose_ids[i - 1], pose_ids[i],
                          addNoiseSE3(delta_true, vo_pos_noise, vo_rot_noise, rng),
                          vo_info);
    }

    Matrix3 map_info = Matrix3::Zero();
    map_info(0, 0) = 1.0 / (map_pos_noise * map_pos_noise);
    map_info(1, 1) = 1.0 / (map_pos_noise * map_pos_noise);
    map_info(2, 2) = 1.0 / (map_rot_noise * map_rot_noise);
    for (int i = 0; i < N; ++i) {
        if (i % map_interval != 0) continue;
        const SE3& Tmw = gt.T_mw_gt[i];
        const Eigen::Matrix3d R = Tmw.rotationMatrix();
        MapObs obs;
        obs << Tmw.translation()(0) + nd(rng) * map_pos_noise,
               Tmw.translation()(2) + nd(rng) * map_pos_noise,
               std::atan2(R(0, 2), R(2, 2)) + nd(rng) * map_rot_noise;
graph.addMapFactor(pose_ids[i], ext_id, obs, map_info);
    }

    // Minimap frame-to-frame odometry factors (world-frame displacement)
    const double odom_pos_noise = 0.02;
    const double odom_rot_noise = 0.01;
    Matrix3 odom_info = Matrix3::Zero();
    odom_info(0, 0) = 1.0 / (odom_pos_noise * odom_pos_noise);
    odom_info(1, 1) = 1.0 / (odom_pos_noise * odom_pos_noise);
    odom_info(2, 2) = 1.0 / (odom_rot_noise * odom_rot_noise);
    for (int i = 1; i < N; ++i) {
        const Eigen::Vector3d ti = gt.T_mw_gt[i - 1].translation();
        const Eigen::Vector3d tj = gt.T_mw_gt[i].translation();
        const Eigen::Matrix3d Ri = gt.T_mw_gt[i - 1].rotationMatrix();
        const Eigen::Matrix3d Rj = gt.T_mw_gt[i].rotationMatrix();
        MapObs d_true;
        d_true << tj(0) - ti(0), tj(2) - ti(2),
                  std::atan2(Rj(0, 2), Rj(2, 2)) - std::atan2(Ri(0, 2), Ri(2, 2));
        while (d_true(2) > M_PI) d_true(2) -= 2.0 * M_PI;
        while (d_true(2) < -M_PI) d_true(2) += 2.0 * M_PI;
        MapObs d_meas;
        d_meas << d_true(0) + nd(rng) * odom_pos_noise,
                  d_true(1) + nd(rng) * odom_pos_noise,
                  d_true(2) + nd(rng) * odom_rot_noise;
        graph.addMinimapOdomFactor(pose_ids[i - 1], ext_id, pose_ids[i],
                                   d_meas, odom_info);
    }

    // --- Optimize ---
    const double initial_chi2 = graph.getChi2();
    std::cout << "Initial chi2: " << initial_chi2 << "\n";
    graph.optimize(50, 1.0, true);
    const double final_chi2 = graph.getChi2();
    std::cout << "Final chi2:   " << final_chi2 << "\n\n";

    const GraphSolveSummary& solve = graph.lastSolveSummary();
    check(solve.usable, "Ceres solution usable",
          "termination=" + solve.termination_type);
    check(solve.termination_type == "CONVERGENCE",
          "Ceres converged before max iterations",
          "iterations=" + std::to_string(solve.iterations));
    check(!solve.iteration_log.empty(), "Ceres iteration log captured",
          "entries=" + std::to_string(solve.iteration_log.size()));
    check(std::abs(initial_chi2 - 2.0 * solve.initial_cost) <
              1e-6 * std::max(1.0, initial_chi2),
          "initial chi2 matches Ceres cost",
          "chi2=" + std::to_string(initial_chi2) +
              " cost=" + std::to_string(solve.initial_cost));
    check(std::abs(final_chi2 - 2.0 * solve.final_cost) <
              1e-6 * std::max(1.0, final_chi2),
          "final chi2 matches Ceres cost",
          "chi2=" + std::to_string(final_chi2) +
              " cost=" + std::to_string(solve.final_cost));

    // --- Results ---
    std::vector<SE3> est_poses(N);
    for (int i = 0; i < N; ++i) est_poses[i] = graph.getNode(pose_ids[i]);
    const SE3 T_mc_est = graph.getNode(ext_id);

    const double ate = computeATE(est_poses, gt.T_cw_gt);
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "Initial Camera ATE: " << init_ate << " m\n";
    std::cout << "Camera ATE:        " << ate << " m\n";

    std::vector<SE3> est_char(N);
    for (int i = 0; i < N; ++i) est_char[i] = est_poses[i] * T_mc_est;
    std::cout << "Character ATE:     " << computeATE(est_char, gt.T_mw_gt) << " m\n";

    const double ext_pos_err =
        (T_mc_est.translation() - gt.T_mc_gt.translation()).norm();
    const double ext_rot_err =
        computeRotError(T_mc_est.rotationMatrix(), gt.T_mc_gt.rotationMatrix());
    std::cout << "Extrinsic t error: " << ext_pos_err << " m\n";
    std::cout << "Extrinsic R error: " << ext_rot_err << " deg\n";
    std::cout << "Est T_mc t: [" << T_mc_est.translation().transpose() << "]^T\n";
    std::cout << "True T_mc t: [" << gt.T_mc_gt.translation().transpose() << "]^T\n";

    std::cout << "\nPer-frame camera position errors:\n";
    for (int i = 0; i < N; i += 5) {
        const double e = (est_poses[i].translation() -
                          gt.T_cw_gt[i].translation()).norm();
        std::cout << "  frame " << i << ": " << e << " m\n";
    }

    // --- Schur marginalization on the converged graph ---
    {
        GraphSLAM marginal = graph;
        const int old_num_nodes = marginal.numNodes();
        marginal.marginalize(0);
        check(marginal.numNodes() == old_num_nodes - 1,
              "converged graph marginalize removes node 0");
        marginal.optimize(50, 1.0, false);
        check(marginal.lastSolveSummary().usable,
              "marginalized graph Ceres usable",
              "termination=" + marginal.lastSolveSummary().termination_type);

        double max_diff = 0.0;
        for (int i = 1; i < N; ++i) {
            const SE3& a = graph.getNode(i);
            const SE3& b = marginal.getNode(i - 1);
            max_diff =
                std::max(max_diff, (a.translation() - b.translation()).norm());
        }
        const SE3 ext_a = graph.getNode(ext_id);
        const SE3 ext_b = marginal.getNode(ext_id - 1);
        max_diff =
            std::max(max_diff, (ext_a.translation() - ext_b.translation()).norm());
        check(max_diff < 1e-4,
              "Schur marginalization preserves converged optimum",
              "max_pos_diff=" + std::to_string(max_diff));
    }

    // Repeated sliding-window marginalization (keeps ext + 20 poses).
    {
        GraphSLAM windowed = graph;
        while (windowed.numNodes() > 21) windowed.marginalize(1);
        check(windowed.numNodes() == 21,
              "sliding window keeps 20 poses + extrinsic");
        windowed.optimize(50, 1.0, false);
        check(windowed.lastSolveSummary().usable,
              "repeatedly marginalized graph Ceres usable",
              "termination=" + windowed.lastSolveSummary().termination_type);
        const double chi2 = windowed.getChi2();
        const double cost = 2.0 * windowed.lastSolveSummary().final_cost;
        check(std::isfinite(chi2) &&
                  std::abs(chi2 - cost) < 1e-5 * std::max(1.0, chi2),
              "windowed chi2 matches Ceres cost",
              "chi2=" + std::to_string(chi2) +
                  " cost2=" + std::to_string(cost));
    }

    // --- Observability analysis (handoff item 6) ---
    GraphSLAM diag;
    std::vector<int> diag_pose_ids(N);
    for (int i = 0; i < N; ++i) diag_pose_ids[i] = diag.addNode(gt.T_cw_gt[i]);
    const int diag_ext_id = diag.addNode(gt.T_mc_gt);
    for (int i = 1; i < N; ++i) {
        diag.addVOFactor(diag_pose_ids[i - 1], diag_pose_ids[i],
                         gt.T_cw_gt[i - 1].inverse() * gt.T_cw_gt[i], vo_info);
    }
    for (int i = 0; i < N; i += map_interval) {
        diag.addMapFactor(diag_pose_ids[i], diag_ext_id,
                          observeMap(gt.T_mw_gt[i]), map_info);
    }
    for (int i = 1; i < N; ++i) {
        diag.addMinimapOdomFactor(diag_pose_ids[i - 1], diag_ext_id,
                                  diag_pose_ids[i],
                                  exactMapDelta(gt.T_cw_gt[i - 1],
                                                gt.T_cw_gt[i],
                                                gt.T_mc_gt),
                                  odom_info);
    }
    check(diag.getChi2() < 1e-12,
          "diagnostic noiseless graph chi2 at ground truth");
    analyzeHessian(diag, "ground truth (no priors)", false, diag_ext_id);
    analyzeHessian(graph, "optimized graph (with priors)", true, ext_id);

    std::cout << "\n====================================================\n";
    if (g_failures == 0)
        std::cout << "  Done. All validation checks passed.\n";
    else
        std::cout << "  Done. " << g_failures << " validation check(s) FAILED.\n";
    std::cout << "====================================================\n";
    return g_failures == 0 ? 0 : 1;
}


