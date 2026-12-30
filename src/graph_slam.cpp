#include "slam/graph_slam.h"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>

namespace slam {

namespace {

double wrapAngle(double a) {
    return std::atan2(std::sin(a), std::cos(a));
}

class IterationLogger : public ceres::IterationCallback {
public:
    IterationLogger(bool verbose, std::vector<IterationStats>* log)
        : verbose_(verbose), log_(log) {}

    ceres::CallbackReturnType operator()(
        const ceres::IterationSummary& summary) override {
        IterationStats stats;
        stats.iteration = summary.iteration;
        stats.cost = summary.cost;
        stats.gradient_norm = summary.gradient_norm;
        stats.step_norm = summary.step_norm;
        stats.trust_region_radius = summary.trust_region_radius;
        log_->push_back(stats);

        if (verbose_) {
            std::cout << "  [Ceres] iter " << std::setw(3) << summary.iteration
                      << " cost=" << std::scientific << std::setprecision(6)
                      << summary.cost
                      << " grad=" << summary.gradient_norm
                      << " step=" << summary.step_norm
                      << " radius=" << summary.trust_region_radius
                      << std::defaultfloat << "\n";
        }
        return ceres::SOLVER_CONTINUE;
    }

private:
    bool verbose_;
    std::vector<IterationStats>* log_;
};

struct MarginalPriorFunctor {
    std::vector<SE3> ref_poses;
    Eigen::MatrixXd sqrt_info;
    Eigen::VectorXd delta_star;

    template <typename T>
    bool operator()(T const* const* params, T* residuals) const {
        const int k = (int)ref_poses.size();
        const int dim = 6 * k;
        Eigen::Matrix<T, Eigen::Dynamic, 1> v(dim);
        for (int i = 0; i < k; ++i) {
            const Sophus::SE3<T> Ti = paramsToSE3<T>(params[i]);
            const Sophus::SE3<T> E =
                ref_poses[i].template cast<T>().inverse() * Ti;
            v.template segment<6>(6 * i) = E.log();
        }
        Eigen::Map<Eigen::Matrix<T, Eigen::Dynamic, 1>> res(residuals, dim);
        res = sqrt_info.template cast<T>() *
              (v - delta_star.template cast<T>());
        return true;
    }
};

} // namespace

// Whiten by square root of information matrix (via Cholesky).
static Matrix6 sqrt_info6(const Matrix6& info) {
    Eigen::LLT<Matrix6> llt(info);
    return llt.matrixL().transpose();  // J^T J = info
}

static Matrix3 sqrt_info3(const Matrix3& info) {
    Eigen::LLT<Matrix3> llt(info);
    return llt.matrixL().transpose();
}

// Compute whitened residual and local whitened Jacobian for any factor.
// Jw rows = residual dimension, columns = 6 * f.node_ids.size() blocks.
static void linearizeFactor(const Factor& f, const std::vector<SE3>& nodes,
                            Eigen::VectorXd& rw, Eigen::MatrixXd& Jw) {
    switch (f.type) {
    case FactorType::VO: {
        const SE3& Ti = nodes[f.node_ids[0]];
        const SE3& Tj = nodes[f.node_ids[1]];
        const Vector6 r = voResidual(Ti, Tj, f.delta_T);
        Matrix6 Ji, Jj;
        voFactorJacobians(Ti, Tj, f.delta_T, Ji, Jj);
        const Matrix6 W = sqrt_info6(f.info6);
        rw = W * r;
        Jw.resize(6, 12);
        Jw.block<6, 6>(0, 0) = W * Ji;
        Jw.block<6, 6>(0, 6) = W * Jj;
        break;
    }
    case FactorType::MAP: {
        const SE3& Tcw = nodes[f.node_ids[0]];
        const SE3& Tmc = nodes[f.node_ids[1]];
        const Eigen::Matrix<double, 3, 1> r = mapResidual(Tcw, Tmc, f.obs);
        Eigen::Matrix<double, 3, 6> Jcw, Jmc;
        mapFactorJacobians(Tcw, Tmc, Jcw, Jmc);
        const Matrix3 W = sqrt_info3(f.info3);
        rw = W * r;
        Jw.resize(3, 12);
        Jw.block<3, 6>(0, 0) = W * Jcw;
        Jw.block<3, 6>(0, 6) = W * Jmc;
        break;
    }
    case FactorType::MAP_ODOM: {
        // node order: i, ext, j
        const SE3& Ti = nodes[f.node_ids[0]];
        const SE3& Tmc = nodes[f.node_ids[1]];
        const SE3& Tj = nodes[f.node_ids[2]];
        const Eigen::Matrix<double, 3, 1> r =
            minimapOdomResidual(Ti, Tj, Tmc, f.obs);
        Eigen::Matrix<double, 3, 6> Ji, Jmc, Jj;
        minimapOdomJacobians(Ti, Tj, Tmc, Ji, Jmc, Jj);
        const Matrix3 W = sqrt_info3(f.info3);
        rw = W * r;
        Jw.resize(3, 18);
        Jw.block<3, 6>(0, 0) = W * Ji;
        Jw.block<3, 6>(0, 6) = W * Jmc;
        Jw.block<3, 6>(0, 12) = W * Jj;
        break;
    }
    case FactorType::PRIOR: {
        const SE3& T = nodes[f.node_ids[0]];
        const Vector6 r = priorResidual(T, f.delta_T);
        const Matrix6 J = priorFactorJacobian(T, f.delta_T);
        const Matrix6 W = sqrt_info6(f.info6);
        rw = W * r;
        Jw = W * J;
        break;
    }
    case FactorType::MARGINAL_PRIOR: {
        const int k = (int)f.node_ids.size();
        const int dim = 6 * k;
        Eigen::VectorXd v(dim);
        Eigen::MatrixXd Jraw = Eigen::MatrixXd::Zero(dim, dim);
        for (int i = 0; i < k; ++i) {
            const SE3 E =
                f.ref_poses[i].inverse() * nodes[f.node_ids[i]];
            const Vector6 vi = E.log();
            v.segment<6>(6 * i) = vi;
            // d log(T_ref^{-1} T) / d delta = Jr^{-1}(v) = Jl^{-1}(-v)
            Jraw.block<6, 6>(6 * i, 6 * i) =
                SE3::leftJacobianInverse(-vi);
        }
        rw = f.marginal_sqrt_info * (v - f.marginal_delta);
        Jw = f.marginal_sqrt_info * Jraw;
        break;
    }
    }
}

static Eigen::MatrixXd pseudoInversePSD(const Eigen::MatrixXd& H) {
    const Eigen::MatrixXd Hs = 0.5 * (H + H.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(Hs);
    if (eig.info() != Eigen::Success) {
        return Eigen::MatrixXd::Zero(H.rows(), H.cols());
    }
    const Eigen::VectorXd ev = eig.eigenvalues();
    const double max_ev = ev.size() > 0 ? ev.maxCoeff() : 0.0;
    const double tol = 1e-10 * std::max(1.0, std::abs(max_ev));
    Eigen::VectorXd inv = Eigen::VectorXd::Zero(H.rows());
    for (int i = 0; i < H.rows(); ++i) {
        if (ev(i) > tol) inv(i) = 1.0 / ev(i);
    }
    return eig.eigenvectors() * inv.asDiagonal() *
           eig.eigenvectors().transpose();
}

Vector6 voResidual(const SE3& Ti, const SE3& Tj, const SE3& delta_T) {
    return (Ti.inverse() * Tj * delta_T.inverse()).log();
}

Eigen::Matrix<double, 3, 1> mapResidual(const SE3& T_cw, const SE3& T_mc,
                                        const MapObs& obs) {
    MapObs r = obs - observeMap(T_cw * T_mc);
    r(2) = wrapAngle(r(2));
    return r;
}

Eigen::Matrix<double, 3, 1> minimapOdomResidual(const SE3& Ti, const SE3& Tj,
                                                const SE3& T_mc,
                                                const MapObs& delta) {
    const MapObs hi = observeMap(Ti * T_mc);
    const MapObs hj = observeMap(Tj * T_mc);
    Eigen::Matrix<double, 3, 1> r;
    r << hj(0) - hi(0), hj(1) - hi(1), wrapAngle(hj(2) - hi(2));
    r -= delta;
    r(2) = wrapAngle(r(2));
    return r;
}

Vector6 priorResidual(const SE3& T, const SE3& T_prior) {
    return (T_prior.inverse() * T).log();
}

Eigen::Matrix<double, 3, 6> mapObsJacobian(const SE3& T_mw) {
    const Matrix3 R = T_mw.rotationMatrix();
    const double fx = R(0, 2);
    const double fz = R(2, 2);

    Eigen::Matrix<double, 3, 6> H = Eigen::Matrix<double, 3, 6>::Zero();
    // Position: t' = t + R * rho
    H.block<1, 3>(0, 0) = R.row(0);
    H.block<1, 3>(1, 0) = R.row(2);

    // Yaw: theta = atan2(R(0,2), R(2,2)); forward f = R * e_z.
    // Under R' = R * exp(phi^), df/dphi = -R * [e_z]_x.
    const double d2 = fx * fx + fz * fz;
    if (d2 > 1e-12) {
        const double inv = 1.0 / d2;
        H(2, 3) = (fx * R(2, 1) - fz * R(0, 1)) * inv;
        H(2, 4) = (fz * R(0, 0) - fx * R(2, 0)) * inv;
        H(2, 5) = 0.0;
    }
    return H;
}

void voFactorJacobians(const SE3& Ti, const SE3& Tj, const SE3& delta_T,
                       Matrix6& J_i, Matrix6& J_j) {
    const SE3 E = Ti.inverse() * Tj * delta_T.inverse();
    const Vector6 xi = E.log();
    // E' = exp(-di) E exp(Ad(delta_T) dj)
    // log(E') ~= xi - Jl^{-1}(xi) di + Jr^{-1}(xi) Ad(delta_T) dj
    J_i = -SE3::leftJacobianInverse(xi);
    J_j = SE3::leftJacobianInverse(-xi) * delta_T.Adj();
}

void mapFactorJacobians(const SE3& T_cw, const SE3& T_mc,
                        Eigen::Matrix<double, 3, 6>& J_cw,
                        Eigen::Matrix<double, 3, 6>& J_mc) {
    const Eigen::Matrix<double, 3, 6> H = mapObsJacobian(T_cw * T_mc);
    J_cw = -H * T_mc.inverse().Adj();
    J_mc = -H;
}

void minimapOdomJacobians(const SE3& Ti, const SE3& Tj, const SE3& T_mc,
                          Eigen::Matrix<double, 3, 6>& J_i,
                          Eigen::Matrix<double, 3, 6>& J_mc,
                          Eigen::Matrix<double, 3, 6>& J_j) {
    const Eigen::Matrix<double, 3, 6> Hi = mapObsJacobian(Ti * T_mc);
    const Eigen::Matrix<double, 3, 6> Hj = mapObsJacobian(Tj * T_mc);
    const Matrix6 Ad_mc_inv = T_mc.inverse().Adj();
    J_i = -Hi * Ad_mc_inv;
    J_mc = Hj - Hi;
    J_j = Hj * Ad_mc_inv;
}

Matrix6 priorFactorJacobian(const SE3& T, const SE3& T_prior) {
    const SE3 E = T_prior.inverse() * T;
    return SE3::leftJacobianInverse(-E.log());
}

GraphSLAM::GraphSLAM() {}

int GraphSLAM::addNode(const SE3& T_init) {
    nodes_.push_back(T_init);
    return (int)nodes_.size() - 1;
}

void GraphSLAM::addVOFactor(int i, int j, const SE3& delta_T_ij, const Matrix6& info) {
    Factor f;
    f.type = FactorType::VO;
    f.node_ids = {i, j};
    f.delta_T = delta_T_ij;
    f.info6 = info;
    factors_.push_back(f);
}

void GraphSLAM::addMapFactor(int pose_idx, int ext_idx, const MapObs& obs,
                             const Matrix3& info) {
    Factor f;
    f.type = FactorType::MAP;
    f.node_ids = {pose_idx, ext_idx};
    f.obs = obs;
    f.info3 = info;
    factors_.push_back(f);
}

void GraphSLAM::addMinimapOdomFactor(int i, int ext_idx, int j,
                                     const MapObs& delta, const Matrix3& info) {
    Factor f;
    f.type = FactorType::MAP_ODOM;
    f.node_ids = {i, ext_idx, j};
    f.obs = delta;
    f.info3 = info;
    factors_.push_back(f);
}

void GraphSLAM::addPriorFactor(int idx, const SE3& T_prior, const Matrix6& info) {
    Factor f;
    f.type = FactorType::PRIOR;
    f.node_ids = {idx};
    f.delta_T = T_prior;
    f.info6 = info;
    factors_.push_back(f);
}

void GraphSLAM::evaluate(const Factor& f, Eigen::VectorXd& r) const {
    if (f.type == FactorType::VO) {
        r = voResidual(nodes_[f.node_ids[0]], nodes_[f.node_ids[1]], f.delta_T);
    } else if (f.type == FactorType::MAP) {
        r = mapResidual(nodes_[f.node_ids[0]], nodes_[f.node_ids[1]], f.obs);
    } else if (f.type == FactorType::MAP_ODOM) {
        r = minimapOdomResidual(nodes_[f.node_ids[0]], nodes_[f.node_ids[2]],
                                nodes_[f.node_ids[1]], f.obs);
    } else if (f.type == FactorType::PRIOR) {
        r = priorResidual(nodes_[f.node_ids[0]], f.delta_T);
    } else {  // MARGINAL_PRIOR
        const int k = (int)f.node_ids.size();
        r.resize(6 * k);
        for (int i = 0; i < k; ++i) {
            const SE3 E =
                f.ref_poses[i].inverse() * nodes_[f.node_ids[i]];
            r.segment<6>(6 * i) = E.log();
        }
        r -= f.marginal_delta;
    }
}

double GraphSLAM::getChi2() const {
    double chi2 = 0.0;
    for (const auto& f : factors_) {
        Eigen::VectorXd r;
        evaluate(f, r);
        if (f.type == FactorType::VO || f.type == FactorType::PRIOR) {
            chi2 += r.dot(f.info6 * r);
        } else if (f.type == FactorType::MARGINAL_PRIOR) {
            chi2 += (f.marginal_sqrt_info * r).squaredNorm();
        } else {
            chi2 += r.dot(f.info3 * r);
        }
    }
    return chi2;
}

void GraphSLAM::optimize(int max_iters, double /*lambda_init*/, bool verbose) {
    last_summary_ = GraphSolveSummary{};
    if (nodes_.empty()) return;

    // Ceres parameter blocks for each node: [qw,qx,qy,qz, x,y,z]
    std::vector<std::array<double, 7>> params(nodes_.size());
    std::vector<double*> param_ptrs(nodes_.size());
    for (size_t i = 0; i < nodes_.size(); ++i) {
        params[i] = se3ToParams(nodes_[i]);
        param_ptrs[i] = params[i].data();
    }

    ceres::Problem problem;

    // Manifold: quaternion (normalized) x Euclidean translation
    for (size_t i = 0; i < nodes_.size(); ++i) {
        auto* manifold =
            new ceres::ProductManifold<ceres::QuaternionManifold,
                                       ceres::EuclideanManifold<3>>(
                ceres::QuaternionManifold(), ceres::EuclideanManifold<3>());
        problem.AddParameterBlock(param_ptrs[i], 7, manifold);
    }

    for (const auto& f : factors_) {
        if (f.type == FactorType::VO) {
            VOFactorFunctor ff{f.delta_T, sqrt_info6(f.info6)};
            auto* cost = new ceres::AutoDiffCostFunction<VOFactorFunctor, 6, 7, 7>(
                new VOFactorFunctor(ff));
            problem.AddResidualBlock(cost, nullptr,
                                     param_ptrs[f.node_ids[0]],
                                     param_ptrs[f.node_ids[1]]);
        } else if (f.type == FactorType::MAP) {
            MapFactorFunctor ff{f.obs, sqrt_info3(f.info3)};
            auto* cost = new ceres::AutoDiffCostFunction<MapFactorFunctor, 3, 7, 7>(
                new MapFactorFunctor(ff));
            problem.AddResidualBlock(cost, nullptr,
                                     param_ptrs[f.node_ids[0]],
                                     param_ptrs[f.node_ids[1]]);
        } else if (f.type == FactorType::MAP_ODOM) {
            MinimapOdomFactorFunctor ff{f.obs, sqrt_info3(f.info3)};
            auto* cost =
                new ceres::AutoDiffCostFunction<MinimapOdomFactorFunctor, 3, 7, 7, 7>(
                    new MinimapOdomFactorFunctor(ff));
            problem.AddResidualBlock(cost, nullptr,
                                     param_ptrs[f.node_ids[0]],
                                     param_ptrs[f.node_ids[1]],
                                     param_ptrs[f.node_ids[2]]);
        } else if (f.type == FactorType::PRIOR) {
            PriorFactorFunctor ff{f.delta_T, sqrt_info6(f.info6)};
            auto* cost = new ceres::AutoDiffCostFunction<PriorFactorFunctor, 6, 7>(
                new PriorFactorFunctor(ff));
            problem.AddResidualBlock(cost, nullptr,
                                     param_ptrs[f.node_ids[0]]);
        } else {  // MARGINAL_PRIOR
            const int k = (int)f.node_ids.size();
            auto* cost = new ceres::DynamicAutoDiffCostFunction<
                MarginalPriorFunctor, 6>(
                new MarginalPriorFunctor{
                    f.ref_poses, f.marginal_sqrt_info, f.marginal_delta});
            cost->SetNumResiduals(6 * k);
            for (int i = 0; i < k; ++i) cost->AddParameterBlock(7);
            std::vector<double*> ptrs;
            ptrs.reserve(k);
            for (int id : f.node_ids) ptrs.push_back(param_ptrs[id]);
            problem.AddResidualBlock(cost, nullptr, ptrs);
        }
    }

    ceres::Solver::Options options;
    options.max_num_iterations = max_iters;
    options.function_tolerance = 1e-10;
    options.gradient_tolerance = 1e-10;
    options.parameter_tolerance = 1e-12;
    options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
    options.minimizer_progress_to_stdout = false;

    IterationLogger logger(verbose, &last_summary_.iteration_log);
    options.callbacks.push_back(&logger);
    options.update_state_every_iteration = false;

    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);

    last_summary_.usable = summary.IsSolutionUsable();
    last_summary_.iterations = (int)summary.iterations.size();
    last_summary_.initial_cost = summary.initial_cost;
    last_summary_.final_cost = summary.final_cost;
    if (!summary.iterations.empty()) {
        last_summary_.final_gradient_norm =
            summary.iterations.back().gradient_norm;
        last_summary_.final_step_norm = summary.iterations.back().step_norm;
    }
    last_summary_.termination_type =
        ceres::TerminationTypeToString(summary.termination_type);
    last_summary_.message = summary.message;

    if (verbose) {
        std::cout << "[GraphSLAM] termination=" << last_summary_.termination_type
                  << " | iterations=" << last_summary_.iterations
                  << " | initial_cost=" << std::scientific
                  << std::setprecision(6) << summary.initial_cost
                  << " | final_cost=" << summary.final_cost
                  << " | grad=" << last_summary_.final_gradient_norm
                  << " | step=" << last_summary_.final_step_norm
                  << std::defaultfloat << "\n"
                  << "[GraphSLAM] " << summary.message << "\n";
    }
    if (!summary.IsSolutionUsable()) return;

    // Write back
    for (size_t i = 0; i < nodes_.size(); ++i) {
        nodes_[i] = paramsToSE3<double>(params[i].data());
    }
}

Eigen::MatrixXd GraphSLAM::computeHessian(bool include_priors) const {
    const int n = (int)nodes_.size();
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(6 * n, 6 * n);

    for (const auto& f : factors_) {
        if (f.type == FactorType::PRIOR && !include_priors) continue;
        Eigen::VectorXd rw;
        Eigen::MatrixXd Jw;
        linearizeFactor(f, nodes_, rw, Jw);
        const int k = (int)f.node_ids.size();
        const int dim = (int)Jw.rows();
        for (int a = 0; a < k; ++a) {
            const int row = 6 * f.node_ids[a];
            for (int b = 0; b < k; ++b) {
                const int col = 6 * f.node_ids[b];
                H.block(row, col, 6, 6) +=
                    Jw.block(0, 6 * a, dim, 6).transpose() *
                    Jw.block(0, 6 * b, dim, 6);
            }
        }
    }

    H = 0.5 * (H + H.transpose());
    return H;
}

void GraphSLAM::marginalize(int idx) {
    if (idx < 0 || idx >= (int)nodes_.size()) return;

    // Remaining nodes connected to idx through any incident factor.
    std::vector<int> remaining_ids;
    for (const auto& f : factors_) {
        if (std::find(f.node_ids.begin(), f.node_ids.end(), idx) ==
            f.node_ids.end()) {
            continue;
        }
        for (int id : f.node_ids) {
            if (id != idx) remaining_ids.push_back(id);
        }
    }
    std::sort(remaining_ids.begin(), remaining_ids.end());
    remaining_ids.erase(
        std::unique(remaining_ids.begin(), remaining_ids.end()),
        remaining_ids.end());

    const int kr = (int)remaining_ids.size();
    const int dim_r = 6 * kr;
    Matrix6 H_mm = Matrix6::Zero();
    Eigen::MatrixXd H_mr = Eigen::MatrixXd::Zero(6, dim_r);
    Eigen::MatrixXd H_rr = Eigen::MatrixXd::Zero(dim_r, dim_r);
    Vector6 b_m = Vector6::Zero();
    Eigen::VectorXd b_r = Eigen::VectorXd::Zero(dim_r);

    for (const auto& f : factors_) {
        if (std::find(f.node_ids.begin(), f.node_ids.end(), idx) ==
            f.node_ids.end()) {
            continue;
        }
        Eigen::VectorXd rw;
        Eigen::MatrixXd Jw;
        linearizeFactor(f, nodes_, rw, Jw);

        const int kf = (int)f.node_ids.size();
        const int dim = (int)rw.size();
        int m_local = -1;
        std::vector<int> r_local(kf, -1);
        for (int a = 0; a < kf; ++a) {
            if (f.node_ids[a] == idx) {
                m_local = a;
            } else {
                const auto it = std::lower_bound(
                    remaining_ids.begin(), remaining_ids.end(), f.node_ids[a]);
                r_local[a] = (int)(it - remaining_ids.begin());
            }
        }
        if (m_local < 0) continue;

        const Eigen::MatrixXd Jm = Jw.block(0, 6 * m_local, dim, 6);
        H_mm += Jm.transpose() * Jm;
        b_m += Jm.transpose() * rw;

        for (int a = 0; a < kf; ++a) {
            if (a == m_local) continue;
            const int ra = r_local[a];
            const Eigen::MatrixXd Ja = Jw.block(0, 6 * a, dim, 6);
            H_mr.block(0, 6 * ra, 6, 6) += Jm.transpose() * Ja;
            b_r.segment<6>(6 * ra) += Ja.transpose() * rw;
            for (int b = 0; b < kf; ++b) {
                if (b == m_local) continue;
                const int rb = r_local[b];
                const Eigen::MatrixXd Jb = Jw.block(0, 6 * b, dim, 6);
                H_rr.block(6 * ra, 6 * rb, 6, 6) += Ja.transpose() * Jb;
            }
        }
    }

    Eigen::MatrixXd W;
    Eigen::VectorXd delta_star;
    if (kr > 0) {
        const Eigen::MatrixXd H_mm_inv = pseudoInversePSD(H_mm);
        const Eigen::MatrixXd H_mr_T = H_mr.transpose();
        Eigen::MatrixXd H_s = H_rr - H_mr_T * H_mm_inv * H_mr;
        H_s = 0.5 * (H_s + H_s.transpose());
        const Eigen::VectorXd b_s = b_r - H_mr_T * H_mm_inv * b_m;

        Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(H_s);
        if (eig.info() == Eigen::Success && H_s.rows() > 0) {
            const Eigen::VectorXd ev = eig.eigenvalues();
            const Eigen::MatrixXd V = eig.eigenvectors();
            const double max_ev = ev.maxCoeff();
            const double tol = 1e-10 * std::max(1.0, std::abs(max_ev));
            const Eigen::VectorXd sqrt_ev = ev.cwiseMax(0.0).cwiseSqrt();
            W = sqrt_ev.asDiagonal() * V.transpose();
            delta_star = Eigen::VectorXd::Zero(dim_r);
            for (int i = 0; i < dim_r; ++i) {
                if (ev(i) > tol) {
                    delta_star -= (V.col(i).dot(b_s) / ev(i)) * V.col(i);
                }
            }
        } else {
            W = Eigen::MatrixXd::Zero(dim_r, dim_r);
            delta_star = Eigen::VectorXd::Zero(dim_r);
        }
    }

    std::vector<SE3> ref_poses(kr);
    for (int i = 0; i < kr; ++i) ref_poses[i] = nodes_[remaining_ids[i]];

    factors_.erase(
        std::remove_if(factors_.begin(), factors_.end(),
                       [idx](const Factor& f) {
                           return std::find(f.node_ids.begin(), f.node_ids.end(),
                                            idx) != f.node_ids.end();
                       }),
        factors_.end());

    nodes_.erase(nodes_.begin() + idx);

    for (auto& f : factors_) {
        for (auto& nid : f.node_ids) {
            if (nid > idx) --nid;
        }
    }

    if (kr > 0) {
        Factor mf;
        mf.type = FactorType::MARGINAL_PRIOR;
        mf.node_ids = remaining_ids;
        for (int& nid : mf.node_ids) {
            if (nid > idx) --nid;
        }
        mf.ref_poses = std::move(ref_poses);
        mf.marginal_sqrt_info = std::move(W);
        mf.marginal_delta = std::move(delta_star);
        factors_.push_back(std::move(mf));
    }
}

} // namespace slam
