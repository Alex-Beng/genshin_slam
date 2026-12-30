#include "slam/pose_graph_2d.h"
#include <ceres/ceres.h>
#include <Eigen/Cholesky>
#include <cmath>

namespace slam {

namespace {

struct PoseGraph2DError {
    double mx = 0.0;
    double mz = 0.0;
    double mtheta = 0.0;
    Eigen::Matrix3d sqrt_info = Eigen::Matrix3d::Identity();

    template <typename T>
    bool operator()(const T* pi, const T* pj, T* residuals) const {
        const T xi = pi[0], zi = pi[1], thi = pi[2];
        const T xj = pj[0], zj = pj[1], thj = pj[2];

        const T ci = cos(thi);
        const T si = sin(thi);
        const T dx = xj - xi;
        const T dz = zj - zi;
        const T pred_x = ci * dx + si * dz;
        const T pred_z = -si * dx + ci * dz;

        const T cm = cos(T(mtheta));
        const T sm = sin(T(mtheta));
        const T diff_x = pred_x - T(mx);
        const T diff_z = pred_z - T(mz);
        const T err_x = cm * diff_x + sm * diff_z;
        const T err_z = -sm * diff_x + cm * diff_z;
        const T diff_th = thj - thi - T(mtheta);
        const T err_th = atan2(sin(diff_th), cos(diff_th));

        Eigen::Matrix<T, 3, 1> r;
        r << err_x, err_z, err_th;
        r = sqrt_info.template cast<T>() * r;
        residuals[0] = r(0);
        residuals[1] = r(1);
        residuals[2] = r(2);
        return true;
    }
};

Eigen::Matrix3d sqrtInformation(const Eigen::Matrix3d& info) {
    Eigen::LLT<Eigen::Matrix3d> llt(info);
    if (llt.info() != Eigen::Success) return Eigen::Matrix3d::Identity();
    return llt.matrixL().transpose();
}

Eigen::Vector3d edgeResidual(const SE2& Ti, const SE2& Tj,
                             const SE2& measurement) {
    const SE2 error = measurement.inverse() * (Ti.inverse() * Tj);
    Eigen::Vector3d r;
    r << error.translation()(0), error.translation()(1),
        error.so2().log();
    return r;
}

} // namespace

PoseGraph2D::PoseGraph2D() = default;

int PoseGraph2D::addNode(const SE2& T_init) {
    nodes_.push_back(T_init);
    constant_.push_back(false);
    return (int)nodes_.size() - 1;
}

void PoseGraph2D::addEdge(int from, int to, const SE2& measurement,
                          const Matrix3& info) {
    if (from < 0 || to < 0 || from >= numNodes() || to >= numNodes()) return;
    PoseGraph2DEdge edge;
    edge.from = from;
    edge.to = to;
    edge.measurement = measurement;
    edge.info = info;
    edges_.push_back(edge);
}

void PoseGraph2D::setNodeConstant(int idx, bool constant) {
    if (idx >= 0 && idx < (int)constant_.size()) constant_[idx] = constant;
}

void PoseGraph2D::setNode(int idx, const SE2& pose) {
    if (idx >= 0 && idx < (int)nodes_.size()) nodes_[idx] = pose;
}

double PoseGraph2D::getChi2() const {
    double chi2 = 0.0;
    for (const auto& edge : edges_) {
        const Eigen::Vector3d r =
            edgeResidual(nodes_[edge.from], nodes_[edge.to], edge.measurement);
        chi2 += r.transpose() * edge.info * r;
    }
    return chi2;
}

bool PoseGraph2D::optimize(const PoseGraph2DOptions& options) {
    last_summary_ = PoseGraph2DSummary{};
    if (nodes_.empty() || edges_.empty()) return false;

    std::vector<Eigen::Vector3d> params(nodes_.size());
    for (size_t i = 0; i < nodes_.size(); ++i) {
        params[i] << nodes_[i].translation()(0), nodes_[i].translation()(1),
            nodes_[i].so2().log();
    }

    ceres::Problem problem;
    for (const auto& edge : edges_) {
        double* pi = params[edge.from].data();
        double* pj = params[edge.to].data();
        PoseGraph2DError error;
        error.mx = edge.measurement.translation()(0);
        error.mz = edge.measurement.translation()(1);
        error.mtheta = edge.measurement.so2().log();
        error.sqrt_info = sqrtInformation(edge.info);
        problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<PoseGraph2DError, 3, 3, 3>(
                new PoseGraph2DError(error)),
            nullptr, pi, pj);
    }
    for (size_t i = 0; i < nodes_.size(); ++i) {
        if (constant_[i]) problem.SetParameterBlockConstant(params[i].data());
    }

    ceres::Solver::Options solver_options;
    solver_options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
    solver_options.max_num_iterations = options.max_iterations;
    solver_options.function_tolerance = 1e-9;
    solver_options.gradient_tolerance = 1e-10;
    solver_options.parameter_tolerance = 1e-9;
    solver_options.minimizer_progress_to_stdout = options.verbose;

    ceres::Solver::Summary summary;
    ceres::Solve(solver_options, &problem, &summary);

    for (size_t i = 0; i < nodes_.size(); ++i) {
        nodes_[i] = SE2(SO2::exp(params[i](2)),
                        Eigen::Vector2d(params[i](0), params[i](1)));
    }

    last_summary_.usable = summary.IsSolutionUsable();
    last_summary_.iterations = (int)summary.iterations.size();
    last_summary_.initial_cost = summary.initial_cost;
    last_summary_.final_cost = summary.final_cost;
    last_summary_.termination_type =
        ceres::TerminationTypeToString(summary.termination_type);
    last_summary_.message = summary.message;
    return last_summary_.usable;
}

} // namespace slam
