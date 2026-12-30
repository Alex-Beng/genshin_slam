#ifndef SLAM_GRAPH_SLAM_H
#define SLAM_GRAPH_SLAM_H

#include "slam/types.h"
#include <ceres/ceres.h>
#include <vector>
#include <array>
#include <string>

namespace slam {

enum class FactorType {
    VO,      // relative pose constraint (6-dim residual)
    MAP,     // minimap observation constraint (3-dim residual)
    PRIOR,   // prior pose constraint (6-dim residual)
    MAP_ODOM,  // minimap SE(2) relative odometry (3-dim residual)
    MARGINAL_PRIOR,  // dense linearized prior from Schur marginalization
};

// A single factor connecting one or more nodes.
struct Factor {
    FactorType type;
    std::vector<int> node_ids;  // indices into GraphSLAM::nodes_
    SE3     delta_T;            // VO measurement (T_j = T_i * delta_T) or prior pose
    MapObs  obs;                // MAP observation / minimap odom delta [x, z, yaw]
    Matrix6 info6;              // information matrix (VO / PRIOR)
    Matrix3 info3;              // information matrix (MAP / MAP_ODOM)
    std::vector<SE3> ref_poses;         // MARGINAL_PRIOR linearization references
    Eigen::MatrixXd marginal_sqrt_info; // MARGINAL_PRIOR whitening (W^T W = H_schur)
    Eigen::VectorXd marginal_delta;     // MARGINAL_PRIOR target perturbation
};

// ============================================================
// Convert SE3 <-> Ceres parameter block [qw, qx, qy, qz, x, y, z]
// ============================================================
inline std::array<double, 7> se3ToParams(const SE3& T) {
    const Eigen::Quaterniond q = T.unit_quaternion();
    const Eigen::Vector3d t = T.translation();
    return {{q.w(), q.x(), q.y(), q.z(), t(0), t(1), t(2)}};
}

template <typename T>
inline Sophus::SE3<T> paramsToSE3(const T* p) {
    Eigen::Quaternion<T> q(p[0], p[1], p[2], p[3]);
    Eigen::Matrix<T, 3, 1> t(p[4], p[5], p[6]);
    return Sophus::SE3<T>(Sophus::SO3<T>(q), t);
}

// Project an SE(3) transform onto the XZ ground plane as SE(2), templated.
template <typename T>
inline Sophus::SE2<T> se3ToSe2(const Sophus::SE3<T>& Tse3) {
    const Eigen::Matrix<T, 3, 3> R = Tse3.rotationMatrix();
    const Eigen::Matrix<T, 3, 1> t = Tse3.translation();
    const T yaw = atan2(R(0, 2), R(2, 2));
    return Sophus::SE2<T>(Sophus::SO2<T>::exp(yaw),
                          Eigen::Matrix<T, 2, 1>(t(0), t(2)));
}

// ============================================================
// Cost functors (AutoDiff-ready, templated on scalar type)
// ============================================================

// VO relative pose factor: r = log(T_i^{-1} T_j * delta_T^{-1})
struct VOFactorFunctor {
    SE3 delta_T;
    Matrix6 sqrt_info;

    template <typename T>
    bool operator()(const T* p_i, const T* p_j, T* residuals) const {
        const Sophus::SE3<T> Ti = paramsToSE3<T>(p_i);
        const Sophus::SE3<T> Tj = paramsToSE3<T>(p_j);
        const Sophus::SE3<T> pred = Ti.inverse() * Tj;
        const Sophus::SE3<T> err = pred * delta_T.template cast<T>().inverse();
        Eigen::Map<Eigen::Matrix<T, 6, 1>> r(residuals);
        r = sqrt_info.template cast<T>() * err.log();
        return true;
    }
};

// Minimap observation factor: r = sqrt_info * (obs - h(T_cw * T_mc))
struct MapFactorFunctor {
    MapObs obs;
    Matrix3 sqrt_info;

    template <typename T>
    bool operator()(const T* p_cam, const T* p_mc, T* residuals) const {
        const Sophus::SE3<T> Tcw = paramsToSE3<T>(p_cam);
        const Sophus::SE3<T> Tmc = paramsToSE3<T>(p_mc);
        const Sophus::SE3<T> Tmw = Tcw * Tmc;

        const Eigen::Matrix<T, 3, 1> t = Tmw.translation();
        const Eigen::Matrix<T, 3, 3> R = Tmw.rotationMatrix();

        // forward vector (local +Z) in world: R * e_z
        const T fx = R(0, 2);
        const T fz = R(2, 2);
        const T theta = atan2(fx, fz);

        Eigen::Matrix<T, 3, 1> pred;
        pred << t(0), t(2), theta;

        Eigen::Matrix<T, 3, 1> r = obs.template cast<T>() - pred;
        // Wrap yaw residual to [-pi, pi] (differentiable for AutoDiff).
        r(2) = atan2(sin(r(2)), cos(r(2)));

        Eigen::Map<Eigen::Matrix<T, 3, 1>> res(residuals);
        res = sqrt_info.template cast<T>() * r;
        return true;
    }
};

// Prior pose factor: r = sqrt_info * log(T_prior^{-1} * T)
struct PriorFactorFunctor {
    SE3 T_prior;
    Matrix6 sqrt_info;

    template <typename T>
    bool operator()(const T* p, T* residuals) const {
        const Sophus::SE3<T> Tcur = paramsToSE3<T>(p);
        const Sophus::SE3<T> err = T_prior.template cast<T>().inverse() * Tcur;
        Eigen::Map<Eigen::Matrix<T, 6, 1>> r(residuals);
        r = sqrt_info.template cast<T>() * err.log();
        return true;
    }
};

// Minimap frame-to-frame odometry factor (world-frame displacement).
// Connects i (T_cw_i), j (T_cw_j) and the shared extrinsic T_mc.
// Residual: r = sqrt_info * (predicted_world_delta - measured_delta)
// where predicted_world_delta = (dx, dz, dyaw) of character pose between i and j.
struct MinimapOdomFactorFunctor {
    MapObs delta;     // measured world-frame character displacement (dx, dz, dyaw)
    Matrix3 sqrt_info;

    template <typename T>
    bool operator()(const T* p_i, const T* p_mc, const T* p_j, T* residuals) const {
        const Sophus::SE3<T> Ti = paramsToSE3<T>(p_i);
        const Sophus::SE3<T> Tmc = paramsToSE3<T>(p_mc);
        const Sophus::SE3<T> Tj = paramsToSE3<T>(p_j);

        const Sophus::SE3<T> mw_i = Ti * Tmc;
        const Sophus::SE3<T> mw_j = Tj * Tmc;

        const Eigen::Matrix<T, 3, 1> ti = mw_i.translation();
        const Eigen::Matrix<T, 3, 1> tj = mw_j.translation();
        const Eigen::Matrix<T, 3, 3> Ri = mw_i.rotationMatrix();
        const Eigen::Matrix<T, 3, 3> Rj = mw_j.rotationMatrix();

        const T yi = atan2(Ri(0, 2), Ri(2, 2));
        const T yj = atan2(Rj(0, 2), Rj(2, 2));

        Eigen::Matrix<T, 3, 1> pred;
        pred << tj(0) - ti(0), tj(2) - ti(2), yj - yi;
        // wrap yaw delta to [-pi, pi] (differentiable for AutoDiff)
        pred(2) = atan2(sin(pred(2)), cos(pred(2)));

        Eigen::Matrix<T, 3, 1> r = pred - delta.template cast<T>();
        // wrap the yaw residual to keep it in [-pi, pi]
        r(2) = atan2(sin(r(2)), cos(r(2)));

        Eigen::Map<Eigen::Matrix<T, 3, 1>> res(residuals);
        res = sqrt_info.template cast<T>() * r;
        return true;
    }
};

// ============================================================
// Double-precision residuals and analytic right-perturbation Jacobians.
// Perturbation convention: T' = T * exp(delta_xi), delta_xi = [rho; phi].
// All Jacobians below are unwhitened (multiply by sqrt_info externally).
// ============================================================

inline MapObs observeMap(const SE3& T_mw) {
    const Eigen::Vector3d t = T_mw.translation();
    const Eigen::Matrix3d R = T_mw.rotationMatrix();
    MapObs obs;
    obs << t(0), t(2), std::atan2(R(0, 2), R(2, 2));
    return obs;
}

// VO residual: r = log(T_i^{-1} * T_j * delta_T^{-1}).
Vector6 voResidual(const SE3& Ti, const SE3& Tj, const SE3& delta_T);

// Minimap absolute residual: r = obs - h(T_cw * T_mc), yaw wrapped.
Eigen::Matrix<double, 3, 1> mapResidual(const SE3& T_cw, const SE3& T_mc,
                                        const MapObs& obs);

// Minimap odometry residual: r = (h(T_j*T_mc) - h(T_i*T_mc)) - delta,
// with yaw difference and residual wrapped to [-pi, pi].
Eigen::Matrix<double, 3, 1> minimapOdomResidual(const SE3& Ti, const SE3& Tj,
                                                const SE3& T_mc,
                                                const MapObs& delta);

// Prior residual: r = log(T_prior^{-1} * T).
Vector6 priorResidual(const SE3& T, const SE3& T_prior);

// d h(T_mw) / d delta_xi for right perturbation of T_mw.
Eigen::Matrix<double, 3, 6> mapObsJacobian(const SE3& T_mw);

// VO residual Jacobians w.r.t. right perturbations of T_i and T_j.
void voFactorJacobians(const SE3& Ti, const SE3& Tj, const SE3& delta_T,
                       Matrix6& J_i, Matrix6& J_j);

// MAP residual Jacobians w.r.t. right perturbations of T_cw and T_mc.
void mapFactorJacobians(const SE3& T_cw, const SE3& T_mc,
                        Eigen::Matrix<double, 3, 6>& J_cw,
                        Eigen::Matrix<double, 3, 6>& J_mc);

// MAP_ODOM residual Jacobians w.r.t. right perturbations of T_i, T_mc, T_j.
void minimapOdomJacobians(const SE3& Ti, const SE3& Tj, const SE3& T_mc,
                          Eigen::Matrix<double, 3, 6>& J_i,
                          Eigen::Matrix<double, 3, 6>& J_mc,
                          Eigen::Matrix<double, 3, 6>& J_j);

// PRIOR residual Jacobian w.r.t. right perturbation of T.
Matrix6 priorFactorJacobian(const SE3& T, const SE3& T_prior);

// ============================================================
// Solver diagnostics
// ============================================================

struct IterationStats {
    int iteration = 0;
    double cost = 0.0;
    double gradient_norm = 0.0;
    double step_norm = 0.0;
    double trust_region_radius = 0.0;
};

struct GraphSolveSummary {
    bool usable = false;
    int iterations = 0;
    double initial_cost = 0.0;
    double final_cost = 0.0;
    double final_gradient_norm = 0.0;
    double final_step_norm = 0.0;
    std::string termination_type;
    std::string message;
    std::vector<IterationStats> iteration_log;
};

// ============================================================
// Graph SLAM (Ceres-backed)
// ============================================================
class GraphSLAM {
public:
    GraphSLAM();

    // Add an SE(3) node (camera pose or shared extrinsic). Returns node id.
    int addNode(const SE3& T_init);

    // VO constraint: measurement delta_T means T_j = T_i * delta_T.
    void addVOFactor(int i, int j, const SE3& delta_T_ij, const Matrix6& info);

    // Minimap constraint: obs = [x_w, z_w, theta_w] of character pose T_cw * T_mc.
    void addMapFactor(int pose_idx, int ext_idx, const MapObs& obs, const Matrix3& info);

    // Minimap frame-to-frame odometry between pose i and pose j (shared extrinsic).
    // delta: measured world-frame character displacement (dx, dz, dyaw) i -> j.
    void addMinimapOdomFactor(int i, int ext_idx, int j,
                              const MapObs& delta, const Matrix3& info);

    // Prior constraint on a pose node.
    void addPriorFactor(int idx, const SE3& T_prior, const Matrix6& info);

    // Run Levenberg-Marquardt via Ceres.
    // verbose=true prints per-iteration cost / gradient / step diagnostics.
    void optimize(int max_iters = 20, double lambda_init = 1.0,
                  bool verbose = false);

    // Marginalize a node via Schur complement and inject a dense linear prior
    // on the remaining nodes connected to it (sliding-window support).
    void marginalize(int idx);

    int numNodes() const { return (int)nodes_.size(); }
    int numFactors() const { return (int)factors_.size(); }
    const SE3& getNode(int idx) const { return nodes_[idx]; }
    double getChi2() const;

    // Last Ceres solve diagnostics (termination reason, iteration log, ...).
    const GraphSolveSummary& lastSolveSummary() const { return last_summary_; }

    // Dense Gauss-Newton Hessian in the 6*N right-perturbation tangent space.
    // include_priors=false excludes PRIOR factors (useful for observability).
    Eigen::MatrixXd computeHessian(bool include_priors = true) const;

private:
    std::vector<SE3> nodes_;
    std::vector<Factor> factors_;
    GraphSolveSummary last_summary_;

    // Compute the 6D/3D residual for a factor in double precision.
    void evaluate(const Factor& f, Eigen::VectorXd& residual) const;
};

} // namespace slam

#endif // SLAM_GRAPH_SLAM_H
