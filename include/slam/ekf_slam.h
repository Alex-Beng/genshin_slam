#ifndef SLAM_EKF_SLAM_H
#define SLAM_EKF_SLAM_H

#include "slam/types.h"
#include <vector>
#include <deque>
#include <cstdint>

namespace slam {

struct EKFState {
    SE3 T_cw;        // camera pose in world frame
    SE3 T_mc;        // character-to-camera extrinsic (M -> C)
    Matrix12 P;      // error-state covariance

    EKFState() : T_cw(), T_mc(), P(Matrix12::Identity()) {}
};

struct EKFDelayedUpdateResult {
    bool applied = false;
    bool out_of_range = false;
    bool future = false;
    bool no_history = false;
    bool failed = false;
    int target_index = -1;
    int replayed_steps = 0;
    double alignment_error = 0.0;
};

struct EKFDelayedStats {
    uint64_t applied = 0;
    uint64_t rejected_out_of_range = 0;
    uint64_t rejected_future = 0;
    uint64_t rejected_no_history = 0;
    uint64_t replayed_steps = 0;
    uint64_t pruned_entries = 0;
};

// Error-state EKF fusing visual odometry (VO) with minimap observations.
// State: T_cw (camera pose), T_mc (extrinsic), 12-D error state (right perturbation).
class EKFSLAM {
public:
    EKFSLAM();

    void init(const SE3& T_cw_init, const SE3& T_mc_init,
              const Matrix12& P_init = Matrix12::Zero());
    void init(const SE3& T_cw_init, const SE3& T_mc_init,
              const Matrix12& P_init, double timestamp);

    // VO-driven prediction: T_cw <- T_cw * delta_T, T_mc unchanged.
    void predict(const SE3& delta_T, const Matrix12& Q);
    bool predict(const SE3& delta_T, const Matrix12& Q, double timestamp);

    // Minimap absolute observation update: obs = [x_w, z_w, theta_w].
    void update(const MapObs& obs, const Matrix3& R);

    // Minimap frame-to-frame odometry update.
    // delta_world: measured world-frame character displacement (dx, dz, dyaw)
    // between the previous and current camera frames.
    void updateMinimapOdom(const Eigen::Vector3d& delta_world, const Matrix3& R);

    EKFDelayedUpdateResult updateDelayed(
        const MapObs& obs, const Matrix3& R, double observation_timestamp);
    EKFDelayedUpdateResult updateMinimapOdomDelayed(
        const Eigen::Vector3d& delta_world, const Matrix3& R,
        double observation_timestamp);

    void setHistoryEnabled(bool enabled, double timestamp = 0.0);
    void setHistoryLimits(int max_entries, double max_age_seconds,
                          double max_alignment_error_seconds = 0.5);
    void clearHistory();
    size_t historySize() const { return history_.size(); }
    double historyStartTime() const;
    double historyEndTime() const;
    const EKFDelayedStats& delayedStats() const { return delayed_stats_; }

    // Replace the full state, e.g. after a graph optimization pass.
    // Resets the odometry reference so the next frame starts a new increment.
    void setState(const SE3& T_cw, const SE3& T_mc, const Matrix12& P);

    // Reset the "previous frame" reference (e.g. after an occlusion gap).
    void resetOdomRef() { prev_pose_set_ = false; }

    // --- Getters ---
    SE3 getCameraPose() const { return state_.T_cw; }
    SE3 getExtrinsic() const  { return state_.T_mc; }
    Matrix12 getCovariance() const { return state_.P; }
    SE3 getCharacterPose() const { return state_.T_cw * state_.T_mc; }

private:
    struct StoredObservation {
        enum class Type { Map, Odom };
        Type type = Type::Map;
        MapObs map_obs = MapObs::Zero();
        Eigen::Vector3d odom_delta = Eigen::Vector3d::Zero();
        Matrix3 R = Matrix3::Identity();
    };

    struct HistoryEntry {
        double timestamp = 0.0;
        SE3 T_cw;
        SE3 T_mc;
        Matrix12 P = Matrix12::Identity();
        SE3 delta_from_prev;
        Matrix12 Q_from_prev = Matrix12::Zero();
        bool has_prev_char = false;
        double prev_char_x = 0.0;
        double prev_char_z = 0.0;
        double prev_char_yaw = 0.0;
        std::vector<StoredObservation> observations;
    };

    EKFState state_;
    double prev_x_ = 0.0, prev_z_ = 0.0, prev_yaw_ = 0.0;  // previous char pose
    bool prev_pose_set_ = false;
    bool history_enabled_ = false;
    std::deque<HistoryEntry> history_;
    EKFDelayedStats delayed_stats_;
    int max_history_entries_ = 600;
    double max_history_age_sec_ = 30.0;
    double max_alignment_error_sec_ = 0.5;
    double last_history_timestamp_ = 0.0;
    double implicit_dt_ = 1.0 / 30.0;

    // Extract [x_w, z_w, theta_w] from T_mw (Y-UP, forward = +Z local axis).
    MapObs observe(const SE3& T_mw) const;
    static void characterState(const SE3& T_cw, const SE3& T_mc,
                               double& x, double& z, double& yaw);

    // Predicted world-frame character displacement (dx, dz, dyaw) between the
    // stored previous pose and the current character pose.
    Eigen::Vector3d odomPrediction(const SE3& T_cw, const SE3& T_mc) const;
    Eigen::Vector3d odomPrediction(const SE3& T_cw, const SE3& T_mc,
                                   double prev_x, double prev_z,
                                   double prev_yaw) const;

    // Numerical Jacobian of observe w.r.t. 12-D error state (right perturbation).
    Eigen::Matrix<double, 3, 12> computeObsJacobian(const SE3& T_cw,
                                                     const SE3& T_mc) const;

    // Numerical Jacobian of the world-frame odometry residual w.r.t. 12-D error
    // state (right perturbation of current T_cw and T_mc; prev pose fixed).
    Eigen::Matrix<double, 3, 12> computeOdomJacobian(const SE3& T_cw,
                                                      const SE3& T_mc) const;
    Eigen::Matrix<double, 3, 12> computeOdomJacobian(const SE3& T_cw,
                                                      const SE3& T_mc,
                                                      double prev_x,
                                                      double prev_z,
                                                      double prev_yaw) const;

    void propagateState(SE3& T_cw, SE3& T_mc, Matrix12& P,
                        const SE3& delta_T, const Matrix12& Q) const;
    bool applyMapUpdate(SE3& T_cw, SE3& T_mc, Matrix12& P,
                        const MapObs& obs, const Matrix3& R) const;
    bool applyOdomUpdate(SE3& T_cw, SE3& T_mc, Matrix12& P,
                         const Eigen::Vector3d& delta_world,
                         const Matrix3& R, double prev_x, double prev_z,
                         double prev_yaw) const;
    void retargetOdomReference();
    void syncCurrentToHistoryBack();
    void pruneHistory();
    EKFDelayedUpdateResult applyDelayedEvent(
        const StoredObservation& event, double observation_timestamp);

    static double wrapAngle(double a);
};

} // namespace slam

#endif // SLAM_EKF_SLAM_H
