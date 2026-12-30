#ifndef SLAM_SIM_SIM_POSE_H
#define SLAM_SIM_SIM_POSE_H

#include "slam/types.h"
#include <Eigen/Core>
#include <cmath>
#include <string>

namespace slam {
namespace sim {

struct SimPose {
    int frame_index = -1;
    double timestamp = 0.0;
    SE3 T_mw;
    SE3 T_cw;
    SE3 T_mc;
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
    int segment_id = 0;
    bool valid = true;

    double yaw() const;
};

struct SimEvent {
    std::string type;
    std::string description;
    double start_time = 0.0;
    double duration = 0.0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    int segment_id = 0;
};

struct SimCameraMount {
    double height_m = 1.6;
    double back_m = 0.35;
    double lateral_m = 0.0;
    double pitch_down_rad = 12.0 * 3.14159265358979323846 / 180.0;
};

inline double yawFromSE3(const SE3& T) {
    const Matrix3 R = T.rotationMatrix();
    return std::atan2(R(0, 2), R(2, 2));
}

inline Eigen::Vector3d forwardFromYaw(double yaw) {
    return Eigen::Vector3d(std::sin(yaw), 0.0, std::cos(yaw));
}

inline SE3 characterPose(double x, double y, double z, double yaw) {
    return SE3(SO3::exp(Eigen::Vector3d(0.0, yaw, 0.0)),
               Eigen::Vector3d(x, y, z));
}

// Returns T_mc = C <- M (maps character-frame points into camera frame).
// Simulator convention matches EKFSLAM:
//   T_cw = T_mw * inverse(T_mc), T_mw = T_cw * T_mc.
SE3 makeCameraExtrinsic(const SimCameraMount& mount = {});

} // namespace sim
} // namespace slam

#endif // SLAM_SIM_SIM_POSE_H
