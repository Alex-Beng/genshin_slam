#include "slam/sim/sim_pose.h"

namespace slam {
namespace sim {

double SimPose::yaw() const {
    return yawFromSE3(T_mw);
}

SE3 makeCameraExtrinsic(const SimCameraMount& mount) {
    const double c = std::cos(mount.pitch_down_rad);
    const double s = std::sin(mount.pitch_down_rad);

    // Camera axes expressed in the character frame (X right/east, Y up,
    // Z forward/south). The camera looks along +Z at yaw 0 and pitches down.
    Matrix3 R_cm = Matrix3::Zero();
    R_cm << -1.0, 0.0, 0.0,
             0.0, -c,  -s,
             0.0, -s,   c;

    const Eigen::Vector3d camera_in_character(
        mount.lateral_m, mount.height_m, -mount.back_m);
    const Eigen::Vector3d t_cm = -R_cm * camera_in_character;
    return SE3(SO3(R_cm), t_cm);
}

} // namespace sim
} // namespace slam
