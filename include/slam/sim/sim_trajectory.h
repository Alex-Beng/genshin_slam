#ifndef SLAM_SIM_SIM_TRAJECTORY_H
#define SLAM_SIM_SIM_TRAJECTORY_H

#include "slam/sim/sim_pose.h"
#include <string>
#include <vector>

namespace slam {
namespace sim {

struct SimTrajectoryConfig {
    std::string kind = "straight";
    double fps = 30.0;
    double duration = 0.0;
    int frame_count = 0;
    double speed = 4.0;

    double start_x = -16.0;
    double start_z = 0.0;
    double start_yaw = 1.5707963267948966;

    double center_x = 0.0;
    double center_z = 0.0;
    double radius = 8.0;
    double side_length = 14.0;
    double corner_radius = 1.5;
    double turns = 1.0;

    double pause_duration = 1.0;
    double turn_angle_rad = -1.5707963267948966;
    double turn_duration = 1.2;
    double straight_distance = 6.0;

    double jump_time = -1.0;
    double jump_duration = 0.5;
    double jump_height = 0.0;

    double teleport_time = 4.0;
    double teleport_x = 13.0;
    double teleport_z = 12.0;
    double teleport_yaw = 0.0;

    unsigned seed = 20261229u;
};

double naturalDuration(const SimTrajectoryConfig& config);
std::vector<SimPose> generateTrajectory(const SimTrajectoryConfig& config,
                                        const SE3& T_mc);

} // namespace sim
} // namespace slam

#endif // SLAM_SIM_SIM_TRAJECTORY_H
