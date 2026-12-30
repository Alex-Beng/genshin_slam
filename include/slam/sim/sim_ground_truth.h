#ifndef SLAM_SIM_SIM_GROUND_TRUTH_H
#define SLAM_SIM_SIM_GROUND_TRUTH_H

#include "slam/sim/camera_renderer.h"
#include "slam/sim/minimap_renderer.h"
#include "slam/sim/sim_noise.h"
#include "slam/sim/sim_pose.h"
#include "slam/sim/sim_trajectory.h"
#include "slam/sim/sim_world.h"
#include <fstream>
#include <string>
#include <vector>

namespace slam {
namespace sim {

struct SimTruthContext {
    std::string scenario_name;
    SimTrajectoryConfig trajectory;
    SimWorldConfig world;
    SimCameraRenderConfig camera;
    MinimapRenderConfig minimap;
    SimNoiseConfig noise;
    MinimapViewMode minimap_mode = MinimapViewMode::Locked;
    double minimap_delay = 0.0;
    int frame_count = 0;
    double fps = 30.0;
    bool ui_enabled = true;
    bool save_frames = false;
    bool write_videos = true;
    std::string coordinate_frame = "sim_world";
};

struct SimFrameTruth {
    SimPose pose;
    double observed_timestamp = 0.0;
    bool valid = true;
    bool dropped = false;
    bool occluded = false;
    bool blackout = false;
    cv::Point2f player_uv = cv::Point2f(0.0f, 0.0f);
    double player_yaw = 0.0;
    double minimap_scale = 1.0;
    int video_frame = 0;
};

class SimGroundTruthWriter {
public:
    SimGroundTruthWriter();
    ~SimGroundTruthWriter();

    bool open(const std::string& output_dir, const SimTruthContext& context,
              std::string* error = nullptr);
    bool writeStatic(const SimWorld& world,
                     const std::vector<SimEvent>& events,
                     std::string* error = nullptr);
    void writeFrame(const SimFrameTruth& frame);
    void close();

private:
    SimTruthContext context_;
    std::string output_dir_;
    std::ofstream poses_;
    std::ofstream trajectory_;
    bool opened_ = false;
};

} // namespace sim
} // namespace slam

#endif // SLAM_SIM_SIM_GROUND_TRUTH_H
