#ifndef SLAM_SIM_SIM_SCENARIO_H
#define SLAM_SIM_SIM_SCENARIO_H

#include "slam/sim/camera_renderer.h"
#include "slam/sim/minimap_renderer.h"
#include "slam/sim/sim_noise.h"
#include "slam/sim/sim_pose.h"
#include "slam/sim/sim_trajectory.h"
#include "slam/sim/sim_world.h"
#include <string>
#include <vector>

namespace slam {
namespace sim {

struct SimScenario {
    std::string name = "straight";
    SimTrajectoryConfig trajectory;
    SimWorldConfig world;
    SimCameraRenderConfig camera;
    MinimapRenderConfig minimap;
    SimCameraMount mount;
    SimNoiseConfig noise;
    MinimapViewMode minimap_mode = MinimapViewMode::Locked;
    bool ui_enabled = true;
    bool save_frames = false;
    bool write_videos = true;
    double minimap_delay = 0.0;
    std::string output_dir = "sim_output";
    int width = 1280;
    int height = 720;
    bool custom_events = false;
    std::vector<SimEvent> events;
};

std::vector<std::string> builtinScenarioNames();
SimScenario defaultScenario(const std::string& name);
bool loadScenarioFile(const std::string& path, SimScenario& scenario,
                      std::string* error = nullptr);
bool validateScenario(const SimScenario& scenario,
                      std::string* error = nullptr);

void applyScenarioGeometry(SimScenario& scenario);
void buildScenarioEvents(SimScenario& scenario);

const char* minimapModeName(MinimapViewMode mode);
bool tryParseMinimapMode(const std::string& text, MinimapViewMode& mode);
MinimapViewMode parseMinimapMode(const std::string& text);
double publishedMinimapYaw(double world_yaw, double anchor_yaw,
                           MinimapViewMode mode);

} // namespace sim
} // namespace slam

#endif // SLAM_SIM_SIM_SCENARIO_H
