#ifndef SLAM_SIM_UI_RENDERER_H
#define SLAM_SIM_UI_RENDERER_H

#include "slam/sim/camera_renderer.h"
#include "slam/sim/minimap_renderer.h"
#include "slam/sim/sim_pose.h"
#include "slam/sim/sim_world.h"
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace slam {
namespace sim {

struct UIDrawResult {
    bool blackout = false;
    bool minimap_marker_drawn = false;
    bool occlusion_active = false;
};

class UIRenderer {
public:
    UIRenderer() = default;
    explicit UIRenderer(std::vector<SimEvent> events);

    void setEvents(std::vector<SimEvent> events);
    const std::vector<SimEvent>& events() const { return events_; }

    bool isBlackout(double timestamp) const;
    bool hasEvent(const std::string& type, double timestamp) const;

    UIDrawResult drawComposite(double timestamp, const SimPose& pose,
                               const SimWorld& world,
                               const SimCameraRenderConfig& camera_config,
                               const MinimapRenderConfig& minimap_config,
                               const MinimapRenderOptions& minimap_options,
                               const MinimapRender& minimap,
                               const std::string& scenario_name,
                               cv::Mat& frame) const;

    static void applyBlackout(cv::Mat& frame);

private:
    std::vector<SimEvent> events_;

    const SimEvent* activeEvent(const std::string& type,
                                double timestamp) const;
};

} // namespace sim
} // namespace slam

#endif // SLAM_SIM_UI_RENDERER_H
