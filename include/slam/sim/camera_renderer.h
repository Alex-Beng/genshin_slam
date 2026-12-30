#ifndef SLAM_SIM_CAMERA_RENDERER_H
#define SLAM_SIM_CAMERA_RENDERER_H

#include "slam/sim/sim_pose.h"
#include "slam/sim/sim_world.h"
#include <opencv2/core.hpp>
#include <vector>

namespace slam {
namespace sim {

struct SimCameraRenderConfig {
    int width = 1280;
    int height = 720;
    double fx = 800.0;
    double fy = 800.0;
    double cx = 640.0;
    double cy = 360.0;
    double near_plane = 0.15;
    double far_plane = 180.0;
    double ambient = 0.55;
    double fog_start = 45.0;
    double fog_end = 130.0;
    bool render_semantic = true;
};

struct CameraRender {
    cv::Mat rgb;
    cv::Mat depth;
    cv::Mat semantic;
};

class Camera3DRenderer {
public:
    explicit Camera3DRenderer(SimCameraRenderConfig config = {});

    const SimCameraRenderConfig& config() const { return config_; }
    bool render(const SimWorld& world, const SimPose& pose,
                CameraRender& out) const;

private:
    struct Ray {
        float x = 0.0f;
        float y = 0.0f;
        float z = 1.0f;
    };

    SimCameraRenderConfig config_;
    std::vector<Ray> rays_;

    void buildRays();
};

} // namespace sim
} // namespace slam

#endif // SLAM_SIM_CAMERA_RENDERER_H
