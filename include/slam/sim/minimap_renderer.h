#ifndef SLAM_SIM_MINIMAP_RENDERER_H
#define SLAM_SIM_MINIMAP_RENDERER_H

#include "slam/sim/sim_pose.h"
#include "slam/sim/sim_world.h"
#include <opencv2/core.hpp>

namespace slam {
namespace sim {

enum class MinimapViewMode { Locked, Follow };

struct MinimapRenderConfig {
    int frame_width = 1280;
    int frame_height = 720;
    double center_frac_x = 168.0 / 1920.0;
    double center_frac_y = 124.0 / 1080.0;
    double radius_frac = 107.0 / 1080.0;
    double px_per_m_at_1080p = 4.0;
    double outer_border_px = 4.0;
    double clean_radius_scale = 0.945;
    bool draw_border = true;
    bool draw_player_arrow = true;
};

struct MinimapRenderOptions {
    MinimapViewMode mode = MinimapViewMode::Locked;
    cv::Point2f center_offset = cv::Point2f(0.0f, 0.0f);
    double scale = 1.0;
    bool draw_player_arrow = true;
};

struct MinimapRender {
    cv::Mat raw;
    cv::Mat clean;
    cv::Mat dynamic_mask;
    cv::Point2f player_uv = cv::Point2f(0.0f, 0.0f);
    double player_yaw = 0.0;
    cv::Point2f center_full = cv::Point2f(0.0f, 0.0f);
    float radius_px = 0.0f;
    double px_per_m = 0.0;
};

class MinimapRenderer {
public:
    explicit MinimapRenderer(MinimapRenderConfig config = {});

    const MinimapRenderConfig& config() const { return config_; }
    cv::Point2f referenceCenter() const;
    float referenceRadius() const;
    double effectivePxPerM() const;

    bool render(const SimWorld& world, const SimPose& pose,
                const MinimapRenderOptions& options,
                MinimapRender& out) const;

    bool pasteInto(const MinimapRender& render, cv::Mat& frame) const;

private:
    MinimapRenderConfig config_;
    mutable cv::Mat minimap_texture_;
    mutable const uchar* texture_world_data_ = nullptr;
    mutable int texture_world_cols_ = 0;
    mutable int texture_world_rows_ = 0;
    mutable int texture_frame_height_ = 0;
    mutable double texture_ppm_ = 0.0;

    void ensureMinimapTexture(const SimWorld& world) const;
    static cv::Vec3b sampleTextureWrap(const cv::Mat& image, double u,
                                       double v);
    cv::Vec3b sampleMinimap(const SimWorld& world, const SimPose& pose,
                            const MinimapRenderOptions& options,
                            double dx, double dy) const;
    void drawPlayerArrow(const cv::Point2f& center, double radius,
                         double direction_x, double direction_y,
                         cv::Mat& raw, cv::Mat& mask) const;
};

} // namespace sim
} // namespace slam

#endif // SLAM_SIM_MINIMAP_RENDERER_H
