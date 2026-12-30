#ifndef SLAM_SIM_SIM_NOISE_H
#define SLAM_SIM_SIM_NOISE_H

#include "slam/sim/minimap_renderer.h"
#include <opencv2/core.hpp>
#include <functional>
#include <string>

namespace slam {
namespace sim {

enum class NoiseLevel { None, Light, Medium, Strong };

struct SimNoiseConfig {
    NoiseLevel level = NoiseLevel::None;
    unsigned seed = 20261229u;
    double pixel_sigma = 0.0;
    double blur_sigma = 0.0;
    int jpeg_quality = 100;
    double drop_probability = 0.0;
    double timestamp_jitter_ms = 0.0;
    int roi_offset_px = 0;
    double minimap_scale_jitter = 0.0;
    double occlusion_probability = 0.0;
    double dynamic_ui_probability = 0.0;
};

struct FrameNoiseState {
    bool dropped = false;
    bool occluded = false;
    bool dynamic_ui = false;
    double observed_timestamp = 0.0;
    cv::Point2f minimap_offset = cv::Point2f(0.0f, 0.0f);
    double minimap_scale = 1.0;
    cv::Point2f occluder_center = cv::Point2f(0.0f, 0.0f);
    cv::Size2f occluder_size = cv::Size2f(0.0f, 0.0f);
    cv::Point2f dynamic_ui_center = cv::Point2f(0.0f, 0.0f);
    float dynamic_ui_radius = 0.0f;
};

struct SimFrameImages {
    cv::Mat scene;
    cv::Mat minimap;
    cv::Mat composite;
};

SimNoiseConfig makeNoisePreset(NoiseLevel level,
                               unsigned seed = 20261229u);
bool tryParseNoiseLevel(const std::string& text, NoiseLevel& level);
NoiseLevel parseNoiseLevel(const std::string& text);
const char* noiseLevelName(NoiseLevel level);

class SimNoiseModel {
public:
    explicit SimNoiseModel(SimNoiseConfig config = {});

    const SimNoiseConfig& config() const { return config_; }
    FrameNoiseState sample(int frame_index, double timestamp,
                           const MinimapRenderConfig& minimap) const;

    void applyNoise(cv::Mat& frame, int frame_index,
                    unsigned salt = 0) const;
    void applyCompression(cv::Mat& frame, int frame_index,
                          unsigned salt = 0) const;
    void drawMinimapDegradations(cv::Mat& frame,
                                 const FrameNoiseState& state,
                                 const cv::Point2f& center,
                                 float radius) const;

private:
    SimNoiseConfig config_;
};

SimFrameImages composeNoisyFrames(
    const cv::Mat& scene_rgb,
    const cv::Mat& minimap_base,
    const SimNoiseModel& noise,
    int frame_index,
    bool blackout,
    const std::function<void(cv::Mat&)>& draw_composite_ui = {});

} // namespace sim
} // namespace slam

#endif // SLAM_SIM_SIM_NOISE_H
