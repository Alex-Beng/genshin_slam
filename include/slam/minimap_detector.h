#ifndef SLAM_MINIMAP_DETECTOR_H
#define SLAM_MINIMAP_DETECTOR_H

#include <opencv2/core.hpp>

namespace slam {

struct MinimapRegion {
    cv::Rect roi;
    cv::Point2f center;
    float radius = 0.0f;
    float confidence = 0.0f;
    bool valid = false;
};

struct MinimapDetectorConfig {
    double ref_cx_frac = 168.0 / 1920.0;
    double ref_cy_frac = 124.0 / 1080.0;
    double ref_r_frac = 107.0 / 1080.0;
    double search_center_frac_of_radius = 0.18;
    double search_radius_frac_of_radius = 0.13;
    double min_confidence = 0.35;
    double min_edge_score = 0.18;
    double min_support = 0.22;
    bool temporal_smoothing = true;
};

class MinimapDetector {
public:
    explicit MinimapDetector(MinimapDetectorConfig config = {});

    void setConfig(const MinimapDetectorConfig& config);
    const MinimapDetectorConfig& config() const { return config_; }

    void reset();
    bool detect(const cv::Mat& frame, MinimapRegion& region);

private:
    MinimapDetectorConfig config_;
    bool have_prev_ = false;
    cv::Point2f prev_center_;
    float prev_radius_ = 0.0f;
    int stable_count_ = 0;
};

} // namespace slam

#endif // SLAM_MINIMAP_DETECTOR_H
