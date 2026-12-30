#ifndef SLAM_MINIMAP_CLEANER_H
#define SLAM_MINIMAP_CLEANER_H

#include "slam/minimap_detector.h"
#include <opencv2/core.hpp>

namespace slam {

struct PlayerMarkerObservation {
    cv::Point2f uv;
    double yaw = 0.0;
    float confidence = 0.0f;
    bool valid = false;
};

struct MinimapFrameQuality {
    float sharpness = 0.0f;
    float texture = 0.0f;
    float contrast = 0.0f;
    float valid_fraction = 0.0f;
    float mask_coverage = 0.0f;
    float overall = 0.0f;
    bool valid = false;
};

struct MinimapCleanerConfig {
    double border_margin_frac = 0.055;
    double center_exclusion_frac = 0.12;
    double marker_search_radius_frac = 0.32;
    double min_valid_fraction = 0.45;
    double min_overall_quality = 0.22;
    bool mask_dynamic_markers = true;
    bool mask_outer_ui_markers = true;
};

struct MinimapCleanResult {
    cv::Mat clean;
    cv::Mat valid_mask;
    cv::Mat stitch_mask;
    PlayerMarkerObservation player;
    MinimapFrameQuality quality;
    float mask_coverage = 0.0f;
    float valid_fraction = 0.0f;
    bool valid = false;
};

class MinimapCleaner {
public:
    explicit MinimapCleaner(MinimapCleanerConfig config = {});

    void setConfig(const MinimapCleanerConfig& config) { config_ = config; }
    const MinimapCleanerConfig& config() const { return config_; }

    bool clean(const cv::Mat& raw_minimap, const MinimapRegion& region,
               MinimapCleanResult& result) const;

private:
    MinimapCleanerConfig config_;

    bool detectPlayerMarker(const cv::Mat& raw, const cv::Mat& hsv,
                            const cv::Point2f& center, float radius,
                            cv::Mat& valid_mask, cv::Mat& hole_mask,
                            PlayerMarkerObservation& player) const;
};

} // namespace slam

#endif // SLAM_MINIMAP_CLEANER_H
