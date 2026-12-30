#ifndef SLAM_MINIMAP_PIPELINE_H
#define SLAM_MINIMAP_PIPELINE_H

#include "slam/minimap_cleaner.h"
#include "slam/minimap_detector.h"
#include "slam/video_observation.h"
#include <opencv2/opencv.hpp>

namespace slam {

class MinimapPipeline {
public:
    MinimapPipeline();

    // Set reference minimap circle (fraction) for non-1080p frames:
    // cx, cy, radius given in fractions of width/height relative to the
    // 1920x1080 reference. By default uses the Genshin reference constants.
    void setReference(double frac_cx, double frac_cy, double frac_r);

    // Crop the minimap square (diameter = 2*r) from the full frame.
    // Output is a square containing the minimap disk.
    bool extract(const cv::Mat& screen, cv::Mat& minimap, cv::Rect& rect) const;

    bool observe(const VideoFrame& frame, MinimapObservation& observation);
    bool observe(const cv::Mat& screen, double timestamp, int frame_index,
                 MinimapObservation& observation);

    MinimapDetector& detector() { return detector_; }
    const MinimapDetector& detector() const { return detector_; }
    MinimapCleaner& cleaner() { return cleaner_; }
    const MinimapCleaner& cleaner() const { return cleaner_; }

    // Full-frame coordinates of the minimap rect (last extract()).
    const cv::Rect& lastRect() const { return last_rect_; }
    const MinimapRegion& lastRegion() const { return last_region_; }

private:
    double frac_cx_, frac_cy_, frac_r_;
    mutable cv::Rect last_rect_;
    mutable MinimapRegion last_region_;
    MinimapDetector detector_;
    MinimapCleaner cleaner_;
};

} // namespace slam

#endif // SLAM_MINIMAP_PIPELINE_H
