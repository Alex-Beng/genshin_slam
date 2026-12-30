#include "slam/minimap_pipeline.h"
#include <cmath>

namespace slam {

// Genshin 1920x1080 reference: MiniMapRect {59,15,218,218} -> center (168,124),
// radius ~107.
MinimapPipeline::MinimapPipeline() {
    setReference(168.0 / 1920.0, 124.0 / 1080.0, 107.0 / 1080.0);
}

void MinimapPipeline::setReference(double frac_cx, double frac_cy, double frac_r) {
    frac_cx_ = frac_cx;
    frac_cy_ = frac_cy;
    frac_r_ = frac_r;
    MinimapDetectorConfig config = detector_.config();
    config.ref_cx_frac = frac_cx_;
    config.ref_cy_frac = frac_cy_;
    config.ref_r_frac = frac_r_;
    detector_.setConfig(config);
}

bool MinimapPipeline::extract(const cv::Mat& screen, cv::Mat& minimap,
                              cv::Rect& rect) const {
    if (screen.empty()) return false;
    const int w = screen.cols;
    const int h = screen.rows;

    const double cx = frac_cx_ * w;
    const double cy = frac_cy_ * h;
    const double r = frac_r_ * h;

    const int side = (int)std::ceil(2.0 * r);
    const int x0 = (int)std::round(cx - r);
    const int y0 = (int)std::round(cy - r);

    rect = cv::Rect(x0, y0, side, side);
    // Clamp to frame
    rect = rect & cv::Rect(0, 0, w, h);
    if (rect.empty()) return false;

    minimap = screen(rect).clone();
    last_rect_ = rect;
    return true;
}

bool MinimapPipeline::observe(const VideoFrame& frame,
                              MinimapObservation& observation) {
    return observe(frame.image, frame.timestamp, frame.frame_index, observation);
}

bool MinimapPipeline::observe(const cv::Mat& screen, double timestamp,
                              int frame_index,
                              MinimapObservation& observation) {
    observation = MinimapObservation{};
    observation.timestamp = timestamp;
    observation.frame_index = frame_index;
    if (!detector_.detect(screen, observation.region)) {
        last_region_ = observation.region;
        last_rect_ = observation.region.roi;
        return false;
    }

    last_region_ = observation.region;
    last_rect_ = observation.region.roi;
    observation.detection_confidence = observation.region.confidence;
    observation.raw = screen(observation.region.roi).clone();

    MinimapCleanResult clean_result;
    cleaner_.clean(observation.raw, observation.region, clean_result);
    observation.clean = clean_result.clean;
    observation.valid_mask = clean_result.valid_mask;
    observation.stitch_mask = clean_result.stitch_mask;
    observation.player = clean_result.player;
    observation.quality = clean_result.quality;
    observation.valid = clean_result.valid;
    observation.confidence = std::clamp(
        observation.detection_confidence *
            (0.35f + 0.65f * observation.quality.overall),
        0.0f, 1.0f);
    return observation.valid;
}

} // namespace slam
