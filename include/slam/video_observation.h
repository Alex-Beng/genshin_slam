#ifndef SLAM_VIDEO_OBSERVATION_H
#define SLAM_VIDEO_OBSERVATION_H

#include "slam/minimap_cleaner.h"
#include "slam/minimap_detector.h"
#include "slam/video_frame.h"

namespace slam {

struct MinimapObservation {
    double timestamp = 0.0;
    int frame_index = -1;
    MinimapRegion region;
    cv::Mat raw;
    cv::Mat clean;
    cv::Mat valid_mask;
    cv::Mat stitch_mask;
    PlayerMarkerObservation player;
    MinimapFrameQuality quality;
    float detection_confidence = 0.0f;
    float confidence = 0.0f;
    bool valid = false;
};

} // namespace slam

#endif // SLAM_VIDEO_OBSERVATION_H
