#ifndef SLAM_VIDEO_FRAME_H
#define SLAM_VIDEO_FRAME_H

#include <opencv2/core.hpp>

namespace slam {

struct VideoFrame {
    double timestamp = 0.0;
    cv::Mat image;
    int frame_index = -1;

    bool valid() const { return !image.empty(); }
};

} // namespace slam

#endif // SLAM_VIDEO_FRAME_H
