#ifndef SLAM_VIEWER_RENDERER_H
#define SLAM_VIEWER_RENDERER_H

#include "viewer/viewer_client.h"
#include <opencv2/core.hpp>
#include <string>

namespace slam {

struct ViewerRenderOptions {
    int width = 1000;
    int height = 1000;
    int margin = 64;
    bool show_grid = true;
};

class ViewerRenderer {
public:
    explicit ViewerRenderer(ViewerRenderOptions options = {});

    const ViewerRenderOptions& options() const { return options_; }
    cv::Mat render(const ViewerSnapshot& snapshot) const;
    cv::Mat render(const ViewerSnapshot& estimate,
                   const ViewerSnapshot& truth) const;
    bool writeImage(const cv::Mat& image, const std::string& path,
                    std::string* error = nullptr) const;
    bool renderToFile(const ViewerSnapshot& snapshot, const std::string& path,
                      std::string* error = nullptr) const;
    bool renderToFile(const ViewerSnapshot& estimate,
                      const ViewerSnapshot& truth, const std::string& path,
                      std::string* error = nullptr) const;

private:
    cv::Mat renderImpl(const ViewerSnapshot& estimate,
                       const ViewerSnapshot* truth) const;
    ViewerRenderOptions options_;
};

} // namespace slam

#endif // SLAM_VIEWER_RENDERER_H
