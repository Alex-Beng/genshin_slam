#ifndef SLAM_VIEWER_WINDOW_H
#define SLAM_VIEWER_WINDOW_H

#include <opencv2/core.hpp>
#include <string>

namespace slam {

class ViewerWindow {
public:
    struct Impl;

    ViewerWindow();
    ~ViewerWindow();

    ViewerWindow(const ViewerWindow&) = delete;
    ViewerWindow& operator=(const ViewerWindow&) = delete;

    bool create(const std::string& title, int width, int height,
                std::string* error = nullptr);
    void close();
    bool isOpen() const;
    bool pumpEvents();
    void present(const cv::Mat& frame);
    bool pollKey(char& key);
    bool closeRequested() const;

private:
    Impl* impl_ = nullptr;
};

} // namespace slam

#endif // SLAM_VIEWER_WINDOW_H
