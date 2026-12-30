#ifndef SLAM_CAPTURE_H
#define SLAM_CAPTURE_H

#include "slam/video_frame.h"
#include <opencv2/opencv.hpp>
#include <chrono>
#include <string>

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#  include <cmath>
#endif

namespace slam {

// Capture abstraction layer: provides game frames from a video file or a
// live window (BitBlt). Runtime-switchable between sources.
class Capture {
public:
    enum class Source { Video, Bitblt };

    Capture();
    virtual ~Capture();

    Source source() const { return source_; }

    // Initialize the capture source. Returns false on failure.
    virtual bool init() = 0;
    virtual void release() = 0;

    // Grab the next frame. Returns false at end-of-stream / on failure.
    virtual bool read(cv::Mat& frame) = 0;

    // Grab the next frame together with a media/steady timestamp and index.
    virtual bool readFrame(VideoFrame& frame);

    // Current frame size (after resize to target_), or empty before first read.
    const cv::Size& size() const { return size_; }

    // Optional resize to a fixed size (empty = keep native).
    void setTargetSize(const cv::Size& s) { target_ = s; }

protected:
    Source source_;
    cv::Size size_;
    cv::Size target_;
    int frame_index_ = 0;
    std::chrono::steady_clock::time_point start_time_;

    // Apply target resize if set.
    bool postprocess(cv::Mat& frame);

    // Timestamp for the frame just returned by read().
    virtual double frameTimestamp(int frame_index) const;
};

// Reads frames from a video file (cv::VideoCapture).
class VideoFileCapture : public Capture {
public:
    explicit VideoFileCapture(const std::string& path);
    bool init() override;
    void release() override;
    bool read(cv::Mat& frame) override;
    bool seek(int frame_index);

    int frameCount() const { return frame_count_; }
    double fps() const { return fps_; }

private:
    std::string path_;
    cv::VideoCapture cap_;
    int frame_count_ = 0;
    double fps_ = 0.0;
    double last_timestamp_ = 0.0;

protected:
    double frameTimestamp(int frame_index) const override;
};

#ifdef _WIN32
// Captures the client area of a game window via BitBlt.
// Window title matching is exact first, then case-insensitive substring.
// An empty title captures the current foreground window.
class BitbltCapture : public Capture {
public:
    explicit BitbltCapture(const std::wstring& title, int max_w = 0, int max_h = 0);
    ~BitbltCapture() override;
    bool init() override;
    void release() override;
    bool read(cv::Mat& frame) override;

private:
    std::wstring title_;
    HWND hwnd_ = nullptr;
    HBITMAP bmp_ = nullptr;
    HDC mem_dc_ = nullptr;
    int max_w_, max_h_;
    int bmp_width_ = 0;
    int bmp_height_ = 0;
    cv::Mat dib_;

    bool findWindow();
    bool captureImpl(cv::Mat& frame);
};
#endif // _WIN32

} // namespace slam

#endif // SLAM_CAPTURE_H
