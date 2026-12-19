#include "slam/capture.h"
#include "slam/minimap_pipeline.h"
#include <iostream>
#include <iomanip>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

using namespace slam;

#ifdef _WIN32
static std::wstring widenAnsi(const char* text) {
    const int size = MultiByteToWideChar(CP_ACP, 0, text, -1, nullptr, 0);
    if (size <= 0) return {};
    std::wstring result((size_t)size, L'\0');
    MultiByteToWideChar(CP_ACP, 0, text, -1, result.data(), size);
    result.resize((size_t)size - 1);
    return result;
}
#endif

int main(int argc, char** argv) {
    std::string video = "F:/Backup/录屏/原神 2022-01-03 11-14-53.mp4";
    bool use_window = false;
    bool foreground = false;
    std::wstring title;
    int max_frames = 60;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--foreground") {
            use_window = true;
            foreground = true;
        } else if (arg == "--window") {
            if (i + 1 >= argc) {
                std::cerr << "--window requires a title\n";
                return 2;
            }
#ifdef _WIN32
            use_window = true;
            foreground = false;
            title = widenAnsi(argv[++i]);
#else
            std::cerr << "Window capture is only supported on Windows\n";
            return 2;
#endif
        } else if (arg == "--frames") {
            if (i + 1 >= argc) {
                std::cerr << "--frames requires a number\n";
                return 2;
            }
            try {
                max_frames = std::stoi(argv[++i]);
            } catch (...) {
                std::cerr << "Invalid --frames value\n";
                return 2;
            }
            if (max_frames < 0) {
                std::cerr << "--frames must be non-negative\n";
                return 2;
            }
        } else {
            video = arg;
        }
    }

    std::unique_ptr<Capture> cap;
#ifdef _WIN32
    if (use_window) {
        if (foreground || title.empty()) {
            std::cout << "Focus the target window; capture starts in 3 seconds...\n";
            std::this_thread::sleep_for(std::chrono::seconds(3));
        }
        cap = std::make_unique<BitbltCapture>(
            foreground ? std::wstring() : title);
    } else
#endif
    {
        cap = std::make_unique<VideoFileCapture>(video);
    }
    if (!cap->init()) {
        std::cerr << "Could not initialize capture source\n";
        return 1;
    }

    if (use_window) {
        std::cout << "Window capture: "
                  << (foreground ? "foreground" : "title match") << "\n";
    } else {
        auto* video_cap = static_cast<VideoFileCapture*>(cap.get());
        std::cout << "Video: " << video_cap->frameCount() << " frames @ "
                  << video_cap->fps() << " fps\n";
    }

    MinimapPipeline mm;

    cv::Mat frame, minimap;
    cv::Rect rect;
    int count = 0;
    double t = cv::getTickCount();
    while ((max_frames <= 0 || count < max_frames) && cap->read(frame)) {
        if (!mm.extract(frame, minimap, rect)) continue;
        ++count;

        // draw the minimap rect on a copy for visualization
        cv::Mat viz = frame.clone();
        cv::rectangle(viz, rect, cv::Scalar(0, 255, 0), 2);

        if (count % 30 == 1) {
            std::cout << "frame " << count << " minimap rect "
                      << rect << "\n";
        }
        if (count == 3) {
            // save a couple frames for inspection
            cv::imwrite("capture_minimap.png", minimap);
            cv::imwrite("capture_rect.png", viz);
        }
    }
    double ms = 1000.0 * (cv::getTickCount() - t) / cv::getTickFrequency();
    std::cout << "Processed " << count << " frames in " << std::fixed
              << std::setprecision(1) << ms << " ms total\n";

    cap->release();
    if (count == 0) {
        std::cerr << "No minimap frames captured\n";
        return 1;
    }
    return 0;
}
