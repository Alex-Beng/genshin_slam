#include "slam/vo_frontend.h"
#include "slam/ekf_slam.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace slam;

namespace {

struct Options {
    std::string video = "F:/Backup/录屏/genshin_cali.mp4";
    bool video_set = false;
    double fx = 1000.0;
    double fy = 1000.0;
    double cx = -1.0;
    double cy = -1.0;
    int max_frames = 0;
    std::string output;
    bool show_help = false;
};

bool parseDouble(const std::string& text, double& value) {
    try {
        size_t used = 0;
        const double parsed = std::stod(text, &used);
        if (used != text.size() || !std::isfinite(parsed)) return false;
        value = parsed;
        return true;
    } catch (...) {
        return false;
    }
}

bool parseInt(const std::string& text, int& value) {
    try {
        size_t used = 0;
        const int parsed = std::stoi(text, &used);
        if (used != text.size()) return false;
        value = parsed;
        return true;
    } catch (...) {
        return false;
    }
}

void printUsage(std::ostream& out) {
    out << "Usage:\n"
        << "  vo_test [video] [options]\n\n"
        << "Options:\n"
        << "  --intrinsics <fx,fy,cx,cy>  Camera intrinsics\n"
        << "  --fx <v> --fy <v> --cx <v> --cy <v>\n"
        << "  --max-frames <n>            Stop after n frames\n"
        << "  --output <trajectory.jsonl> Write per-frame VO trajectory\n"
        << "  -h, --help                  Show this help\n";
}

bool parseOptions(int argc, char** argv, Options& options, std::string& error) {
    std::vector<std::string> positional;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            options.show_help = true;
            return true;
        }
        auto need = [&](const char* name, std::string& value) {
            if (i + 1 >= argc) {
                error = std::string(name) + " requires a value";
                return false;
            }
            value = argv[++i];
            return true;
        };
        std::string value;
        if (arg == "--intrinsics") {
            if (!need("--intrinsics", value)) return false;
            for (char& c : value) {
                if (c == ',') c = ' ';
            }
            std::istringstream in(value);
            if (!(in >> options.fx >> options.fy >> options.cx >> options.cy)) {
                error = "--intrinsics expects fx,fy,cx,cy";
                return false;
            }
        } else if (arg == "--fx") {
            if (!need("--fx", value) || !parseDouble(value, options.fx)) {
                error = "--fx requires a number";
                return false;
            }
        } else if (arg == "--fy") {
            if (!need("--fy", value) || !parseDouble(value, options.fy)) {
                error = "--fy requires a number";
                return false;
            }
        } else if (arg == "--cx") {
            if (!need("--cx", value) || !parseDouble(value, options.cx)) {
                error = "--cx requires a number";
                return false;
            }
        } else if (arg == "--cy") {
            if (!need("--cy", value) || !parseDouble(value, options.cy)) {
                error = "--cy requires a number";
                return false;
            }
        } else if (arg == "--max-frames") {
            if (!need("--max-frames", value) ||
                !parseInt(value, options.max_frames) ||
                options.max_frames < 0) {
                error = "--max-frames requires a non-negative integer";
                return false;
            }
        } else if (arg == "--output") {
            if (!need("--output", options.output)) return false;
        } else if (!arg.empty() && arg[0] == '-') {
            error = "unknown option: " + arg;
            return false;
        } else {
            positional.push_back(arg);
        }
    }
    if (!positional.empty()) {
        options.video = positional.front();
        options.video_set = true;
        positional.erase(positional.begin());
    }
    if (!positional.empty()) {
        error = "too many positional arguments";
        return false;
    }
    return true;
}

std::string matrixJson(const SE3& T) {
    const Matrix4 M = T.matrix();
    std::ostringstream out;
    out << "[";
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            out << std::setprecision(12) << M(r, c);
            if (!(r == 3 && c == 3)) out << ",";
        }
    }
    out << "]";
    return out.str();
}

} // namespace

int main(int argc, char** argv) {
    Options options;
    std::string error;
    if (!parseOptions(argc, argv, options, error)) {
        std::cerr << "Argument error: " << error << "\n\n";
        printUsage(std::cerr);
        return 2;
    }
    if (options.show_help) {
        printUsage(std::cout);
        return 0;
    }
    const char* video_path = options.video.c_str();

    std::cout << "Opening video: " << video_path << "\n";
    cv::VideoCapture cap(video_path);
    if (!cap.isOpened()) {
        std::cerr << "ERROR: could not open " << video_path << "\n";
        return 1;
    }

    int w = (int)cap.get(cv::CAP_PROP_FRAME_WIDTH);
    int h = (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT);
    double fps = cap.get(cv::CAP_PROP_FPS);
    int total = (int)cap.get(cv::CAP_PROP_FRAME_COUNT);
    std::cout << "  " << w << "x" << h << "  " << fps << " fps  "
              << total << " frames\n";

    Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
    if (options.cx < 0.0) options.cx = w / 2.0;
    if (options.cy < 0.0) options.cy = h / 2.0;
    K(0, 0) = options.fx;
    K(1, 1) = options.fy;
    K(0, 2) = options.cx;
    K(1, 2) = options.cy;
    std::cout << "  intrinsics: fx=" << options.fx << " fy=" << options.fy
              << " cx=" << options.cx << " cy=" << options.cy << "\n";

    VOFrontend vo(K, 2000);

    // EKF state: identity initial pose, identity extrinsic (no minimap here)
    EKFSLAM ekf;
    ekf.init(SE3(), SE3(), Matrix12::Identity() * 0.1);

    // Process noise: large for pure VO (no scale, no absolute constraints)
    Matrix12 Q = Matrix12::Zero();
    for (int i = 0; i < 3; ++i) Q(i, i) = 0.1;
    for (int i = 3; i < 6; ++i) Q(i, i) = 0.01;
    for (int i = 6; i < 12; ++i) Q(i, i) = 1e-8;

    cv::Mat frame;
    int frame_idx = 0;
    SE3 trajectory;  // accumulated camera pose (no scale correction)

    std::ofstream output;
    if (!options.output.empty()) {
        const std::filesystem::path out_path =
            std::filesystem::u8path(options.output);
        if (!out_path.parent_path().empty()) {
            std::error_code ec;
            std::filesystem::create_directories(out_path.parent_path(), ec);
        }
        output.open(out_path, std::ios::out | std::ios::trunc);
        if (!output) {
            std::cerr << "ERROR: cannot open output " << options.output
                      << "\n";
            return 1;
        }
    }

    std::cout << "\nProcessing frames...\n";
    std::cout << "frame  inliers  |dt|      camera_x    camera_z  yaw\n";

    while (cap.read(frame)) {
        SE3 delta = vo.processFrame(frame);
        int inliers = vo.inlierCount();

        // Accumulate unscaled trajectory for display
        trajectory = trajectory * delta;

        if (frame_idx > 0) {
            ekf.predict(delta, Q);
        }
        SE3 cam = frame_idx > 0 ? ekf.getCameraPose() : SE3();

        Eigen::Matrix3d R = trajectory.rotationMatrix();
        double yaw = std::atan2(R(0, 2), R(2, 2));
        const Eigen::Vector3d p = trajectory.translation();
        const bool valid = frame_idx > 0 && inliers >= 8;

        if (output.is_open()) {
            output << "{\"frame\":" << frame_idx
                   << ",\"timestamp\":" << std::setprecision(12)
                   << (fps > 0.0 ? frame_idx / fps : 0.0)
                   << ",\"inliers\":" << inliers
                   << ",\"valid\":" << (valid ? "true" : "false")
                   << ",\"x\":" << p.x() << ",\"y\":" << p.y()
                   << ",\"z\":" << p.z()
                   << ",\"yaw\":" << yaw
                   << ",\"T_cw\":" << matrixJson(trajectory) << "}\n";
        }

        if (frame_idx < 5 || frame_idx % 50 == 0) {
            std::cout << std::setw(5) << frame_idx << "  "
                      << std::setw(4) << inliers << "     "
                      << std::fixed << std::setprecision(3)
                      << delta.log().norm() << "     "
                      << cam.translation()(0) << "  "
                      << cam.translation()(2) << "  "
                      << yaw << "\n";
        }

        ++frame_idx;
        if (options.max_frames > 0 && frame_idx >= options.max_frames) break;
        if (frame_idx >= total) break;
    }

    if (output.is_open()) {
        output.flush();
        output.close();
        std::cout << "Wrote VO trajectory: " << options.output << "\n";
    }
    std::cout << "\nProcessed " << frame_idx << " frames.\n";
    cap.release();
    return 0;
}
