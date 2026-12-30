#include "slam/capture.h"
#include "slam/minimap_mapper.h"
#include "slam/minimap_pipeline.h"
#include "slam/result_publisher.h"
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <shellapi.h>
#endif

using namespace slam;

namespace {

std::atomic<bool> g_stop{false};

void handleSignal(int) {
    g_stop.store(true);
}

enum class CaptureSource { Video, Window };

struct Options {
    CaptureSource source = CaptureSource::Video;
    std::string video;
    std::wstring window_title;
    int max_frames = 0;
    double live_fps = 30.0;
    std::string output_dir = "video_output";
    std::string publish_host = "127.0.0.1";
    int publish_port = 0;
    int publish_linger_ms = 0;
    bool enable_loop = true;
    bool enable_pose_graph = true;
    bool replay_realtime = false;
};

std::string toUtf8(const std::wstring& text) {
#ifdef _WIN32
    if (text.empty()) return {};
    const int size = WideCharToMultiByte(CP_UTF8, 0, text.data(),
                                         (int)text.size(), nullptr, 0,
                                         nullptr, nullptr);
    if (size <= 0) return {};
    std::string result((size_t)size, '\0');
    WideCharToMultiByte(CP_UTF8, 0, text.data(), (int)text.size(),
                        result.data(), size, nullptr, nullptr);
    return result;
#else
    return std::string(text.begin(), text.end());
#endif
}

std::vector<std::wstring> commandLineArgs(int argc, char** argv) {
#ifdef _WIN32
    (void)argc;
    (void)argv;
    int count = 0;
    LPWSTR* wide = CommandLineToArgvW(GetCommandLineW(), &count);
    if (!wide) return {};
    std::vector<std::wstring> args(wide, wide + count);
    LocalFree(wide);
    return args;
#else
    std::vector<std::wstring> args;
    for (int i = 0; i < argc; ++i)
        args.emplace_back(argv[i], argv[i] + std::strlen(argv[i]));
    return args;
#endif
}

bool parseInt(const std::wstring& text, int& value) {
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

bool parseDouble(const std::wstring& text, double& value) {
    try {
        size_t used = 0;
        const double parsed = std::stod(text, &used);
        if (used != text.size()) return false;
        value = parsed;
        return true;
    } catch (...) {
        return false;
    }
}

void printUsage(std::ostream& out) {
    out
        << "Usage:\n"
        << "  video_slam [options]\n"
        << "  video_slam <video> [options]\n\n"
        << "Capture:\n"
        << "  --video <path>         Read a video file\n"
        << "  --window <title>       Capture a window by exact/partial title\n"
        << "  --foreground           Capture the foreground window\n\n"
        << "Options:\n"
        << "  --frames <n>           Stop after n frames (0 = EOF/Ctrl+C)\n"
        << "  --fps <n>              Live capture rate (default: 30)\n"
        << "  --output-dir <dir>     Output directory (default: video_output)\n"
        << "  --publish-host <host>  Result publisher bind host (default: 127.0.0.1)\n"
        << "  --publish-port <port>  JSONL TCP publisher port (0 = disabled)\n"
        << "  --publish-linger-ms <ms> Keep publisher alive after processing\n"
        << "  --no-loop              Disable loop closure detection\n"
        << "  --no-pose-graph        Disable 2D pose graph optimization\n"
        << "  --realtime             Pace video-file playback to media timestamps\n"
        << "  -h, --help             Show this help\n\n"
        << "Outputs: trajectory.jsonl, map_texture.png, map_texture_mask.png.\n"
        << "No precomputed big map (output.png) or SURF cache is required.\n";
}

bool parseOptions(const std::vector<std::wstring>& args, Options& options,
                  bool& show_help, std::string& error) {
    show_help = false;
    bool video_set = false;
    std::vector<std::wstring> positional;

    for (size_t i = 1; i < args.size(); ++i) {
        const std::wstring& arg = args[i];
        if (arg == L"-h" || arg == L"--help") {
            show_help = true;
            return true;
        }
        if (arg == L"--video") {
            if (i + 1 >= args.size()) {
                error = "--video requires a path";
                return false;
            }
            options.source = CaptureSource::Video;
            options.video = toUtf8(args[++i]);
            video_set = true;
        } else if (arg.rfind(L"--video=", 0) == 0) {
            options.source = CaptureSource::Video;
            options.video = toUtf8(arg.substr(8));
            video_set = true;
        } else if (arg == L"--window") {
            if (i + 1 >= args.size()) {
                error = "--window requires a title";
                return false;
            }
            options.source = CaptureSource::Window;
            options.window_title = args[++i];
        } else if (arg.rfind(L"--window=", 0) == 0) {
            options.source = CaptureSource::Window;
            options.window_title = arg.substr(9);
        } else if (arg == L"--foreground") {
            options.source = CaptureSource::Window;
            options.window_title.clear();
        } else if (arg == L"--frames") {
            if (i + 1 >= args.size() ||
                !parseInt(args[++i], options.max_frames) ||
                options.max_frames < 0) {
                error = "--frames requires a non-negative integer";
                return false;
            }
        } else if (arg == L"--fps") {
            if (i + 1 >= args.size() ||
                !parseDouble(args[++i], options.live_fps) ||
                options.live_fps <= 0.0) {
                error = "--fps requires a positive number";
                return false;
            }
        } else if (arg == L"--output-dir") {
            if (i + 1 >= args.size()) {
                error = "--output-dir requires a path";
                return false;
            }
            options.output_dir = toUtf8(args[++i]);
        } else if (arg == L"--publish-host") {
            if (i + 1 >= args.size()) {
                error = "--publish-host requires a host";
                return false;
            }
            options.publish_host = toUtf8(args[++i]);
        } else if (arg == L"--publish-port") {
            if (i + 1 >= args.size() ||
                !parseInt(args[++i], options.publish_port) ||
                options.publish_port < 0 || options.publish_port > 65535) {
                error = "--publish-port requires an integer in 0..65535";
                return false;
            }
        } else if (arg == L"--publish-linger-ms") {
            if (i + 1 >= args.size() ||
                !parseInt(args[++i], options.publish_linger_ms) ||
                options.publish_linger_ms < 0 ||
                options.publish_linger_ms > 600000) {
                error = "--publish-linger-ms requires an integer in 0..600000";
                return false;
            }
        } else if (arg == L"--no-loop") {
            options.enable_loop = false;
        } else if (arg == L"--no-pose-graph") {
            options.enable_pose_graph = false;
        } else if (arg == L"--realtime" || arg == L"--replay") {
            options.replay_realtime = true;
        } else if (!arg.empty() && arg[0] == L'-') {
            error = "unknown option: " + toUtf8(arg);
            return false;
        } else {
            positional.push_back(arg);
        }
    }

    if (options.source == CaptureSource::Video && !video_set &&
        !positional.empty()) {
        options.video = toUtf8(positional.front());
        positional.erase(positional.begin());
    }
    if (!positional.empty()) {
        error = "too many positional arguments";
        return false;
    }
    if (options.source == CaptureSource::Video && options.video.empty()) {
        error = "provide --video <path> or a video file argument";
        return false;
    }
    return true;
}

std::string jsonNumber(double value) {
    if (!std::isfinite(value)) return "0";
    std::ostringstream out;
    out << std::setprecision(9) << value;
    return out.str();
}

void writeTrajectoryLine(std::ostream& out,
                         const MinimapTrajectoryPoint& point,
                         const MinimapObservation& observation,
                         const MinimapOdomResult& odom) {
    out << "{\"timestamp\":" << jsonNumber(point.timestamp)
        << ",\"frame_index\":" << point.frame_index
        << ",\"x\":" << jsonNumber(point.x)
        << ",\"y\":0"
        << ",\"z\":" << jsonNumber(point.z)
        << ",\"yaw\":" << jsonNumber(point.yaw)
        << ",\"confidence\":" << jsonNumber(point.confidence)
        << ",\"segment_id\":" << point.segment_id
        << ",\"valid\":" << (point.valid ? "true" : "false")
        << ",\"quality\":" << jsonNumber(observation.quality.overall)
        << ",\"detection_confidence\":"
        << jsonNumber(observation.detection_confidence)
        << ",\"matches\":" << odom.matches
        << ",\"inliers\":" << odom.inliers << "}\n";
}

PoseMessage characterPose(const MinimapTrajectoryPoint& point,
                          int frame_index) {
    const double x = std::isfinite(point.x) ? point.x : 0.0;
    const double z = std::isfinite(point.z) ? point.z : 0.0;
    const double yaw = std::isfinite(point.yaw) ? point.yaw : 0.0;
    const SE3 T(SO3::exp(Eigen::Vector3d(0.0, yaw, 0.0)),
                Eigen::Vector3d(x, 0.0, z));
    return poseFromSE3(T, point.timestamp,
                       (uint32_t)std::max(0, frame_index),
                       (uint8_t)PoseType::Character);
}

TrajectoryPointMessage trajectoryMessage(
    const MinimapTrajectoryPoint& point) {
    TrajectoryPointMessage message;
    message.timestamp = point.timestamp;
    message.x = point.x;
    message.y = 0.0;
    message.z = point.z;
    message.yaw = point.yaw;
    message.confidence = point.confidence;
    message.segment_id = point.segment_id;
    message.valid = point.valid;
    return message;
}

DiagnosticsMessage diagnosticsMessage(const MinimapMapper& mapper,
                                      const MinimapTrajectoryPoint& point,
                                      const MinimapObservation& observation,
                                      int frame_index, bool valid) {
    DiagnosticsMessage diag;
    diag.timestamp = point.timestamp;
    diag.frame_quality = observation.quality.overall;
    diag.tracking_confidence = point.confidence;
    diag.inliers = mapper.lastOdom().inliers;
    diag.graph_nodes = mapper.poseGraph().numNodes();
    diag.graph_iterations = mapper.poseGraph().lastSummary().iterations;
    diag.graph_cost = mapper.poseGraph().lastSummary().final_cost;
    diag.tracking_state =
        !valid ? "LOST" : (mapper.trackingLost() ? "RECOVERING" : "OK");
    diag.segment_id = point.segment_id;
    diag.frame_id = (uint32_t)std::max(0, frame_index);
    diag.residual =
        mapper.lastOdom().valid ? (1.0 - mapper.lastOdom().confidence) : 1.0;
    return diag;
}

} // namespace

int main(int argc, char** argv) {
    Options options;
    bool show_help = false;
    std::string error;
    if (!parseOptions(commandLineArgs(argc, argv), options, show_help, error)) {
        std::cerr << "Argument error: " << error << "\n\n";
        printUsage(std::cerr);
        return 2;
    }
    if (show_help) {
        printUsage(std::cout);
        return 0;
    }

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    std::unique_ptr<Capture> capture;
    const bool live = options.source == CaptureSource::Window;
#ifdef _WIN32
    if (live) {
        if (options.window_title.empty()) {
            std::cout << "Focus the game window; capture starts in 3 seconds...\n";
            std::this_thread::sleep_for(std::chrono::seconds(3));
        }
        capture = std::make_unique<BitbltCapture>(options.window_title);
        std::cout << "Window capture: "
                  << (options.window_title.empty()
                          ? "foreground"
                          : toUtf8(options.window_title))
                  << "\n";
    } else
#endif
    {
        if (live) {
            std::cerr << "Window capture is only supported on Windows\n";
            return 1;
        }
        capture = std::make_unique<VideoFileCapture>(options.video);
        std::cout << "Video input: " << options.video << "\n";
    }
    if (!capture->init()) {
        std::cerr << "Could not initialize capture source\n";
        return 1;
    }

    const std::filesystem::path output_dir =
        std::filesystem::u8path(options.output_dir);
    std::error_code fs_error;
    std::filesystem::create_directories(output_dir, fs_error);
    if (fs_error) {
        std::cerr << "Cannot create output directory: " << fs_error.message()
                  << "\n";
        return 1;
    }
    const std::filesystem::path trajectory_path =
        output_dir / "trajectory.jsonl";
    std::ofstream trajectory_file(trajectory_path);
    if (!trajectory_file) {
        std::cerr << "Cannot open trajectory file: "
                  << trajectory_path.string() << "\n";
        return 1;
    }

    std::unique_ptr<ResultPublisher> publisher;
    if (options.publish_port > 0) {
        ResultPublisherConfig config;
        config.host = options.publish_host;
        config.port = options.publish_port;
        config.coordinate_frame = "local_minimap";
        publisher = std::make_unique<ResultPublisher>(config);
        std::string publish_error;
        if (!publisher->start(&publish_error)) {
            std::cerr << "Failed to start result publisher: " << publish_error
                      << "\n";
            return 1;
        }
        std::cout << "Result publisher listening on " << config.host << ":"
                  << publisher->boundPort() << " (JSON Lines over TCP)\n";
    }

    MinimapMapperConfig mapper_config;
    mapper_config.enable_loop_closure = options.enable_loop;
    mapper_config.enable_pose_graph = options.enable_pose_graph;
    MinimapMapper mapper(mapper_config);
    MinimapPipeline pipeline;

    long frame_count = 0;
    long valid_frames = 0;
    long lost_frames = 0;
    uint32_t published_segment = 0;
    MinimapObservation last_observation;
    MinimapTrajectoryPoint last_point;
    bool have_last = false;
    const auto start_time = std::chrono::steady_clock::now();
    auto next_frame = start_time;
    const auto frame_period =
        std::chrono::duration<double>(1.0 / options.live_fps);
    double first_media_timestamp = -1.0;

    while (!g_stop.load() &&
           (options.max_frames <= 0 || frame_count < options.max_frames)) {
        VideoFrame frame;
        if (!capture->readFrame(frame)) break;
        ++frame_count;

        MinimapObservation observation;
        pipeline.observe(frame, observation);
        MinimapTrajectoryPoint point;
        const bool valid = mapper.addFrame(observation, point);
        if (valid) ++valid_frames;
        else ++lost_frames;
        last_observation = observation;
        last_point = point;
        have_last = true;

        writeTrajectoryLine(trajectory_file, point, observation,
                            mapper.lastOdom());

        if (publisher) {
            if (point.segment_id != published_segment) {
                ResetMessage reset;
                reset.coordinate_frame = "local_minimap";
                reset.segment_id = point.segment_id;
                reset.reason = "tracking_segment_changed";
                reset.clear_trajectory = false;
                publisher->publishReset(reset);
                published_segment = point.segment_id;
            }
            if (valid) {
                publisher->publishPose(characterPose(point, frame.frame_index));
            }
            publisher->publishTrajectoryPoint(trajectoryMessage(point));
            if (frame_count == 1 || frame_count % 5 == 0) {
                publisher->publishDiagnostics(diagnosticsMessage(
                    mapper, point, observation, frame.frame_index, valid));
            }
        }

        if (frame_count % 30 == 0) {
            std::cout << "frame " << std::setw(5) << frame_count
                      << " | t=" << std::fixed << std::setprecision(2)
                      << frame.timestamp
                      << " | valid=" << (valid ? "yes" : "no ")
                      << " | conf=" << std::setprecision(2)
                      << point.confidence
                      << " | pos=(" << std::setprecision(1) << point.x << ", "
                      << point.z << ")"
                      << " | yaw=" << std::setprecision(3) << point.yaw
                      << " | keyframes=" << mapper.keyframes().size()
                      << " loops=" << mapper.loopClosureCount()
                      << " graph_opt=" << mapper.poseGraphOptimizations()
                      << "\n";
        }

        if (live) {
            next_frame += std::chrono::duration_cast<
                std::chrono::steady_clock::duration>(frame_period);
            const auto now = std::chrono::steady_clock::now();
            if (next_frame > now)
                std::this_thread::sleep_until(next_frame);
            else
                next_frame = now;
        } else if (options.replay_realtime) {
            if (first_media_timestamp < 0.0) {
                first_media_timestamp = frame.timestamp;
            }
            const double target_seconds =
                std::max(0.0, frame.timestamp - first_media_timestamp);
            const auto now = std::chrono::steady_clock::now();
            const auto target =
                start_time +
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(target_seconds));
            if (target > now) std::this_thread::sleep_until(target);
        }
    }

    trajectory_file.flush();
    trajectory_file.close();

    if (have_last && publisher && frame_count % 5 != 0) {
        publisher->publishDiagnostics(diagnosticsMessage(
            mapper, last_point, last_observation, last_point.frame_index,
            last_point.valid));
    }

    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      start_time)
            .count();
    MinimapMapData map_data;
    const bool have_map = mapper.buildMap(map_data);
    bool map_saved = false;
    if (have_map) {
        const std::filesystem::path texture_path =
            output_dir / "map_texture.png";
        const std::filesystem::path mask_path =
            output_dir / "map_texture_mask.png";
        const bool texture_ok =
            cv::imwrite(texture_path.string(), map_data.texture);
        const bool mask_ok = cv::imwrite(mask_path.string(), map_data.mask);
        map_saved = texture_ok && mask_ok;
        if (!map_saved) {
            std::cerr << "Failed to write map textures to "
                      << output_dir.string() << "\n";
        }
    }

    std::cout << "\nProcessed " << frame_count << " frames in "
              << std::fixed << std::setprecision(2) << elapsed << "s\n"
              << "Valid frames: " << valid_frames
              << ", lost frames: " << lost_frames
              << ", keyframes: " << mapper.keyframes().size()
              << ", loop closures: " << mapper.loopClosureCount()
              << ", pose graph optimizations: "
              << mapper.poseGraphOptimizations() << "\n";
    if (have_map) {
        const double coverage =
            map_data.width > 0 && map_data.height > 0
                ? (double)cv::countNonZero(map_data.mask) /
                      (double)(map_data.width * map_data.height)
                : 0.0;
        std::cout << "Map: " << map_data.width << "x" << map_data.height
                  << " px, stitched keyframes: "
                  << map_data.keyframes_stitched
                  << ", mask coverage: " << std::setprecision(3) << coverage
                  << (map_data.truncated ? " (truncated)" : "") << "\n";
    } else {
        std::cout << "No valid keyframes; map texture not generated\n";
    }
    std::cout << "Outputs: " << trajectory_path.string();
    if (map_saved) {
        std::cout << ", " << (output_dir / "map_texture.png").string() << ", "
                  << (output_dir / "map_texture_mask.png").string();
    }
    std::cout << "\n";

    if (publisher) {
        if (options.publish_linger_ms > 0) {
            const auto linger_start = std::chrono::steady_clock::now();
            const auto linger_duration =
                std::chrono::milliseconds(options.publish_linger_ms);
            while (!g_stop.load() &&
                   std::chrono::steady_clock::now() - linger_start <
                       linger_duration) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        const ResultPublisher::Stats stats = publisher->stats();
        publisher->stop();
        std::cout << "Publisher stats: queued=" << stats.queued
                  << " sent=" << stats.sent << " dropped=" << stats.dropped
                  << " clients_total=" << stats.clients_total << "\n";
    }

    capture->release();
    if (frame_count == 0) {
        std::cerr << "No frames were read from the capture source\n";
        return 1;
    }
    return map_saved || !have_map ? 0 : 1;
}
