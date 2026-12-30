#include "slam/capture.h"
#include "slam/minimap_pipeline.h"
#include "slam/map_store.h"
#include "slam/surf_loc.h"
#include "slam/minimap_odom.h"
#include "slam/ekf_slam.h"
#include "slam/graph_slam.h"
#include "slam/result_publisher.h"
#include "slam/vo_frontend.h"
#include <iostream>
#include <iomanip>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <shellapi.h>
#endif

using namespace slam;

namespace {

enum class CaptureSource { Video, Window };

struct Options {
    CaptureSource source = CaptureSource::Video;
    std::string video = "F:/Backup/录屏/原神 2022-01-03 11-14-53.mp4";
    std::wstring window_title;
    std::string map_path = "output.png";
    std::string cache_path = "bigmap_features.bin";
    int max_frames = 0;
    double live_fps = 30.0;
    bool use_vo = true;
    double vo_focal = 0.0;
    double vo_scale = 0.0;
    bool use_graph = true;
    int graph_every = 30;
    int graph_window = 0;  // 0 = unlimited (no marginalization)
    double minimap_delay = 0.0;  // simulated minimap observation latency
    std::string publish_host = "127.0.0.1";
    int publish_port = 0;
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
        << "  slam_main [options]\n"
        << "  slam_main [video] [map] [cache]\n\n"
        << "Capture:\n"
        << "  --video <path>       Read a video file (default)\n"
        << "  --window <title>     Capture a window by exact/partial title\n"
        << "  --foreground         Capture the foreground window\n\n"
        << "Options:\n"
        << "  --map <path>         Big-map PNG (default: output.png, required)\n"
        << "  --cache <path>       SURF feature cache path\n"
        << "  --frames <n>         Stop after n frames (0 = until EOF/Ctrl+C)\n"
        << "  --fps <n>            Live capture rate (default 30)\n"
        << "  --no-vo              Disable monocular visual odometry\n"
        << "  --vo-focal <px>      VO focal length (0 = auto from frame width)\n"
        << "  --vo-scale <s>       VO translation scale (0 = rotation only)\n"
        << "  --no-graph           Disable graph optimization\n"
        << "  --graph-every <n>    Optimize every n frames; 0 = build only\n"
        << "  --graph-window <n>   Keep at most n pose nodes in graph; 0 = unlimited\n"
        << "  --minimap-delay <s>  Simulated minimap latency in seconds (default: 0)\n"
        << "  --publish-host <h>   Result publisher bind host (default: 127.0.0.1)\n"
        << "  --publish-port <n>   JSONL TCP publisher port (0 = disabled)\n"
        << "  -h, --help           Show this help\n\n"
        << "For --foreground, switch to the game window after starting.\n";
}

bool parseOptions(const std::vector<std::wstring>& args, Options& options,
                  bool& show_help, std::string& error) {
    show_help = false;
    bool video_set = false;
    bool map_set = false;
    bool cache_set = false;
    std::vector<std::wstring> positional;

    for (size_t i = 1; i < args.size(); ++i) {
        const std::wstring& arg = args[i];
        if (arg == L"-h" || arg == L"--help") {
            show_help = true;
            return true;
        }
        if (arg == L"--window") {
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
        } else if (arg == L"--video") {
            if (i + 1 >= args.size()) {
                error = "--video requires a path";
                return false;
            }
            options.source = CaptureSource::Video;
            options.video = toUtf8(args[++i]);
            video_set = true;
        } else if (arg == L"--map") {
            if (i + 1 >= args.size()) {
                error = "--map requires a path";
                return false;
            }
            options.map_path = toUtf8(args[++i]);
            map_set = true;
        } else if (arg == L"--cache") {
            if (i + 1 >= args.size()) {
                error = "--cache requires a path";
                return false;
            }
            options.cache_path = toUtf8(args[++i]);
            cache_set = true;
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
        } else if (arg == L"--no-vo") {
            options.use_vo = false;
        } else if (arg == L"--vo-focal") {
            if (i + 1 >= args.size() ||
                !parseDouble(args[++i], options.vo_focal) ||
                options.vo_focal < 0.0) {
                error = "--vo-focal requires a non-negative number";
                return false;
            }
        } else if (arg == L"--vo-scale") {
            if (i + 1 >= args.size() ||
                !parseDouble(args[++i], options.vo_scale) ||
                options.vo_scale < 0.0) {
                error = "--vo-scale requires a non-negative number";
                return false;
            }
        } else if (arg == L"--no-graph") {
            options.use_graph = false;
        } else if (arg == L"--graph-every") {
            if (i + 1 >= args.size() ||
                !parseInt(args[++i], options.graph_every) ||
                options.graph_every < 0) {
                error = "--graph-every requires a non-negative integer";
                return false;
            }
        } else if (arg == L"--graph-window") {
            if (i + 1 >= args.size() ||
                !parseInt(args[++i], options.graph_window) ||
                options.graph_window < 0) {
                error = "--graph-window requires a non-negative integer";
                return false;
            }
        } else if (arg == L"--minimap-delay") {
            if (i + 1 >= args.size() ||
                !parseDouble(args[++i], options.minimap_delay) ||
                options.minimap_delay < 0.0) {
                error = "--minimap-delay requires a non-negative number";
                return false;
            }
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
        } else if (!arg.empty() && arg[0] == L'-') {
            error = "unknown option";
            return false;
        } else {
            positional.push_back(arg);
        }
    }

    size_t next = 0;
    if (options.source == CaptureSource::Video && !video_set &&
        next < positional.size()) {
        options.video = toUtf8(positional[next++]);
    }
    if (!map_set && next < positional.size())
        options.map_path = toUtf8(positional[next++]);
    if (!cache_set && next < positional.size())
        options.cache_path = toUtf8(positional[next++]);
    if (next < positional.size()) {
        error = "too many positional arguments";
        return false;
    }
    return true;
}

double poseYaw(const SE3& T) {
    const Matrix3 R = T.rotationMatrix();
    return std::atan2(R(0, 2), R(2, 2));
}

cv::Rect voCropRect(const cv::Size& size) {
    const int width = std::max(16, size.width * 3 / 5);
    const int height = std::max(16, size.height * 3 / 5);
    return cv::Rect((size.width - width) / 2, (size.height - height) / 2,
                    width, height);
}

struct PendingMinimapEvent {
    double apply_time = 0.0;
    double target_time = 0.0;
    bool is_odom = false;
    Eigen::Vector3d odom_delta = Eigen::Vector3d::Zero();
    MapObs abs_obs = MapObs::Zero();
    Matrix3 R = Matrix3::Identity();
};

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

    // ---------- MapStore: big map minus map scale for pixel->world ----------
    // World coords = map pixel coords (output.png pixels). SURF locator works
    // in downscaled map pixels; convert back to original map pixels.
    MapStore store;
    if (!store.load(options.map_path, 4.0)) {
        std::cerr << "Failed to load map: " << options.map_path << "\n"
                  << "Provide the stitched big-map PNG (output.png) with "
                     "--map <path>.\n";
        return 1;
    }
    if (!store.loadCache(options.cache_path)) {
        std::cout << "Building map features...\n";
        store.buildFeatures(1024, 128, 800.0);
        if (!store.saveCache(options.cache_path))
            std::cerr << "cache save failed\n";
    }
    std::cout << "Big map features: " << store.keypoints().size() << "\n";
    const double map_scale_inv = 1.0 / store.scale();  // working->original px

    // ---------- Surf locator ----------
    SurfLocator locator;
    if (!locator.setMapFeatures(store.keypoints(), store.descriptors())) {
        std::cerr << "Failed to init locator\n";
        return 1;
    }

    // ---------- Capture ----------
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
        capture = std::make_unique<VideoFileCapture>(options.video);
        std::cout << "Video input: " << options.video << "\n";
    }
    if (!capture->init()) {
        std::cerr << "Could not initialize capture source\n";
        return 1;
    }

    MinimapPipeline mm;
    MinimapOdom odom;
    bool have_prev = false;
    cv::Point2d last_pos(-1, -1);  // big map original px

    // ---------- EKF ----------
    EKFSLAM ekf;
    // 2.557 is measured in original output.png pixels. SURF/keypoints live in
    // the 4x-downscaled working map, so convert through store.scale().
    const double map_px_per_m = 2.557;
    const double work_px_per_m = map_px_per_m * store.scale();
    // Start at the origin with large position uncertainty; the first SURF
    // observation dominates. T_mc stays unknown and is jointly estimated.
    Matrix12 P0 = Matrix12::Zero();
    for (int i = 0; i < 3; ++i) P0(i, i) = 1e6;
    for (int i = 3; i < 6; ++i) P0(i, i) = 1.0;
    for (int i = 6; i < 12; ++i) P0(i, i) = 1e-6;
    ekf.init(SE3(), SE3(), P0, 0.0);
    ekf.setHistoryLimits(
        600, std::max(30.0, options.minimap_delay * 3.0 + 5.0), 0.5);

    // VO translation from an essential matrix has no metric scale. Unless the
    // user supplies one, only its rotation is treated as a measurement.
    const bool vo_has_scale = options.use_vo && options.vo_scale > 0.0;
    Matrix12 Q = Matrix12::Zero();
    for (int i = 0; i < 3; ++i) Q(i, i) = vo_has_scale ? 0.02 : 0.05;
    for (int i = 3; i < 6; ++i) Q(i, i) = 0.01;
    for (int i = 6; i < 12; ++i) Q(i, i) = 1e-6;

    Matrix3 R_abs = Matrix3::Zero();
    const double map_pos_sigma = 2.0 / map_px_per_m;   // ~2 original px
    R_abs(0, 0) = map_pos_sigma * map_pos_sigma;
    R_abs(1, 1) = map_pos_sigma * map_pos_sigma;
    R_abs(2, 2) = 0.1;
    Matrix3 R_odom = Matrix3::Zero();
    R_odom(0, 0) = 0.1; R_odom(1, 1) = 0.1; R_odom(2, 2) = 0.05;

    // ---------- Visual odometry ----------
    std::unique_ptr<VOFrontend> vo;
    cv::Size vo_input_size;

    // ---------- Graph ----------
    GraphSLAM graph;
    int ext_id = -1;
    int prev_pose_id = -1;
    int graph_poses = 0;
    int n_map_factors = 0;
    int n_graph_opt = 0;
    Matrix6 graph_vo_info = Matrix6::Zero();
    for (int i = 0; i < 3; ++i)
        graph_vo_info(i, i) = vo_has_scale ? 100.0 : 1e-6;
    for (int i = 3; i < 6; ++i) graph_vo_info(i, i) = 1000.0;
    Matrix6 graph_weak_vo_info = Matrix6::Identity() * 1e-6;
    Matrix6 graph_anchor_info = Matrix6::Identity() * 1e-4;
    Matrix6 graph_ext_prior_info = Matrix6::Zero();
    // se3 tangent order: translation, rotation. Pin the unobservable Y
    // translation of T_mc; leave its X/Z and rotation loosely constrained.
    graph_ext_prior_info.diagonal() << 1.0, 1e4, 1.0, 100.0, 100.0, 100.0;
    const Matrix3 graph_map_info = R_abs.inverse();
    const Matrix3 graph_odom_info = R_odom.inverse();
    std::deque<PendingMinimapEvent> pending_observations;
    const auto flushPending = [&](double now_time, bool flush_all) {
        while (!pending_observations.empty() &&
               (flush_all ||
                pending_observations.front().apply_time <= now_time + 1e-9)) {
            const PendingMinimapEvent event = pending_observations.front();
            pending_observations.pop_front();
            if (event.is_odom) {
                ekf.updateMinimapOdomDelayed(event.odom_delta, event.R,
                                             event.target_time);
            } else {
                ekf.updateDelayed(event.abs_obs, event.R, event.target_time);
            }
        }
    };

    // ---------- Optional result publisher ----------
    std::unique_ptr<ResultPublisher> publisher;
    if (options.publish_port > 0) {
        ResultPublisherConfig publish_config;
        publish_config.host = options.publish_host;
        publish_config.port = options.publish_port;
        publish_config.coordinate_frame = "local_minimap";
        publisher = std::make_unique<ResultPublisher>(publish_config);
        std::string publish_error;
        if (!publisher->start(&publish_error)) {
            std::cerr << "Failed to start result publisher: "
                      << publish_error << "\n";
            return 1;
        }
        std::cout << "Result publisher listening on " << publish_config.host
                  << ":" << publisher->boundPort() << "\n";
    }

    // ---------- Main loop ----------
    cv::Mat minimap;
    cv::Rect mrect;
    int idx = 0, n_locate = 0, n_odom = 0, n_vo = 0;
    int last_inliers = 0;
    auto t0 = std::chrono::steady_clock::now();
    double last_frame_time = 0.0;
    double map_scale = 1.0;   // map working px per minimap px
    bool have_map_scale = false;
    auto next_frame = std::chrono::steady_clock::now();
    const auto frame_period =
        std::chrono::duration<double>(1.0 / options.live_fps);

    while (options.max_frames <= 0 || idx < options.max_frames) {
        VideoFrame video_frame;
        if (!capture->readFrame(video_frame)) break;
        ++idx;
        const cv::Mat& frame = video_frame.image;
        double frame_time = video_frame.timestamp;
        if (!std::isfinite(frame_time) ||
            frame_time <= ekf.historyEndTime()) {
            frame_time = ekf.historyEndTime() + 1e-3;
        }
        last_frame_time = frame_time;

        // --- VO on a central crop: excludes the minimap and most HUD ---
        SE3 vo_delta;
        bool vo_valid = false;
        if (options.use_vo && !frame.empty()) {
            const cv::Rect roi = voCropRect(frame.size());
            if (roi.width > 8 && roi.height > 8) {
                if (!vo || roi.size() != vo_input_size) {
                    const double focal = options.vo_focal > 0.0
                                             ? options.vo_focal
                                             : std::max(1.0, roi.width * 0.85);
                    Matrix3 K = Matrix3::Zero();
                    K(0, 0) = focal;
                    K(1, 1) = focal;
                    K(0, 2) = roi.width * 0.5;
                    K(1, 2) = roi.height * 0.5;
                    K(2, 2) = 1.0;
                    vo = std::make_unique<VOFrontend>(K);
                    vo_input_size = roi.size();
                }
                vo_delta = vo->processFrame(frame(roi));
                last_inliers = vo->inlierCount();
                vo_valid = last_inliers >= 8;
            }
        }
        if (vo_valid) {
            ++n_vo;
            if (!vo_has_scale)
                vo_delta = SE3(vo_delta.so3(), Vector3::Zero());
        } else {
            vo_delta = SE3();
        }

        // Always predict, even without VO, so the odometry reference advances.
        ekf.predict(vo_delta, Q, frame_time);

        // --- Minimap localization / odometry ---
        bool surf_ok = false;
        bool odom_valid = false;
        MapObs abs_obs = MapObs::Zero();
        Eigen::Vector3d odom_delta = Eigen::Vector3d::Zero();
        cv::Point2d map_pt(-1, -1);
        int inl = 0;
        double score = 0.0;
        MinimapOdomResult odom_res;

        if (mm.extract(frame, minimap, mrect)) {
            if (!have_prev) {
                odom.setReference(minimap);
                have_prev = true;
            } else {
                odom_res = odom.odometry(minimap);
                odom_valid = odom_res.valid;
            }

            // SURF is relatively expensive; run it at ~1/10 of the frames.
            if (idx % 10 == 1) {
                double measured_scale = 0.0;
                if (locator.locate(minimap, map_pt, measured_scale,
                                   inl, score) &&
                    std::isfinite(measured_scale) && measured_scale > 0.0) {
                    map_scale = measured_scale;
                    have_map_scale = true;
                    surf_ok = true;
                    last_pos = map_pt;
                    ++n_locate;
                    abs_obs << map_pt.x / work_px_per_m,
                               map_pt.y / work_px_per_m,
                               poseYaw(ekf.getCharacterPose());
                }
            }

            if (odom_valid) {
                ++n_odom;
                Matrix3 R_used = R_odom;
                if (have_map_scale) {
                    // Feature displacement is opposite to character motion.
                    odom_delta << -odom_res.dx_px * map_scale / work_px_per_m,
                                  -odom_res.dz_px * map_scale / work_px_per_m,
                                  odom_res.dyaw;
                } else {
                    // Translation is unusable before the SURF scale is known;
                    // yaw remains valid.
                    odom_delta << 0.0, 0.0, odom_res.dyaw;
                    R_used(0, 0) = 1e6;
                    R_used(1, 1) = 1e6;
                }
                PendingMinimapEvent event;
                event.is_odom = true;
                event.target_time = frame_time;
                event.apply_time = frame_time + options.minimap_delay;
                event.odom_delta = odom_delta;
                event.R = R_used;
                pending_observations.push_back(event);
            }

            // Absolute update last: it retargets the odometry reference.
            if (surf_ok) {
                PendingMinimapEvent event;
                event.is_odom = false;
                event.target_time = frame_time;
                event.apply_time = frame_time + options.minimap_delay;
                event.abs_obs = abs_obs;
                event.R = R_abs;
                pending_observations.push_back(event);
            }
        }
        flushPending(frame_time, false);

        // --- Graph: one camera node per frame, one shared extrinsic node ---
        if (options.use_graph) {
            if (ext_id < 0) {
                ext_id = graph.addNode(ekf.getExtrinsic());
                graph.addPriorFactor(ext_id, ekf.getExtrinsic(),
                                     graph_ext_prior_info);
            }

            int pose_id = graph.addNode(ekf.getCameraPose());
            ++graph_poses;
            if (prev_pose_id < 0) {
                graph.addPriorFactor(pose_id, ekf.getCameraPose(),
                                     graph_anchor_info);
            } else {
                const bool valid_vo = options.use_vo && vo_valid;
                graph.addVOFactor(prev_pose_id, pose_id,
                                  valid_vo ? vo_delta : SE3(),
                                  valid_vo ? graph_vo_info
                                           : graph_weak_vo_info);
            }

            if (surf_ok) {
                graph.addMapFactor(pose_id, ext_id, abs_obs, graph_map_info);
                ++n_map_factors;
            }

            if (odom_valid) {
                Matrix3 info = graph_odom_info;
                MapObs delta = odom_delta;
                if (!have_map_scale) {
                    info(0, 0) = 1e-6;
                    info(1, 1) = 1e-6;
                    delta(0) = delta(1) = 0.0;
                }
                graph.addMinimapOdomFactor(prev_pose_id, ext_id, pose_id,
                                           delta, info);
            }

            if (options.graph_every > 0 && n_map_factors > 0 &&
                idx % options.graph_every == 0) {
                flushPending(frame_time, true);
                graph.optimize(20);
                ekf.setState(graph.getNode(pose_id), graph.getNode(ext_id),
                             ekf.getCovariance());
                ++n_graph_opt;
            }

            // Optional sliding window: marginalize the oldest pose via Schur
            // complement after optimization. The extrinsic node is index 0.
            if (options.graph_window > 0) {
                while (graph_poses > options.graph_window) {
                    const int oldest_pose = 1;
                    graph.marginalize(oldest_pose);
                    --graph_poses;
                    if (ext_id > oldest_pose) --ext_id;
                    if (prev_pose_id > oldest_pose) --prev_pose_id;
                    if (pose_id > oldest_pose) --pose_id;
                }
            }
            prev_pose_id = pose_id;
        }

        if (publisher) {
            const double now_sec = std::chrono::duration<double>(
                                       std::chrono::steady_clock::now() - t0)
                                       .count();
            const SE3 char_pose = ekf.getCharacterPose();
            const Eigen::Vector3d char_t = char_pose.translation();
            const double char_yaw = poseYaw(char_pose);
            publisher->publishPose(poseFromSE3(
                char_pose, now_sec, (uint32_t)idx,
                (uint8_t)PoseType::Character));

            TrajectoryPointMessage point;
            point.timestamp = now_sec;
            point.x = char_t(0);
            point.y = char_t(1);
            point.z = char_t(2);
            point.yaw = char_yaw;
            point.confidence =
                std::clamp(last_inliers / 100.0, 0.0, 1.0);
            point.segment_id = 0;
            point.valid = true;
            publisher->publishTrajectoryPoint(point);

            if (idx % 5 == 0) {
                DiagnosticsMessage diag;
                diag.timestamp = now_sec;
                diag.frame_quality =
                    std::clamp(last_inliers / 200.0, 0.0, 1.0);
                diag.tracking_confidence = point.confidence;
                const Matrix12& cov = ekf.getCovariance();
                for (int i = 0; i < 12; ++i) {
                    diag.covariance_diag[i] = cov(i, i);
                }
                diag.inliers = last_inliers;
                diag.graph_nodes = graph.numNodes();
                diag.graph_iterations =
                    graph.lastSolveSummary().iterations;
                diag.graph_cost = graph.lastSolveSummary().final_cost;
                diag.tracking_state =
                    last_inliers > 0 ? "TRACKING" : "IDLE";
                diag.frame_id = (uint32_t)idx;
                publisher->publishDiagnostics(diag);
            }
        }

        if (idx % 60 == 0) {
            const SE3 cam = ekf.getCameraPose();
            const Eigen::Vector3d t = cam.translation();
            const double char_yaw = poseYaw(ekf.getCharacterPose());
            std::cout << "frame " << std::setw(4) << idx
                      << " | SURF " << n_locate << " odom " << n_odom
                      << " VO " << n_vo << "(" << last_inliers << ")"
                      << " graph " << graph.numNodes() << "/" << n_graph_opt
                      << " | pos(px) x=" << std::setprecision(2)
                      << (last_pos.x > 0 ? last_pos.x * map_scale_inv : 0)
                      << " z=" << (last_pos.y > 0
                                       ? last_pos.y * map_scale_inv
                                       : 0)
                      << " | EKF t=(" << t(0) << ", " << t(2) << ")"
                      << " yaw=" << char_yaw
                      << " inl=" << inl
                      << " scale=" << (have_map_scale ? map_scale : 0.0)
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
        }
    }
    flushPending(last_frame_time, true);
    double sec = std::chrono::duration<double>(
                     std::chrono::steady_clock::now() - t0).count();
    std::cout << "\nProcessed " << idx << " frames in " << sec << "s\n";
    std::cout << "SURF localizations: " << n_locate
              << ", minimap odometry: " << n_odom
              << ", VO frames: " << n_vo
              << ", graph optimizations: " << n_graph_opt << "\n";
    const EKFDelayedStats& delayed_stats = ekf.delayedStats();
    std::cout << "Delayed EKF: applied=" << delayed_stats.applied
              << " (replayed steps=" << delayed_stats.replayed_steps << ")"
              << ", rejected_out_of_range="
              << delayed_stats.rejected_out_of_range
              << ", rejected_future=" << delayed_stats.rejected_future
              << ", rejected_no_history="
              << delayed_stats.rejected_no_history
              << ", pruned=" << delayed_stats.pruned_entries
              << ", pending=" << pending_observations.size() << "\n";

    if (publisher) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        const ResultPublisher::Stats stats = publisher->stats();
        publisher->stop();
        std::cout << "Publisher stats: queued=" << stats.queued
                  << " sent=" << stats.sent << " dropped=" << stats.dropped
                  << " clients_total=" << stats.clients_total << "\n";
    }

    capture->release();
    return 0;
}
