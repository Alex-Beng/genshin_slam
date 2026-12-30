#include "slam/result_publisher.h"
#include "slam/sim/camera_renderer.h"
#include "slam/sim/minimap_renderer.h"
#include "slam/sim/sim_ground_truth.h"
#include "slam/sim/sim_json.h"
#include "slam/sim/sim_noise.h"
#include "slam/sim/sim_scenario.h"
#include "slam/sim/sim_trajectory.h"
#include "slam/sim/sim_world.h"
#include "slam/sim/ui_renderer.h"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace slam;
using namespace slam::sim;

namespace {

struct Options {
    std::string scenario = "straight";
    std::string scenario_file;
    std::string output_dir;
    int frames = 0;
    double fps = 0.0;
    double duration = -1.0;
    int width = 0;
    int height = 0;
    unsigned seed = 0;
    bool seed_set = false;
    bool minimap_mode_set = false;
    MinimapViewMode minimap_mode = MinimapViewMode::Locked;
    bool noise_set = false;
    NoiseLevel noise_level = NoiseLevel::None;
    unsigned noise_seed = 0;
    bool noise_seed_set = false;
    bool ui_set = false;
    bool ui_enabled = true;
    bool save_frames_set = false;
    bool save_frames = false;
    bool write_videos_set = false;
    bool write_videos = true;
    bool render_semantic = false;
    bool realtime = false;
    std::string video_codec = "mjpg";
    std::string publish_frame = "sim_world";
    std::string publish_host = "127.0.0.1";
    int publish_port = 0;
    int publish_linger_ms = 300;
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    double camera_height = -1.0;
    double camera_back = -1.0;
    double camera_pitch_deg = -1.0;
    double minimap_px_per_m = -1.0;
    bool list_scenarios = false;
};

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

bool parseUnsigned(const std::string& text, unsigned& value) {
    try {
        size_t used = 0;
        const unsigned long parsed = std::stoul(text, &used);
        if (used != text.size()) return false;
        value = (unsigned)parsed;
        return true;
    } catch (...) {
        return false;
    }
}

void printUsage(std::ostream& out) {
    out << "Usage:\n"
        << "  simulator_main [--scenario <name>] [options]\n"
        << "  simulator_main --scenario-file <scenario.json> [options]\n\n"
        << "Scenarios:\n"
        << "  straight, circle, loop, figure8, teleport, follow_view,\n"
        << "  repeat_texture, low_texture, ui_occlusion, delayed_observation\n\n"
        << "Options:\n"
        << "  --output-dir <dir>       Output root (default: sim_output)\n"
        << "  --frames <n>             Override generated frame count\n"
        << "  --fps <n>                Frame rate (default: scenario)\n"
        << "  --duration <s>           Override trajectory duration\n"
        << "  --width <n> --height <n> Render resolution (default: 1280x720)\n"
        << "  --seed <n>               World/trajectory/noise seed\n"
        << "  --minimap-mode <mode>    locked | follow\n"
        << "  --noise <level>          none | light | medium | strong\n"
        << "  --noise-seed <n>         Noise RNG seed\n"
        << "  --save-frames            Write frames/*.png and depth images\n"
        << "  --no-videos              Skip AVI output\n"
        << "  --video-codec <codec>    mjpg | ffv1 (default: mjpg)\n"
        << "  --no-ui                  Disable composite UI overlays\n"
        << "  --semantic              Save camera semantic masks with --save-frames\n"
        << "  --realtime               Sleep to video time when publishing\n"
        << "  --publish-host <host>    TCP publisher host (default 127.0.0.1)\n"
        << "  --publish-port <port>    Publish ground truth over JSONL TCP\n"
        << "  --publish-frame <frame>  sim_world | local_minimap\n"
        << "  --publish-linger-ms <ms> Keep publisher alive after processing (default 300)\n"
        << "  --minimap-px-per-m <n>   Minimap scale at 1080p (default 4.0)\n"
        << "  --camera-height <m>      Camera mount height (default 1.6)\n"
        << "  --camera-back <m>        Camera mount back offset (default 0.35)\n"
        << "  --camera-pitch-deg <d>   Downward camera pitch (default 12)\n"
        << "  --fx/--fy/--cx/--cy <v>  Override camera intrinsics\n"
        << "  --list-scenarios         Print built-in scenario names\n"
        << "  -h, --help               Show this help\n";
}

bool parseOptions(int argc, char** argv, Options& options, bool& show_help,
                  std::string& error) {
    show_help = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto need = [&](const char* name, std::string& value) {
            if (i + 1 >= argc) {
                error = std::string(name) + " requires a value";
                return false;
            }
            value = argv[++i];
            return true;
        };
        if (arg == "-h" || arg == "--help") {
            show_help = true;
            return true;
        }
        if (arg == "--list-scenarios") {
            options.list_scenarios = true;
            continue;
        }
        if (arg == "--save-frames") {
            options.save_frames_set = true;
            options.save_frames = true;
            continue;
        }
        if (arg == "--no-videos") {
            options.write_videos_set = true;
            options.write_videos = false;
            continue;
        }
        if (arg == "--no-ui") {
            options.ui_set = true;
            options.ui_enabled = false;
            continue;
        }
        if (arg == "--semantic") {
            options.render_semantic = true;
            continue;
        }
        if (arg == "--realtime") {
            options.realtime = true;
            continue;
        }

        std::string value;
        if (arg == "--scenario") {
            if (!need("--scenario", value)) return false;
            options.scenario = value;
        } else if (arg == "--scenario-file") {
            if (!need("--scenario-file", value)) return false;
            options.scenario_file = value;
        } else if (arg == "--output-dir") {
            if (!need("--output-dir", value)) return false;
            options.output_dir = value;
        } else if (arg == "--frames") {
            if (!need("--frames", value) ||
                !parseInt(value, options.frames) || options.frames <= 0) {
                error = "--frames requires a positive integer";
                return false;
            }
        } else if (arg == "--fps") {
            if (!need("--fps", value) ||
                !parseDouble(value, options.fps) || options.fps <= 0.0) {
                error = "--fps requires a positive number";
                return false;
            }
        } else if (arg == "--duration") {
            if (!need("--duration", value) ||
                !parseDouble(value, options.duration) ||
                options.duration <= 0.0) {
                error = "--duration requires a positive number";
                return false;
            }
        } else if (arg == "--width") {
            if (!need("--width", value) ||
                !parseInt(value, options.width) || options.width < 320) {
                error = "--width requires an integer >= 320";
                return false;
            }
        } else if (arg == "--height") {
            if (!need("--height", value) ||
                !parseInt(value, options.height) || options.height < 240) {
                error = "--height requires an integer >= 240";
                return false;
            }
        } else if (arg == "--seed") {
            if (!need("--seed", value) ||
                !parseUnsigned(value, options.seed)) {
                error = "--seed requires a non-negative integer";
                return false;
            }
            options.seed_set = true;
        } else if (arg == "--minimap-mode") {
            if (!need("--minimap-mode", value)) return false;
            if (!tryParseMinimapMode(value, options.minimap_mode)) {
                error = "--minimap-mode expects locked or follow";
                return false;
            }
            options.minimap_mode_set = true;
        } else if (arg == "--noise") {
            if (!need("--noise", value)) return false;
            if (!tryParseNoiseLevel(value, options.noise_level)) {
                error = "--noise expects none, light, medium, or strong";
                return false;
            }
            options.noise_set = true;
        } else if (arg == "--noise-seed") {
            if (!need("--noise-seed", value) ||
                !parseUnsigned(value, options.noise_seed)) {
                error = "--noise-seed requires a non-negative integer";
                return false;
            }
            options.noise_seed_set = true;
        } else if (arg == "--publish-host") {
            if (!need("--publish-host", value)) return false;
            options.publish_host = value;
        } else if (arg == "--publish-port") {
            if (!need("--publish-port", value) ||
                !parseInt(value, options.publish_port) ||
                options.publish_port < 0 || options.publish_port > 65535) {
                error = "--publish-port requires an integer in 0..65535";
                return false;
            }
        } else if (arg == "--publish-linger-ms") {
            if (!need("--publish-linger-ms", value) ||
                !parseInt(value, options.publish_linger_ms) ||
                options.publish_linger_ms < 0 ||
                options.publish_linger_ms > 600000) {
                error =
                    "--publish-linger-ms requires an integer in 0..600000";
                return false;
            }
        } else if (arg == "--video-codec") {
            if (!need("--video-codec", value)) return false;
            if (value == "mjpg" || value == "mjpeg") {
                options.video_codec = "mjpg";
            } else if (value == "ffv1") {
                options.video_codec = "ffv1";
            } else {
                error = "--video-codec expects mjpg or ffv1";
                return false;
            }
        } else if (arg == "--publish-frame") {
            if (!need("--publish-frame", value)) return false;
            if (value == "sim_world" || value == "world") {
                options.publish_frame = "sim_world";
            } else if (value == "local_minimap" || value == "minimap") {
                options.publish_frame = "local_minimap";
            } else {
                error = "--publish-frame expects sim_world or local_minimap";
                return false;
            }
        } else if (arg == "--fx") {
            if (!need("--fx", value) || !parseDouble(value, options.fx) ||
                options.fx <= 0.0) {
                error = "--fx requires a positive number";
                return false;
            }
        } else if (arg == "--fy") {
            if (!need("--fy", value) || !parseDouble(value, options.fy) ||
                options.fy <= 0.0) {
                error = "--fy requires a positive number";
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
        } else if (arg == "--camera-height") {
            if (!need("--camera-height", value) ||
                !parseDouble(value, options.camera_height) ||
                options.camera_height <= 0.0) {
                error = "--camera-height requires a positive number";
                return false;
            }
        } else if (arg == "--camera-back") {
            if (!need("--camera-back", value) ||
                !parseDouble(value, options.camera_back) ||
                options.camera_back < 0.0) {
                error = "--camera-back requires a non-negative number";
                return false;
            }
        } else if (arg == "--camera-pitch-deg") {
            if (!need("--camera-pitch-deg", value) ||
                !parseDouble(value, options.camera_pitch_deg)) {
                error = "--camera-pitch-deg requires a number";
                return false;
            }
        } else if (arg == "--minimap-px-per-m") {
            if (!need("--minimap-px-per-m", value) ||
                !parseDouble(value, options.minimap_px_per_m) ||
                options.minimap_px_per_m <= 0.0) {
                error = "--minimap-px-per-m requires a positive number";
                return false;
            }
        } else {
            error = "unknown option: " + arg;
            return false;
        }
    }
    return true;
}

void writeDepthImage(const std::filesystem::path& frames_dir, int frame_index,
                     const cv::Mat& depth_m) {
    if (depth_m.empty()) return;
    char name[64];
    if (cv::haveImageWriter(".exr")) {
        std::snprintf(name, sizeof(name), "depth_%06d.exr", frame_index);
        cv::imwrite((frames_dir / name).string(), depth_m);
        return;
    }
    cv::Mat depth_mm;
    depth_m.convertTo(depth_mm, CV_16U, 1000.0);
    std::snprintf(name, sizeof(name), "depth_%06d.png", frame_index);
    cv::imwrite((frames_dir / name).string(), depth_mm);
}

std::string formatSeconds(double value) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(2) << value;
    return out.str();
}

} // namespace

int main(int argc, char** argv) {
    Options options;
    bool show_help = false;
    std::string error;
    if (!parseOptions(argc, argv, options, show_help, error)) {
        std::cerr << "Argument error: " << error << "\n\n";
        printUsage(std::cerr);
        return 2;
    }
    if (show_help) {
        printUsage(std::cout);
        return 0;
    }
    if (options.list_scenarios) {
        for (const std::string& name : builtinScenarioNames()) {
            std::cout << name << "\n";
        }
        return 0;
    }

    SimScenario scenario;
    if (!options.scenario_file.empty()) {
        if (!loadScenarioFile(options.scenario_file, scenario, &error)) {
            std::cerr << "Scenario error: " << error << "\n";
            return 2;
        }
    } else {
        const auto names = builtinScenarioNames();
        if (std::find(names.begin(), names.end(), options.scenario) ==
            names.end()) {
            std::cerr << "Unknown scenario: " << options.scenario << "\n\n";
            printUsage(std::cerr);
            return 2;
        }
        scenario = defaultScenario(options.scenario);
    }

    if (!options.output_dir.empty()) scenario.output_dir = options.output_dir;
    if (options.frames > 0) scenario.trajectory.frame_count = options.frames;
    if (options.fps > 0.0) scenario.trajectory.fps = options.fps;
    if (options.duration > 0.0) {
        scenario.trajectory.duration = options.duration;
        if (options.frames == 0) scenario.trajectory.frame_count = 0;
    }
    if (options.width > 0 || options.height > 0) {
        const double old_w = scenario.width;
        const double old_h = scenario.height;
        if (options.width > 0) scenario.width = options.width;
        if (options.height > 0) scenario.height = options.height;
        const double sx = scenario.width / std::max(1.0, old_w);
        const double sy = scenario.height / std::max(1.0, old_h);
        scenario.camera.fx *= sx;
        scenario.camera.fy *= sy;
        scenario.camera.cx *= sx;
        scenario.camera.cy *= sy;
    }
    if (options.fx > 0.0) scenario.camera.fx = options.fx;
    if (options.fy > 0.0) scenario.camera.fy = options.fy;
    if (options.cx > 0.0) scenario.camera.cx = options.cx;
    if (options.cy > 0.0) scenario.camera.cy = options.cy;
    if (options.camera_height > 0.0) {
        scenario.mount.height_m = options.camera_height;
    }
    if (options.camera_back >= 0.0) scenario.mount.back_m = options.camera_back;
    if (options.camera_pitch_deg >= 0.0) {
        scenario.mount.pitch_down_rad =
            options.camera_pitch_deg * 3.14159265358979323846 / 180.0;
    }
    if (options.minimap_px_per_m > 0.0) {
        scenario.minimap.px_per_m_at_1080p = options.minimap_px_per_m;
    }
    if (options.minimap_mode_set) scenario.minimap_mode = options.minimap_mode;
    if (options.seed_set) {
        scenario.world.seed = options.seed;
        scenario.trajectory.seed = options.seed;
        if (!options.noise_seed_set) scenario.noise.seed = options.seed;
    }
    if (options.noise_set) {
        scenario.noise = makeNoisePreset(options.noise_level,
                                         scenario.noise.seed);
    }
    if (options.noise_seed_set) {
        scenario.noise.seed = options.noise_seed;
    }
    if (options.ui_set) scenario.ui_enabled = options.ui_enabled;
    if (options.save_frames_set) scenario.save_frames = options.save_frames;
    if (options.write_videos_set) {
        scenario.write_videos = options.write_videos;
    }
    scenario.camera.render_semantic =
        scenario.camera.render_semantic || options.render_semantic;
    if (!validateScenario(scenario, &error)) {
        std::cerr << "Scenario error: " << error << "\n";
        return 2;
    }
    applyScenarioGeometry(scenario);
    buildScenarioEvents(scenario);

    const std::filesystem::path output_dir =
        std::filesystem::u8path(scenario.output_dir);
    const std::filesystem::path map_dir = output_dir / "map";
    const std::filesystem::path video_dir = output_dir / "video";
    const std::filesystem::path frames_dir = output_dir / "frames";
    const std::filesystem::path truth_dir = output_dir / "truth";
    std::error_code ec;
    std::filesystem::create_directories(map_dir, ec);
    if (scenario.write_videos) std::filesystem::create_directories(video_dir, ec);
    if (scenario.save_frames) std::filesystem::create_directories(frames_dir, ec);
    std::filesystem::create_directories(truth_dir, ec);
    if (ec) {
        std::cerr << "Cannot create output directories: " << ec.message()
                  << "\n";
        return 1;
    }

    SimWorld world(scenario.world);
    if (!world.saveMaps(map_dir.string(), &error)) {
        std::cerr << "Map output error: " << error << "\n";
        return 1;
    }

    const SE3 T_mc = makeCameraExtrinsic(scenario.mount);
    const std::vector<SimPose> poses =
        generateTrajectory(scenario.trajectory, T_mc);
    if (poses.empty()) {
        std::cerr << "Trajectory generation produced no frames\n";
        return 1;
    }
    const int frame_count = (int)poses.size();
    const double fps = scenario.trajectory.fps;
    const double actual_duration =
        frame_count > 1 ? poses.back().timestamp - poses.front().timestamp
                        : 0.0;
    scenario.trajectory.duration = actual_duration;

    SimTruthContext truth_context;
    truth_context.scenario_name = scenario.name;
    truth_context.trajectory = scenario.trajectory;
    truth_context.world = scenario.world;
    truth_context.camera = scenario.camera;
    truth_context.minimap = scenario.minimap;
    truth_context.noise = scenario.noise;
    truth_context.minimap_mode = scenario.minimap_mode;
    truth_context.minimap_delay = scenario.minimap_delay;
    truth_context.frame_count = frame_count;
    truth_context.fps = fps;
    truth_context.ui_enabled = scenario.ui_enabled;
    truth_context.save_frames = scenario.save_frames;
    truth_context.write_videos = scenario.write_videos;
    truth_context.coordinate_frame = "sim_world";

    SimGroundTruthWriter truth;
    if (!truth.open(output_dir.string(), truth_context, &error)) {
        std::cerr << "Truth output error: " << error << "\n";
        return 1;
    }
    if (!truth.writeStatic(world, scenario.events, &error)) {
        std::cerr << "Truth static output error: " << error << "\n";
        return 1;
    }

    cv::VideoWriter scene_writer;
    cv::VideoWriter minimap_writer;
    cv::VideoWriter composite_writer;
    if (scenario.write_videos) {
        const int fourcc =
            options.video_codec == "ffv1"
                ? cv::VideoWriter::fourcc('F', 'F', 'V', '1')
                : cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
        const cv::Size size(scenario.width, scenario.height);
        if (!scene_writer.open((video_dir / "scene.avi").string(), fourcc, fps,
                               size, true) ||
            !minimap_writer.open((video_dir / "minimap.avi").string(), fourcc,
                                 fps, size, true) ||
            !composite_writer.open((video_dir / "composite.avi").string(),
                                   fourcc, fps, size, true)) {
            std::cerr << "Cannot open output video files\n";
            return 1;
        }
        scene_writer.set(cv::VIDEOWRITER_PROP_QUALITY, 100);
        minimap_writer.set(cv::VIDEOWRITER_PROP_QUALITY, 100);
        composite_writer.set(cv::VIDEOWRITER_PROP_QUALITY, 100);
    }

    std::unique_ptr<ResultPublisher> publisher;
    if (options.publish_port > 0) {
        ResultPublisherConfig config;
        config.host = options.publish_host;
        config.port = options.publish_port;
        config.coordinate_frame = options.publish_frame;
        publisher = std::make_unique<ResultPublisher>(config);
        std::string publish_error;
        if (!publisher->start(&publish_error)) {
            std::cerr << "Failed to start truth publisher: " << publish_error
                      << "\n";
            return 1;
        }
        std::cout << "Truth publisher listening on " << config.host << ":"
                  << publisher->boundPort()
                  << " (frame=" << config.coordinate_frame << ")\n";
    }

    Camera3DRenderer camera_renderer(scenario.camera);
    MinimapRenderer minimap_renderer(scenario.minimap);
    SimNoiseModel noise(scenario.noise);
    UIRenderer ui(scenario.events);

    cv::Mat previous_scene;
    cv::Mat previous_minimap;
    cv::Mat previous_composite;
    int valid_frames = 0;
    int dropped_frames = 0;
    int blackout_frames = 0;
    int last_published_segment = -1;
    const Eigen::Vector3d publish_anchor =
        poses.front().T_mw.translation();
    const double publish_anchor_yaw = poses.front().yaw();
    const double publish_ppm = minimap_renderer.effectivePxPerM();
    const auto start_time = std::chrono::steady_clock::now();

    for (int i = 0; i < frame_count; ++i) {
        const SimPose& pose = poses[i];
        CameraRender camera_render;
        if (!camera_renderer.render(world, pose, camera_render)) {
            std::cerr << "Camera render failed at frame " << i << "\n";
            return 1;
        }
        const FrameNoiseState noise_state =
            noise.sample(i, pose.timestamp, scenario.minimap);
        MinimapRenderOptions mm_options;
        mm_options.mode = scenario.minimap_mode;
        mm_options.center_offset = noise_state.minimap_offset;
        mm_options.scale = noise_state.minimap_scale;
        mm_options.draw_player_arrow = true;
        MinimapRender minimap_render;
        if (!minimap_renderer.render(world, pose, mm_options, minimap_render)) {
            std::cerr << "Minimap render failed at frame " << i << "\n";
            return 1;
        }

        cv::Mat minimap_base = camera_render.rgb.clone();
        minimap_renderer.pasteInto(minimap_render, minimap_base);
        noise.drawMinimapDegradations(minimap_base, noise_state,
                                      minimap_render.center_full,
                                      minimap_render.radius_px);
        const bool blackout = ui.isBlackout(pose.timestamp);
        const SimFrameImages frame_images = composeNoisyFrames(
            camera_render.rgb, minimap_base, noise, i, blackout,
            [&](cv::Mat& composite) {
                if (!scenario.ui_enabled) return;
                ui.drawComposite(pose.timestamp, pose, world,
                                 scenario.camera, scenario.minimap,
                                 mm_options, minimap_render,
                                 scenario.name, composite);
            });
        cv::Mat scene_frame = frame_images.scene;
        cv::Mat minimap_frame = frame_images.minimap;
        cv::Mat composite = frame_images.composite;

        const bool effective_dropped =
            noise_state.dropped && !previous_scene.empty();
        if (effective_dropped) {
            scene_frame = previous_scene;
            minimap_frame = previous_minimap;
            composite = previous_composite;
        }
        const bool valid = !effective_dropped && !blackout;
        if (valid) ++valid_frames;
        if (effective_dropped) ++dropped_frames;
        if (blackout) ++blackout_frames;

        if (scenario.write_videos) {
            scene_writer.write(scene_frame);
            minimap_writer.write(minimap_frame);
            composite_writer.write(composite);
        }
        if (scenario.save_frames) {
            char name[64];
            std::snprintf(name, sizeof(name), "scene_%06d.png", i);
            cv::imwrite((frames_dir / name).string(), scene_frame);
            std::snprintf(name, sizeof(name), "minimap_%06d.png", i);
            cv::imwrite((frames_dir / name).string(), minimap_frame);
            std::snprintf(name, sizeof(name), "minimap_raw_%06d.png", i);
            cv::imwrite((frames_dir / name).string(), minimap_render.raw);
            std::snprintf(name, sizeof(name), "composite_%06d.png", i);
            cv::imwrite((frames_dir / name).string(), composite);
            writeDepthImage(frames_dir, i, camera_render.depth);
            if (!camera_render.semantic.empty()) {
                std::snprintf(name, sizeof(name), "semantic_%06d.png", i);
                cv::imwrite((frames_dir / name).string(),
                            camera_render.semantic);
            }
        }

        SimFrameTruth truth_frame;
        truth_frame.pose = pose;
        truth_frame.observed_timestamp = noise_state.observed_timestamp;
        truth_frame.valid = valid;
        truth_frame.dropped = effective_dropped;
        truth_frame.occluded = noise_state.occluded;
        truth_frame.blackout = blackout;
        truth_frame.player_uv = minimap_render.player_uv;
        truth_frame.player_yaw = minimap_render.player_yaw;
        truth_frame.minimap_scale = noise_state.minimap_scale;
        truth_frame.video_frame = i;
        truth.writeFrame(truth_frame);

        if (publisher) {
            if (last_published_segment >= 0 &&
                pose.segment_id != last_published_segment) {
                ResetMessage reset;
                reset.coordinate_frame = options.publish_frame;
                reset.segment_id = (uint32_t)pose.segment_id;
                reset.reason = "simulator_segment_change";
                reset.clear_trajectory = true;
                publisher->publishReset(reset);
            }
            last_published_segment = pose.segment_id;
            const double published_timestamp =
                truth_frame.observed_timestamp;
            const Eigen::Vector3d p = pose.T_mw.translation();
            const double yaw =
                options.publish_frame == "local_minimap"
                    ? publishedMinimapYaw(pose.yaw(), publish_anchor_yaw,
                                          scenario.minimap_mode)
                    : pose.yaw();
            double px = p.x();
            double py = p.y();
            double pz = p.z();
            SE3 published_pose = pose.T_mw;
            if (options.publish_frame == "local_minimap") {
                px = (p.x() - publish_anchor.x()) * publish_ppm;
                py = 0.0;
                pz = (p.z() - publish_anchor.z()) * publish_ppm;
                published_pose = SE3(
                    SO3::exp(Eigen::Vector3d(0.0, yaw, 0.0)),
                    Eigen::Vector3d(px, py, pz));
            }
            publisher->publishPose(poseFromSE3(
                published_pose, published_timestamp, (uint32_t)i,
                (uint8_t)PoseType::Character));
            TrajectoryPointMessage point;
            point.timestamp = published_timestamp;
            point.x = px;
            point.y = py;
            point.z = pz;
            point.yaw = yaw;
            point.confidence = valid ? 1.0f : 0.0f;
            point.segment_id = (uint32_t)pose.segment_id;
            point.valid = valid;
            publisher->publishTrajectoryPoint(point);
            if (i == 0 || i % 5 == 0 || i + 1 == frame_count) {
                DiagnosticsMessage diagnostics;
                diagnostics.timestamp = published_timestamp;
                diagnostics.frame_id = (uint32_t)i;
                diagnostics.segment_id = (uint32_t)pose.segment_id;
                diagnostics.tracking_state =
                    valid ? "SIM_OK" : (blackout ? "SIM_BLACKOUT"
                                                 : "SIM_DROPPED");
                diagnostics.tracking_confidence = valid ? 1.0 : 0.0;
                diagnostics.frame_quality = 1.0;
                publisher->publishDiagnostics(diagnostics);
            }
        }

        previous_scene = scene_frame;
        previous_minimap = minimap_frame;
        previous_composite = composite;

        if (i == 0 || (i + 1) % 30 == 0 || i + 1 == frame_count) {
            std::cout << "frame " << std::setw(5) << i
                      << " | t=" << formatSeconds(pose.timestamp)
                      << " | pos=(" << std::fixed << std::setprecision(2)
                      << pose.T_mw.translation().x() << ", "
                      << pose.T_mw.translation().z() << ")"
                      << " | yaw=" << std::setprecision(3)
                      << pose.yaw()
                      << " | segment=" << pose.segment_id
                      << (valid ? "" : (blackout ? " [blackout]"
                                                  : " [dropped]"))
                      << "\n";
        }
        if (options.realtime) {
            const auto target =
                start_time + std::chrono::duration_cast<
                                 std::chrono::steady_clock::duration>(
                                 std::chrono::duration<double>(i / fps));
            std::this_thread::sleep_until(target);
        }
    }

    truth.close();
    if (scene_writer.isOpened()) scene_writer.release();
    if (minimap_writer.isOpened()) minimap_writer.release();
    if (composite_writer.isOpened()) composite_writer.release();

    if (publisher) {
        if (options.publish_linger_ms > 0) {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(options.publish_linger_ms));
        }
        publisher->stop();
        const ResultPublisher::Stats stats = publisher->stats();
        std::cout << "Publisher stats: queued=" << stats.queued
                  << " sent=" << stats.sent << " dropped=" << stats.dropped
                  << " clients_total=" << stats.clients_total << "\n";
    }

    std::cout << "\nScenario: " << scenario.name
              << " | frames=" << frame_count
              << " | fps=" << std::fixed << std::setprecision(2) << fps
              << " | duration=" << formatSeconds(actual_duration) << "s\n"
              << "Valid frames: " << valid_frames
              << ", dropped: " << dropped_frames
              << ", blackout: " << blackout_frames << "\n"
              << "Resolution: " << scenario.width << "x" << scenario.height
              << ", noise=" << noiseLevelName(scenario.noise.level)
              << ", minimap=" << minimapModeName(scenario.minimap_mode)
              << "\nOutputs:\n"
              << "  truth: " << (truth_dir / "poses.jsonl").string() << "\n"
              << "  map:   " << (map_dir / "world_map.png").string() << "\n";
    if (scenario.write_videos) {
        std::cout << "  video: " << (video_dir / "scene.avi").string()
                  << ", " << (video_dir / "minimap.avi").string() << ", "
                  << (video_dir / "composite.avi").string() << "\n";
    }
    if (scenario.save_frames) {
        std::cout << "  frames: " << frames_dir.string() << "\n";
    }
    return 0;
}
