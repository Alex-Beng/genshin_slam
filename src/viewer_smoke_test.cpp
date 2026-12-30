#include "slam/result_protocol.h"
#include "slam/result_publisher.h"
#include "viewer/viewer_client.h"
#include "viewer/viewer_renderer.h"
#include "viewer/viewer_window.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace slam;

namespace {

constexpr double kPi = 3.14159265358979323846;

int g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    std::cout << "  [" << (ok ? "PASS" : "FAIL") << "] " << name;
    if (!detail.empty()) std::cout << " (" << detail << ")";
    std::cout << "\n";
    if (!ok) ++g_failures;
}

template <typename Predicate>
bool waitUntil(Predicate predicate, int timeout_ms) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (predicate()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return predicate();
}

struct Options {
    bool show_window = false;
    double seconds = 2.0;
    int window_size = 900;
    std::string render_path;
};

void printUsage(std::ostream& out) {
    out
        << "Usage:\n"
        << "  viewer_smoke_test [options]\n\n"
        << "Options:\n"
        << "  --window             Show the native viewer window during the test\n"
        << "  --seconds <n>        Window display duration in seconds (default: 2)\n"
        << "  --window-size <px>   Window size in pixels (default: 900)\n"
        << "  --render <png>       Write the final XZ render to PNG\n"
        << "  -h, --help           Show this help\n";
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

bool parseDouble(const std::string& text, double& value) {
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

bool parseOptions(int argc, char** argv, Options& options, bool& show_help,
                  std::string& error) {
    show_help = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            show_help = true;
            return true;
        }
        if (arg == "--window") {
            options.show_window = true;
        } else if (arg == "--seconds") {
            if (i + 1 >= argc || !parseDouble(argv[++i], options.seconds) ||
                options.seconds < 0.0) {
                error = "--seconds requires a non-negative number";
                return false;
            }
        } else if (arg == "--window-size") {
            if (i + 1 >= argc || !parseInt(argv[++i], options.window_size) ||
                options.window_size < 320 || options.window_size > 4096) {
                error = "--window-size requires an integer in 320..4096";
                return false;
            }
        } else if (arg == "--render") {
            if (i + 1 >= argc) {
                error = "--render requires a PNG path";
                return false;
            }
            options.render_path = argv[++i];
        } else {
            error = "unknown option: " + arg;
            return false;
        }
    }
    return true;
}

struct SyntheticSample {
    double timestamp = 0.0;
    double x = 0.0;
    double z = 0.0;
    double yaw = 0.0;
};

std::vector<SyntheticSample> makeTrajectory(int count) {
    std::vector<SyntheticSample> samples;
    samples.reserve(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i) {
        const double u = static_cast<double>(i) /
                         static_cast<double>(std::max(1, count - 1));
        const double angle = 2.0 * kPi * u;
        SyntheticSample sample;
        sample.timestamp = u * 12.0;
        sample.x = 16.0 * std::sin(angle);
        sample.z = 9.0 * std::sin(2.0 * angle);
        const double dx = 16.0 * std::cos(angle);
        const double dz = 18.0 * std::cos(2.0 * angle);
        sample.yaw = std::atan2(dx, dz);
        samples.push_back(sample);
    }
    return samples;
}

PoseMessage makePose(uint8_t type, const SyntheticSample& sample,
                     uint32_t frame_id) {
    PoseMessage pose;
    pose.timestamp = sample.timestamp;
    pose.position[0] = sample.x;
    pose.position[1] = 0.5;
    pose.position[2] = sample.z;
    pose.quaternion[0] = std::cos(sample.yaw * 0.5);
    pose.quaternion[1] = 0.0;
    pose.quaternion[2] = std::sin(sample.yaw * 0.5);
    pose.quaternion[3] = 0.0;
    pose.frame_id = frame_id;
    pose.pose_type = type;
    return pose;
}

TrajectoryPointMessage makePoint(const SyntheticSample& sample) {
    TrajectoryPointMessage point;
    point.timestamp = sample.timestamp;
    point.x = sample.x;
    point.y = 0.0;
    point.z = sample.z;
    point.yaw = sample.yaw;
    point.confidence = 0.95f;
    point.segment_id = 0;
    point.valid = true;
    return point;
}

DiagnosticsMessage makeDiagnostics(const SyntheticSample& sample, int nodes) {
    DiagnosticsMessage diagnostics;
    diagnostics.timestamp = sample.timestamp;
    diagnostics.tracking_state = "OK";
    diagnostics.tracking_confidence = 0.96;
    diagnostics.frame_quality = 0.92;
    diagnostics.inliers = 148;
    diagnostics.graph_nodes = nodes;
    diagnostics.graph_iterations = 4;
    diagnostics.graph_cost = 0.42;
    diagnostics.segment_id = 0;
    return diagnostics;
}

void testRendererCoordinateFrameMismatch() {
    std::cout << "\nViewer renderer coordinate-frame validation\n";
    ViewerRenderOptions options;
    options.width = 480;
    options.height = 360;
    options.margin = 40;
    ViewerRenderer renderer(options);

    ViewerSnapshot estimate;
    estimate.coordinate_frame = "local_minimap";
    TrajectoryPointMessage first;
    first.x = 0.0;
    first.z = 0.0;
    TrajectoryPointMessage second;
    second.x = 10.0;
    second.z = 0.0;
    TrajectoryPointMessage south;
    south.x = 5.0;
    south.z = -5.0;
    TrajectoryPointMessage north;
    north.x = 5.0;
    north.z = 5.0;
    estimate.trajectory = {first, second, south, north};
    PoseMessage pose;
    pose.position[0] = 5.0;
    pose.position[2] = 0.0;
    pose.pose_type = (uint8_t)PoseType::Character;
    estimate.poses = {pose};

    const cv::Mat baseline = renderer.render(estimate);
    const cv::Rect plot_roi(0, 200, options.width, options.height - 200);
    const cv::Rect panel_roi(0, 0, options.width, 200);

    ViewerSnapshot mismatch = estimate;
    mismatch.coordinate_frame = "sim_world";
    mismatch.trajectory[0].x = 1000.0;
    mismatch.trajectory[1].x = 1010.0;
    mismatch.poses[0].position[0] = 1000.0;
    const cv::Mat mismatched_render = renderer.render(estimate, mismatch);
    check(cv::norm(mismatched_render(plot_roi), baseline(plot_roi),
                   cv::NORM_L1) == 0.0,
          "mismatched truth excluded from plot bounds");
    check(cv::norm(mismatched_render(panel_roi), baseline(panel_roi),
                   cv::NORM_L1) > 0.0,
          "mismatched truth warning shown in status panel");

    ViewerSnapshot compatible = estimate;
    compatible.coordinate_frame = "local_minimap";
    compatible.trajectory[0].z = 2.0;
    compatible.trajectory[1].z = 2.0;
    compatible.trajectory[2].x = 3.0;
    compatible.trajectory[2].z = -3.0;
    compatible.trajectory[3].x = 7.0;
    compatible.trajectory[3].z = 3.0;
    compatible.poses[0].position[2] = 2.0;
    const cv::Mat overlaid = renderer.render(estimate, compatible);
    check(cv::norm(overlaid(plot_roi), baseline(plot_roi), cv::NORM_L1) >
              0.0,
          "compatible truth overlay drawn");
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

    constexpr int kTotalPoints = 120;
    constexpr int kInitialPoints = 24;
    const std::vector<SyntheticSample> samples = makeTrajectory(kTotalPoints);

    std::cout << "GSLAM viewer smoke test\n";

    ResultPublisherConfig config;
    config.host = "127.0.0.1";
    config.port = 0;
    ResultPublisher publisher(config);
    std::string publisher_error;
    const bool publisher_started = publisher.start(&publisher_error);
    check(publisher_started && publisher.boundPort() > 0,
          "publisher starts on ephemeral port",
          publisher_started
              ? "port=" + std::to_string(publisher.boundPort())
              : publisher_error);
    if (g_failures > 0) return 1;
    testRendererCoordinateFrameMismatch();

    ViewerClient client("127.0.0.1", publisher.boundPort());
    client.start();
    check(client.waitForConnected(3000), "viewer client connects");
    check(waitUntil(
              [&] { return client.snapshot().messages_received >= 2; }, 2000),
          "viewer receives HELLO and FULL_STATE handshake");

    std::vector<TrajectoryPointMessage> initial_points;
    for (int i = 0; i < kInitialPoints; ++i) {
        initial_points.push_back(makePoint(samples[i]));
    }
    publisher.publishTrajectoryPoints(initial_points);
    publisher.publishPose(
        makePose(static_cast<uint8_t>(PoseType::Character),
                 samples[kInitialPoints - 1], kInitialPoints - 1));
    publisher.publishPose(
        makePose(static_cast<uint8_t>(PoseType::Camera),
                 samples[kInitialPoints - 1], kInitialPoints - 1));
    publisher.publishDiagnostics(
        makeDiagnostics(samples[kInitialPoints - 1], kInitialPoints));

    const bool initial_received =
        waitUntil(
            [&] {
                const ViewerSnapshot snapshot = client.snapshot();
                return snapshot.trajectory.size() >=
                           static_cast<size_t>(kInitialPoints) &&
                       snapshot.poses.size() >= 2 &&
                       snapshot.diagnostics.graph_nodes == kInitialPoints;
            },
            3000);
    const ViewerSnapshot initial_snapshot = client.snapshot();
    check(initial_received, "viewer receives synthetic poses and trajectory",
          "poses=" + std::to_string(initial_snapshot.poses.size()) +
              " traj=" + std::to_string(initial_snapshot.trajectory.size()));

    ViewerRenderer renderer;
    const cv::Mat initial_canvas = renderer.render(initial_snapshot);
    check(initial_canvas.cols == renderer.options().width &&
              initial_canvas.rows == renderer.options().height &&
              initial_canvas.type() == CV_8UC3,
          "renderer produces a BGR canvas");
    if (!options.render_path.empty()) {
        std::string render_error;
        check(renderer.writeImage(initial_canvas, options.render_path,
                                  &render_error),
              "renderer writes PNG", render_error);
    }

    int presented = 0;
    if (options.show_window) {
        std::unique_ptr<ViewerWindow> window = std::make_unique<ViewerWindow>();
        std::string window_error;
        const bool opened =
            window->create("GSLAM Viewer Smoke Test", options.window_size,
                           options.window_size, &window_error);
        check(opened, "native viewer window opens", window_error);
        if (!opened) {
            client.stop();
            publisher.stop();
            return 1;
        }
        window->present(initial_canvas);
        ++presented;

        const auto start = std::chrono::steady_clock::now();
        int published = kInitialPoints;
        auto next_step = start;
        auto next_present = start;
        auto next_snapshot_wait = start;
        bool stopped_by_user = false;
        const auto duration =
            std::chrono::duration<double>(options.seconds);
        while (window->isOpen()) {
            if (!window->pumpEvents()) break;
            char key = 0;
            while (window->pollKey(key)) {
                if (key == 'q' || key == 'Q') {
                    stopped_by_user = true;
                    break;
                }
            }
            if (stopped_by_user) break;

            const auto now = std::chrono::steady_clock::now();
            if (now - start >= duration) break;
            if (now >= next_step && published < kTotalPoints) {
                const int remaining = kTotalPoints - published;
                const int count = std::min(4, remaining);
                std::vector<TrajectoryPointMessage> batch;
                batch.reserve(static_cast<size_t>(count));
                for (int i = 0; i < count; ++i) {
                    batch.push_back(makePoint(samples[published + i]));
                }
                published += count;
                publisher.publishTrajectoryPoints(batch);
                const int index = published - 1;
                publisher.publishPose(
                    makePose(static_cast<uint8_t>(PoseType::Character),
                             samples[index], static_cast<uint32_t>(index)));
                publisher.publishPose(
                    makePose(static_cast<uint8_t>(PoseType::Camera),
                             samples[index], static_cast<uint32_t>(index)));
                publisher.publishDiagnostics(
                    makeDiagnostics(samples[index], published));
                next_step = now + std::chrono::milliseconds(50);
            }
            if (now >= next_snapshot_wait) {
                const uint64_t target = client.snapshot().messages_received;
                waitUntil(
                    [&] {
                        return client.snapshot().messages_received > target ||
                               client.snapshot().trajectory.size() >=
                                   static_cast<size_t>(published);
                    },
                    250);
                next_snapshot_wait = now + std::chrono::milliseconds(100);
            }
            if (now >= next_present) {
                window->present(renderer.render(client.snapshot()));
                ++presented;
                next_present = now + std::chrono::milliseconds(100);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        check(presented > 1, "window presents live frames",
              "frames=" + std::to_string(presented));

        if (!stopped_by_user) {
            while (published < kTotalPoints) {
                const int count = std::min(8, kTotalPoints - published);
                std::vector<TrajectoryPointMessage> batch;
                for (int i = 0; i < count; ++i) {
                    batch.push_back(makePoint(samples[published + i]));
                }
                publisher.publishTrajectoryPoints(batch);
                published += count;
            }
            const int index = kTotalPoints - 1;
            publisher.publishPose(
                makePose(static_cast<uint8_t>(PoseType::Character),
                         samples[index], static_cast<uint32_t>(index)));
            publisher.publishPose(
                makePose(static_cast<uint8_t>(PoseType::Camera),
                         samples[index], static_cast<uint32_t>(index)));
            publisher.publishDiagnostics(
                makeDiagnostics(samples[index], kTotalPoints));
            waitUntil(
                [&] {
                    return client.snapshot().trajectory.size() >=
                           static_cast<size_t>(kTotalPoints);
                },
                2000);
            window->present(renderer.render(client.snapshot()));
            ++presented;
        }
        window->close();
    }

    const ViewerSnapshot final_snapshot = client.snapshot();
    check(final_snapshot.poses.size() >= 2 &&
              final_snapshot.trajectory.size() >=
                  static_cast<size_t>(kInitialPoints),
          "final snapshot retained",
          "traj=" + std::to_string(final_snapshot.trajectory.size()));
    if (!options.render_path.empty()) {
        std::string render_error;
        check(renderer.writeImage(renderer.render(final_snapshot),
                                  options.render_path, &render_error),
              "final PNG render written", render_error);
    }

    client.stop();
    publisher.stop();

    if (g_failures == 0) {
        std::cout << "All viewer smoke checks passed.\n";
        return 0;
    }
    std::cout << g_failures << " viewer smoke check(s) FAILED.\n";
    return 1;
}
