#include "viewer/viewer_client.h"
#include "viewer/viewer_renderer.h"
#include "viewer/viewer_window.h"
#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#ifdef _WIN32
#include <conio.h>
#else
#include <cstdio>
#include <sys/select.h>
#include <unistd.h>
#endif

using namespace slam;

namespace {

std::atomic<bool> g_stop{false};
constexpr double kPi = 3.14159265358979323846;

void handleSignal(int) {
    g_stop.store(true);
}

bool pollKey(char& key) {
#ifdef _WIN32
    if (_kbhit()) {
        key = (char)_getch();
        return true;
    }
    return false;
#else
    static bool stdin_closed = false;
    if (stdin_closed) return false;
    fd_set read_fds;
    FD_ZERO(&read_fds);
    FD_SET(STDIN_FILENO, &read_fds);
    timeval timeout{0, 0};
    if (select(STDIN_FILENO + 1, &read_fds, nullptr, nullptr, &timeout) > 0 &&
        FD_ISSET(STDIN_FILENO, &read_fds)) {
        const int ch = std::getchar();
        if (ch == EOF) {
            stdin_closed = true;
            return false;
        }
        key = (char)ch;
        return true;
    }
    return false;
#endif
}

struct Options {
    std::string host = "127.0.0.1";
    int port = 8765;
    std::string truth_host = "127.0.0.1";
    int truth_port = 0;
    double seconds = 0.0;
    int refresh_ms = 200;
    std::string render_path;
    bool show_window = false;
    int window_size = 900;
};

void printUsage(std::ostream& out) {
    out
        << "Usage:\n"
        << "  socket_viewer [options]\n\n"
        << "Options:\n"
        << "  --host <host>       SLAM publisher host (default: 127.0.0.1)\n"
        << "  --port <port>       SLAM publisher port (default: 8765)\n"
        << "  --truth-host <host> Ground-truth publisher host (default: 127.0.0.1)\n"
        << "  --truth-port <port> Ground-truth publisher port (0 = off)\n"
        << "  --seconds <n>       Run for n seconds; 0 = until Ctrl+C (default: 0)\n"
        << "  --refresh-ms <ms>   Status/render refresh interval (default: 200)\n"
        << "  --render <png>      Write an XZ trajectory render to PNG\n"
        << "  --window            Open a native preview window (Win32 GDI)\n"
        << "  --window-size <px>  Preview window size in pixels (default: 900)\n"
        << "  -h, --help          Show this help\n\n"
        << "The viewer prints pose/trajectory/diagnostics to the console and\n"
        << "renders XZ plots to PNG or a native window (OpenCV highgui is\n"
        << "not required). With --truth-port, estimated and ground-truth\n"
        << "trajectories are drawn together (estimate in color, truth in white).\n\n"
        << "Interactive keys:\n"
        << "  p / space           Pause / resume display updates\n"
        << "  r                   Request FULL_STATE from the publisher\n"
        << "  c                   Clear local trajectory\n"
        << "  q                   Quit\n";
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
        if (arg == "--host") {
            if (i + 1 >= argc) {
                error = "--host requires a value";
                return false;
            }
            options.host = argv[++i];
        } else if (arg == "--port") {
            if (i + 1 >= argc || !parseInt(argv[++i], options.port) ||
                options.port <= 0 || options.port > 65535) {
                error = "--port requires an integer in 1..65535";
                return false;
            }
        } else if (arg == "--truth-host") {
            if (i + 1 >= argc) {
                error = "--truth-host requires a value";
                return false;
            }
            options.truth_host = argv[++i];
        } else if (arg == "--truth-port") {
            if (i + 1 >= argc || !parseInt(argv[++i], options.truth_port) ||
                options.truth_port < 0 || options.truth_port > 65535) {
                error = "--truth-port requires an integer in 0..65535";
                return false;
            }
        } else if (arg == "--seconds") {
            if (i + 1 >= argc || !parseDouble(argv[++i], options.seconds) ||
                options.seconds < 0.0) {
                error = "--seconds requires a non-negative number";
                return false;
            }
        } else if (arg == "--refresh-ms") {
            if (i + 1 >= argc || !parseInt(argv[++i], options.refresh_ms) ||
                options.refresh_ms < 20) {
                error = "--refresh-ms requires an integer >= 20";
                return false;
            }
        } else if (arg == "--render") {
            if (i + 1 >= argc) {
                error = "--render requires a PNG path";
                return false;
            }
            options.render_path = argv[++i];
        } else if (arg == "--window") {
            options.show_window = true;
        } else if (arg == "--window-size") {
            if (i + 1 >= argc || !parseInt(argv[++i], options.window_size) ||
                options.window_size < 320 || options.window_size > 4096) {
                error = "--window-size requires an integer in 320..4096";
                return false;
            }
        } else {
            error = "unknown option: " + arg;
            return false;
        }
    }
    return true;
}

std::string poseText(const ViewerSnapshot& snapshot) {
    const PoseMessage* selected = nullptr;
    for (const auto& pose : snapshot.poses) {
        if (pose.pose_type == (uint8_t)PoseType::Character) {
            selected = &pose;
            break;
        }
        if (!selected) selected = &pose;
    }
    if (!selected) return "none";

    Eigen::Quaterniond q(selected->quaternion[0], selected->quaternion[1],
                         selected->quaternion[2], selected->quaternion[3]);
    double yaw_deg = 0.0;
    if (std::isfinite(q.norm()) && q.norm() > 1e-9) {
        q.normalize();
        const Eigen::Vector3d forward = q * Eigen::Vector3d(0.0, 0.0, 1.0);
        yaw_deg = std::atan2(forward.x(), forward.z()) * 180.0 / kPi;
    }
    std::ostringstream out;
    out << std::fixed << std::setprecision(2) << "x=" << selected->position[0]
        << " z=" << selected->position[2] << " yaw=" << yaw_deg
        << "deg";
    return out.str();
}

void printStatus(const ViewerSnapshot& snapshot, bool final_line = false,
                 const std::string& tag = {}) {
    std::cout << (final_line ? "[viewer] final  " : "[viewer] ")
              << (tag.empty() ? "" : tag + " ")
              << "state=" << snapshot.connection_state
              << " frame=" << snapshot.coordinate_frame
              << " seq=" << snapshot.last_sequence
              << " msgs=" << snapshot.messages_received
              << " traj=" << snapshot.trajectory.size()
              << " pose{" << poseText(snapshot) << "}"
              << " diag=" << snapshot.diagnostics.tracking_state
              << " nodes=" << snapshot.diagnostics.graph_nodes
              << " gaps=" << snapshot.sequence_gaps
              << " reconnects=" << snapshot.reconnect_count
              << " rtt_ms=" << std::fixed << std::setprecision(1)
              << snapshot.last_rtt_ms << "\n";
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

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    ViewerClient client(options.host, options.port);
    std::unique_ptr<ViewerClient> truth_client;
    if (options.truth_port > 0) {
        truth_client = std::make_unique<ViewerClient>(
            options.truth_host, options.truth_port);
    }
    ViewerRenderer renderer;
    std::unique_ptr<ViewerWindow> window;
    if (options.show_window) {
        window = std::make_unique<ViewerWindow>();
        std::string window_error;
        const std::string title =
            "GSLAM Viewer - " + options.host + ":" +
            std::to_string(options.port);
        if (!window->create(title, options.window_size, options.window_size,
                            &window_error)) {
            std::cerr << "Failed to create viewer window: " << window_error
                      << "\n";
            return 2;
        }
        std::cout << "Window: opened (" << options.window_size << "x"
                  << options.window_size << ")\n";
        const cv::Mat initial =
            truth_client
                ? renderer.render(client.snapshot(), truth_client->snapshot())
                : renderer.render(client.snapshot());
        window->present(initial);
    }
    client.start();
    if (truth_client) truth_client->start();

    std::cout << "Connecting to " << options.host << ":" << options.port;
    if (truth_client) {
        std::cout << " (estimate) and " << options.truth_host << ":"
                  << options.truth_port << " (truth)";
    }
    std::cout << (options.seconds > 0.0
                      ? " for " + std::to_string(options.seconds) + "s"
                      : " (Ctrl+C to stop)")
              << "\nKeys: p/space pause, r FULL_STATE, c clear, q quit\n";

    const auto start = std::chrono::steady_clock::now();
    auto next_status = start;
    auto next_render = start;
    bool render_failed = false;
    bool paused = false;

    const auto handleKey = [&](char key) {
        if (key == 0 || (unsigned char)key == 224) return;
        if (key == 'p' || key == 'P' || key == ' ') {
            paused = !paused;
            std::cout << (paused ? "[viewer] display paused\n"
                                 : "[viewer] display resumed\n");
            const auto current = std::chrono::steady_clock::now();
            next_status =
                current + std::chrono::milliseconds(options.refresh_ms);
            next_render =
                current + std::chrono::milliseconds(options.refresh_ms);
        } else if (key == 'r' || key == 'R') {
            client.requestFullState();
            if (truth_client) truth_client->requestFullState();
            std::cout << "[viewer] requested FULL_STATE\n";
        } else if (key == 'c' || key == 'C') {
            client.clearLocalTrajectory();
            if (truth_client) truth_client->clearLocalTrajectory();
            std::cout << "[viewer] cleared local trajectory\n";
        } else if (key == 'q' || key == 'Q') {
            g_stop.store(true);
        }
    };

    const auto renderSnapshot = [&]() {
        const cv::Mat canvas =
            truth_client
                ? renderer.render(client.snapshot(), truth_client->snapshot())
                : renderer.render(client.snapshot());
        if (window) window->present(canvas);
        if (!options.render_path.empty()) {
            std::string render_error;
            if (!renderer.writeImage(canvas, options.render_path,
                                     &render_error)) {
                if (!render_failed) {
                    std::cerr << "Render failed: " << render_error << "\n";
                }
                render_failed = true;
            }
        }
    };

    while (!g_stop.load()) {
        const auto now = std::chrono::steady_clock::now();
        const double elapsed =
            std::chrono::duration<double>(now - start).count();
        if (options.seconds > 0.0 && elapsed >= options.seconds) break;

        char key = 0;
        while (pollKey(key)) handleKey(key);
        if (window) {
            if (!window->pumpEvents()) {
                g_stop.store(true);
                break;
            }
            while (window->pollKey(key)) handleKey(key);
            if (window->closeRequested()) {
                g_stop.store(true);
                break;
            }
        }
        if (g_stop.load()) break;

        if (!paused) {
            if (now >= next_status) {
                printStatus(client.snapshot());
                if (truth_client) {
                    printStatus(truth_client->snapshot(), false, "truth");
                }
                next_status =
                    now + std::chrono::milliseconds(options.refresh_ms);
            }
            if ((window || !options.render_path.empty()) &&
                now >= next_render) {
                renderSnapshot();
                next_render =
                    now + std::chrono::milliseconds(options.refresh_ms);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    if (window || !options.render_path.empty()) {
        renderSnapshot();
    }
    if (window) window->close();
    if (truth_client) truth_client->stop();
    client.stop();
    printStatus(client.snapshot(), true);
    if (truth_client) printStatus(truth_client->snapshot(), true, "truth");
    if (!options.render_path.empty() && !render_failed) {
        std::cout << "Rendered XZ view to " << options.render_path << "\n";
    }
    return render_failed ? 1 : 0;
}
