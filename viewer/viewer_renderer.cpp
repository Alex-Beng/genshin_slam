#include "viewer/viewer_renderer.h"
#include <Eigen/Geometry>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <limits>
#include <sstream>

namespace slam {

namespace {

cv::Scalar segmentColor(uint32_t segment_id) {
    static const cv::Scalar palette[] = {
        cv::Scalar(90, 220, 120),  cv::Scalar(255, 190, 80),
        cv::Scalar(120, 170, 255), cv::Scalar(220, 120, 255),
        cv::Scalar(80, 220, 230),  cv::Scalar(200, 220, 80)};
    return palette[segment_id % (sizeof(palette) / sizeof(palette[0]))];
}

double niceStep(double span, int target_divisions) {
    if (!(span > 0.0) || target_divisions <= 0) return 1.0;
    const double raw = span / target_divisions;
    const double magnitude = std::pow(10.0, std::floor(std::log10(raw)));
    const double normalized = raw / magnitude;
    double chosen = 1.0;
    if (normalized >= 5.0) chosen = 5.0;
    else if (normalized >= 2.0) chosen = 2.0;
    else chosen = 1.0;
    return chosen * magnitude;
}

bool poseForwardXZ(const PoseMessage& pose, double& fx, double& fz) {
    Eigen::Quaterniond q(pose.quaternion[0], pose.quaternion[1],
                         pose.quaternion[2], pose.quaternion[3]);
    if (!std::isfinite(q.norm()) || q.norm() < 1e-9) {
        fx = 0.0;
        fz = 1.0;
        return false;
    }
    q.normalize();
    const Eigen::Vector3d forward = q * Eigen::Vector3d(0.0, 0.0, 1.0);
    fx = forward.x();
    fz = forward.z();
    if (!std::isfinite(fx) || !std::isfinite(fz) ||
        std::hypot(fx, fz) < 1e-9) {
        fx = 0.0;
        fz = 1.0;
        return false;
    }
    const double norm = std::hypot(fx, fz);
    fx /= norm;
    fz /= norm;
    return true;
}

std::string formatDouble(double value, int precision = 2) {
    if (!std::isfinite(value)) return "nan";
    std::ostringstream out;
    out << std::fixed << std::setprecision(precision) << value;
    return out.str();
}

bool writeCanvasFile(const cv::Mat& canvas, const std::string& path,
                     std::string* error) {
    if (path.empty()) {
        if (error) *error = "empty render path";
        return false;
    }
    const std::filesystem::path output_path = std::filesystem::u8path(path);
    if (output_path.has_parent_path()) {
        std::error_code ec;
        std::filesystem::create_directories(output_path.parent_path(), ec);
        if (ec) {
            if (error) {
                *error = "cannot create render directory: " + ec.message();
            }
            return false;
        }
    }
    if (!cv::imwrite(output_path.string(), canvas)) {
        if (error) *error = "cv::imwrite failed for " + path;
        return false;
    }
    return true;
}

void drawStatusPanel(cv::Mat& canvas, const ViewerSnapshot& snapshot,
                     const ViewerSnapshot* truth = nullptr) {
    const bool truth_frame_mismatch =
        truth && truth->coordinate_frame != snapshot.coordinate_frame;
    const int panel_x = 12;
    const int panel_y = 12;
    const int panel_w = std::min(canvas.cols - 24, 600);
    const int panel_h = truth ? (truth_frame_mismatch ? 180 : 156) : 132;
    cv::rectangle(canvas, cv::Rect(panel_x, panel_y, panel_w, panel_h),
                  cv::Scalar(44, 47, 53), -1);
    cv::rectangle(canvas, cv::Rect(panel_x, panel_y, panel_w, panel_h),
                  cv::Scalar(90, 96, 106), 1);

    const cv::Scalar text_color(228, 232, 238);
    const cv::Scalar dim_color(160, 168, 178);
    const int line_h = 24;
    int y = panel_y + 23;
    const auto put = [&](const std::string& text, const cv::Scalar& color) {
        cv::putText(canvas, text, cv::Point(panel_x + 12, y),
                    cv::FONT_HERSHEY_SIMPLEX, 0.48, color, 1, cv::LINE_AA);
        y += line_h;
    };

    put("GSLAM Viewer  |  state: " + snapshot.connection_state +
            (snapshot.connected ? " (online)" : " (offline)"),
        snapshot.connected ? cv::Scalar(120, 230, 140)
                           : cv::Scalar(110, 170, 255));
    put("frame: " + snapshot.coordinate_frame +
            "  |  seq: " + std::to_string(snapshot.last_sequence) +
            "  |  messages: " +
            std::to_string(snapshot.messages_received),
        text_color);
    put("trajectory: " + std::to_string(snapshot.trajectory.size()) +
            "  |  gaps: " + std::to_string(snapshot.sequence_gaps) +
            "  |  reconnects: " + std::to_string(snapshot.reconnect_count) +
            "  |  rtt: " + formatDouble(snapshot.last_rtt_ms, 1) + " ms",
        text_color);

    const DiagnosticsMessage& diag = snapshot.diagnostics;
    put("diag: " + diag.tracking_state +
            "  |  conf=" + formatDouble(diag.tracking_confidence) +
            "  |  quality=" + formatDouble(diag.frame_quality) +
            "  |  inliers=" + std::to_string(diag.inliers),
        text_color);
    put("graph: nodes=" + std::to_string(diag.graph_nodes) +
            "  iter=" + std::to_string(diag.graph_iterations) +
            "  cost=" + formatDouble(diag.graph_cost) +
            "  |  segment=" + std::to_string(diag.segment_id),
        dim_color);
    if (truth) {
        const cv::Scalar truth_color =
            truth_frame_mismatch ? cv::Scalar(100, 170, 255)
                                 : cv::Scalar(238, 238, 238);
        const std::string truth_label =
            truth_frame_mismatch ? "truth (hidden): " : "truth (white): ";
        put(truth_label + truth->connection_state +
                "  |  frame: " + truth->coordinate_frame +
                "  |  seq: " + std::to_string(truth->last_sequence) +
                "  |  trajectory: " +
                std::to_string(truth->trajectory.size()),
            truth_color);
        if (truth_frame_mismatch) {
            put("WARNING: frame mismatch; truth overlay hidden",
                cv::Scalar(80, 180, 255));
        }
    }
}

void drawPose(cv::Mat& canvas, const PoseMessage& pose,
              const std::function<cv::Point(double, double)>& toScreen,
              double scale, bool truth_style = false) {
    if (!std::isfinite(pose.position[0]) ||
        !std::isfinite(pose.position[2])) {
        return;
    }
    const double x = pose.position[0];
    const double z = pose.position[2];
    const cv::Point center = toScreen(x, z);

    cv::Scalar color(255, 255, 255);
    const char* label = "POSE";
    if (pose.pose_type == (uint8_t)PoseType::Character) {
        color = cv::Scalar(80, 200, 255);
        label = "CHAR";
    } else if (pose.pose_type == (uint8_t)PoseType::Camera) {
        color = cv::Scalar(255, 190, 70);
        label = "CAM";
    } else if (pose.pose_type == (uint8_t)PoseType::Map) {
        color = cv::Scalar(220, 120, 255);
        label = "MAP";
    }
    if (truth_style) {
        color = cv::Scalar(238, 238, 238);
        label = "TRUTH";
    }

    double fx = 0.0, fz = 1.0;
    poseForwardXZ(pose, fx, fz);
    const double arrow_world = std::max(8.0, 22.0 / std::max(scale, 1e-6));
    const cv::Point arrow_end =
        toScreen(x + fx * arrow_world, z + fz * arrow_world);
    cv::arrowedLine(canvas, center, arrow_end, color, 2, cv::LINE_AA, 0.25);
    cv::circle(canvas, center, 6, color, -1, cv::LINE_AA);
    cv::circle(canvas, center, 7, cv::Scalar(24, 26, 30), 1, cv::LINE_AA);
    cv::putText(canvas, label, cv::Point(center.x + 9, center.y - 7),
                cv::FONT_HERSHEY_SIMPLEX, 0.42, color, 1, cv::LINE_AA);
}

} // namespace

ViewerRenderer::ViewerRenderer(ViewerRenderOptions options)
    : options_(options) {
    options_.width = std::max(320, options_.width);
    options_.height = std::max(320, options_.height);
    options_.margin =
        std::clamp(options_.margin, 8, std::min(options_.width,
                                                options_.height) / 3);
}

cv::Mat ViewerRenderer::renderImpl(const ViewerSnapshot& estimate,
                                   const ViewerSnapshot* truth) const {
    cv::Mat canvas(options_.height, options_.width, CV_8UC3,
                   cv::Scalar(26, 28, 32));
    const ViewerSnapshot* drawable_truth =
        truth && truth->coordinate_frame == estimate.coordinate_frame
            ? truth
            : nullptr;

    bool have_bounds = false;
    double min_x = std::numeric_limits<double>::max();
    double max_x = -std::numeric_limits<double>::max();
    double min_z = std::numeric_limits<double>::max();
    double max_z = -std::numeric_limits<double>::max();
    const auto extend = [&](double x, double z) {
        if (!std::isfinite(x) || !std::isfinite(z)) return;
        have_bounds = true;
        min_x = std::min(min_x, x);
        max_x = std::max(max_x, x);
        min_z = std::min(min_z, z);
        max_z = std::max(max_z, z);
    };
    for (const auto& point : estimate.trajectory) extend(point.x, point.z);
    for (const auto& pose : estimate.poses) {
        extend(pose.position[0], pose.position[2]);
    }
    if (drawable_truth) {
        for (const auto& point : drawable_truth->trajectory) {
            extend(point.x, point.z);
        }
        for (const auto& pose : drawable_truth->poses) {
            extend(pose.position[0], pose.position[2]);
        }
    }

    double scale = 1.0;
    double center_x = 0.0;
    double center_z = 0.0;
    if (have_bounds) {
        const double span_x = std::max(max_x - min_x, 10.0);
        const double span_z = std::max(max_z - min_z, 10.0);
        center_x = 0.5 * (min_x + max_x);
        center_z = 0.5 * (min_z + max_z);
        const double available_w =
            std::max(1.0, (double)options_.width - 2.0 * options_.margin);
        const double available_h =
            std::max(1.0, (double)options_.height - 2.0 * options_.margin);
        scale = std::min(available_w / span_x, available_h / span_z);
        scale = std::max(scale, 1e-9);
    }

    const auto toScreen = [&](double x, double z) {
        const double sx = options_.width * 0.5 + (x - center_x) * scale;
        const double sy = options_.height * 0.5 - (z - center_z) * scale;
        return cv::Point((int)std::lround(sx), (int)std::lround(sy));
    };

    if (options_.show_grid && have_bounds) {
        const double visible_w = options_.width / scale;
        const double visible_z = options_.height / scale;
        const double step = niceStep(std::max(visible_w, visible_z), 8);
        const double left = center_x - options_.width * 0.5 / scale;
        const double right = center_x + options_.width * 0.5 / scale;
        const double bottom = center_z - options_.height * 0.5 / scale;
        const double top = center_z + options_.height * 0.5 / scale;
        const cv::Scalar grid_color(48, 52, 59);
        const cv::Scalar label_color(118, 126, 138);

        for (double gx = std::ceil(left / step) * step; gx <= right;
             gx += step) {
            const cv::Point p = toScreen(gx, center_z);
            cv::line(canvas, cv::Point(p.x, options_.margin),
                     cv::Point(p.x, options_.height - options_.margin),
                     grid_color, 1, cv::LINE_AA);
            cv::putText(canvas, formatDouble(gx, 0),
                        cv::Point(p.x + 3, options_.height - 14),
                        cv::FONT_HERSHEY_SIMPLEX, 0.36, label_color, 1,
                        cv::LINE_AA);
        }
        for (double gz = std::ceil(bottom / step) * step; gz <= top;
             gz += step) {
            const cv::Point p = toScreen(center_x, gz);
            cv::line(canvas, cv::Point(options_.margin, p.y),
                     cv::Point(options_.width - options_.margin, p.y),
                     grid_color, 1, cv::LINE_AA);
            cv::putText(canvas, formatDouble(gz, 0),
                        cv::Point(8, p.y - 3), cv::FONT_HERSHEY_SIMPLEX,
                        0.36, label_color, 1, cv::LINE_AA);
        }
    }

    if (!have_bounds) {
        const std::string waiting = "WAITING FOR SLAM DATA";
        int baseline = 0;
        const cv::Size text_size = cv::getTextSize(
            waiting, cv::FONT_HERSHEY_SIMPLEX, 0.8, 2, &baseline);
        cv::putText(canvas, waiting,
                    cv::Point((options_.width - text_size.width) / 2,
                              options_.height / 2),
                    cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(150, 158, 170),
                    2, cv::LINE_AA);
    } else {
        const cv::Scalar truth_color(238, 238, 238);
        const auto drawTrajectory = [&](const ViewerSnapshot& snap,
                                        bool truth_style) {
            std::vector<cv::Point> polyline;
            uint32_t polyline_segment =
                std::numeric_limits<uint32_t>::max();
            const auto flush = [&]() {
                if (polyline.size() >= 2) {
                    const std::vector<std::vector<cv::Point>> contours{
                        polyline};
                    if (truth_style) {
                        cv::polylines(canvas, contours, false, truth_color, 3,
                                      cv::LINE_AA);
                    } else {
                        cv::polylines(canvas, contours, false,
                                      segmentColor(polyline_segment), 2,
                                      cv::LINE_AA);
                    }
                }
                polyline.clear();
            };

            for (const auto& point : snap.trajectory) {
                if (!std::isfinite(point.x) || !std::isfinite(point.z)) {
                    flush();
                    continue;
                }
                const cv::Point p = toScreen(point.x, point.z);
                if (!point.valid) {
                    flush();
                    cv::circle(canvas, p, 2,
                               truth_style ? truth_color
                                           : cv::Scalar(70, 90, 235),
                               -1, cv::LINE_AA);
                    continue;
                }
                if (polyline_segment != point.segment_id) {
                    flush();
                    polyline_segment = point.segment_id;
                }
                polyline.push_back(p);
                if (!truth_style && snap.trajectory.size() <= 3000) {
                    cv::circle(canvas, p, 1,
                               segmentColor(point.segment_id), -1,
                               cv::LINE_AA);
                }
            }
            flush();
        };

        if (drawable_truth) drawTrajectory(*drawable_truth, true);
        drawTrajectory(estimate, false);
    }

    if (drawable_truth) {
        for (const auto& pose : drawable_truth->poses) {
            drawPose(canvas, pose, toScreen, scale, true);
        }
    }
    for (const auto& pose : estimate.poses) {
        drawPose(canvas, pose, toScreen, scale);
    }

    drawStatusPanel(canvas, estimate, truth);

    const std::string axis_label = "XZ plane (Z up)  |  grid unit: world";
    int axis_baseline = 0;
    const cv::Size axis_size =
        cv::getTextSize(axis_label, cv::FONT_HERSHEY_SIMPLEX, 0.42, 1,
                        &axis_baseline);
    cv::putText(canvas, axis_label,
                cv::Point(options_.width - axis_size.width - 14, 24),
                cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(150, 158, 170),
                1, cv::LINE_AA);
    return canvas;
}

cv::Mat ViewerRenderer::render(const ViewerSnapshot& snapshot) const {
    return renderImpl(snapshot, nullptr);
}

cv::Mat ViewerRenderer::render(const ViewerSnapshot& estimate,
                               const ViewerSnapshot& truth) const {
    return renderImpl(estimate, &truth);
}

bool ViewerRenderer::writeImage(const cv::Mat& image, const std::string& path,
                                std::string* error) const {
    if (image.empty()) {
        if (error) *error = "empty render image";
        return false;
    }
    return writeCanvasFile(image, path, error);
}

bool ViewerRenderer::renderToFile(const ViewerSnapshot& snapshot,
                                  const std::string& path,
                                  std::string* error) const {
    const cv::Mat canvas = render(snapshot);
    return writeCanvasFile(canvas, path, error);
}

bool ViewerRenderer::renderToFile(const ViewerSnapshot& estimate,
                                  const ViewerSnapshot& truth,
                                  const std::string& path,
                                  std::string* error) const {
    const cv::Mat canvas = render(estimate, truth);
    return writeCanvasFile(canvas, path, error);
}

} // namespace slam
