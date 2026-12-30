#include "slam/sim/ui_renderer.h"
#include "slam/sim/sim_scenario.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace slam {
namespace sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

bool inWindow(const SimEvent& event, double timestamp) {
    return timestamp >= event.start_time &&
           timestamp < event.start_time + std::max(1e-6, event.duration);
}

void drawTranslucentRect(cv::Mat& frame, const cv::Rect& rect,
                         const cv::Scalar& color, double alpha) {
    const cv::Rect clipped = rect & cv::Rect(0, 0, frame.cols, frame.rows);
    if (clipped.empty()) return;
    cv::Mat patch = frame(clipped).clone();
    patch.setTo(color * alpha, cv::noArray());
    cv::addWeighted(frame(clipped), 1.0 - alpha, patch, alpha, 0.0,
                    frame(clipped));
}

bool projectWorld(const SimPose& pose, const SimCameraRenderConfig& camera,
                  const Eigen::Vector3d& world, cv::Point2f& uv,
                  double& depth) {
    const Eigen::Vector3d pc = pose.T_cw.inverse() * world;
    depth = pc.z();
    if (depth <= camera.near_plane) return false;
    uv.x = (float)(camera.cx + camera.fx * pc.x() / depth);
    uv.y = (float)(camera.cy + camera.fy * pc.y() / depth);
    return uv.x >= 0.0f && uv.y >= 0.0f && uv.x < (float)camera.width &&
           uv.y < (float)camera.height;
}

bool projectToMinimap(const SimPose& pose, const MinimapRender& minimap,
                      MinimapViewMode mode, const Eigen::Vector3d& world,
                      cv::Point2f& full_uv) {
    const Eigen::Vector3d t = pose.T_mw.translation();
    const double dx_world = world.x() - t.x();
    const double dz_world = world.z() - t.z();
    double dx = 0.0;
    double dy = 0.0;
    if (mode == MinimapViewMode::Follow) {
        const double yaw = yawFromSE3(pose.T_mw);
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        dx = -c * dx_world + s * dz_world;
        dy = -s * dx_world - c * dz_world;
        dx *= minimap.px_per_m;
        dy *= minimap.px_per_m;
    } else {
        dx = dx_world * minimap.px_per_m;
        dy = dz_world * minimap.px_per_m;
    }
    const double radius = std::max(1.0, (double)minimap.radius_px);
    const double dist = std::hypot(dx, dy);
    if (dist > 0.88 * radius) return false;
    full_uv.x = minimap.center_full.x + (float)dx;
    full_uv.y = minimap.center_full.y + (float)dy;
    return true;
}

void drawMinimapMarker(cv::Mat& frame, const cv::Point2f& uv, float radius,
                       const cv::Scalar& fill) {
    const cv::Point p((int)std::lround(uv.x), (int)std::lround(uv.y));
    const int r = std::max(2, (int)std::lround(radius));
    cv::circle(frame, p, r + 1, cv::Scalar(26, 29, 33), -1, cv::LINE_AA);
    cv::circle(frame, p, r, fill, -1, cv::LINE_AA);
    cv::circle(frame, p, std::max(1, r / 2), cv::Scalar(42, 46, 50), -1,
               cv::LINE_AA);
}

} // namespace

UIRenderer::UIRenderer(std::vector<SimEvent> events)
    : events_(std::move(events)) {}

void UIRenderer::setEvents(std::vector<SimEvent> events) {
    events_ = std::move(events);
}

const SimEvent* UIRenderer::activeEvent(const std::string& type,
                                        double timestamp) const {
    for (const SimEvent& event : events_) {
        if (event.type == type && inWindow(event, timestamp)) {
            return &event;
        }
    }
    return nullptr;
}

bool UIRenderer::isBlackout(double timestamp) const {
    return activeEvent("teleport_blackout", timestamp) != nullptr;
}

bool UIRenderer::hasEvent(const std::string& type, double timestamp) const {
    return activeEvent(type, timestamp) != nullptr;
}

void UIRenderer::applyBlackout(cv::Mat& frame) {
    if (frame.empty()) return;
    frame.setTo(cv::Scalar(4, 4, 7));
}

UIDrawResult UIRenderer::drawComposite(
    double timestamp, const SimPose& pose, const SimWorld& world,
    const SimCameraRenderConfig& camera_config,
    const MinimapRenderConfig& minimap_config,
    const MinimapRenderOptions& minimap_options, const MinimapRender& minimap,
    const std::string& scenario_name, cv::Mat& frame) const {
    UIDrawResult result;
    if (frame.empty()) return result;
    if (isBlackout(timestamp)) {
        applyBlackout(frame);
        result.blackout = true;
        return result;
    }
    (void)world;
    (void)minimap_config;

    const int w = frame.cols;
    const int h = frame.rows;
    const double scale = h / 1080.0;
    const int font = cv::FONT_HERSHEY_SIMPLEX;
    const double text_scale = std::max(0.45, 0.72 * scale);
    const int text_thick = std::max(1, (int)std::lround(1.4 * scale));

    // Quest panel in the top-right corner.
    const int panel_w = std::max(240, (int)std::lround(360 * scale));
    const int panel_h = std::max(64, (int)std::lround(92 * scale));
    const cv::Rect quest_panel(w - panel_w - 18, 18, panel_w, panel_h);
    drawTranslucentRect(frame, quest_panel, cv::Scalar(18, 20, 24), 0.72);
    cv::rectangle(frame, quest_panel, cv::Scalar(170, 146, 82), 1,
                  cv::LINE_AA);
    cv::putText(frame, "SIMULATOR // " + scenario_name,
                cv::Point(quest_panel.x + 12, quest_panel.y + 26),
                font, text_scale, cv::Scalar(228, 221, 192), text_thick,
                cv::LINE_AA);
    cv::putText(frame, "t=" + std::to_string(timestamp).substr(0, 5) + "s" +
                           "  segment=" + std::to_string(pose.segment_id),
                cv::Point(quest_panel.x + 12, quest_panel.y + 52),
                font, text_scale * 0.85, cv::Scalar(190, 195, 198),
                text_thick, cv::LINE_AA);
    cv::putText(frame, "Minimap " +
                           std::string(minimapModeName(minimap_options.mode)),
                cv::Point(quest_panel.x + 12, quest_panel.y + 75),
                font, text_scale * 0.80, cv::Scalar(150, 170, 182),
                text_thick, cv::LINE_AA);

    // Position readout beside the minimap.
    const Eigen::Vector3d p = pose.T_mw.translation();
    const cv::Point readout(
        std::min(w - 230, (int)std::lround(minimap.center_full.x +
                                           minimap.radius_px + 18.0f)),
        std::max(24, (int)std::lround(minimap.center_full.y - 8.0f)));
    cv::putText(frame,
                "x=" + std::to_string(p.x()).substr(0, 5) +
                    " z=" + std::to_string(p.z()).substr(0, 5),
                readout, font, text_scale * 0.78, cv::Scalar(224, 226, 222),
                text_thick, cv::LINE_AA);
    cv::putText(frame,
                "yaw=" + std::to_string(yawFromSE3(pose.T_mw)).substr(0, 5),
                readout + cv::Point(0, (int)std::lround(24 * scale)), font,
                text_scale * 0.78, cv::Scalar(224, 226, 222), text_thick,
                cv::LINE_AA);

    // Navigation marker: screen projection + minimap marker.
    if (const SimEvent* nav =
            activeEvent("navigation_marker", timestamp)) {
        cv::Point2f screen_uv;
        double depth = 0.0;
        if (projectWorld(pose, camera_config, nav->position, screen_uv,
                         depth)) {
            const cv::Point sp((int)std::lround(screen_uv.x),
                               (int)std::lround(screen_uv.y));
            const int r = std::max(6, (int)std::lround(12 * scale));
            std::vector<cv::Point> diamond{
                {sp.x, sp.y - r}, {sp.x + r, sp.y},
                {sp.x, sp.y + r}, {sp.x - r, sp.y}};
            cv::fillConvexPoly(frame, diamond, cv::Scalar(52, 198, 235),
                               cv::LINE_AA);
            cv::polylines(frame, diamond, true, cv::Scalar(24, 30, 36),
                          std::max(2, text_thick), cv::LINE_AA);
            cv::putText(frame,
                        nav->description + " " +
                            std::to_string((int)std::lround(depth)) + "m",
                        sp + cv::Point(r + 6, 4), font, text_scale * 0.82,
                        cv::Scalar(238, 232, 205), text_thick, cv::LINE_AA);
        }
        cv::Point2f mini_uv;
        if (projectToMinimap(pose, minimap, minimap_options.mode,
                             nav->position, mini_uv)) {
            drawMinimapMarker(frame, mini_uv,
                              std::max(2.0f, minimap.radius_px * 0.045f),
                              cv::Scalar(62, 202, 238));
            result.minimap_marker_drawn = true;
        }
    }

    // Teammate markers on the minimap and small screen labels.
    for (const SimEvent& event : events_) {
        if (event.type != "teammate_marker" || !inWindow(event, timestamp)) {
            continue;
        }
        cv::Point2f uv;
        if (!projectToMinimap(pose, minimap, minimap_options.mode,
                              event.position, uv)) {
            continue;
        }
        const double radius = std::max(1.0, (double)minimap.radius_px);
        const float dx = uv.x - minimap.center_full.x;
        const float dy = uv.y - minimap.center_full.y;
        const float dist = std::hypot(dx, dy);
        if (dist < 0.58f * radius) {
            const float scale_to = 0.64f * radius / std::max(1.0f, dist);
            uv.x = minimap.center_full.x + dx * scale_to;
            uv.y = minimap.center_full.y + dy * scale_to;
        }
        drawMinimapMarker(frame, uv,
                          std::max(2.0f, minimap.radius_px * 0.038f),
                          cv::Scalar(238, 240, 238));
        result.minimap_marker_drawn = true;
    }

    // Interaction prompt at the bottom center.
    if (const SimEvent* prompt =
            activeEvent("interaction_prompt", timestamp)) {
        const std::string text =
            "[E] " + (prompt->description.empty() ? "Interact"
                                                  : prompt->description);
        int baseline = 0;
        const cv::Size text_size = cv::getTextSize(
            text, font, text_scale * 0.95, text_thick, &baseline);
        const cv::Rect box(
            (w - text_size.width) / 2 - 18,
            h - (int)std::lround(92 * scale) - text_size.height - 10,
            text_size.width + 36, text_size.height + 22);
        drawTranslucentRect(frame, box, cv::Scalar(16, 18, 22), 0.76);
        cv::rectangle(frame, box, cv::Scalar(184, 176, 148), 1, cv::LINE_AA);
        cv::putText(frame, text,
                    cv::Point((w - text_size.width) / 2, box.y + 6 +
                                                        text_size.height),
                    font, text_scale * 0.95, cv::Scalar(235, 232, 216),
                    text_thick, cv::LINE_AA);
    }

    // Explicit minimap occlusion event for UI resilience scenarios.
    if (const SimEvent* occlusion =
            activeEvent("minimap_occlusion", timestamp)) {
        const double r = std::max(8.0, (double)minimap.radius_px);
        const double angle =
            occlusion->start_time * 1.7 + occlusion->segment_id * 0.9;
        const cv::Point c(
            (int)std::lround(minimap.center_full.x +
                             std::cos(angle) * 0.56 * r),
            (int)std::lround(minimap.center_full.y +
                             std::sin(angle) * 0.56 * r));
        const cv::Size axes((int)std::lround(0.30 * r),
                            (int)std::lround(0.20 * r));
        cv::Rect roi(c.x - axes.width - 2, c.y - axes.height - 2,
                     axes.width * 2 + 4, axes.height * 2 + 4);
        roi &= cv::Rect(0, 0, frame.cols, frame.rows);
        if (!roi.empty()) {
            cv::Mat patch = frame(roi).clone();
            cv::ellipse(patch, c - roi.tl(), axes, 28.0, 0.0, 360.0,
                        cv::Scalar(52, 56, 60), -1, cv::LINE_AA);
            cv::addWeighted(patch, 0.78, frame(roi), 0.22, 0.0, frame(roi));
        }
        result.occlusion_active = true;
    }

    (void)kPi;
    return result;
}

} // namespace sim
} // namespace slam
