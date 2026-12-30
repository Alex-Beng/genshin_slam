#include "slam/sim/minimap_renderer.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace slam {
namespace sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

double wrapAngle(double angle) {
    angle = std::fmod(angle + kPi, 2.0 * kPi);
    if (angle < 0.0) angle += 2.0 * kPi;
    return angle - kPi;
}

} // namespace

MinimapRenderer::MinimapRenderer(MinimapRenderConfig config)
    : config_(config) {}

cv::Point2f MinimapRenderer::referenceCenter() const {
    return cv::Point2f(
        (float)(config_.center_frac_x * config_.frame_width),
        (float)(config_.center_frac_y * config_.frame_height));
}

float MinimapRenderer::referenceRadius() const {
    return (float)(config_.radius_frac * config_.frame_height);
}

double MinimapRenderer::effectivePxPerM() const {
    return config_.px_per_m_at_1080p *
           (double)config_.frame_height / 1080.0;
}

cv::Vec3b MinimapRenderer::sampleTextureWrap(const cv::Mat& image, double u,
                                             double v) {
    const double w = (double)image.cols;
    const double h = (double)image.rows;
    u = std::fmod(u, w);
    if (u < 0.0) u += w;
    v = std::fmod(v, h);
    if (v < 0.0) v += h;

    const int x0 = (int)std::floor(u);
    const int y0 = (int)std::floor(v);
    const int x1 = (x0 + 1) % image.cols;
    const int y1 = (y0 + 1) % image.rows;
    const int xa = std::clamp(x0, 0, image.cols - 1);
    const int ya = std::clamp(y0, 0, image.rows - 1);
    const float fx = (float)(u - std::floor(u));
    const float fy = (float)(v - std::floor(v));

    const cv::Vec3b p00 = image.at<cv::Vec3b>(ya, xa);
    const cv::Vec3b p10 = image.at<cv::Vec3b>(ya, x1);
    const cv::Vec3b p01 = image.at<cv::Vec3b>(y1, xa);
    const cv::Vec3b p11 = image.at<cv::Vec3b>(y1, x1);
    cv::Vec3b out;
    for (int c = 0; c < 3; ++c) {
        const float top = p00[c] * (1.0f - fx) + p10[c] * fx;
        const float bottom = p01[c] * (1.0f - fx) + p11[c] * fx;
        out[c] = (uchar)std::lround(top * (1.0f - fy) + bottom * fy);
    }
    return out;
}

void MinimapRenderer::ensureMinimapTexture(const SimWorld& world) const {
    const cv::Mat& src = world.worldMap();
    if (src.empty() || src.type() != CV_8UC3) {
        minimap_texture_.release();
        texture_world_data_ = nullptr;
        return;
    }
    const double ppm = effectivePxPerM();
    if (!minimap_texture_.empty() &&
        texture_world_data_ == src.data &&
        texture_world_cols_ == src.cols &&
        texture_world_rows_ == src.rows &&
        texture_frame_height_ == config_.frame_height &&
        std::abs(texture_ppm_ - ppm) < 1e-9) {
        return;
    }

    const double width_m = std::max(1.0, world.config().width_m);
    const double depth_m = std::max(1.0, world.config().depth_m);
    const int dst_w = std::max(16, (int)std::lround(width_m * ppm));
    const int dst_h = std::max(16, (int)std::lround(depth_m * ppm));
    const double src_scale_x = (double)src.cols / (double)dst_w;
    const double src_scale_y = (double)src.rows / (double)dst_h;
    const int blur_x = std::max(1, (int)std::lround(src_scale_x));
    const int blur_y = std::max(1, (int)std::lround(src_scale_y));
    const int kernel_x = blur_x % 2 == 0 ? blur_x + 1 : blur_x;
    const int kernel_y = blur_y % 2 == 0 ? blur_y + 1 : blur_y;

    cv::Mat prefiltered;
    if (blur_x > 1 || blur_y > 1) {
        const int pad_x = kernel_x / 2;
        const int pad_y = kernel_y / 2;
        cv::Mat padded;
        cv::copyMakeBorder(src, padded, pad_y, pad_y, pad_x, pad_x,
                           cv::BORDER_WRAP);
        cv::Mat blurred;
        cv::blur(padded, blurred, cv::Size(kernel_x, kernel_y));
        prefiltered =
            blurred(cv::Rect(pad_x, pad_y, src.cols, src.rows)).clone();
    } else {
        prefiltered = src;
    }

    minimap_texture_.create(dst_h, dst_w, CV_8UC3);
    for (int y = 0; y < dst_h; ++y) {
        const double v = src.rows * 0.5 + (y - dst_h * 0.5) * src_scale_y;
        for (int x = 0; x < dst_w; ++x) {
            const double u = src.cols * 0.5 + (x - dst_w * 0.5) * src_scale_x;
            minimap_texture_.at<cv::Vec3b>(y, x) =
                sampleTextureWrap(prefiltered, u, v);
        }
    }
    texture_world_data_ = src.data;
    texture_world_cols_ = src.cols;
    texture_world_rows_ = src.rows;
    texture_frame_height_ = config_.frame_height;
    texture_ppm_ = ppm;
}

cv::Vec3b MinimapRenderer::sampleMinimap(
    const SimWorld& world, const SimPose& pose,
    const MinimapRenderOptions& options, double dx, double dy) const {
    const double ppm = std::max(0.05, effectivePxPerM() * options.scale);
    const Eigen::Vector3d t = pose.T_mw.translation();
    double wx = t.x();
    double wz = t.z();
    if (options.mode == MinimapViewMode::Follow) {
        const double yaw = yawFromSE3(pose.T_mw);
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        wx += (-dx * c - dy * s) / ppm;
        wz += (dx * s - dy * c) / ppm;
    } else {
        wx += dx / ppm;
        wz += dy / ppm;
    }
    ensureMinimapTexture(world);
    if (minimap_texture_.empty()) return world.sampleWorldMap(wx, wz);
    const double tex_ppm = effectivePxPerM();
    const double u = minimap_texture_.cols * 0.5 + wx * tex_ppm;
    const double v = minimap_texture_.rows * 0.5 + wz * tex_ppm;
    return sampleTextureWrap(minimap_texture_, u, v);
}

void MinimapRenderer::drawPlayerArrow(const cv::Point2f& center, double radius,
                                      double direction_x, double direction_y,
                                      cv::Mat& raw, cv::Mat& mask) const {
    const double len = std::hypot(direction_x, direction_y);
    if (len < 1e-9) {
        direction_x = 0.0;
        direction_y = 1.0;
    } else {
        direction_x /= len;
        direction_y /= len;
    }
    const double px = -direction_y;
    const double py = direction_x;
    const double tip_len = std::max(4.0, radius * 0.18);
    const double back_len = std::max(3.0, radius * 0.11);
    const double half_w = std::max(2.5, radius * 0.085);

    auto makePoly = [&](double scale) {
        std::vector<cv::Point> pts;
        pts.emplace_back(
            (int)std::lround(center.x + direction_x * tip_len * scale),
            (int)std::lround(center.y + direction_y * tip_len * scale));
        pts.emplace_back(
            (int)std::lround(center.x - direction_x * back_len * scale +
                             px * half_w * scale),
            (int)std::lround(center.y - direction_y * back_len * scale +
                             py * half_w * scale));
        pts.emplace_back(
            (int)std::lround(center.x - direction_x * back_len * scale -
                             px * half_w * scale),
            (int)std::lround(center.y - direction_y * back_len * scale -
                             py * half_w * scale));
        return pts;
    };

    const std::vector<cv::Point> dark = makePoly(1.28);
    cv::fillConvexPoly(raw, dark, cv::Scalar(18, 20, 24), cv::LINE_AA);
    const std::vector<cv::Point> white = makePoly(1.0);
    cv::fillConvexPoly(raw, white, cv::Scalar(248, 250, 250), cv::LINE_AA);
    cv::fillConvexPoly(mask, white, cv::Scalar(255), cv::LINE_AA);
}

bool MinimapRenderer::render(const SimWorld& world, const SimPose& pose,
                             const MinimapRenderOptions& options,
                             MinimapRender& out) const {
    out = MinimapRender{};
    if (world.worldMap().empty() || config_.frame_height <= 0 ||
        config_.frame_width <= 0) {
        return false;
    }
    const double scale = std::clamp(options.scale, 0.5, 1.5);
    const double radius =
        std::max(8.0, (double)referenceRadius() * scale);
    const double border = std::max(2.0, config_.outer_border_px * scale);
    const int side = 2 * (int)std::ceil(radius + border);
    const double center = side * 0.5;
    const double map_radius = radius - 1.0;
    const double outer_radius = radius + border;

    out.raw = cv::Mat::zeros(side, side, CV_8UC3);
    out.raw.setTo(cv::Scalar(9, 9, 11));
    out.clean = cv::Mat::zeros(side, side, CV_8UC3);
    out.dynamic_mask = cv::Mat::zeros(side, side, CV_8U);
    out.player_uv = cv::Point2f((float)center, (float)center);
    out.center_full = referenceCenter() + options.center_offset;
    out.radius_px = (float)radius;
    out.px_per_m = effectivePxPerM() * scale;

    const double yaw = yawFromSE3(pose.T_mw);
    out.player_yaw =
        options.mode == MinimapViewMode::Follow ? 0.0 : wrapAngle(yaw);

    for (int y = 0; y < side; ++y) {
        cv::Vec3b* raw_row = out.raw.ptr<cv::Vec3b>(y);
        cv::Vec3b* clean_row = out.clean.ptr<cv::Vec3b>(y);
        for (int x = 0; x < side; ++x) {
            const double dx = (x + 0.5) - center;
            const double dy = (y + 0.5) - center;
            const double dist = std::hypot(dx, dy);
            if (dist <= map_radius) {
                const cv::Vec3b color =
                    sampleMinimap(world, pose, options, dx, dy);
                raw_row[x] = color;
                clean_row[x] = color;
            } else if (dist <= outer_radius) {
                const double t = std::clamp(
                    (dist - map_radius) / std::max(1.0, border), 0.0, 1.0);
                const uchar v = (uchar)std::lround(36.0 - 18.0 * t);
                raw_row[x] = cv::Vec3b(v, v, (uchar)(v + 2));
            }
        }
    }

    // A thin bright inner rim improves the visible circular edge while the
    // dark outer ring keeps strong contrast for MinimapDetector.
    if (config_.draw_border) {
        cv::circle(out.raw, cv::Point((int)std::lround(center),
                                      (int)std::lround(center)),
                   (int)std::lround(std::max(2.0, map_radius)),
                   cv::Scalar(70, 74, 78),
                   std::max(1, (int)std::lround(border * 0.35)),
                   cv::LINE_AA);
    }

    if (config_.draw_player_arrow && options.draw_player_arrow) {
        double dir_x = std::sin(yaw);
        double dir_y = std::cos(yaw);
        if (options.mode == MinimapViewMode::Follow) {
            dir_x = 0.0;
            dir_y = -1.0;
        }
        drawPlayerArrow(out.player_uv, radius, dir_x, dir_y, out.raw,
                        out.dynamic_mask);
    }
    return true;
}

bool MinimapRenderer::pasteInto(const MinimapRender& render,
                                cv::Mat& frame) const {
    if (frame.empty() || render.raw.empty()) return false;
    const double radius = render.radius_px;
    if (radius < 4.0) return false;
    const double outer_radius =
        radius + std::max(2.0, config_.outer_border_px *
                                  std::clamp(
                                      render.px_per_m /
                                          std::max(1e-6, effectivePxPerM()),
                                      0.5, 1.5));
    const int side = render.raw.cols;
    const double raw_center = side * 0.5;
    const int half = (int)std::ceil(outer_radius + 1.0);
    const int x0 = std::max(0, (int)std::floor(render.center_full.x) - half);
    const int y0 = std::max(0, (int)std::floor(render.center_full.y) - half);
    const int x1 = std::min(frame.cols - 1,
                            (int)std::ceil(render.center_full.x) + half);
    const int y1 = std::min(frame.rows - 1,
                            (int)std::ceil(render.center_full.y) + half);
    for (int y = y0; y <= y1; ++y) {
        cv::Vec3b* dst = frame.ptr<cv::Vec3b>(y);
        for (int x = x0; x <= x1; ++x) {
            const double dx = (x + 0.5) - render.center_full.x;
            const double dy = (y + 0.5) - render.center_full.y;
            if (dx * dx + dy * dy > outer_radius * outer_radius) continue;
            const double sx = raw_center + dx;
            const double sy = raw_center + dy;
            if (sx < 0.0 || sy < 0.0 || sx >= side || sy >= side) continue;
            const int ix = std::clamp((int)std::floor(sx), 0, side - 1);
            const int iy = std::clamp((int)std::floor(sy), 0, side - 1);
            const cv::Vec3b color = render.raw.at<cv::Vec3b>(iy, ix);
            if (color[0] == 0 && color[1] == 0 && color[2] == 0) continue;
            dst[x] = color;
        }
    }
    return true;
}

} // namespace sim
} // namespace slam
