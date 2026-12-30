#include "slam/minimap_detector.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <cmath>

namespace slam {

namespace {

constexpr int kAngularSamples = 64;

struct CircleScore {
    float score = 0.0f;
    float edge = 0.0f;
    float support = 0.0f;
    float contrast = 0.0f;
    float prior = 0.0f;
};

cv::Mat toGray(const cv::Mat& image) {
    cv::Mat gray;
    if (image.channels() == 4) {
        cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
    } else if (image.channels() == 3) {
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    } else {
        gray = image;
    }
    return gray;
}

float sampleBilinear(const cv::Mat& image, float x, float y) {
    x = std::clamp(x, 0.0f, (float)(image.cols - 1));
    y = std::clamp(y, 0.0f, (float)(image.rows - 1));
    const int x0 = (int)x;
    const int y0 = (int)y;
    const int x1 = std::min(x0 + 1, image.cols - 1);
    const int y1 = std::min(y0 + 1, image.rows - 1);
    const float fx = x - (float)x0;
    const float fy = y - (float)y0;
    const float v00 = image.at<float>(y0, x0);
    const float v10 = image.at<float>(y0, x1);
    const float v01 = image.at<float>(y1, x0);
    const float v11 = image.at<float>(y1, x1);
    return (v00 * (1.0f - fx) + v10 * fx) * (1.0f - fy) +
           (v01 * (1.0f - fx) + v11 * fx) * fy;
}

CircleScore evaluateCircle(const cv::Mat& blur, const cv::Mat& gx,
                           const cv::Mat& gy, float cx, float cy, float r,
                           float prior_cx, float prior_cy, float prior_r,
                           float sigma_c, float sigma_r) {
    CircleScore result;
    if (r < 4.0f) return result;

    float edge_sum = 0.0f;
    float support_sum = 0.0f;
    float contrast_sum = 0.0f;
    constexpr float kStep = 2.0f * 3.14159265358979323846f /
                            (float)kAngularSamples;
    for (int i = 0; i < kAngularSamples; ++i) {
        const float angle = (float)i * kStep;
        const float ux = std::cos(angle);
        const float uy = std::sin(angle);
        const float px = cx + ux * r;
        const float py = cy + uy * r;
        const float gxv = sampleBilinear(gx, px, py);
        const float gyv = sampleBilinear(gy, px, py);
        const float signed_radial = gxv * ux + gyv * uy;
        const float inward = std::max(0.0f, -signed_radial);
        const float outward = std::max(0.0f, signed_radial);
        const float radial = 0.8f * inward + 0.2f * outward;
        edge_sum += std::min(radial / 120.0f, 1.0f);
        if (radial > 40.0f) support_sum += 1.0f;

        const float inner =
            sampleBilinear(blur, cx + ux * r * 0.93f, cy + uy * r * 0.93f);
        const float outer =
            sampleBilinear(blur, cx + ux * r * 1.07f, cy + uy * r * 1.07f);
        contrast_sum += std::min(std::max(0.0f, inner - outer) / 50.0f, 1.0f);
    }

    const float inv = 1.0f / (float)kAngularSamples;
    result.edge = edge_sum * inv;
    result.support = support_sum * inv;
    result.contrast = contrast_sum * inv;
    const float dcx = (cx - prior_cx) / std::max(1.0f, sigma_c);
    const float dcy = (cy - prior_cy) / std::max(1.0f, sigma_c);
    const float dr = (r - prior_r) / std::max(1.0f, sigma_r);
    result.prior =
        std::exp(-0.5f * (dcx * dcx + dcy * dcy + dr * dr));
    result.score = 0.45f * result.edge + 0.25f * result.support +
                   0.15f * result.contrast + 0.15f * result.prior;
    return result;
}

struct CircleCandidate {
    float cx = 0.0f;
    float cy = 0.0f;
    float r = 0.0f;
    CircleScore score;
};

void refineGrid(const cv::Mat& blur, const cv::Mat& gx, const cv::Mat& gy,
                float prior_cx, float prior_cy, float prior_r,
                float sigma_c, float sigma_r, float step_c, float step_r,
                CircleCandidate& best) {
    const float base_cx = best.cx;
    const float base_cy = best.cy;
    const float base_r = best.r;
    for (int ic = -2; ic <= 2; ++ic) {
        for (int jc = -2; jc <= 2; ++jc) {
            for (int ir = -2; ir <= 2; ++ir) {
                const float cx = base_cx + (float)ic * step_c;
                const float cy = base_cy + (float)jc * step_c;
                const float r = base_r + (float)ir * step_r;
                const CircleScore s = evaluateCircle(
                    blur, gx, gy, cx, cy, r, prior_cx, prior_cy, prior_r,
                    sigma_c, sigma_r);
                if (s.score > best.score.score) {
                    best = CircleCandidate{cx, cy, r, s};
                }
            }
        }
    }
}

} // namespace

MinimapDetector::MinimapDetector(MinimapDetectorConfig config)
    : config_(config) {}

void MinimapDetector::setConfig(const MinimapDetectorConfig& config) {
    config_ = config;
}

void MinimapDetector::reset() {
    have_prev_ = false;
    prev_center_ = cv::Point2f();
    prev_radius_ = 0.0f;
    stable_count_ = 0;
}

bool MinimapDetector::detect(const cv::Mat& frame, MinimapRegion& region) {
    region = MinimapRegion{};
    if (frame.empty() || frame.cols < 64 || frame.rows < 64) return false;

    const float expected_cx = (float)(config_.ref_cx_frac * frame.cols);
    const float expected_cy = (float)(config_.ref_cy_frac * frame.rows);
    const float expected_r = (float)(config_.ref_r_frac * frame.rows);
    if (expected_r < 8.0f) return false;

    const float search_c =
        (float)(config_.search_center_frac_of_radius * expected_r);
    const float search_r =
        (float)(config_.search_radius_frac_of_radius * expected_r);
    const float half = expected_r * 1.45f + search_c + search_r;

    cv::Rect search_rect(
        (int)std::floor(expected_cx - half),
        (int)std::floor(expected_cy - half),
        (int)std::ceil(2.0f * half),
        (int)std::ceil(2.0f * half));
    search_rect &= cv::Rect(0, 0, frame.cols, frame.rows);
    if (search_rect.width < 16 || search_rect.height < 16) return false;

    const cv::Mat gray = toGray(frame);
    cv::Mat gray_roi = gray(search_rect);

    const double max_side = 256.0;
    const double scale =
        std::min(1.0, max_side / (double)std::max(gray_roi.cols, gray_roi.rows));

    cv::Mat small;
    if (scale < 0.999) {
        cv::resize(gray_roi, small, cv::Size(), scale, scale, cv::INTER_AREA);
    } else {
        small = gray_roi.clone();
    }

    cv::Mat blur;
    cv::GaussianBlur(small, blur, cv::Size(5, 5), 1.0);
    cv::Mat blur32;
    blur.convertTo(blur32, CV_32F);
    cv::Mat gx, gy;
    cv::Sobel(blur, gx, CV_32F, 1, 0, 3);
    cv::Sobel(blur, gy, CV_32F, 0, 1, 3);

    const float prior_cx = (expected_cx - (float)search_rect.x) * (float)scale;
    const float prior_cy = (expected_cy - (float)search_rect.y) * (float)scale;
    const float prior_r = expected_r * (float)scale;
    const float sigma_c = std::max(2.0f, prior_r * 0.11f);
    const float sigma_r = std::max(1.5f, prior_r * 0.09f);

    CircleCandidate best;
    best.score.score = -1.0f;
    const float step_c = std::max(1.0f, search_c * (float)scale * 0.5f);
    const float step_r = std::max(1.0f, search_r * (float)scale * 0.5f);
    for (int ic = -2; ic <= 2; ++ic) {
        for (int jc = -2; jc <= 2; ++jc) {
            for (int ir = -2; ir <= 2; ++ir) {
                const float cx = prior_cx + (float)ic * step_c;
                const float cy = prior_cy + (float)jc * step_c;
                const float r = prior_r + (float)ir * step_r;
                const CircleScore s = evaluateCircle(
                    blur32, gx, gy, cx, cy, r, prior_cx, prior_cy, prior_r,
                    sigma_c, sigma_r);
                if (s.score > best.score.score) {
                    best = CircleCandidate{cx, cy, r, s};
                }
            }
        }
    }
    refineGrid(blur32, gx, gy, prior_cx, prior_cy, prior_r, sigma_c, sigma_r,
               step_c * 0.5f, step_r * 0.5f, best);
    refineGrid(blur32, gx, gy, prior_cx, prior_cy, prior_r, sigma_c, sigma_r,
               step_c * 0.25f, step_r * 0.25f, best);

    cv::Mat full_blur;
    cv::GaussianBlur(gray_roi, full_blur, cv::Size(5, 5), 1.0);
    cv::Mat full_blur32;
    full_blur.convertTo(full_blur32, CV_32F);
    cv::Mat full_gx, full_gy;
    cv::Sobel(full_blur, full_gx, CV_32F, 1, 0, 3);
    cv::Sobel(full_blur, full_gy, CV_32F, 0, 1, 3);

    CircleCandidate full_best;
    full_best.cx = (float)(search_rect.x) + best.cx / (float)scale;
    full_best.cy = (float)(search_rect.y) + best.cy / (float)scale;
    full_best.r = best.r / (float)scale;
    full_best.score = best.score;
    refineGrid(full_blur32, full_gx, full_gy, expected_cx, expected_cy,
               expected_r, std::max(4.0f, expected_r * 0.11f),
               std::max(3.0f, expected_r * 0.09f), 1.5f, 1.5f, full_best);
    refineGrid(full_blur32, full_gx, full_gy, expected_cx, expected_cy,
               expected_r, std::max(4.0f, expected_r * 0.11f),
               std::max(3.0f, expected_r * 0.09f), 0.5f, 0.5f, full_best);

    CircleScore score = full_best.score;
    float confidence = 0.45f * score.edge + 0.25f * score.support +
                       0.15f * score.contrast + 0.15f * score.prior;
    confidence = std::clamp(confidence, 0.0f, 1.0f);

    cv::Point2f center(full_best.cx, full_best.cy);
    float radius = full_best.r;
    if (config_.temporal_smoothing && have_prev_) {
        const float dist = (float)cv::norm(center - prev_center_);
        const float dr = std::abs(radius - prev_radius_);
        const float near_thresh = std::max(2.0f, expected_r * 0.025f);
        const float jump_thresh = std::max(6.0f, expected_r * 0.07f);
        if (dist <= near_thresh && dr <= near_thresh) {
            center = prev_center_ * 0.7f + center * 0.3f;
            radius = prev_radius_ * 0.7f + radius * 0.3f;
            stable_count_ = std::min(stable_count_ + 1, 30);
            confidence = std::min(1.0f, confidence + 0.02f);
        } else if (dist <= jump_thresh && dr <= jump_thresh) {
            center = prev_center_ * 0.5f + center * 0.5f;
            radius = prev_radius_ * 0.5f + radius * 0.5f;
            stable_count_ = 1;
        } else {
            stable_count_ = 1;
            confidence *= 0.9f;
        }
    } else {
        stable_count_ = 1;
    }

    const bool valid = score.edge >= (float)config_.min_edge_score &&
                       score.support >= (float)config_.min_support &&
                       confidence >= (float)config_.min_confidence;

    prev_center_ = center;
    prev_radius_ = radius;
    have_prev_ = true;

    const int side = std::max(16, (int)std::ceil(2.0 * expected_r));
    const int x0 = (int)std::round(center.x - side * 0.5f);
    const int y0 = (int)std::round(center.y - side * 0.5f);
    cv::Rect roi(x0, y0, side, side);
    roi &= cv::Rect(0, 0, frame.cols, frame.rows);
    if (roi.empty()) return false;

    region.roi = roi;
    region.center = center;
    region.radius = radius;
    region.confidence = confidence;
    region.valid = valid;
    return valid;
}

} // namespace slam
