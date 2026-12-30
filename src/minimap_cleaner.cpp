#include "slam/minimap_cleaner.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

namespace slam {

namespace {

constexpr float kPi = 3.14159265358979323846f;

void eraseDisk(cv::Mat& mask, const cv::Point2f& center, float radius) {
    if (mask.empty() || radius <= 0.0f) return;
    const cv::Rect bounds(0, 0, mask.cols, mask.rows);
    cv::Rect region((int)std::floor(center.x - radius - 1.0f),
                    (int)std::floor(center.y - radius - 1.0f),
                    (int)std::ceil(2.0f * radius + 2.0f),
                    (int)std::ceil(2.0f * radius + 2.0f));
    region &= bounds;
    const float r2 = radius * radius;
    for (int y = region.y; y < region.y + region.height; ++y) {
        uchar* row = mask.ptr<uchar>(y);
        for (int x = region.x; x < region.x + region.width; ++x) {
            const float dx = (float)x - center.x;
            const float dy = (float)y - center.y;
            if (dx * dx + dy * dy <= r2) row[x] = 0;
        }
    }
}

cv::Mat toBgr(const cv::Mat& image) {
    cv::Mat bgr;
    if (image.channels() == 1) {
        cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
    } else if (image.channels() == 4) {
        cv::cvtColor(image, bgr, cv::COLOR_BGRA2BGR);
    } else {
        bgr = image;
    }
    return bgr;
}

void maskComponent(cv::Mat& mask, const cv::Mat& labels, int label,
                   int dilation) {
    cv::Mat component = (labels == label);
    if (dilation > 0) {
        const int k = 2 * dilation + 1;
        cv::dilate(component, component,
                   cv::getStructuringElement(cv::MORPH_ELLIPSE,
                                             cv::Size(k, k)));
    }
    mask.setTo(0, component);
}

cv::Mat diffuseFill(const cv::Mat& source, const cv::Mat& hole_mask,
                    int iterations) {
    cv::Mat filled = source.clone();
    if (cv::countNonZero(hole_mask) == 0) return filled;
    cv::Mat blurred;
    for (int i = 0; i < iterations; ++i) {
        cv::blur(filled, blurred, cv::Size(3, 3));
        blurred.copyTo(filled, hole_mask);
    }
    return filled;
}

} // namespace

MinimapCleaner::MinimapCleaner(MinimapCleanerConfig config)
    : config_(config) {}

bool MinimapCleaner::detectPlayerMarker(const cv::Mat& raw,
                                        const cv::Mat& hsv,
                                        const cv::Point2f& center,
                                        float radius, cv::Mat& valid_mask,
                                        cv::Mat& hole_mask,
                                        PlayerMarkerObservation& player) const {
    player = PlayerMarkerObservation{};
    if (!config_.mask_dynamic_markers || raw.empty() || hsv.empty()) {
        return false;
    }

    cv::Mat bright;
    cv::inRange(hsv, cv::Scalar(0, 0, 195), cv::Scalar(180, 80, 255), bright);
    cv::Mat labels, stats, centroids;
    const int count = cv::connectedComponentsWithStats(
        bright, labels, stats, centroids, 8, CV_32S);
    if (count <= 1) return false;

    const float disk_area = kPi * radius * radius;
    const int min_area = std::max(6, (int)std::round(disk_area * 0.00025f));
    const int max_player_area =
        std::max(40, (int)std::round(disk_area * 0.045f));
    const int max_ui_area = std::max(24, (int)std::round(disk_area * 0.012f));
    const float player_search_r = radius * (float)config_.marker_search_radius_frac;

    int player_label = -1;
    float player_score = 0.0f;
    std::vector<int> mask_labels;
    for (int i = 1; i < count; ++i) {
        const int area = stats.at<int>(i, cv::CC_STAT_AREA);
        if (area < min_area) continue;
        const cv::Point2f c((float)centroids.at<double>(i, 0),
                            (float)centroids.at<double>(i, 1));
        const float dist = (float)cv::norm(c - center);
        if (dist <= player_search_r && area <= max_player_area) {
            const float score =
                (float)area * (1.0f - 0.5f * dist / std::max(1.0f, player_search_r));
            if (score > player_score) {
                player_score = score;
                player_label = i;
            }
            mask_labels.push_back(i);
        } else if (config_.mask_outer_ui_markers && area <= max_ui_area &&
                   dist >= radius * 0.58f && dist <= radius * 0.95f) {
            mask_labels.push_back(i);
        }
    }

    for (int label : mask_labels) {
        maskComponent(valid_mask, labels, label, 2);
        maskComponent(hole_mask, labels, label, 2);
    }

    if (player_label < 0) return false;

    const int area = stats.at<int>(player_label, cv::CC_STAT_AREA);
    const cv::Point2f c((float)centroids.at<double>(player_label, 0),
                        (float)centroids.at<double>(player_label, 1));
    player.uv = c;
    player.valid = area >= min_area;
    player.confidence =
        std::clamp((float)area / 80.0f, 0.15f, 0.95f);

    double sum_x = 0.0, sum_y = 0.0, sum_xx = 0.0, sum_xy = 0.0, sum_yy = 0.0;
    double sum_proj3 = 0.0;
    std::vector<cv::Point2f> pixels;
    const cv::Rect bbox(stats.at<int>(player_label, cv::CC_STAT_LEFT),
                        stats.at<int>(player_label, cv::CC_STAT_TOP),
                        stats.at<int>(player_label, cv::CC_STAT_WIDTH),
                        stats.at<int>(player_label, cv::CC_STAT_HEIGHT));
    for (int y = bbox.y; y < bbox.y + bbox.height; ++y) {
        const int* row = labels.ptr<int>(y);
        for (int x = bbox.x; x < bbox.x + bbox.width; ++x) {
            if (row[x] != player_label) continue;
            const double dx = (double)x - c.x;
            const double dy = (double)y - c.y;
            sum_x += dx;
            sum_y += dy;
            sum_xx += dx * dx;
            sum_xy += dx * dy;
            sum_yy += dy * dy;
            pixels.emplace_back((float)dx, (float)dy);
        }
    }

    const int n = std::max(1, (int)pixels.size());
    const double mx = sum_x / n;
    const double my = sum_y / n;
    const double cxx = std::max(1e-6, sum_xx / n - mx * mx);
    const double cxy = sum_xy / n - mx * my;
    const double cyy = std::max(1e-6, sum_yy / n - my * my);
    const double theta = 0.5 * std::atan2(2.0 * cxy, cxx - cyy);
    cv::Point2f axis((float)std::cos(theta), (float)std::sin(theta));

    float min_proj = 1e9f, max_proj = -1e9f;
    for (const auto& p : pixels) {
        const float proj = p.x * axis.x + p.y * axis.y;
        min_proj = std::min(min_proj, proj);
        max_proj = std::max(max_proj, proj);
        sum_proj3 += (double)proj * proj * proj;
    }
    if (sum_proj3 < 0.0 || std::abs(max_proj) < std::abs(min_proj)) {
        axis = -axis;
    }
    player.yaw = std::atan2((double)axis.x, (double)axis.y);
    const float elongation = std::min(
        1.0f, (float)std::sqrt((cxx + cyy + 2.0 * std::abs(cxy)) /
                               std::max(1e-6, cxx + cyy - 2.0 * std::abs(cxy))) /
                  3.0f);
    player.confidence =
        std::clamp(player.confidence * (0.55f + 0.45f * elongation), 0.1f, 0.95f);
    return player.valid;
}

bool MinimapCleaner::clean(const cv::Mat& raw_minimap,
                           const MinimapRegion& region,
                           MinimapCleanResult& result) const {
    result = MinimapCleanResult{};
    if (raw_minimap.empty() || region.radius < 4.0f) return false;
    if (raw_minimap.channels() != 1 && raw_minimap.channels() != 3 &&
        raw_minimap.channels() != 4) {
        return false;
    }

    const cv::Mat bgr = toBgr(raw_minimap);
    cv::Mat hsv, gray;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);

    const cv::Point2f center(region.center.x - (float)region.roi.x,
                             region.center.y - (float)region.roi.y);
    const float radius = region.radius;
    const float keep_radius =
        radius * std::max(0.5f, 1.0f - (float)config_.border_margin_frac);
    const float keep_r2 = keep_radius * keep_radius;

    cv::Mat keep_mask = cv::Mat::zeros(raw_minimap.size(), CV_8U);
    const cv::Rect bounds(0, 0, raw_minimap.cols, raw_minimap.rows);
    cv::Rect disk_rect(
        (int)std::floor(center.x - keep_radius - 1.0f),
        (int)std::floor(center.y - keep_radius - 1.0f),
        (int)std::ceil(2.0f * keep_radius + 2.0f),
        (int)std::ceil(2.0f * keep_radius + 2.0f));
    disk_rect &= bounds;
    for (int y = disk_rect.y; y < disk_rect.y + disk_rect.height; ++y) {
        uchar* row = keep_mask.ptr<uchar>(y);
        for (int x = disk_rect.x; x < disk_rect.x + disk_rect.width; ++x) {
            const float dx = (float)x - center.x;
            const float dy = (float)y - center.y;
            if (dx * dx + dy * dy <= keep_r2) row[x] = 255;
        }
    }

    result.valid_mask = keep_mask.clone();
    const float center_exclusion =
        std::max(3.0f, radius * (float)config_.center_exclusion_frac);
    eraseDisk(result.valid_mask, center, center_exclusion);

    cv::Mat hole_mask = keep_mask.clone();
    hole_mask.setTo(0, result.valid_mask);
    detectPlayerMarker(bgr, hsv, center, radius, result.valid_mask, hole_mask,
                       result.player);
    result.stitch_mask = keep_mask.clone();

    const int hole_count = cv::countNonZero(hole_mask);
    const int fill_iterations =
        std::max(4, (int)std::ceil(radius * 0.22f));
    cv::Mat cleaned_bgr =
        hole_count > 0 ? diffuseFill(bgr, hole_mask, fill_iterations)
                       : bgr.clone();
    result.clean = cv::Mat::zeros(bgr.size(), bgr.type());
    cleaned_bgr.copyTo(result.clean, keep_mask);

    const int total_keep = std::max(1, cv::countNonZero(keep_mask));
    const int valid_pixels = cv::countNonZero(result.valid_mask);
    result.valid_fraction = (float)valid_pixels / (float)total_keep;
    result.mask_coverage = 1.0f - result.valid_fraction;

    cv::Mat clean_gray;
    cv::cvtColor(result.clean, clean_gray, cv::COLOR_BGR2GRAY);
    cv::Mat laplacian;
    cv::Laplacian(clean_gray, laplacian, CV_32F, 3);
    cv::Scalar lap_mean, lap_std;
    cv::meanStdDev(laplacian, lap_mean, lap_std, result.valid_mask);
    cv::Scalar gray_mean, gray_std;
    cv::meanStdDev(clean_gray, gray_mean, gray_std, result.valid_mask);
    cv::Mat gx, gy, gmag;
    cv::Sobel(clean_gray, gx, CV_32F, 1, 0, 3);
    cv::Sobel(clean_gray, gy, CV_32F, 0, 1, 3);
    cv::magnitude(gx, gy, gmag);
    const double mean_grad = cv::mean(gmag, result.valid_mask)[0];

    MinimapFrameQuality& q = result.quality;
    q.sharpness =
        std::clamp((float)(lap_std[0] * lap_std[0]) / 400.0f, 0.0f, 1.0f);
    q.texture = std::clamp((float)mean_grad / 35.0f, 0.0f, 1.0f);
    q.contrast = std::clamp((float)gray_std[0] / 64.0f, 0.0f, 1.0f);
    q.valid_fraction = result.valid_fraction;
    q.mask_coverage = result.mask_coverage;
    q.overall = std::clamp(0.35f * q.sharpness + 0.35f * q.texture +
                               0.20f * q.contrast + 0.10f * q.valid_fraction,
                           0.0f, 1.0f);
    q.valid = region.valid &&
              q.valid_fraction >= (float)config_.min_valid_fraction &&
              q.overall >= (float)config_.min_overall_quality;
    result.valid = q.valid;
    return result.valid;
}

} // namespace slam
