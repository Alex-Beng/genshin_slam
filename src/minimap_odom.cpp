#include "slam/minimap_odom.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace slam {

namespace {

constexpr double kMatchUpscale = 2.0;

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

cv::Mat circularMask(const cv::Size& size) {
    cv::Mat mask = cv::Mat::zeros(size, CV_8U);
    const double radius = 0.48 * std::min(size.width, size.height);
    cv::circle(mask, cv::Point(size.width / 2, size.height / 2),
               (int)std::round(radius), 255, -1);
    return mask;
}

cv::Mat sanitizeMask(const cv::Mat& mask, const cv::Size& size) {
    if (mask.empty() || mask.size() != size) return circularMask(size);
    cv::Mat gray;
    if (mask.channels() == 3) {
        cv::cvtColor(mask, gray, cv::COLOR_BGR2GRAY);
    } else if (mask.channels() == 4) {
        cv::cvtColor(mask, gray, cv::COLOR_BGRA2GRAY);
    } else {
        gray = mask;
    }
    if (gray.type() != CV_8U) gray.convertTo(gray, CV_8U);
    return gray;
}

} // namespace

MinimapOdom::MinimapOdom() {
    orb_ = cv::ORB::create(3000, 1.2f, 8, 19, 0, 2, cv::ORB::HARRIS_SCORE,
                           31, 20);
}

void MinimapOdom::setReference(const cv::Mat& minimap,
                               const cv::Mat& valid_mask) {
    ref_ = minimap.clone();
    ref_mask_ = valid_mask.empty() ? cv::Mat() : valid_mask.clone();
    have_ref_ = !ref_.empty();
}

void MinimapOdom::reset() {
    ref_.release();
    ref_mask_.release();
    have_ref_ = false;
}

bool MinimapOdom::estimateSimilarity(const cv::Mat& ref, const cv::Mat& cur,
                                     const cv::Mat& ref_mask,
                                     const cv::Mat& cur_mask,
                                     MinimapSimilarity& out) const {
    out = MinimapSimilarity{};
    if (ref.empty() || cur.empty()) return false;

    const cv::Mat ref_gray = toGray(ref);
    const cv::Mat cur_gray = toGray(cur);
    const cv::Mat mask_ref = sanitizeMask(ref_mask, ref_gray.size());
    const cv::Mat mask_cur = sanitizeMask(cur_mask, cur_gray.size());

    cv::Mat ref_match, cur_match, mask_ref_match, mask_cur_match;
    if (kMatchUpscale > 1.0) {
        cv::resize(ref_gray, ref_match, cv::Size(), kMatchUpscale,
                   kMatchUpscale, cv::INTER_CUBIC);
        cv::resize(cur_gray, cur_match, cv::Size(), kMatchUpscale,
                   kMatchUpscale, cv::INTER_CUBIC);
        cv::resize(mask_ref, mask_ref_match, cv::Size(), kMatchUpscale,
                   kMatchUpscale, cv::INTER_NEAREST);
        cv::resize(mask_cur, mask_cur_match, cv::Size(), kMatchUpscale,
                   kMatchUpscale, cv::INTER_NEAREST);
    } else {
        ref_match = ref_gray;
        cur_match = cur_gray;
        mask_ref_match = mask_ref;
        mask_cur_match = mask_cur;
    }

    std::vector<cv::KeyPoint> kp_ref, kp_cur;
    cv::Mat desc_ref, desc_cur;
    orb_->detectAndCompute(ref_match, mask_ref_match, kp_ref, desc_ref);
    orb_->detectAndCompute(cur_match, mask_cur_match, kp_cur, desc_cur);
    if (desc_ref.empty() || desc_cur.empty() || kp_ref.size() < 8 ||
        kp_cur.size() < 8) {
        return false;
    }

    cv::BFMatcher matcher(cv::NORM_HAMMING);
    std::vector<std::vector<cv::DMatch>> knn;
    matcher.knnMatch(desc_ref, desc_cur, knn, 2);

    std::vector<cv::DMatch> good;
    good.reserve(knn.size());
    for (const auto& m : knn) {
        if (m.size() >= 2 && m[0].distance < 0.75f * m[1].distance) {
            good.push_back(m[0]);
        }
    }
    out.matches = (int)good.size();
    if (good.size() < 8) return false;

    std::vector<cv::Point2f> src, dst;
    src.reserve(good.size());
    dst.reserve(good.size());
    for (const auto& m : good) {
        src.push_back(kp_ref[m.queryIdx].pt);
        dst.push_back(kp_cur[m.trainIdx].pt);
    }

    cv::Mat inliers;
    cv::Mat affine = cv::estimateAffinePartial2D(
        src, dst, inliers, cv::RANSAC, 3.0 * kMatchUpscale, 2000, 0.995, 10);
    if (affine.empty() || affine.rows != 2 || affine.cols != 3) return false;

    cv::Mat affine64;
    affine.convertTo(affine64, CV_64F);
    const double a = affine64.at<double>(0, 0);
    const double b = affine64.at<double>(0, 1);
    const double tx = affine64.at<double>(0, 2);
    const double c = affine64.at<double>(1, 0);
    const double d = affine64.at<double>(1, 1);
    const double ty = affine64.at<double>(1, 2);
    const double scale = std::sqrt(a * a + c * c);
    const double yaw = std::atan2(c, a);
    const int inlier_count =
        inliers.empty() ? 0 : cv::countNonZero(inliers);
    if (!std::isfinite(scale) || !std::isfinite(yaw) || inlier_count < 8) {
        return false;
    }
    if (scale < 0.85 || scale > 1.15) return false;
    const double max_shift =
        0.85 * (double)std::min(ref_gray.cols, ref_gray.rows);
    if (std::hypot(tx, ty) / kMatchUpscale > max_shift) return false;

    out.valid = true;
    out.tx = tx / kMatchUpscale;
    out.ty = ty / kMatchUpscale;
    out.yaw = yaw;
    out.scale = scale;
    out.inliers = inlier_count;
    out.ref_to_cur = cv::Matx23d(a, b, out.tx, c, d, out.ty);
    const double inlier_ratio =
        (double)inlier_count / (double)std::max<size_t>(1, good.size());
    out.confidence = std::clamp(
        std::min(1.0, (double)inlier_count / 60.0) *
            (0.5 + 0.5 * inlier_ratio),
        0.0, 1.0);
    return true;
}

double MinimapOdom::rotationAngle(const cv::Mat& minimap, const cv::Mat& ref,
                                  double* response) const {
    if (response) *response = 0.0;
    cv::Mat a = toGray(minimap);
    cv::Mat b = toGray(ref);
    if (a.size() != b.size() || a.empty()) return 0.0;

    const int CW = 512;
    const double R = std::max(a.cols, a.rows) * 0.5;
    cv::Mat pa, pb;
    cv::warpPolar(a, pa, cv::Size(CW, CW),
                  cv::Point2f(a.cols / 2.0f, a.rows / 2.0f), R,
                  cv::WARP_POLAR_LINEAR);
    cv::warpPolar(b, pb, cv::Size(CW, CW),
                  cv::Point2f(b.cols / 2.0f, b.rows / 2.0f), R,
                  cv::WARP_POLAR_LINEAR);

    cv::Mat sA = pa.rowRange(CW / 4, 3 * CW / 4).clone();
    cv::Mat sB = pb.rowRange(CW / 4, 3 * CW / 4).clone();
    if (sA.empty() || sB.empty()) return 0.0;
    sA.convertTo(sA, CV_32F);
    sB.convertTo(sB, CV_32F);

    const cv::Point2d shift =
        cv::phaseCorrelate(sB, sA, cv::noArray(), response);
    double ang = shift.x * 2.0 * CV_PI / (double)CW;
    if (ang > CV_PI) ang -= 2.0 * CV_PI;
    if (ang < -CV_PI) ang += 2.0 * CV_PI;
    return ang;
}

MinimapOdomResult MinimapOdom::odometry(const cv::Mat& minimap,
                                        const cv::Mat& valid_mask) {
    MinimapOdomResult res;
    if (!have_ref_ || ref_.empty() || minimap.empty()) {
        setReference(minimap, valid_mask);
        return res;
    }

    MinimapSimilarity sim;
    if (estimateSimilarity(ref_, minimap, ref_mask_, valid_mask, sim)) {
        res.valid = true;
        res.translation_valid = true;
        res.rotation_valid = true;
        res.dx_px = sim.tx;
        res.dz_px = sim.ty;
        res.dyaw = sim.yaw;
        res.scale = sim.scale;
        res.matches = sim.matches;
        res.inliers = sim.inliers;
        res.confidence = sim.confidence;
        res.ref_to_cur = sim.ref_to_cur;
    } else {
        double response = 0.0;
        res.dyaw = rotationAngle(minimap, ref_, &response);
        res.rotation_valid = std::isfinite(res.dyaw) && response >= 0.25;
    }
    setReference(minimap, valid_mask);
    return res;
}

} // namespace slam
