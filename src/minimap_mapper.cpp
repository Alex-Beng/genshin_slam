#include "slam/minimap_mapper.h"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

namespace slam {

namespace {

Matrix3 odometryInfo() {
    Matrix3 info = Matrix3::Zero();
    info.diagonal() << 0.25, 0.25, 400.0;
    return info;
}

Matrix3 loopInfo() {
    Matrix3 info = Matrix3::Zero();
    info.diagonal() << 0.50, 0.50, 250.0;
    return info;
}

cv::Matx23d transformToAffine(const SE2& T, double origin_x,
                              double origin_z) {
    const Eigen::Matrix2d R = T.rotationMatrix();
    const Eigen::Vector2d t = T.translation();
    return cv::Matx23d(R(0, 0), R(0, 1), t(0) - origin_x,
                       R(1, 0), R(1, 1), t(1) - origin_z);
}

cv::Point2f playerCenterInCrop(const MinimapObservation& observation) {
    const cv::Point2f fallback(observation.clean.cols * 0.5f,
                               observation.clean.rows * 0.5f);
    if (observation.region.roi.width <= 0 ||
        observation.region.roi.height <= 0) {
        return fallback;
    }
    const cv::Point2f center(
        observation.region.center.x - (float)observation.region.roi.x,
        observation.region.center.y - (float)observation.region.roi.y);
    if (!std::isfinite(center.x) || !std::isfinite(center.y) ||
        center.x < 0.0f || center.y < 0.0f ||
        center.x > (float)(observation.clean.cols - 1) ||
        center.y > (float)(observation.clean.rows - 1)) {
        return fallback;
    }
    return center;
}

} // namespace

MinimapMapper::MinimapMapper(MinimapMapperConfig config)
    : config_(config) {}

void MinimapMapper::reset() {
    odom_.reset();
    last_odom_ = MinimapOdomResult{};
    graph_ = PoseGraph2D();
    keyframes_.clear();
    trajectory_.clear();
    have_pose_ = false;
    have_prev_clean_ = false;
    T_current_ = SE2();
    last_center_ = cv::Point2f();
    last_yaw_ = 0.0;
    segment_id_ = 0;
    lost_streak_ = 0;
    loop_closures_ = 0;
    graph_optimizations_ = 0;
}

SE2 MinimapMapper::inverseSimilarity(const MinimapOdomResult& odom) {
    MinimapSimilarity sim;
    sim.valid = odom.valid;
    sim.tx = odom.dx_px;
    sim.ty = odom.dz_px;
    sim.yaw = odom.dyaw;
    sim.scale = odom.scale;
    return inverseSimilarity(sim);
}

SE2 MinimapMapper::inverseSimilarity(const MinimapSimilarity& sim) {
    const double c = std::cos(sim.yaw);
    const double s = std::sin(sim.yaw);
    const double inv_scale = 1.0 / std::max(0.5, sim.scale);
    const Eigen::Vector2d t(sim.tx, sim.ty);
    const Eigen::Vector2d rotated(c * t.x() + s * t.y(),
                                  -s * t.x() + c * t.y());
    return SE2(SO2::exp(-sim.yaw), -rotated * inv_scale);
}

Eigen::Vector2d MinimapMapper::characterCenter(const SE2& T,
                                               const cv::Point2f& center) {
    return T * Eigen::Vector2d(center.x, center.y);
}

double MinimapMapper::updateYaw(const MinimapObservation& observation,
                                const SE2& T_frame_to_map,
                                double fallback) const {
    if (config_.use_player_marker_yaw && observation.player.valid &&
        observation.player.confidence >= 0.25f) {
        return observation.player.yaw + T_frame_to_map.so2().log();
    }
    return fallback;
}

bool MinimapMapper::shouldAddKeyframe(
    const MinimapObservation& observation, const SE2& T_current) const {
    if (keyframes_.empty()) return true;
    if ((int)keyframes_.size() >= config_.max_keyframes) return false;
    const KeyframeData& last = keyframes_.back();
    const SE2 relative = last.keyframe.T_map_from_frame.inverse() * T_current;
    const double translation = relative.translation().norm();
    const double rotation = std::abs(relative.so2().log());
    if (translation >= (double)config_.keyframe_min_translation_px ||
        rotation >= config_.keyframe_min_rotation_rad) {
        return true;
    }
    if (observation.frame_index >= 0 && last.keyframe.frame_index >= 0 &&
        observation.frame_index - last.keyframe.frame_index >=
            config_.keyframe_max_frame_gap) {
        return true;
    }
    return false;
}

void MinimapMapper::optimizePoseGraph() {
    if (!config_.enable_pose_graph || graph_.numNodes() < 2) return;
    PoseGraph2DOptions options;
    options.max_iterations = 50;
    if (!graph_.optimize(options)) return;
    ++graph_optimizations_;
    for (int i = 0; i < (int)keyframes_.size(); ++i) {
        keyframes_[i].keyframe.T_map_from_frame = graph_.getNode(i);
    }
    if (!keyframes_.empty()) {
        T_current_ = keyframes_.back().keyframe.T_map_from_frame;
    }
}

void MinimapMapper::detectLoopClosure(int current_keyframe) {
    if (!config_.enable_loop_closure || current_keyframe < 0 ||
        current_keyframe >= (int)keyframes_.size()) {
        return;
    }

    const KeyframeData& current = keyframes_[current_keyframe];
    const Eigen::Vector2d current_pos =
        characterCenter(current.keyframe.T_map_from_frame,
                        current.keyframe.frame_center);
    std::vector<std::pair<double, int>> candidates;
    const int oldest = std::max(0, current_keyframe - 120);
    for (int j = current_keyframe - config_.loop_min_keyframe_gap;
         j >= oldest; --j) {
        const Eigen::Vector2d p =
            characterCenter(keyframes_[j].keyframe.T_map_from_frame,
                            keyframes_[j].keyframe.frame_center);
        const double distance = (p - current_pos).norm();
        if (distance <= config_.loop_search_radius_px) {
            candidates.emplace_back(distance, j);
        }
    }
    std::sort(candidates.begin(), candidates.end());
    if (candidates.size() > 30) candidates.resize(30);

    int best_candidate = -1;
    int best_inliers = 0;
    SE2 best_measurement;
    for (const auto& entry : candidates) {
        const int j = entry.second;
        MinimapSimilarity sim;
        if (!odom_.estimateSimilarity(keyframes_[j].clean, current.clean,
                                      keyframes_[j].valid_mask,
                                      current.valid_mask, sim)) {
            continue;
        }
        if (!sim.valid || sim.inliers < config_.loop_min_inliers ||
            sim.inliers <= best_inliers) {
            continue;
        }
        const SE2 measured = inverseSimilarity(sim);
        const SE2 predicted =
            keyframes_[j].keyframe.T_map_from_frame.inverse() *
            current.keyframe.T_map_from_frame;
        const SE2 error = predicted.inverse() * measured;
        if (error.translation().norm() >
                config_.loop_max_translation_error_px ||
            std::abs(error.so2().log()) >
                config_.loop_max_rotation_error_rad) {
            continue;
        }
        best_candidate = j;
        best_inliers = sim.inliers;
        best_measurement = measured;
    }

    if (best_candidate < 0) return;
    graph_.addEdge(best_candidate, current_keyframe, best_measurement,
                   loopInfo());
    keyframes_[best_candidate].keyframe.loop_closure = true;
    keyframes_[current_keyframe].keyframe.loop_closure = true;
    ++loop_closures_;
    optimizePoseGraph();
}

void MinimapMapper::addKeyframe(const MinimapObservation& observation,
                                const cv::Point2f& center, double confidence) {
    if (keyframes_.empty()) {
        KeyframeData data;
        data.keyframe.id = 0;
        data.keyframe.frame_index = observation.frame_index;
        data.keyframe.timestamp = observation.timestamp;
        data.keyframe.T_map_from_frame = T_current_;
        data.keyframe.frame_center = center;
        data.keyframe.confidence = confidence;
        data.clean = observation.clean.clone();
        data.valid_mask = observation.valid_mask.clone();
        data.stitch_mask = observation.stitch_mask.clone();
        keyframes_.push_back(data);
        const int node = graph_.addNode(T_current_);
        graph_.setNodeConstant(node, true);
        return;
    }

    const KeyframeData& last = keyframes_.back();
    MinimapSimilarity sim;
    if (odom_.estimateSimilarity(last.clean, observation.clean,
                                 last.valid_mask, observation.valid_mask,
                                 sim) &&
        sim.valid && sim.inliers >= 12) {
        const SE2 direct =
            last.keyframe.T_map_from_frame * inverseSimilarity(sim);
        const SE2 diff = T_current_.inverse() * direct;
        if (diff.translation().norm() <= 30.0 &&
            std::abs(diff.so2().log()) <= 0.35) {
            T_current_ = direct;
        }
    }

    const SE2 relative =
        last.keyframe.T_map_from_frame.inverse() * T_current_;
    const int node = graph_.addNode(T_current_);
    graph_.addEdge(last.keyframe.id, node, relative, odometryInfo());

    KeyframeData data;
    data.keyframe.id = node;
    data.keyframe.frame_index = observation.frame_index;
    data.keyframe.timestamp = observation.timestamp;
    data.keyframe.T_map_from_frame = T_current_;
    data.keyframe.frame_center = center;
    data.keyframe.confidence = confidence;
    data.clean = observation.clean.clone();
    data.valid_mask = observation.valid_mask.clone();
    data.stitch_mask = observation.stitch_mask.clone();
    keyframes_.push_back(data);

    detectLoopClosure((int)keyframes_.size() - 1);
}

bool MinimapMapper::addFrame(const MinimapObservation& observation,
                             MinimapTrajectoryPoint& point) {
    point = MinimapTrajectoryPoint{};
    point.timestamp = observation.timestamp;
    point.frame_index = observation.frame_index;
    point.segment_id = (uint32_t)segment_id_;
    if (have_pose_) {
        const Eigen::Vector2d pos =
            characterCenter(T_current_, last_center_);
        point.x = pos.x();
        point.z = pos.y();
    }
    point.yaw = last_yaw_;

    const bool observation_ok =
        observation.valid && !observation.clean.empty() &&
        !observation.valid_mask.empty() && !observation.stitch_mask.empty();
    if (!observation_ok) {
        last_odom_ = MinimapOdomResult{};
        ++lost_streak_;
        if (lost_streak_ == config_.lost_frames_for_new_segment) {
            ++segment_id_;
        }
        if (lost_streak_ >= config_.lost_frames_for_reset) {
            odom_.reset();
            have_prev_clean_ = false;
        }
        point.segment_id = (uint32_t)segment_id_;
        point.valid = false;
        point.confidence = 0.0f;
        if ((int)trajectory_.size() < max_trajectory_points_) {
            trajectory_.push_back(point);
        }
        return false;
    }

    const cv::Point2f center = playerCenterInCrop(observation);
    last_center_ = center;
    if (!have_pose_) {
        T_current_ = SE2(SO2::exp(0.0),
                         Eigen::Vector2d(-center.x, -center.y));
        have_pose_ = true;
        have_prev_clean_ = true;
        lost_streak_ = 0;
        odom_.setReference(observation.clean, observation.valid_mask);
        point.segment_id = (uint32_t)segment_id_;
        point.x = 0.0;
        point.z = 0.0;
        point.yaw = updateYaw(observation, T_current_, last_yaw_);
        point.confidence =
            std::clamp(observation.confidence * 0.8f, 0.1f, 0.9f);
        point.valid = true;
        last_yaw_ = point.yaw;
        addKeyframe(observation, center, point.confidence);
        trajectory_.push_back(point);
        return true;
    }

    if (!have_prev_clean_) {
        odom_.setReference(observation.clean, observation.valid_mask);
        have_prev_clean_ = true;
        lost_streak_ = 0;
        const Eigen::Vector2d pos = characterCenter(T_current_, center);
        point.x = pos.x();
        point.z = pos.y();
        point.yaw = last_yaw_;
        point.valid = false;
        point.confidence = 0.0f;
        trajectory_.push_back(point);
        return false;
    }

    last_odom_ = odom_.odometry(observation.clean, observation.valid_mask);
    const bool odom_ok =
        last_odom_.valid &&
        last_odom_.confidence >= config_.odom_min_confidence;
    const bool step_ok =
        odom_ok &&
        std::hypot(last_odom_.dx_px, last_odom_.dz_px) <=
            config_.max_step_translation_px &&
        std::abs(last_odom_.dyaw) <= config_.max_step_rotation_rad;

    if (!step_ok) {
        ++lost_streak_;
        if (lost_streak_ >= config_.lost_frames_for_new_segment) {
            ++segment_id_;
        }
        if (lost_streak_ >= config_.lost_frames_for_reset) {
            odom_.reset();
            have_prev_clean_ = false;
        }
        point.segment_id = (uint32_t)segment_id_;
        point.valid = false;
        point.confidence = 0.0f;
        const Eigen::Vector2d pos = characterCenter(T_current_, center);
        point.x = pos.x();
        point.z = pos.y();
        point.yaw = last_yaw_;
        if ((int)trajectory_.size() < max_trajectory_points_) {
            trajectory_.push_back(point);
        }
        return false;
    }

    T_current_ = T_current_ * inverseSimilarity(last_odom_);
    lost_streak_ = 0;
    point.segment_id = (uint32_t)segment_id_;
    point.valid = true;
    point.confidence =
        std::clamp(0.55 * observation.confidence +
                       0.45 * last_odom_.confidence,
                   0.0, 1.0);
    point.yaw = updateYaw(observation, T_current_, last_yaw_);

    if (shouldAddKeyframe(observation, T_current_)) {
        addKeyframe(observation, center, point.confidence);
    }

    const Eigen::Vector2d pos = characterCenter(T_current_, center);
    point.x = pos.x();
    point.z = pos.y();
    point.yaw = updateYaw(observation, T_current_, point.yaw);
    last_yaw_ = point.yaw;
    if ((int)trajectory_.size() < max_trajectory_points_) {
        trajectory_.push_back(point);
    }
    return true;
}

std::vector<MinimapKeyframe> MinimapMapper::keyframes() const {
    std::vector<MinimapKeyframe> result;
    result.reserve(keyframes_.size());
    for (const auto& data : keyframes_) result.push_back(data.keyframe);
    return result;
}

bool MinimapMapper::buildMap(MinimapMapData& map) const {
    map = MinimapMapData{};
    if (keyframes_.empty()) return false;

    double min_x = std::numeric_limits<double>::max();
    double min_z = std::numeric_limits<double>::max();
    double max_x = -std::numeric_limits<double>::max();
    double max_z = -std::numeric_limits<double>::max();
    for (const auto& data : keyframes_) {
        const int w = data.clean.cols;
        const int h = data.clean.rows;
        const cv::Point2f corners[4] = {
            cv::Point2f(0.0f, 0.0f), cv::Point2f((float)w, 0.0f),
            cv::Point2f(0.0f, (float)h), cv::Point2f((float)w, (float)h)};
        for (const auto& c : corners) {
            const Eigen::Vector2d g =
                data.keyframe.T_map_from_frame *
                Eigen::Vector2d(c.x, c.y);
            min_x = std::min(min_x, g.x());
            min_z = std::min(min_z, g.y());
            max_x = std::max(max_x, g.x());
            max_z = std::max(max_z, g.y());
        }
    }

    constexpr double kMargin = 8.0;
    min_x -= kMargin;
    min_z -= kMargin;
    max_x += kMargin;
    max_z += kMargin;
    const int desired_w = std::max(1, (int)std::ceil(max_x - min_x));
    const int desired_h = std::max(1, (int)std::ceil(max_z - min_z));
    const int width = std::min(desired_w, std::max(1, config_.max_texture_dim));
    const int height = std::min(desired_h, std::max(1, config_.max_texture_dim));
    map.truncated = width < desired_w || height < desired_h;
    map.origin_x = min_x;
    map.origin_z = min_z;
    map.width = width;
    map.height = height;

    cv::Mat texture = cv::Mat::zeros(height, width, CV_8UC3);
    cv::Mat weight = cv::Mat::zeros(height, width, CV_16UC1);
    const cv::Rect canvas_rect(0, 0, width, height);

    for (const auto& data : keyframes_) {
        cv::Matx23d affine =
            transformToAffine(data.keyframe.T_map_from_frame, map.origin_x,
                              map.origin_z);
        const int w = data.clean.cols;
        const int h = data.clean.rows;
        double kmin_x = std::numeric_limits<double>::max();
        double kmin_z = std::numeric_limits<double>::max();
        double kmax_x = -std::numeric_limits<double>::max();
        double kmax_z = -std::numeric_limits<double>::max();
        const cv::Point2f corners[4] = {
            cv::Point2f(0.0f, 0.0f), cv::Point2f((float)w, 0.0f),
            cv::Point2f(0.0f, (float)h), cv::Point2f((float)w, (float)h)};
        for (const auto& c : corners) {
            const double x = affine(0, 0) * c.x + affine(0, 1) * c.y +
                             affine(0, 2);
            const double z = affine(1, 0) * c.x + affine(1, 1) * c.y +
                             affine(1, 2);
            kmin_x = std::min(kmin_x, x);
            kmin_z = std::min(kmin_z, z);
            kmax_x = std::max(kmax_x, x);
            kmax_z = std::max(kmax_z, z);
        }
        const cv::Rect roi =
            cv::Rect((int)std::floor(kmin_x), (int)std::floor(kmin_z),
                     (int)std::ceil(kmax_x - kmin_x) + 1,
                     (int)std::ceil(kmax_z - kmin_z) + 1) &
            canvas_rect;
        if (roi.empty()) continue;

        cv::Matx23d affine_roi = affine;
        affine_roi(0, 2) -= roi.x;
        affine_roi(1, 2) -= roi.y;
        cv::Mat warped, warped_mask;
        cv::warpAffine(data.clean, warped, cv::Mat(affine_roi), roi.size(),
                       cv::INTER_LINEAR, cv::BORDER_CONSTANT,
                       cv::Scalar(0, 0, 0));
        cv::warpAffine(data.stitch_mask, warped_mask, cv::Mat(affine_roi),
                       roi.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT,
                       cv::Scalar(0));

        const int confidence_q =
            (int)std::round(std::clamp(data.keyframe.confidence, 0.25, 1.0) *
                            255.0);
        for (int y = 0; y < roi.height; ++y) {
            const uchar* src = warped.ptr<uchar>(y);
            const uchar* mask = warped_mask.ptr<uchar>(y);
            uchar* dst = texture.ptr<uchar>(roi.y + y) + roi.x * 3;
            ushort* wrow = weight.ptr<ushort>(roi.y + y) + roi.x;
            for (int x = 0; x < roi.width; ++x) {
                const int alpha =
                    ((int)mask[x] * confidence_q + 127) / 255;
                if (alpha <= 0) continue;
                const int old_w = wrow[x];
                const int new_w = std::min(65535, old_w + alpha);
                if (new_w <= 0) continue;
                const int src_off = x * 3;
                for (int c = 0; c < 3; ++c) {
                    dst[src_off + c] = (uchar)std::clamp(
                        (dst[src_off + c] * old_w +
                         src[src_off + c] * alpha) /
                            new_w,
                        0, 255);
                }
                wrow[x] = (ushort)new_w;
            }
        }
        ++map.keyframes_stitched;
    }

    map.texture = texture;
    map.mask = cv::Mat::zeros(height, width, CV_8U);
    for (int y = 0; y < height; ++y) {
        const ushort* wrow = weight.ptr<ushort>(y);
        uchar* mrow = map.mask.ptr<uchar>(y);
        for (int x = 0; x < width; ++x) {
            if (wrow[x] > 0) mrow[x] = 255;
        }
    }
    return map.keyframes_stitched > 0;
}

bool MinimapMapper::saveMap(const std::string& texture_path,
                            const std::string& mask_path) const {
    MinimapMapData map;
    if (!buildMap(map)) return false;
    if (!cv::imwrite(texture_path, map.texture)) return false;
    if (!mask_path.empty() && !cv::imwrite(mask_path, map.mask)) return false;
    return true;
}

} // namespace slam
