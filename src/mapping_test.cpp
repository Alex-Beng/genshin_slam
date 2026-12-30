#include "slam/minimap_mapper.h"
#include "slam/pose_graph_2d.h"
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

using namespace slam;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    std::cout << "  [" << (ok ? "PASS" : "FAIL") << "] " << name;
    if (!detail.empty()) std::cout << " (" << detail << ")";
    std::cout << "\n";
    if (!ok) ++g_failures;
}

cv::Mat makeTexture(int width, int height, unsigned seed) {
    cv::RNG rng(seed);
    cv::Mat image(height, width, CV_8UC3, cv::Scalar(118, 122, 120));
    for (int i = 0; i < width * height / 180; ++i) {
        const int x = rng.uniform(0, width);
        const int y = rng.uniform(0, height);
        const int w = rng.uniform(4, 28);
        const int h = rng.uniform(3, 18);
        const cv::Scalar color(rng.uniform(20, 240), rng.uniform(20, 240),
                               rng.uniform(20, 240));
        if (i % 2 == 0) {
            cv::rectangle(image, cv::Rect(x, y, w, h), color, -1);
        } else {
            cv::circle(image, cv::Point(x, y), w / 2, color, -1);
        }
    }
    for (int i = 0; i < 250; ++i) {
        cv::line(image, cv::Point(rng.uniform(0, width), rng.uniform(0, height)),
                 cv::Point(rng.uniform(0, width), rng.uniform(0, height)),
                 cv::Scalar(rng.uniform(0, 255), rng.uniform(0, 255),
                            rng.uniform(0, 255)),
                 1);
    }
    return image;
}

MinimapObservation makeObservation(const cv::Mat& map,
                                   const cv::Point2i& character,
                                   int frame_index) {
    constexpr int kSize = 214;
    constexpr int kCenter = kSize / 2;
    MinimapObservation obs;
    obs.timestamp = (double)frame_index / 30.0;
    obs.frame_index = frame_index;
    obs.confidence = 0.92f;
    obs.detection_confidence = 0.95f;
    obs.valid = true;

    const cv::Rect roi(character.x - kCenter, character.y - kCenter, kSize,
                       kSize);
    cv::Mat raw = map(roi).clone();
    cv::Mat disk = cv::Mat::zeros(kSize, kSize, CV_8U);
    cv::circle(disk, cv::Point(kCenter, kCenter), 102, cv::Scalar(255), -1);
    obs.clean = cv::Mat::zeros(kSize, kSize, CV_8UC3);
    raw.copyTo(obs.clean, disk);
    obs.stitch_mask = disk.clone();
    obs.valid_mask = disk.clone();
    cv::circle(obs.valid_mask, cv::Point(kCenter, kCenter), 13,
               cv::Scalar(0), -1);
    obs.quality.overall = 0.92f;
    obs.quality.sharpness = 0.9f;
    obs.quality.texture = 0.9f;
    obs.quality.contrast = 0.9f;
    obs.quality.valid_fraction = 0.85f;
    obs.quality.mask_coverage = 0.15f;
    obs.quality.valid = true;
    return obs;
}

void testPoseGraph2D() {
    std::cout << "\nSE(2) pose graph\n";
    PoseGraph2D graph;
    const Eigen::Vector2d truth[4] = {
        Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(10.0, 0.0),
        Eigen::Vector2d(10.0, 10.0), Eigen::Vector2d(0.0, 10.0)};
    const Eigen::Vector2d initial[4] = {
        Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(10.7, -0.4),
        Eigen::Vector2d(10.5, 10.6), Eigen::Vector2d(-0.3, 9.6)};
    for (int i = 0; i < 4; ++i) {
        graph.addNode(SE2(SO2::exp(0.0), initial[i]));
    }
    graph.setNodeConstant(0, true);
    for (int i = 0; i < 4; ++i) {
        const int j = (i + 1) % 4;
        const Eigen::Vector2d d = truth[j] - truth[i];
        graph.addEdge(i, j, SE2(SO2::exp(0.0), d));
    }
    const double initial_chi2 = graph.getChi2();
    const bool ok = graph.optimize();
    double max_error = 0.0;
    for (int i = 0; i < 4; ++i) {
        max_error =
            std::max(max_error,
                     (graph.getNode(i).translation() - truth[i]).norm());
    }
    check(ok && graph.lastSummary().usable, "optimize square pose graph",
          graph.lastSummary().termination_type);
    check(graph.getChi2() < 1e-6,
          "pose graph chi2 converges",
          "initial=" + std::to_string(initial_chi2) +
              " final=" + std::to_string(graph.getChi2()));
    check(max_error < 1e-3, "pose graph recovers ground truth",
          "max_error=" + std::to_string(max_error));
}

void testMinimapMapping() {
    std::cout << "\nMinimap video mapping\n";
    cv::Mat map = makeTexture(1000, 1000, 202u);
    std::vector<cv::Point2i> gt;
    cv::Point2i p(500, 500);
    for (int i = 0; i < 20; ++i) {
        gt.push_back(p);
        p.x += 10;
    }
    for (int i = 0; i < 20; ++i) {
        gt.push_back(p);
        p.y += 10;
    }
    for (int i = 0; i < 20; ++i) {
        gt.push_back(p);
        p.x -= 10;
    }
    for (int i = 0; i < 20; ++i) {
        gt.push_back(p);
        p.y -= 10;
    }
    gt.push_back(p);

    MinimapMapperConfig config;
    config.keyframe_min_translation_px = 18;
    config.keyframe_max_frame_gap = 20;
    config.loop_search_radius_px = 110.0;
    config.loop_min_inliers = 30;
    MinimapMapper mapper(config);

    int valid_points = 0;
    double max_error = 0.0;
    double final_error = 0.0;
    for (int i = 0; i < (int)gt.size(); ++i) {
        MinimapObservation obs = makeObservation(map, gt[i], i);
        MinimapTrajectoryPoint point;
        if (mapper.addFrame(obs, point) && point.valid) {
            ++valid_points;
            const double truth_x = gt[i].x - gt[0].x;
            const double truth_z = gt[i].y - gt[0].y;
            const double err = std::hypot(point.x - truth_x,
                                          point.z - truth_z);
            max_error = std::max(max_error, err);
            final_error = err;
        }
    }

    check((int)mapper.trajectory().size() == (int)gt.size(),
          "trajectory keeps one point per frame");
    check(valid_points >= (int)gt.size() - 4, "most frames produce valid poses",
          "valid=" + std::to_string(valid_points) + "/" +
              std::to_string(gt.size()));
    check(max_error < 12.0, "trajectory tracks synthetic map",
          "max_error_px=" + std::to_string(max_error));
    check(final_error < 10.0, "closed loop returns near start",
          "final_error_px=" + std::to_string(final_error));
    check(mapper.keyframes().size() >= 10, "keyframes selected",
          "count=" + std::to_string(mapper.keyframes().size()));
    check(mapper.loopClosureCount() >= 1, "loop closure detected",
          "loops=" + std::to_string(mapper.loopClosureCount()));
    check(mapper.poseGraphOptimizations() >= 1,
          "pose graph optimized",
          "optimizations=" +
              std::to_string(mapper.poseGraphOptimizations()));

    MinimapMapData map_data;
    const bool map_ok = mapper.buildMap(map_data);
    check(map_ok && !map_data.texture.empty() && !map_data.mask.empty(),
          "stitch local map texture");
    check(map_data.width > 300 && map_data.height > 300,
          "stitched map covers trajectory",
          "size=" + std::to_string(map_data.width) + "x" +
              std::to_string(map_data.height));
    const double coverage =
        (double)cv::countNonZero(map_data.mask) /
        (double)(map_data.width * map_data.height);
    check(coverage > 0.35 && coverage <= 1.0, "stitched mask coverage",
          "coverage=" + std::to_string(coverage));
}

} // namespace

int main() {
    testPoseGraph2D();
    testMinimapMapping();
    std::cout << "\n";
    if (g_failures == 0) {
        std::cout << "All mapping checks passed.\n";
        return 0;
    }
    std::cout << g_failures << " mapping check(s) FAILED.\n";
    return 1;
}
