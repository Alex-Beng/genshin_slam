#include "slam/minimap_mapper.h"
#include "slam/minimap_pipeline.h"
#include "slam/sim/camera_renderer.h"
#include "slam/sim/minimap_renderer.h"
#include "slam/sim/sim_json.h"
#include "slam/sim/sim_noise.h"
#include "slam/sim/sim_scenario.h"
#include "slam/sim/sim_trajectory.h"
#include "slam/sim/sim_world.h"
#include "slam/sim/ui_renderer.h"
#include "slam/vo_frontend.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace slam;
using namespace slam::sim;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    std::cout << "  [" << (ok ? "PASS" : "FAIL") << "] " << name;
    if (!detail.empty()) std::cout << " (" << detail << ")";
    std::cout << "\n";
    if (!ok) ++g_failures;
}

double wrapAngle(double angle) {
    constexpr double pi = 3.14159265358979323846;
    angle = std::fmod(angle + pi, 2.0 * pi);
    if (angle < 0.0) angle += 2.0 * pi;
    return angle - pi;
}

double rotationResidual(const Matrix3& a, const Matrix3& b) {
    return (a.transpose() * b - Matrix3::Identity()).norm();
}

struct ErrorStats {
    int count = 0;
    double rmse = 0.0;
    double max = 0.0;
    double final = 0.0;
};

void testTrajectories() {
    std::cout << "\nTrajectory and extrinsic contract\n";
    const SE3 T_mc = makeCameraExtrinsic(SimCameraMount{});

    for (const std::string& kind :
         {"straight", "circle", "loop", "figure8", "stop_turn", "teleport"}) {
        SimTrajectoryConfig config;
        config.kind = kind;
        config.fps = 10.0;
        config.duration = 0.0;
        config.speed = 4.0;
        config.start_x = -8.0;
        config.start_z = 0.0;
        config.start_yaw = 1.5707963267948966;
        config.radius = 8.0;
        config.side_length = 14.0;
        config.corner_radius = 1.5;
        if (kind == "straight") config.duration = 2.0;
        if (kind == "teleport") {
            config.duration = 5.0;
            config.teleport_time = 2.0;
        }
        const std::vector<SimPose> poses = generateTrajectory(config, T_mc);
        bool finite = true;
        double max_translation = 0.0;
        double max_rotation = 0.0;
        double last_t = -1.0;
        bool monotonic = true;
        bool has_segment_1 = false;
        for (const SimPose& pose : poses) {
            if (!pose.T_mw.translation().allFinite() ||
                !pose.T_cw.translation().allFinite() ||
                !std::isfinite(pose.timestamp)) {
                finite = false;
            }
            if (pose.timestamp < last_t) monotonic = false;
            last_t = pose.timestamp;
            const SE3 product = pose.T_cw * pose.T_mc;
            max_translation =
                std::max(max_translation,
                         (pose.T_mw.translation() -
                          product.translation()).norm());
            max_rotation =
                std::max(max_rotation,
                         rotationResidual(pose.T_mw.rotationMatrix(),
                                          product.rotationMatrix()));
            if (pose.segment_id == 1) has_segment_1 = true;
        }
        check(poses.size() >= 2 && finite, kind + " pose stream",
              "frames=" + std::to_string(poses.size()));
        check(monotonic, kind + " monotonic timestamps");
        check(max_translation < 1e-9 && max_rotation < 1e-9,
              kind + " T_mw == T_cw * T_mc",
              "t=" + std::to_string(max_translation) +
                  " r=" + std::to_string(max_rotation));
        if (kind == "teleport") {
            check(has_segment_1, "teleport segment switch");
        }
        if (kind == "loop") {
            const Eigen::Vector3d start = poses.front().T_mw.translation();
            const Eigen::Vector3d end = poses.back().T_mw.translation();
            check(std::hypot(end.x() - start.x(), end.z() - start.z()) < 0.8,
                  "loop returns near start",
                  "err=" + std::to_string(
                               std::hypot(end.x() - start.x(),
                                          end.z() - start.z())));
        }
        if (kind == "circle") {
            double max_radius_error = 0.0;
            for (const SimPose& pose : poses) {
                const Eigen::Vector3d p = pose.T_mw.translation();
                max_radius_error =
                    std::max(max_radius_error,
                             std::abs(std::hypot(p.x(), p.z()) - 8.0));
            }
            check(max_radius_error < 1e-3, "circle radius",
                  "err=" + std::to_string(max_radius_error));
        }
    }

    SimTrajectoryConfig jump;
    jump.kind = "straight";
    jump.fps = 20.0;
    jump.duration = 2.0;
    jump.jump_time = 1.0;
    jump.jump_duration = 0.5;
    jump.jump_height = 1.5;
    const auto jump_poses = generateTrajectory(jump, T_mc);
    double max_y = 0.0;
    for (const SimPose& pose : jump_poses) {
        max_y = std::max(max_y, pose.T_mw.translation().y());
    }
    check(max_y > 1.4 && max_y <= 1.5001, "jump height profile",
          "max_y=" + std::to_string(max_y));
}

void testMinimapPipeline() {
    std::cout << "\nWorld and minimap detection/cleanup\n";
    SimWorldConfig world_config;
    SimWorld world(world_config);
    check(world.widthPx() >= 512 && world.heightPx() >= 512,
          "procedural world map", std::to_string(world.widthPx()) + "x" +
                                      std::to_string(world.heightPx()));
    check(world.objects().size() > 20, "world contains semantic objects",
          "objects=" + std::to_string(world.objects().size()));
    check(cv::countNonZero(world.obstacleMask()) > 1000,
          "obstacle mask populated");

    MinimapRenderConfig mm_config;
    mm_config.frame_width = 1280;
    mm_config.frame_height = 720;
    MinimapRenderer renderer(mm_config);
    const SE3 T_mc = makeCameraExtrinsic(SimCameraMount{});

    SimTrajectoryConfig traj;
    traj.kind = "straight";
    traj.fps = 20.0;
    traj.duration = 0.5;
    traj.start_x = -6.0;
    traj.start_z = 0.0;
    traj.start_yaw = 0.85;
    const auto poses = generateTrajectory(traj, T_mc);
    MinimapRenderOptions options;
    MinimapRender render;
    check(renderer.render(world, poses.front(), options, render),
          "render minimap crop");
    cv::Mat frame(720, 1280, CV_8UC3, cv::Scalar(72, 78, 76));
    renderer.pasteInto(render, frame);

    MinimapPipeline pipeline;
    MinimapObservation observation;
    const bool observed = pipeline.observe(frame, 0.0, 0, observation);
    check(observed && observation.valid, "MinimapPipeline observes simulator",
          "det=" + std::to_string(observation.detection_confidence) +
              " quality=" + std::to_string(observation.quality.overall) +
              " inliers=" + std::to_string(observation.player.confidence));
    check(observation.region.valid &&
              std::abs(observation.region.center.x - 112.0f) < 3.0f &&
              std::abs(observation.region.center.y - 82.67f) < 3.0f,
          "detected minimap center",
          "c=" + std::to_string(observation.region.center.x) + "," +
              std::to_string(observation.region.center.y));
    check(observation.player.valid, "player arrow detected");
    const double yaw_error =
        std::abs(wrapAngle(observation.player.yaw - yawFromSE3(poses.front().T_mw)));
    check(yaw_error < 0.22, "player yaw recoverable",
          "err=" + std::to_string(yaw_error) +
              " rad, yaw=" + std::to_string(observation.player.yaw));

    // Follow-view render should look different and still detect.
    MinimapRenderOptions follow = options;
    follow.mode = MinimapViewMode::Follow;
    MinimapRender follow_render;
    renderer.render(world, poses.back(), follow, follow_render);
    cv::Mat follow_frame(720, 1280, CV_8UC3, cv::Scalar(72, 78, 76));
    renderer.pasteInto(follow_render, follow_frame);
    MinimapObservation follow_obs;
    const bool follow_ok =
        pipeline.observe(follow_frame, 0.5, 10, follow_obs);
    check(follow_ok && follow_obs.valid, "follow-view minimap observable",
          "det=" + std::to_string(follow_obs.detection_confidence) +
              " player=" + std::to_string(follow_obs.player.confidence));
}

ErrorStats runMinimapMapping(const SimWorld& world, const SimPose& anchor,
                             const std::string& kind, int& valid_frames,
                             int& total_frames, int& loop_closures) {
    SimTrajectoryConfig traj;
    traj.kind = kind;
    traj.fps = 15.0;
    traj.duration = 0.0;
    traj.speed = 4.0;
    traj.center_x = 0.0;
    traj.center_z = 0.0;
    traj.radius = 8.0;
    traj.side_length = 14.0;
    traj.corner_radius = 1.5;
    if (kind == "straight") {
        traj.fps = 12.0;
        traj.duration = 3.0;
        traj.start_x = -8.0;
        traj.start_z = 0.0;
        traj.start_yaw = 1.5707963267948966;
    }
    const SE3 T_mc = makeCameraExtrinsic(SimCameraMount{});
    const auto poses = generateTrajectory(traj, T_mc);
    MinimapRenderConfig mm_config;
    mm_config.frame_width = 1280;
    mm_config.frame_height = 720;
    MinimapRenderer renderer(mm_config);
    MinimapPipeline pipeline;
    MinimapMapperConfig mapper_config;
    mapper_config.enable_loop_closure = true;
    mapper_config.enable_pose_graph = true;
    MinimapMapper mapper(mapper_config);

    ErrorStats stats;
    double sum_sq = 0.0;
    double max_err = 0.0;
    double final_err = 0.0;
    double anchor_x = 0.0;
    double anchor_z = 0.0;
    bool have_anchor = false;
    cv::Mat frame(720, 1280, CV_8UC3);
    for (size_t i = 0; i < poses.size(); ++i) {
        frame.setTo(cv::Scalar(70, 78, 74));
        MinimapRenderOptions options;
        MinimapRender minimap;
        renderer.render(world, poses[i], options, minimap);
        renderer.pasteInto(minimap, frame);
        MinimapObservation observation;
        pipeline.observe(frame, poses[i].timestamp, (int)i, observation);
        MinimapTrajectoryPoint point;
        const bool ok = mapper.addFrame(observation, point);
        if (!ok || !point.valid) continue;
        ++stats.count;
        ++valid_frames;
        const Eigen::Vector3d truth = poses[i].T_mw.translation();
        if (!have_anchor) {
            have_anchor = true;
            anchor_x = truth.x();
            anchor_z = truth.z();
        }
        const double exp_x = (truth.x() - anchor_x) * minimap.px_per_m;
        const double exp_z = (truth.z() - anchor_z) * minimap.px_per_m;
        const double err = std::hypot(point.x - exp_x, point.z - exp_z);
        sum_sq += err * err;
        max_err = std::max(max_err, err);
        final_err = err;
    }
    if (stats.count > 0) {
        stats.rmse = std::sqrt(sum_sq / stats.count);
        stats.max = max_err;
        stats.final = final_err;
    }
    total_frames = (int)poses.size();
    loop_closures = mapper.loopClosureCount();
    (void)anchor;
    return stats;
}

void testMinimapMapping() {
    std::cout << "\nMinimap mapping acceptance\n";
    SimWorldConfig config;
    SimWorld world(config);
    const SE3 T_mc = makeCameraExtrinsic(SimCameraMount{});

    int valid = 0, total = 0, loops = 0;
    SimPose unused;
    ErrorStats straight =
        runMinimapMapping(world, unused, "straight", valid, total, loops);
    check(straight.count > total * 8 / 10, "straight mapping valid frames",
          std::to_string(straight.count) + "/" + std::to_string(total));
    check(straight.rmse < 1.0, "straight minimap RMSE < 1 px",
          "rmse=" + std::to_string(straight.rmse) +
              " max=" + std::to_string(straight.max) +
              " final=" + std::to_string(straight.final));

    valid = 0;
    total = 0;
    loops = 0;
    ErrorStats loop =
        runMinimapMapping(world, unused, "loop", valid, total, loops);
    check(loop.count > total * 8 / 10, "loop mapping valid frames",
          std::to_string(loop.count) + "/" + std::to_string(total));
    check(loop.rmse < 1.0, "loop minimap RMSE < 1 px",
          "rmse=" + std::to_string(loop.rmse) +
              " max=" + std::to_string(loop.max));
    check(loop.final < 2.0, "loop final error < 2 px",
          "final=" + std::to_string(loop.final));
    std::cout << "  [INFO] loop closures=" << loops << "\n";
    (void)T_mc;
}

void testCameraAndVO() {
    std::cout << "\n3D camera rendering and VO\n";
    SimWorldConfig world_config;
    world_config.world_px_per_m = 16.0;
    SimWorld world(world_config);
    SimCameraRenderConfig camera_config;
    camera_config.width = 640;
    camera_config.height = 360;
    camera_config.fx = 400.0;
    camera_config.fy = 400.0;
    camera_config.cx = 320.0;
    camera_config.cy = 180.0;
    camera_config.render_semantic = false;
    Camera3DRenderer renderer(camera_config);

    SimTrajectoryConfig traj;
    traj.kind = "straight";
    traj.fps = 10.0;
    traj.duration = 2.5;
    traj.speed = 4.0;
    traj.start_x = -8.0;
    traj.start_z = 0.0;
    traj.start_yaw = 1.5707963267948966;
    const SE3 T_mc = makeCameraExtrinsic(SimCameraMount{});
    const auto poses = generateTrajectory(traj, T_mc);

    CameraRender first;
    const bool rendered = renderer.render(world, poses.front(), first);
    check(rendered && !first.rgb.empty() && first.depth.rows == 360,
          "camera render output");
    double depth_sum = 0.0;
    int depth_count = 0;
    for (int y = 0; y < first.depth.rows; y += 8) {
        const float* row = first.depth.ptr<float>(y);
        for (int x = 0; x < first.depth.cols; x += 8) {
            if (row[x] > 0.0f) {
                depth_sum += row[x];
                ++depth_count;
            }
        }
    }
    check(depth_count > 100 && depth_sum / depth_count > 1.0,
          "ground depth populated",
          "pixels=" + std::to_string(depth_count));

    Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
    K(0, 0) = camera_config.fx;
    K(1, 1) = camera_config.fy;
    K(0, 2) = camera_config.cx;
    K(1, 2) = camera_config.cy;
    VOFrontend vo(K, 1500);
    SE3 accumulated;
    int tracked = 0;
    long inlier_sum = 0;
    for (size_t i = 0; i < poses.size(); ++i) {
        CameraRender render;
        renderer.render(world, poses[i], render);
        const SE3 delta = vo.processFrame(render.rgb);
        accumulated = accumulated * delta;
        if (vo.inlierCount() >= 8) {
            ++tracked;
            inlier_sum += vo.inlierCount();
        }
    }
    const Eigen::Vector3d t = accumulated.translation();
    const int mean_inliers = tracked > 0 ? (int)(inlier_sum / tracked) : 0;
    check(tracked >= (int)poses.size() * 2 / 3,
          "VO tracking ratio",
          std::to_string(tracked) + "/" + std::to_string(poses.size()));
    check(mean_inliers >= 15, "VO mean inliers",
          "mean=" + std::to_string(mean_inliers));
    check(t.z() > 0.2 && std::abs(t.x()) < std::abs(t.z()) * 0.5,
          "VO forward direction",
          "t=[" + std::to_string(t.x()) + "," + std::to_string(t.y()) +
              "," + std::to_string(t.z()) + "]");
}

void testNoiseAndJson() {
    std::cout << "\nNoise model and JSON utilities\n";
    SimNoiseConfig config = makeNoisePreset(NoiseLevel::Medium, 123u);
    SimNoiseModel model(config);
    MinimapRenderConfig mm;
    const FrameNoiseState a = model.sample(10, 1.0, mm);
    const FrameNoiseState b = model.sample(10, 1.0, mm);
    check(a.observed_timestamp == b.observed_timestamp &&
              a.minimap_offset == b.minimap_offset &&
              a.minimap_scale == b.minimap_scale,
          "deterministic noise sampling");

    cv::Mat image(180, 320, CV_8UC3);
    cv::randu(image, 0, 255);
    cv::Mat original = image.clone();
    model.applyNoise(image, 10, 1);
    model.applyCompression(image, 10, 1);
    double diff = cv::norm(image, original, cv::NORM_L1);
    check(diff > 1000.0, "noise/compression changes frame",
          "l1=" + std::to_string(diff));
    cv::Mat undistorted = original.clone();
    const FrameNoiseState clean{};
    model.drawMinimapDegradations(undistorted, clean, cv::Point2f(160, 90),
                                  50.0f);
    check(cv::norm(undistorted, original, cv::NORM_L1) == 0.0,
          "no degradation when state is clean");

    SimNoiseConfig other_config = makeNoisePreset(NoiseLevel::Medium, 124u);
    SimNoiseModel other_model(other_config);
    cv::Mat image_a = original.clone();
    cv::Mat image_b = original.clone();
    model.applyNoise(image_a, 10, 1);
    other_model.applyNoise(image_b, 10, 1);
    check(cv::norm(image_a, image_b, cv::NORM_L1) > 1000.0,
          "noise seed changes pixels",
          "l1=" +
              std::to_string(cv::norm(image_a, image_b, cv::NORM_L1)));

    cv::Mat uniform(180, 320, CV_8UC3, cv::Scalar(120, 120, 120));
    const SimFrameImages composed =
        composeNoisyFrames(uniform, uniform, model, 10, false);
    const cv::Rect minimap_roi(120, 60, 80, 60);
    const double minimap_diff =
        cv::norm(composed.minimap(minimap_roi), uniform(minimap_roi),
                 cv::NORM_L1);
    const double composite_diff =
        cv::norm(composed.composite(minimap_roi), uniform(minimap_roi),
                 cv::NORM_L1);
    check(minimap_diff > 1000.0, "minimap stream receives noise",
          "l1=" + std::to_string(minimap_diff));
    check(composite_diff > 1000.0, "composite stream receives minimap noise",
          "l1=" + std::to_string(composite_diff));

    MinimapViewMode mode = MinimapViewMode::Locked;
    check(tryParseMinimapMode("follow", mode) &&
              mode == MinimapViewMode::Follow &&
              tryParseMinimapMode("locked", mode) &&
              mode == MinimapViewMode::Locked,
          "minimap mode strict parser");
    check(!tryParseMinimapMode("sideways", mode),
          "minimap mode rejects unknown value");
    NoiseLevel level = NoiseLevel::None;
    check(tryParseNoiseLevel("medium", level) &&
              level == NoiseLevel::Medium,
          "noise level strict parser");
    check(!tryParseNoiseLevel("extreme", level),
          "noise level rejects unknown value");

    JsonValue value;
    std::string error;
    const bool parsed = parseJson(
        "{\"name\":\"straight\",\"frames\":120,\"ok\":true,"
        "\"arr\":[1,2,3]}",
        value, &error);
    check(parsed && value.find("name") &&
              value.find("name")->asString() == "straight" &&
              value.find("frames")->asNumber() == 120.0 &&
              value.find("ok")->asBool() &&
              value.find("arr")->array.size() == 3,
          "JSON parser round-trip", error);
    check(jsonNumber(1.23456789, 4) == "1.235", "JSON number formatting");
}

std::string findScenarioFile(const std::string& name) {
    const std::filesystem::path candidates[] = {
        std::filesystem::u8path("scenarios") / name,
        std::filesystem::u8path("..") / "scenarios" / name,
        std::filesystem::u8path("..") / ".." / "scenarios" / name};
    for (const auto& candidate : candidates) {
        std::error_code ec;
        if (std::filesystem::is_regular_file(candidate, ec)) {
            return candidate.string();
        }
    }
    return {};
}

void testScenarioFiles() {
    std::cout << "\nScenario JSON files\n";
    const std::string straight_path = findScenarioFile("straight.json");
    check(!straight_path.empty(), "straight.json located",
          straight_path.empty() ? "missing" : straight_path);
    if (!straight_path.empty()) {
        SimScenario scenario;
        std::string error;
        const bool loaded =
            loadScenarioFile(straight_path, scenario, &error);
        check(loaded, "nested scenario loads", error);
        check(scenario.name == "straight" &&
                  scenario.trajectory.kind == "straight" &&
                  std::abs(scenario.trajectory.fps - 15.0) < 1e-9 &&
                  std::abs(scenario.trajectory.duration - 4.0) < 1e-9 &&
                  std::abs(scenario.trajectory.start_x + 8.0) < 1e-9,
              "trajectory object parsed");
        check(std::abs(scenario.camera.fx - 800.0) < 1e-9 &&
                  std::abs(scenario.mount.height_m - 1.6) < 1e-9 &&
                  std::abs(scenario.mount.pitch_down_rad -
                           12.0 * 3.14159265358979323846 / 180.0) < 1e-9,
              "camera object parsed");
        check(std::abs(scenario.world.width_m - 80.0) < 1e-9 &&
                  scenario.world.seed == 20261229u &&
                  scenario.noise.level == NoiseLevel::None,
              "world and noise objects parsed");
        check(!scenario.custom_events && !scenario.events.empty(),
              "built-in events generated when events omitted");
    }

    const std::string ui_path = findScenarioFile("ui_occlusion.json");
    if (!ui_path.empty()) {
        SimScenario scenario;
        std::string error;
        const bool loaded = loadScenarioFile(ui_path, scenario, &error);
        check(loaded, "ui_occlusion.json loads", error);
        bool has_occlusion = false;
        bool has_prompt = false;
        for (const SimEvent& event : scenario.events) {
            has_occlusion |= event.type == "minimap_occlusion";
            has_prompt |= event.type == "interaction_prompt";
        }
        check(scenario.custom_events && scenario.events.size() == 10 &&
                  has_occlusion && has_prompt,
              "custom events preserved without auto events",
              "events=" + std::to_string(scenario.events.size()));
        check(scenario.noise.level == NoiseLevel::Medium &&
                  std::abs(scenario.noise.occlusion_probability - 0.12) <
                      1e-9 &&
                  std::abs(scenario.noise.dynamic_ui_probability - 0.20) <
                      1e-9,
              "nested noise overrides parsed");
    }

    const std::string follow_path = findScenarioFile("follow_view.json");
    if (!follow_path.empty()) {
        SimScenario scenario;
        std::string error;
        const bool loaded = loadScenarioFile(follow_path, scenario, &error);
        check(loaded && scenario.minimap_mode == MinimapViewMode::Follow &&
                  scenario.trajectory.kind == "circle",
              "follow_view.json parsed", error);
    }
}

void testScenarioDefaultsAndValidation() {
    std::cout << "\nScenario defaults, validation and publish yaw\n";

    bool all_match = true;
    std::string mismatch;
    for (const std::string& name : builtinScenarioNames()) {
        const std::string path = findScenarioFile(name + ".json");
        if (path.empty()) {
            all_match = false;
            mismatch = name + ": missing file";
            break;
        }
        const SimScenario from_default = defaultScenario(name);
        SimScenario from_file;
        std::string error;
        if (!loadScenarioFile(path, from_file, &error)) {
            all_match = false;
            mismatch = name + ": " + error;
            break;
        }
        const bool same =
            from_default.name == from_file.name &&
            from_default.width == from_file.width &&
            from_default.height == from_file.height &&
            from_default.trajectory.kind == from_file.trajectory.kind &&
            std::abs(from_default.trajectory.fps -
                     from_file.trajectory.fps) < 1e-12 &&
            std::abs(from_default.trajectory.duration -
                     from_file.trajectory.duration) < 1e-12 &&
            std::abs(from_default.trajectory.start_x -
                     from_file.trajectory.start_x) < 1e-12 &&
            std::abs(from_default.trajectory.radius -
                     from_file.trajectory.radius) < 1e-12 &&
            std::abs(from_default.trajectory.side_length -
                     from_file.trajectory.side_length) < 1e-12 &&
            from_default.minimap_mode == from_file.minimap_mode &&
            from_default.noise.level == from_file.noise.level &&
            std::abs(from_default.minimap_delay -
                     from_file.minimap_delay) < 1e-12 &&
            from_default.world.repeated_texture ==
                from_file.world.repeated_texture &&
            from_default.world.low_texture ==
                from_file.world.low_texture &&
            from_default.custom_events == from_file.custom_events &&
            from_default.events.size() == from_file.events.size();
        if (!same) {
            all_match = false;
            mismatch = name + ": defaults differ from JSON";
            break;
        }
    }
    check(all_match, "built-in scenarios match scenarios/*.json", mismatch);

    SimScenario invalid = defaultScenario("straight");
    invalid.trajectory.speed = -1.0;
    std::string error;
    check(!validateScenario(invalid, &error) && !error.empty(),
          "reject negative trajectory speed", error);
    invalid = defaultScenario("straight");
    invalid.trajectory.kind = "unknown_path";
    error.clear();
    check(!validateScenario(invalid, &error) && !error.empty(),
          "reject unknown trajectory kind", error);
    invalid = defaultScenario("straight");
    invalid.noise.drop_probability = 1.5;
    error.clear();
    check(!validateScenario(invalid, &error) && !error.empty(),
          "reject out-of-range probability", error);

    const std::filesystem::path bad_path =
        std::filesystem::temp_directory_path() /
        "genshin_slam_invalid_scenario.json";
    {
        std::ofstream out(bad_path, std::ios::trunc);
        out << "{\"name\":\"bad\",\"width\":1280,\"height\":720,"
               "\"trajectory\":{\"kind\":\"straight\",\"fps\":15},"
               "\"minimap_mode\":\"sideways\"}\n";
    }
    SimScenario bad;
    error.clear();
    check(!loadScenarioFile(bad_path.string(), bad, &error) &&
              !error.empty(),
          "reject invalid minimap mode in JSON", error);
    {
        std::ofstream out(bad_path, std::ios::trunc);
        out << "{\"name\":\"bad\",\"width\":10,\"height\":720,"
               "\"trajectory\":{\"kind\":\"straight\",\"fps\":15}}\n";
    }
    error.clear();
    check(!loadScenarioFile(bad_path.string(), bad, &error) &&
              !error.empty(),
          "reject out-of-range width in JSON", error);
    std::error_code ec;
    std::filesystem::remove(bad_path, ec);

    check(std::abs(publishedMinimapYaw(
                       2.0, 0.5, MinimapViewMode::Follow) -
                   wrapAngle(2.0 - 0.5)) < 1e-12,
          "follow local_minimap yaw is relative to first frame");
    check(std::abs(publishedMinimapYaw(
                       2.0, 0.5, MinimapViewMode::Locked) -
                   wrapAngle(2.0)) < 1e-12,
          "locked local_minimap yaw keeps world yaw");
    check(std::abs(publishedMinimapYaw(
                       3.1, -3.1, MinimapViewMode::Follow) -
                   wrapAngle(6.2)) < 1e-12,
          "follow local_minimap yaw wraps across pi");
}

} // namespace

int main() {
    testTrajectories();
    testMinimapPipeline();
    testMinimapMapping();
    testCameraAndVO();
    testNoiseAndJson();
    testScenarioFiles();
    testScenarioDefaultsAndValidation();
    std::cout << "\n";
    if (g_failures == 0) {
        std::cout << "All simulator checks passed.\n";
        return 0;
    }
    std::cout << g_failures << " simulator check(s) FAILED.\n";
    return 1;
}
