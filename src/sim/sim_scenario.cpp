#include "slam/sim/sim_scenario.h"
#include "slam/sim/sim_json.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>

#ifndef SIM_DEFAULT_SCENARIO_DIR
#define SIM_DEFAULT_SCENARIO_DIR ""
#endif

namespace slam {
namespace sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

double wrapAngle(double angle) {
    angle = std::fmod(angle + kPi, 2.0 * kPi);
    if (angle < 0.0) angle += 2.0 * kPi;
    return angle - kPi;
}

void setDefaultCamera(SimScenario& scenario) {
    scenario.camera.width = scenario.width;
    scenario.camera.height = scenario.height;
    scenario.camera.fx = 0.625 * scenario.width;
    scenario.camera.fy = 0.625 * scenario.width;
    scenario.camera.cx = scenario.width * 0.5;
    scenario.camera.cy = scenario.height * 0.5;
    scenario.camera.near_plane = 0.15;
    scenario.camera.far_plane = 180.0;
    scenario.camera.ambient = 0.55;
    scenario.camera.fog_start = 45.0;
    scenario.camera.fog_end = 130.0;
    scenario.camera.render_semantic = false;
}

void setDefaultRenderGeometry(SimScenario& scenario) {
    scenario.minimap.frame_width = scenario.width;
    scenario.minimap.frame_height = scenario.height;
    scenario.minimap.center_frac_x = 168.0 / 1920.0;
    scenario.minimap.center_frac_y = 124.0 / 1080.0;
    scenario.minimap.radius_frac = 107.0 / 1080.0;
    scenario.minimap.px_per_m_at_1080p = 4.0;
    scenario.minimap.outer_border_px = 4.0;
    scenario.minimap.clean_radius_scale = 0.945;
    scenario.minimap.draw_border = true;
    scenario.minimap.draw_player_arrow = true;
    scenario.world.width_m = 80.0;
    scenario.world.depth_m = 80.0;
    scenario.world.world_px_per_m = 20.0;
    scenario.world.minimap_px_per_m_at_1080p = 4.0;
}

void addPeriodicEvent(std::vector<SimEvent>& events, const std::string& type,
                      const std::string& description, double start,
                      double duration, double period, double total,
                      const Eigen::Vector3d& position = Eigen::Vector3d::Zero(),
                      int segment_id = 0) {
    if (period <= 0.0) {
        SimEvent event;
        event.type = type;
        event.description = description;
        event.start_time = start;
        event.duration = duration;
        event.position = position;
        event.segment_id = segment_id;
        events.push_back(event);
        return;
    }
    for (double t = start; t < total; t += period) {
        SimEvent event;
        event.type = type;
        event.description = description;
        event.start_time = t;
        event.duration = duration;
        event.position = position;
        event.segment_id = segment_id;
        events.push_back(event);
    }
}

std::string canonicalScenarioName(std::string name) {
    if (name.empty()) name = "straight";
    if (name == "square") name = "loop";
    if (name == "multi_segment") name = "teleport";
    return name;
}

std::string findBundledScenarioFile(const std::string& name) {
    std::vector<std::filesystem::path> roots;
    roots.push_back(std::filesystem::u8path("scenarios"));
    roots.push_back(std::filesystem::u8path("..") / "scenarios");
    roots.push_back(std::filesystem::u8path("..") / ".." / "scenarios");
    const std::string configured = SIM_DEFAULT_SCENARIO_DIR;
    if (!configured.empty()) {
        roots.push_back(std::filesystem::u8path(configured));
    }
    for (const auto& root : roots) {
        const std::filesystem::path candidate = root / (name + ".json");
        std::error_code ec;
        if (std::filesystem::is_regular_file(candidate, ec)) {
            return candidate.string();
        }
    }
    return {};
}

} // namespace

const char* minimapModeName(MinimapViewMode mode) {
    return mode == MinimapViewMode::Follow ? "follow" : "locked";
}

bool tryParseMinimapMode(const std::string& text, MinimapViewMode& mode) {
    std::string lower = text;
    for (char& c : lower) {
        c = (char)std::tolower((unsigned char)c);
    }
    if (lower == "follow" || lower == "rotating" || lower == "rotate") {
        mode = MinimapViewMode::Follow;
        return true;
    }
    if (lower == "locked" || lower == "lock" || lower == "fixed") {
        mode = MinimapViewMode::Locked;
        return true;
    }
    return false;
}

MinimapViewMode parseMinimapMode(const std::string& text) {
    MinimapViewMode mode = MinimapViewMode::Locked;
    tryParseMinimapMode(text, mode);
    return mode;
}

double publishedMinimapYaw(double world_yaw, double anchor_yaw,
                           MinimapViewMode mode) {
    if (mode == MinimapViewMode::Follow) {
        return wrapAngle(world_yaw - anchor_yaw);
    }
    return wrapAngle(world_yaw);
}

std::vector<std::string> builtinScenarioNames() {
    return {"straight",     "circle",   "loop",
            "figure8",      "teleport", "follow_view",
            "repeat_texture", "low_texture", "ui_occlusion",
            "delayed_observation"};
}

static SimScenario builtinScenarioDefaults(
    const std::string& requested_name) {
    SimScenario scenario;
    const std::string name = canonicalScenarioName(requested_name);
    scenario.name = name;
    scenario.width = 1280;
    scenario.height = 720;
    setDefaultCamera(scenario);
    setDefaultRenderGeometry(scenario);

    scenario.trajectory.kind = "straight";
    scenario.trajectory.fps = 15.0;
    scenario.trajectory.duration = 4.0;
    scenario.trajectory.speed = 4.0;
    scenario.trajectory.start_x = -8.0;
    scenario.trajectory.start_z = 0.0;
    scenario.trajectory.start_yaw = kPi * 0.5;
    scenario.trajectory.center_x = 0.0;
    scenario.trajectory.center_z = 0.0;
    scenario.trajectory.radius = 8.0;
    scenario.trajectory.side_length = 14.0;
    scenario.trajectory.corner_radius = 1.5;
    scenario.trajectory.turns = 1.0;
    scenario.mount = SimCameraMount{};
    scenario.noise = makeNoisePreset(NoiseLevel::None, 20261229u);
    scenario.minimap_mode = MinimapViewMode::Locked;
    scenario.ui_enabled = true;
    scenario.save_frames = false;
    scenario.write_videos = true;
    scenario.minimap_delay = 0.0;
    scenario.output_dir = "sim_output";

    if (name == "circle" || name == "follow_view") {
        scenario.trajectory.kind = "circle";
        scenario.trajectory.duration = 0.0;
        scenario.trajectory.center_x = 0.0;
        scenario.trajectory.center_z = 0.0;
        scenario.trajectory.radius = 8.0;
        scenario.trajectory.speed = 4.0;
        scenario.trajectory.turns = 1.0;
        if (name == "follow_view") {
            scenario.minimap_mode = MinimapViewMode::Follow;
        }
    } else if (name == "loop" || name == "repeat_texture" ||
               name == "ui_occlusion" || name == "delayed_observation") {
        scenario.trajectory.kind = "square";
        scenario.trajectory.duration = 0.0;
        scenario.trajectory.center_x = 0.0;
        scenario.trajectory.center_z = 0.0;
        scenario.trajectory.side_length = 14.0;
        scenario.trajectory.corner_radius = 1.5;
        scenario.trajectory.speed = 4.0;
        scenario.trajectory.turns = 1.0;
        if (name == "repeat_texture") {
            scenario.world.repeated_texture = true;
        } else if (name == "ui_occlusion") {
            scenario.noise = makeNoisePreset(NoiseLevel::Light,
                                             scenario.noise.seed);
        } else if (name == "delayed_observation") {
            scenario.noise = makeNoisePreset(NoiseLevel::Light,
                                             scenario.noise.seed);
            scenario.minimap_delay = 0.2;
        }
    } else if (name == "figure8") {
        scenario.trajectory.kind = "figure8";
        scenario.trajectory.duration = 0.0;
        scenario.trajectory.radius = 8.0;
        scenario.trajectory.speed = 4.0;
        scenario.trajectory.turns = 1.0;
    } else if (name == "low_texture") {
        scenario.trajectory.kind = "circle";
        scenario.trajectory.duration = 0.0;
        scenario.trajectory.radius = 8.0;
        scenario.trajectory.speed = 4.0;
        scenario.world.low_texture = true;
    } else if (name == "teleport") {
        scenario.trajectory.kind = "teleport";
        scenario.trajectory.fps = 15.0;
        scenario.trajectory.duration = 9.0;
        scenario.trajectory.speed = 4.0;
        scenario.trajectory.start_x = -14.0;
        scenario.trajectory.start_z = -2.0;
        scenario.trajectory.start_yaw = kPi * 0.5;
        scenario.trajectory.teleport_time = 4.0;
        scenario.trajectory.teleport_x = 10.0;
        scenario.trajectory.teleport_z = 11.0;
        scenario.trajectory.teleport_yaw = 0.0;
    }

    return scenario;
}

SimScenario defaultScenario(const std::string& requested_name) {
    const std::string name = canonicalScenarioName(requested_name);
    const std::string scenario_file = findBundledScenarioFile(name);
    if (!scenario_file.empty()) {
        SimScenario loaded;
        std::string error;
        if (loadScenarioFile(scenario_file, loaded, &error)) {
            return loaded;
        }
    }
    SimScenario scenario = builtinScenarioDefaults(name);
    applyScenarioGeometry(scenario);
    buildScenarioEvents(scenario);
    return scenario;
}

void applyScenarioGeometry(SimScenario& scenario) {
    scenario.width = std::max(320, scenario.width);
    scenario.height = std::max(240, scenario.height);
    scenario.camera.width = scenario.width;
    scenario.camera.height = scenario.height;
    if (scenario.camera.fx <= 0.0) scenario.camera.fx = 0.625 * scenario.width;
    if (scenario.camera.fy <= 0.0) scenario.camera.fy = 0.625 * scenario.width;
    if (scenario.camera.cx <= 0.0) scenario.camera.cx = scenario.width * 0.5;
    if (scenario.camera.cy <= 0.0) scenario.camera.cy = scenario.height * 0.5;
    scenario.minimap.frame_width = scenario.width;
    scenario.minimap.frame_height = scenario.height;
    scenario.world.minimap_px_per_m_at_1080p =
        scenario.minimap.px_per_m_at_1080p;
    scenario.minimap.radius_frac =
        std::clamp(scenario.minimap.radius_frac, 0.025, 0.35);
    scenario.trajectory.duration =
        scenario.trajectory.duration > 0.0
            ? scenario.trajectory.duration
            : naturalDuration(scenario.trajectory);
    scenario.trajectory.fps =
        scenario.trajectory.fps > 0.1 ? scenario.trajectory.fps : 30.0;
}

bool validateScenario(const SimScenario& scenario, std::string* error) {
    const auto fail = [&](const std::string& message) {
        if (error) *error = message;
        return false;
    };
    const auto finite = [&](double value, const char* field) {
        return std::isfinite(value)
                   ? true
                   : fail(std::string(field) + " must be finite");
    };
    const auto inRange = [&](double value, double low, double high,
                             const char* field) {
        if (!finite(value, field)) return false;
        if (value < low || value > high) {
            return fail(std::string(field) + " must be in [" +
                        std::to_string(low) + ", " + std::to_string(high) +
                        "]");
        }
        return true;
    };

    if (scenario.width < 320 || scenario.width > 8192 ||
        scenario.height < 240 || scenario.height > 8192) {
        return fail("render resolution must be within 320x240..8192x8192");
    }
    if (scenario.camera.fx <= 0.0 || scenario.camera.fy <= 0.0) {
        return fail("camera.fx and camera.fy must be positive");
    }
    if (!finite(scenario.camera.fx, "camera.fx") ||
        !finite(scenario.camera.fy, "camera.fy") ||
        !finite(scenario.camera.cx, "camera.cx") ||
        !finite(scenario.camera.cy, "camera.cy")) {
        return false;
    }
    if (scenario.camera.cx < 0.0 || scenario.camera.cx > scenario.width ||
        scenario.camera.cy < 0.0 || scenario.camera.cy > scenario.height) {
        return fail("camera principal point must lie inside the image");
    }
    if (scenario.camera.near_plane <= 0.0 ||
        scenario.camera.far_plane <= scenario.camera.near_plane) {
        return fail("camera planes require 0 < near_plane < far_plane");
    }
    if (!inRange(scenario.camera.ambient, 0.0, 1.0, "camera.ambient") ||
        !inRange(scenario.camera.fog_start, 0.0, 10000.0,
                 "camera.fog_start") ||
        !inRange(scenario.camera.fog_end, scenario.camera.fog_start, 10000.0,
                 "camera.fog_end")) {
        return false;
    }
    if (!finite(scenario.mount.height_m, "camera.mount.height_m") ||
        scenario.mount.height_m <= 0.0 ||
        !finite(scenario.mount.back_m, "camera.mount.back_m") ||
        scenario.mount.back_m < 0.0 ||
        !finite(scenario.mount.lateral_m, "camera.mount.lateral_m") ||
        !finite(scenario.mount.pitch_down_rad,
                "camera.mount.pitch_down_rad")) {
        return fail("camera mount height/back/lateral/pitch are invalid");
    }

    if (!inRange(scenario.minimap.center_frac_x, 0.0, 1.0,
                 "minimap.center_frac_x") ||
        !inRange(scenario.minimap.center_frac_y, 0.0, 1.0,
                 "minimap.center_frac_y") ||
        !inRange(scenario.minimap.radius_frac, 0.025, 0.35,
                 "minimap.radius_frac") ||
        !finite(scenario.minimap.px_per_m_at_1080p,
                "minimap.px_per_m_at_1080p") ||
        scenario.minimap.px_per_m_at_1080p <= 0.0 ||
        !finite(scenario.minimap.outer_border_px,
                "minimap.outer_border_px") ||
        scenario.minimap.outer_border_px < 0.0 ||
        !inRange(scenario.minimap.clean_radius_scale, 0.05, 1.0,
                 "minimap.clean_radius_scale")) {
        return fail("minimap geometry/scale is invalid");
    }

    const std::string& kind = scenario.trajectory.kind;
    const char* valid_kinds[] = {"straight",  "circle",     "square",
                                 "loop",      "figure8",    "stop_turn",
                                 "teleport",  "multi_segment"};
    bool kind_valid = false;
    for (const char* candidate : valid_kinds) {
        if (kind == candidate) {
            kind_valid = true;
            break;
        }
    }
    if (!kind_valid) {
        return fail("unsupported trajectory kind: " + kind);
    }
    if (!finite(scenario.trajectory.fps, "trajectory.fps") ||
        scenario.trajectory.fps <= 0.0 || scenario.trajectory.fps > 240.0) {
        return fail("trajectory.fps must be in (0, 240]");
    }
    if (!finite(scenario.trajectory.duration, "trajectory.duration") ||
        scenario.trajectory.duration < 0.0 ||
        scenario.trajectory.frame_count < 0 ||
        !finite(scenario.trajectory.speed, "trajectory.speed") ||
        scenario.trajectory.speed <= 0.0 ||
        !finite(scenario.trajectory.radius, "trajectory.radius") ||
        scenario.trajectory.radius <= 0.0 ||
        !finite(scenario.trajectory.side_length, "trajectory.side_length") ||
        scenario.trajectory.side_length <= 0.0 ||
        !finite(scenario.trajectory.corner_radius,
                "trajectory.corner_radius") ||
        scenario.trajectory.corner_radius < 0.0 ||
        scenario.trajectory.corner_radius >
            scenario.trajectory.side_length * 0.5 ||
        !finite(scenario.trajectory.turns, "trajectory.turns") ||
        scenario.trajectory.turns <= 0.0 ||
        !finite(scenario.trajectory.pause_duration,
                "trajectory.pause_duration") ||
        scenario.trajectory.pause_duration < 0.0 ||
        !finite(scenario.trajectory.turn_duration,
                "trajectory.turn_duration") ||
        scenario.trajectory.turn_duration < 0.0 ||
        !finite(scenario.trajectory.straight_distance,
                "trajectory.straight_distance") ||
        scenario.trajectory.straight_distance < 0.0 ||
        !finite(scenario.trajectory.jump_duration,
                "trajectory.jump_duration") ||
        scenario.trajectory.jump_duration <= 0.0 ||
        !finite(scenario.trajectory.jump_height, "trajectory.jump_height") ||
        scenario.trajectory.jump_height < 0.0 ||
        !finite(scenario.trajectory.teleport_time,
                "trajectory.teleport_time") ||
        scenario.trajectory.teleport_time < 0.0) {
        return fail("trajectory parameters are out of range");
    }
    if (scenario.trajectory.jump_time != -1.0 &&
        (!finite(scenario.trajectory.jump_time, "trajectory.jump_time") ||
         scenario.trajectory.jump_time < 0.0)) {
        return fail("trajectory.jump_time must be -1 or non-negative");
    }
    if (!finite(scenario.trajectory.start_x, "trajectory.start_x") ||
        !finite(scenario.trajectory.start_z, "trajectory.start_z") ||
        !finite(scenario.trajectory.start_yaw, "trajectory.start_yaw") ||
        !finite(scenario.trajectory.center_x, "trajectory.center_x") ||
        !finite(scenario.trajectory.center_z, "trajectory.center_z") ||
        !finite(scenario.trajectory.turn_angle_rad,
                "trajectory.turn_angle_rad") ||
        !finite(scenario.trajectory.teleport_x, "trajectory.teleport_x") ||
        !finite(scenario.trajectory.teleport_z, "trajectory.teleport_z") ||
        !finite(scenario.trajectory.teleport_yaw,
                "trajectory.teleport_yaw")) {
        return false;
    }
    const double effective_duration =
        scenario.trajectory.duration > 0.0
            ? scenario.trajectory.duration
            : naturalDuration(scenario.trajectory);
    if (!std::isfinite(effective_duration) || effective_duration <= 0.0) {
        return fail("trajectory duration must resolve to a positive value");
    }

    if (!finite(scenario.world.width_m, "world.width_m") ||
        scenario.world.width_m <= 0.0 ||
        !finite(scenario.world.depth_m, "world.depth_m") ||
        scenario.world.depth_m <= 0.0 ||
        !finite(scenario.world.world_px_per_m, "world.world_px_per_m") ||
        scenario.world.world_px_per_m <= 0.0 ||
        scenario.world.building_count < 0) {
        return fail("world geometry is invalid");
    }

    if (!finite(scenario.noise.pixel_sigma, "noise.pixel_sigma") ||
        scenario.noise.pixel_sigma < 0.0 ||
        !finite(scenario.noise.blur_sigma, "noise.blur_sigma") ||
        scenario.noise.blur_sigma < 0.0 ||
        scenario.noise.jpeg_quality < 0 ||
        scenario.noise.jpeg_quality > 100 ||
        !inRange(scenario.noise.drop_probability, 0.0, 1.0,
                 "noise.drop_probability") ||
        !inRange(scenario.noise.timestamp_jitter_ms, 0.0, 10000.0,
                 "noise.timestamp_jitter_ms") ||
        scenario.noise.roi_offset_px < 0 ||
        !inRange(scenario.noise.minimap_scale_jitter, 0.0, 0.99,
                 "noise.minimap_scale_jitter") ||
        !inRange(scenario.noise.occlusion_probability, 0.0, 1.0,
                 "noise.occlusion_probability") ||
        !inRange(scenario.noise.dynamic_ui_probability, 0.0, 1.0,
                 "noise.dynamic_ui_probability")) {
        return fail("noise parameters are out of range");
    }
    if (!finite(scenario.minimap_delay, "minimap_delay") ||
        scenario.minimap_delay < 0.0) {
        return fail("minimap_delay must be non-negative");
    }
    return true;
}

void buildScenarioEvents(SimScenario& scenario) {
    if (scenario.custom_events) return;
    scenario.events.clear();
    const double total = scenario.trajectory.duration > 0.0
                             ? scenario.trajectory.duration
                             : naturalDuration(scenario.trajectory);
    const double tp = scenario.trajectory.teleport_time;
    if (scenario.trajectory.kind == "teleport" ||
        scenario.trajectory.kind == "multi_segment") {
        SimEvent blackout;
        blackout.type = "teleport_blackout";
        blackout.description = "teleport transition";
        blackout.start_time = std::max(0.0, tp - 0.10);
        blackout.duration = 0.45;
        blackout.segment_id = 1;
        blackout.position = Eigen::Vector3d(
            scenario.trajectory.teleport_x, 0.0,
            scenario.trajectory.teleport_z);
        scenario.events.push_back(blackout);

        SimEvent teleport;
        teleport.type = "teleport";
        teleport.description = "segment change at teleport";
        teleport.start_time = tp;
        teleport.duration = 0.02;
        teleport.segment_id = 1;
        teleport.position = blackout.position;
        scenario.events.push_back(teleport);
    }

    if (scenario.ui_enabled) {
        SimEvent quest;
        quest.type = "quest_text";
        quest.description = scenario.name;
        quest.start_time = 0.0;
        quest.duration = total + 1.0;
        scenario.events.push_back(quest);

        addPeriodicEvent(scenario.events, "interaction_prompt",
                         "Open chest", 1.2, 0.75, 3.8, total);
        addPeriodicEvent(scenario.events, "interaction_prompt",
                         "Activate mechanism", 2.7, 0.65, 5.1, total);

        SimEvent nav;
        nav.type = "navigation_marker";
        nav.description = "Nav";
        nav.start_time = 0.0;
        nav.duration = total + 1.0;
        if (scenario.trajectory.kind == "straight") {
            nav.position = Eigen::Vector3d(12.0, 1.0, 0.0);
        } else if (scenario.trajectory.kind == "teleport") {
            nav.position = Eigen::Vector3d(scenario.trajectory.teleport_x,
                                           1.0, scenario.trajectory.teleport_z);
        } else {
            nav.position = Eigen::Vector3d(0.0, 1.5, 0.0);
        }
        scenario.events.push_back(nav);

        SimEvent mate_a;
        mate_a.type = "teammate_marker";
        mate_a.description = "Teammate A";
        mate_a.start_time = 0.0;
        mate_a.duration = total + 1.0;
        mate_a.position = Eigen::Vector3d(4.0, 1.0, 4.0);
        scenario.events.push_back(mate_a);

        SimEvent mate_b;
        mate_b.type = "teammate_marker";
        mate_b.description = "Teammate B";
        mate_b.start_time = 0.0;
        mate_b.duration = total + 1.0;
        mate_b.position = Eigen::Vector3d(-4.0, 1.0, -4.0);
        scenario.events.push_back(mate_b);
    }

    if (scenario.name == "ui_occlusion") {
        addPeriodicEvent(scenario.events, "minimap_occlusion",
                         "dynamic UI occlusion", 0.8, 0.7, 2.4, total);
        SimEvent extra_mate;
        extra_mate.type = "teammate_marker";
        extra_mate.description = "Teammate C";
        extra_mate.start_time = 0.0;
        extra_mate.duration = total + 1.0;
        extra_mate.position = Eigen::Vector3d(6.0, 1.0, -2.0);
        scenario.events.push_back(extra_mate);
    }

    if (scenario.minimap_delay > 0.0) {
        SimEvent delay;
        delay.type = "delayed_observation";
        delay.description =
            "minimap_delay=" + jsonNumber(scenario.minimap_delay, 6);
        delay.start_time = 0.0;
        delay.duration = total + 1.0;
        scenario.events.push_back(delay);
    }
}

bool loadScenarioFile(const std::string& path, SimScenario& scenario,
                      std::string* error) {
    JsonValue root;
    if (!readJsonFile(path, root, error)) return false;
    if (root.type != JsonValue::Type::Object) {
        if (error) *error = "scenario root must be a JSON object";
        return false;
    }

    const std::string file_stem =
        std::filesystem::u8path(path).stem().string();
    const JsonValue* trajectory_value = root.find("trajectory");
    const JsonValue* trajectory_obj =
        trajectory_value &&
                trajectory_value->type == JsonValue::Type::Object
            ? trajectory_value
            : nullptr;
    std::string kind_hint;
    if (trajectory_obj) {
        if (const JsonValue* kind = trajectory_obj->find("kind")) {
            kind_hint = kind->asString("");
        }
    } else if (trajectory_value) {
        kind_hint = trajectory_value->asString("");
    }
    std::string name = root.find("name")
                           ? root.find("name")->asString(file_stem)
                           : file_stem;
    if (root.find("name") == nullptr && !kind_hint.empty()) {
        name = kind_hint;
    }
    const std::string base_name = !kind_hint.empty() ? kind_hint : name;
    scenario = builtinScenarioDefaults(base_name);
    scenario.name = name;

    auto objectChild = [&](const char* key) -> const JsonValue* {
        const JsonValue* value = root.find(key);
        return value && value->type == JsonValue::Type::Object ? value
                                                               : nullptr;
    };
    const JsonValue* camera_obj = objectChild("camera");
    const JsonValue* minimap_obj = objectChild("minimap");
    const JsonValue* world_obj = objectChild("world");
    const JsonValue* noise_obj = objectChild("noise");

    const int old_width = scenario.width;
    const int old_height = scenario.height;
    int new_width = old_width;
    int new_height = old_height;
    bool width_set = false;
    bool height_set = false;
    if (const JsonValue* value = root.find("width")) {
        if (value->type != JsonValue::Type::Number ||
            !std::isfinite(value->number)) {
            if (error) *error = "width must be a finite number";
            return false;
        }
        new_width = (int)std::lround(value->number);
        width_set = true;
    }
    if (const JsonValue* value = root.find("height")) {
        if (value->type != JsonValue::Type::Number ||
            !std::isfinite(value->number)) {
            if (error) *error = "height must be a finite number";
            return false;
        }
        new_height = (int)std::lround(value->number);
        height_set = true;
    }

    auto overrideNumber = [&](const char* key, double& target) {
        if (const JsonValue* value = root.find(key)) {
            if (value->type == JsonValue::Type::Number) target = value->number;
        }
    };
    auto overrideInt = [&](const char* key, int& target) {
        if (const JsonValue* value = root.find(key)) {
            if (value->type == JsonValue::Type::Number) {
                target = (int)std::lround(value->number);
            }
        }
    };
    auto overrideUnsigned = [&](const char* key, unsigned& target) {
        if (const JsonValue* value = root.find(key)) {
            if (value->type == JsonValue::Type::Number &&
                value->number >= 0.0) {
                target = (unsigned)std::lround(value->number);
            }
        }
    };
    auto overrideBool = [&](const char* key, bool& target) {
        if (const JsonValue* value = root.find(key)) target = value->asBool();
    };
    auto overrideString = [&](const char* key, std::string& target) {
        if (const JsonValue* value = root.find(key)) {
            if (value->type == JsonValue::Type::String) target = value->string;
        }
    };
    auto numberIn = [](const JsonValue* obj, const char* key,
                       double& target) {
        if (!obj) return;
        if (const JsonValue* value = obj->find(key)) {
            if (value->type == JsonValue::Type::Number) target = value->number;
        }
    };
    auto intIn = [](const JsonValue* obj, const char* key, int& target) {
        if (!obj) return;
        if (const JsonValue* value = obj->find(key)) {
            if (value->type == JsonValue::Type::Number) {
                target = (int)std::lround(value->number);
            }
        }
    };
    auto unsignedIn = [](const JsonValue* obj, const char* key,
                         unsigned& target) {
        if (!obj) return;
        if (const JsonValue* value = obj->find(key)) {
            if (value->type == JsonValue::Type::Number &&
                value->number >= 0.0) {
                target = (unsigned)std::lround(value->number);
            }
        }
    };
    auto boolIn = [](const JsonValue* obj, const char* key, bool& target) {
        if (!obj) return;
        if (const JsonValue* value = obj->find(key)) {
            if (value->type != JsonValue::Type::Null) target = value->asBool();
        }
    };
    auto stringIn = [](const JsonValue* obj, const char* key,
                       std::string& target) {
        if (!obj) return;
        if (const JsonValue* value = obj->find(key)) {
            if (value->type == JsonValue::Type::String) {
                target = value->string;
            }
        }
    };

    if (width_set || height_set) {
        scenario.width = new_width;
        scenario.height = new_height;
        const double sx = (double)new_width / std::max(1, old_width);
        const double sy = (double)new_height / std::max(1, old_height);
        scenario.camera.fx *= sx;
        scenario.camera.fy *= sy;
        scenario.camera.cx *= sx;
        scenario.camera.cy *= sy;
    }

    overrideString("trajectory", scenario.trajectory.kind);
    overrideString("kind", scenario.trajectory.kind);
    overrideNumber("fps", scenario.trajectory.fps);
    overrideNumber("duration", scenario.trajectory.duration);
    overrideInt("frames", scenario.trajectory.frame_count);
    overrideInt("frame_count", scenario.trajectory.frame_count);
    overrideNumber("speed", scenario.trajectory.speed);
    overrideNumber("start_x", scenario.trajectory.start_x);
    overrideNumber("start_z", scenario.trajectory.start_z);
    overrideNumber("start_yaw", scenario.trajectory.start_yaw);
    overrideNumber("center_x", scenario.trajectory.center_x);
    overrideNumber("center_z", scenario.trajectory.center_z);
    overrideNumber("radius", scenario.trajectory.radius);
    overrideNumber("side_length", scenario.trajectory.side_length);
    overrideNumber("corner_radius", scenario.trajectory.corner_radius);
    overrideNumber("turns", scenario.trajectory.turns);
    overrideNumber("pause_duration", scenario.trajectory.pause_duration);
    overrideNumber("turn_angle_rad", scenario.trajectory.turn_angle_rad);
    overrideNumber("turn_duration", scenario.trajectory.turn_duration);
    overrideNumber("straight_distance", scenario.trajectory.straight_distance);
    overrideNumber("jump_time", scenario.trajectory.jump_time);
    overrideNumber("jump_duration", scenario.trajectory.jump_duration);
    overrideNumber("jump_height", scenario.trajectory.jump_height);
    overrideNumber("teleport_time", scenario.trajectory.teleport_time);
    overrideNumber("teleport_x", scenario.trajectory.teleport_x);
    overrideNumber("teleport_z", scenario.trajectory.teleport_z);
    overrideNumber("teleport_yaw", scenario.trajectory.teleport_yaw);
    overrideUnsigned("trajectory_seed", scenario.trajectory.seed);
    if (trajectory_obj) {
        stringIn(trajectory_obj, "kind", scenario.trajectory.kind);
        numberIn(trajectory_obj, "fps", scenario.trajectory.fps);
        numberIn(trajectory_obj, "duration", scenario.trajectory.duration);
        intIn(trajectory_obj, "frames", scenario.trajectory.frame_count);
        intIn(trajectory_obj, "frame_count",
              scenario.trajectory.frame_count);
        numberIn(trajectory_obj, "speed", scenario.trajectory.speed);
        numberIn(trajectory_obj, "start_x", scenario.trajectory.start_x);
        numberIn(trajectory_obj, "start_z", scenario.trajectory.start_z);
        numberIn(trajectory_obj, "start_yaw", scenario.trajectory.start_yaw);
        numberIn(trajectory_obj, "center_x", scenario.trajectory.center_x);
        numberIn(trajectory_obj, "center_z", scenario.trajectory.center_z);
        numberIn(trajectory_obj, "radius", scenario.trajectory.radius);
        numberIn(trajectory_obj, "side_length",
                 scenario.trajectory.side_length);
        numberIn(trajectory_obj, "corner_radius",
                 scenario.trajectory.corner_radius);
        numberIn(trajectory_obj, "turns", scenario.trajectory.turns);
        numberIn(trajectory_obj, "pause_duration",
                 scenario.trajectory.pause_duration);
        numberIn(trajectory_obj, "turn_angle_rad",
                 scenario.trajectory.turn_angle_rad);
        numberIn(trajectory_obj, "turn_duration",
                 scenario.trajectory.turn_duration);
        numberIn(trajectory_obj, "straight_distance",
                 scenario.trajectory.straight_distance);
        numberIn(trajectory_obj, "jump_time", scenario.trajectory.jump_time);
        numberIn(trajectory_obj, "jump_duration",
                 scenario.trajectory.jump_duration);
        numberIn(trajectory_obj, "jump_height",
                 scenario.trajectory.jump_height);
        numberIn(trajectory_obj, "teleport_time",
                 scenario.trajectory.teleport_time);
        numberIn(trajectory_obj, "teleport_x",
                 scenario.trajectory.teleport_x);
        numberIn(trajectory_obj, "teleport_z",
                 scenario.trajectory.teleport_z);
        numberIn(trajectory_obj, "teleport_yaw",
                 scenario.trajectory.teleport_yaw);
        unsignedIn(trajectory_obj, "seed", scenario.trajectory.seed);
    }

    overrideNumber("camera_fx", scenario.camera.fx);
    overrideNumber("fx", scenario.camera.fx);
    overrideNumber("camera_fy", scenario.camera.fy);
    overrideNumber("fy", scenario.camera.fy);
    overrideNumber("camera_cx", scenario.camera.cx);
    overrideNumber("cx", scenario.camera.cx);
    overrideNumber("camera_cy", scenario.camera.cy);
    overrideNumber("cy", scenario.camera.cy);
    overrideNumber("camera_height", scenario.mount.height_m);
    overrideNumber("camera_back", scenario.mount.back_m);
    overrideNumber("camera_lateral", scenario.mount.lateral_m);
    double pitch_deg = scenario.mount.pitch_down_rad * 180.0 / kPi;
    if (root.find("camera_pitch_down_deg")) {
        pitch_deg = root.find("camera_pitch_down_deg")->asNumber(pitch_deg);
        scenario.mount.pitch_down_rad = pitch_deg * kPi / 180.0;
    }
    if (camera_obj) {
        numberIn(camera_obj, "fx", scenario.camera.fx);
        numberIn(camera_obj, "fy", scenario.camera.fy);
        numberIn(camera_obj, "cx", scenario.camera.cx);
        numberIn(camera_obj, "cy", scenario.camera.cy);
        numberIn(camera_obj, "near_plane", scenario.camera.near_plane);
        numberIn(camera_obj, "far_plane", scenario.camera.far_plane);
        numberIn(camera_obj, "ambient", scenario.camera.ambient);
        numberIn(camera_obj, "fog_start", scenario.camera.fog_start);
        numberIn(camera_obj, "fog_end", scenario.camera.fog_end);
        boolIn(camera_obj, "render_semantic",
               scenario.camera.render_semantic);
        numberIn(camera_obj, "height_m", scenario.mount.height_m);
        numberIn(camera_obj, "back_m", scenario.mount.back_m);
        numberIn(camera_obj, "lateral_m", scenario.mount.lateral_m);
        numberIn(camera_obj, "pitch_down_rad", scenario.mount.pitch_down_rad);
        if (const JsonValue* value = camera_obj->find("pitch_down_deg")) {
            if (value->type == JsonValue::Type::Number) {
                scenario.mount.pitch_down_rad = value->number * kPi / 180.0;
            }
        }
        if (const JsonValue* mount = camera_obj->find("mount")) {
            if (mount->type == JsonValue::Type::Object) {
                numberIn(mount, "height_m", scenario.mount.height_m);
                numberIn(mount, "height", scenario.mount.height_m);
                numberIn(mount, "back_m", scenario.mount.back_m);
                numberIn(mount, "back", scenario.mount.back_m);
                numberIn(mount, "lateral_m", scenario.mount.lateral_m);
                numberIn(mount, "lateral", scenario.mount.lateral_m);
                numberIn(mount, "pitch_down_rad",
                         scenario.mount.pitch_down_rad);
                if (const JsonValue* value = mount->find("pitch_down_deg")) {
                    if (value->type == JsonValue::Type::Number) {
                        scenario.mount.pitch_down_rad =
                            value->number * kPi / 180.0;
                    }
                }
            }
        }
    }

    overrideNumber("minimap_px_per_m_at_1080p",
                   scenario.minimap.px_per_m_at_1080p);
    overrideNumber("minimap_border_px", scenario.minimap.outer_border_px);
    MinimapViewMode minimap_mode = scenario.minimap_mode;
    auto applyMinimapMode = [&](const JsonValue* value,
                                const char* field) -> bool {
        if (!value) return true;
        if (value->type != JsonValue::Type::String ||
            !tryParseMinimapMode(value->string, minimap_mode)) {
            if (error) *error = std::string("invalid ") + field +
                                " (expected locked or follow)";
            return false;
        }
        return true;
    };
    if (!applyMinimapMode(root.find("minimap_mode"), "minimap_mode") ||
        !applyMinimapMode(root.find("mode"), "mode") ||
        !applyMinimapMode(minimap_obj ? minimap_obj->find("mode") : nullptr,
                          "minimap.mode")) {
        return false;
    }
    scenario.minimap_mode = minimap_mode;
    if (minimap_obj) {
        numberIn(minimap_obj, "center_frac_x",
                 scenario.minimap.center_frac_x);
        numberIn(minimap_obj, "center_frac_y",
                 scenario.minimap.center_frac_y);
        numberIn(minimap_obj, "radius_frac", scenario.minimap.radius_frac);
        numberIn(minimap_obj, "px_per_m_at_1080p",
                 scenario.minimap.px_per_m_at_1080p);
        numberIn(minimap_obj, "outer_border_px",
                 scenario.minimap.outer_border_px);
        numberIn(minimap_obj, "clean_radius_scale",
                 scenario.minimap.clean_radius_scale);
        boolIn(minimap_obj, "draw_border", scenario.minimap.draw_border);
        boolIn(minimap_obj, "draw_player_arrow",
               scenario.minimap.draw_player_arrow);
    }
    overrideNumber("minimap_delay", scenario.minimap_delay);

    overrideNumber("world_width_m", scenario.world.width_m);
    overrideNumber("world_depth_m", scenario.world.depth_m);
    overrideNumber("world_px_per_m", scenario.world.world_px_per_m);
    overrideUnsigned("world_seed", scenario.world.seed);
    overrideInt("building_count", scenario.world.building_count);
    overrideBool("repeat_texture", scenario.world.repeated_texture);
    overrideBool("low_texture", scenario.world.low_texture);
    if (world_obj) {
        numberIn(world_obj, "width_m", scenario.world.width_m);
        numberIn(world_obj, "depth_m", scenario.world.depth_m);
        numberIn(world_obj, "world_px_per_m", scenario.world.world_px_per_m);
        numberIn(world_obj, "px_per_m", scenario.world.world_px_per_m);
        unsignedIn(world_obj, "seed", scenario.world.seed);
        intIn(world_obj, "building_count", scenario.world.building_count);
        boolIn(world_obj, "repeated_texture",
               scenario.world.repeated_texture);
        boolIn(world_obj, "low_texture", scenario.world.low_texture);
    }

    unsigned noise_seed = scenario.noise.seed;
    overrideUnsigned("noise_seed", noise_seed);
    NoiseLevel noise_level = scenario.noise.level;
    auto applyNoiseLevel = [&](const JsonValue* value,
                               const char* field) -> bool {
        if (!value) return true;
        if (value->type != JsonValue::Type::String ||
            !tryParseNoiseLevel(value->string, noise_level)) {
            if (error) *error = std::string("invalid ") + field +
                                " (expected none/light/medium/strong)";
            return false;
        }
        return true;
    };
    if (const JsonValue* value = root.find("noise")) {
        if (value->type == JsonValue::Type::String) {
            if (!applyNoiseLevel(value, "noise")) return false;
        } else if (value->type != JsonValue::Type::Object &&
                   value->type != JsonValue::Type::Null) {
            if (error) *error = "noise must be a level string or object";
            return false;
        }
    }
    if (!applyNoiseLevel(root.find("noise_level"), "noise_level") ||
        !applyNoiseLevel(noise_obj ? noise_obj->find("level") : nullptr,
                         "noise.level")) {
        return false;
    }
    if (noise_obj) {
        unsignedIn(noise_obj, "seed", noise_seed);
    }
    scenario.noise = makeNoisePreset(noise_level, noise_seed);
    overrideNumber("noise_pixel_sigma", scenario.noise.pixel_sigma);
    overrideNumber("noise_blur_sigma", scenario.noise.blur_sigma);
    overrideInt("noise_jpeg_quality", scenario.noise.jpeg_quality);
    overrideNumber("noise_drop_probability", scenario.noise.drop_probability);
    overrideNumber("noise_timestamp_jitter_ms",
                   scenario.noise.timestamp_jitter_ms);
    overrideInt("noise_roi_offset_px", scenario.noise.roi_offset_px);
    overrideNumber("noise_minimap_scale_jitter",
                   scenario.noise.minimap_scale_jitter);
    overrideNumber("noise_occlusion_probability",
                   scenario.noise.occlusion_probability);
    overrideNumber("noise_dynamic_ui_probability",
                   scenario.noise.dynamic_ui_probability);
    if (noise_obj) {
        numberIn(noise_obj, "pixel_sigma", scenario.noise.pixel_sigma);
        numberIn(noise_obj, "blur_sigma", scenario.noise.blur_sigma);
        intIn(noise_obj, "jpeg_quality", scenario.noise.jpeg_quality);
        numberIn(noise_obj, "drop_probability",
                 scenario.noise.drop_probability);
        numberIn(noise_obj, "timestamp_jitter_ms",
                 scenario.noise.timestamp_jitter_ms);
        intIn(noise_obj, "roi_offset_px", scenario.noise.roi_offset_px);
        numberIn(noise_obj, "minimap_scale_jitter",
                 scenario.noise.minimap_scale_jitter);
        numberIn(noise_obj, "occlusion_probability",
                 scenario.noise.occlusion_probability);
        numberIn(noise_obj, "dynamic_ui_probability",
                 scenario.noise.dynamic_ui_probability);
    }

    overrideBool("ui", scenario.ui_enabled);
    overrideBool("ui_enabled", scenario.ui_enabled);
    overrideBool("save_frames", scenario.save_frames);
    overrideBool("write_videos", scenario.write_videos);
    overrideBool("videos", scenario.write_videos);
    overrideString("output_dir", scenario.output_dir);

    scenario.custom_events = false;
    if (const JsonValue* events = root.find("events")) {
        if (events->type == JsonValue::Type::Array) {
            scenario.custom_events = true;
            scenario.events.clear();
            for (const JsonValue& item : events->array) {
                if (item.type != JsonValue::Type::Object) continue;
                SimEvent event;
                if (const JsonValue* type = item.find("type")) {
                    event.type = type->asString("");
                }
                if (event.type.empty()) continue;
                if (const JsonValue* description = item.find("description")) {
                    event.description = description->asString("");
                }
                if (const JsonValue* start = item.find("start_time")) {
                    event.start_time = start->asNumber(0.0);
                }
                if (const JsonValue* duration = item.find("duration")) {
                    event.duration = duration->asNumber(0.0);
                }
                if (const JsonValue* segment = item.find("segment_id")) {
                    event.segment_id = (int)std::lround(
                        segment->asNumber(0.0));
                }
                if (const JsonValue* position = item.find("position")) {
                    if (position->type == JsonValue::Type::Array &&
                        position->array.size() >= 3) {
                        event.position = Eigen::Vector3d(
                            position->array[0].asNumber(0.0),
                            position->array[1].asNumber(0.0),
                            position->array[2].asNumber(0.0));
                    } else if (position->type == JsonValue::Type::Object) {
                        event.position = Eigen::Vector3d(
                            position->find("x")
                                ? position->find("x")->asNumber(0.0)
                                : 0.0,
                            position->find("y")
                                ? position->find("y")->asNumber(0.0)
                                : 0.0,
                            position->find("z")
                                ? position->find("z")->asNumber(0.0)
                                : 0.0);
                    }
                }
                scenario.events.push_back(event);
            }
        }
    }

    if (!validateScenario(scenario, error)) return false;
    applyScenarioGeometry(scenario);
    buildScenarioEvents(scenario);
    return true;
}

} // namespace sim
} // namespace slam
