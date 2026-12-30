#include "slam/sim/sim_ground_truth.h"
#include "slam/sim/sim_json.h"
#include <filesystem>
#include <sstream>

namespace slam {
namespace sim {

namespace {

std::string matrix4x4Json(const SE3& T) {
    const Matrix4 M = T.matrix();
    std::ostringstream out;
    out << "[";
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            out << jsonNumber(M(r, c), 12);
            if (!(r == 3 && c == 3)) out << ",";
        }
    }
    out << "]";
    return out.str();
}

std::string vector3Json(const Eigen::Vector3d& v) {
    return "[" + jsonNumber(v.x(), 9) + "," + jsonNumber(v.y(), 9) +
           "," + jsonNumber(v.z(), 9) + "]";
}

std::string intrinsicsJson(const SimCameraRenderConfig& camera) {
    return "{\"fx\":" + jsonNumber(camera.fx, 9) +
           ",\"fy\":" + jsonNumber(camera.fy, 9) +
           ",\"cx\":" + jsonNumber(camera.cx, 9) +
           ",\"cy\":" + jsonNumber(camera.cy, 9) + "}";
}

} // namespace

SimGroundTruthWriter::SimGroundTruthWriter() = default;

SimGroundTruthWriter::~SimGroundTruthWriter() {
    close();
}

bool SimGroundTruthWriter::open(const std::string& output_dir,
                                const SimTruthContext& context,
                                std::string* error) {
    close();
    context_ = context;
    output_dir_ = output_dir;
    std::error_code ec;
    const std::filesystem::path dir =
        std::filesystem::u8path(output_dir) / "truth";
    std::filesystem::create_directories(dir, ec);
    if (ec) {
        if (error) *error = "cannot create truth directory: " + ec.message();
        return false;
    }
    poses_.open(dir / "poses.jsonl", std::ios::out | std::ios::trunc);
    trajectory_.open(dir / "trajectory.jsonl", std::ios::out | std::ios::trunc);
    if (!poses_ || !trajectory_) {
        if (error) *error = "cannot open truth JSONL files";
        return false;
    }
    opened_ = true;
    return true;
}

bool SimGroundTruthWriter::writeStatic(const SimWorld& world,
                                       const std::vector<SimEvent>& events,
                                       std::string* error) {
    if (!opened_) {
        if (error) *error = "truth writer is not open";
        return false;
    }
    const std::filesystem::path root = std::filesystem::u8path(output_dir_);
    const std::filesystem::path truth_dir = root / "truth";

    {
        std::ofstream landmarks(truth_dir / "landmarks.jsonl",
                                std::ios::out | std::ios::trunc);
        if (!landmarks) {
            if (error) *error = "cannot write landmarks.jsonl";
            return false;
        }
        for (const SimObject& object : world.objects()) {
            landmarks
                << "{\"id\":" << object.id << ",\"name\":\""
                << jsonEscape(object.name) << "\",\"type\":\""
                << jsonEscape(object.type) << "\",\"position\":"
                << vector3Json(object.center) << ",\"size\":"
                << vector3Json(object.size) << ",\"yaw\":"
                << jsonNumber(object.yaw, 9)
                << ",\"color_bgr\":[" << (int)object.color[0] << ","
                << (int)object.color[1] << ","
                << (int)object.color[2] << "]"
                << ",\"semantic_id\":" << object.semantic_id
                << ",\"walkable\":" << (object.walkable ? "true" : "false")
                << ",\"obstacle\":" << (object.obstacle ? "true" : "false")
                << "}\n";
        }
    }

    {
        std::ofstream events_file(truth_dir / "events.jsonl",
                                  std::ios::out | std::ios::trunc);
        if (!events_file) {
            if (error) *error = "cannot write events.jsonl";
            return false;
        }
        for (size_t i = 0; i < events.size(); ++i) {
            const SimEvent& event = events[i];
            events_file
                << "{\"index\":" << i << ",\"type\":\""
                << jsonEscape(event.type) << "\",\"description\":\""
                << jsonEscape(event.description) << "\",\"start_time\":"
                << jsonNumber(event.start_time, 12)
                << ",\"duration\":" << jsonNumber(event.duration, 12)
                << ",\"position\":" << vector3Json(event.position)
                << ",\"segment_id\":" << event.segment_id << "}\n";
        }
    }

    const double effective_px_per_m =
        context_.minimap.px_per_m_at_1080p *
        (double)context_.minimap.frame_height / 1080.0;
    std::ofstream config(root / "config.json",
                         std::ios::out | std::ios::trunc);
    if (!config) {
        if (error) *error = "cannot write config.json";
        return false;
    }
    config
        << "{\n"
        << "  \"scenario\": \"" << jsonEscape(context_.scenario_name)
        << "\",\n"
        << "  \"frame_count\": " << context_.frame_count << ",\n"
        << "  \"fps\": " << jsonNumber(context_.fps, 9) << ",\n"
        << "  \"width\": " << context_.camera.width << ",\n"
        << "  \"height\": " << context_.camera.height << ",\n"
        << "  \"coordinate_frame\": \""
        << jsonEscape(context_.coordinate_frame) << "\",\n"
        << "  \"ui_enabled\": "
        << (context_.ui_enabled ? "true" : "false") << ",\n"
        << "  \"save_frames\": "
        << (context_.save_frames ? "true" : "false") << ",\n"
        << "  \"write_videos\": "
        << (context_.write_videos ? "true" : "false") << ",\n"
        << "  \"minimap_delay\": "
        << jsonNumber(context_.minimap_delay, 9) << ",\n"
        << "  \"camera\": {\n"
        << "    \"fx\": " << jsonNumber(context_.camera.fx, 9) << ",\n"
        << "    \"fy\": " << jsonNumber(context_.camera.fy, 9) << ",\n"
        << "    \"cx\": " << jsonNumber(context_.camera.cx, 9) << ",\n"
        << "    \"cy\": " << jsonNumber(context_.camera.cy, 9) << ",\n"
        << "    \"near_plane\": "
        << jsonNumber(context_.camera.near_plane, 9) << ",\n"
        << "    \"far_plane\": "
        << jsonNumber(context_.camera.far_plane, 9) << "\n"
        << "  },\n"
        << "  \"minimap\": {\n"
        << "    \"mode\": \""
        << (context_.minimap_mode == MinimapViewMode::Follow
                ? "follow"
                : "locked")
        << "\",\n"
        << "    \"center_frac_x\": "
        << jsonNumber(context_.minimap.center_frac_x, 12) << ",\n"
        << "    \"center_frac_y\": "
        << jsonNumber(context_.minimap.center_frac_y, 12) << ",\n"
        << "    \"radius_frac\": "
        << jsonNumber(context_.minimap.radius_frac, 12) << ",\n"
        << "    \"px_per_m_at_1080p\": "
        << jsonNumber(context_.minimap.px_per_m_at_1080p, 9) << ",\n"
        << "    \"effective_px_per_m\": "
        << jsonNumber(effective_px_per_m, 9) << ",\n"
        << "    \"clean_radius_scale\": "
        << jsonNumber(context_.minimap.clean_radius_scale, 9) << ",\n"
        << "    \"outer_border_px\": "
        << jsonNumber(context_.minimap.outer_border_px, 9) << "\n"
        << "  },\n"
        << "  \"noise\": {\n"
        << "    \"level\": \"" << noiseLevelName(context_.noise.level)
        << "\",\n"
        << "    \"seed\": " << context_.noise.seed << ",\n"
        << "    \"pixel_sigma\": "
        << jsonNumber(context_.noise.pixel_sigma, 9) << ",\n"
        << "    \"blur_sigma\": "
        << jsonNumber(context_.noise.blur_sigma, 9) << ",\n"
        << "    \"jpeg_quality\": " << context_.noise.jpeg_quality << ",\n"
        << "    \"drop_probability\": "
        << jsonNumber(context_.noise.drop_probability, 9) << ",\n"
        << "    \"timestamp_jitter_ms\": "
        << jsonNumber(context_.noise.timestamp_jitter_ms, 9) << ",\n"
        << "    \"roi_offset_px\": " << context_.noise.roi_offset_px << ",\n"
        << "    \"minimap_scale_jitter\": "
        << jsonNumber(context_.noise.minimap_scale_jitter, 9) << ",\n"
        << "    \"occlusion_probability\": "
        << jsonNumber(context_.noise.occlusion_probability, 9) << ",\n"
        << "    \"dynamic_ui_probability\": "
        << jsonNumber(context_.noise.dynamic_ui_probability, 9) << "\n"
        << "  },\n"
        << "  \"trajectory\": {\n"
        << "    \"kind\": \"" << jsonEscape(context_.trajectory.kind)
        << "\",\n"
        << "    \"speed\": " << jsonNumber(context_.trajectory.speed, 9)
        << ",\n"
        << "    \"duration\": "
        << jsonNumber(context_.trajectory.duration, 9) << ",\n"
        << "    \"radius\": " << jsonNumber(context_.trajectory.radius, 9)
        << ",\n"
        << "    \"side_length\": "
        << jsonNumber(context_.trajectory.side_length, 9) << ",\n"
        << "    \"turns\": " << jsonNumber(context_.trajectory.turns, 9)
        << ",\n"
        << "    \"start_x\": " << jsonNumber(context_.trajectory.start_x, 9)
        << ",\n"
        << "    \"start_z\": " << jsonNumber(context_.trajectory.start_z, 9)
        << ",\n"
        << "    \"start_yaw\": "
        << jsonNumber(context_.trajectory.start_yaw, 12) << ",\n"
        << "    \"teleport_time\": "
        << jsonNumber(context_.trajectory.teleport_time, 9) << ",\n"
        << "    \"teleport_x\": "
        << jsonNumber(context_.trajectory.teleport_x, 9) << ",\n"
        << "    \"teleport_z\": "
        << jsonNumber(context_.trajectory.teleport_z, 9) << "\n"
        << "  },\n"
        << "  \"world\": {\n"
        << "    \"width_m\": " << jsonNumber(context_.world.width_m, 9)
        << ",\n"
        << "    \"depth_m\": " << jsonNumber(context_.world.depth_m, 9)
        << ",\n"
        << "    \"world_px_per_m\": "
        << jsonNumber(context_.world.world_px_per_m, 9) << ",\n"
        << "    \"minimap_px_per_m_at_1080p\": "
        << jsonNumber(context_.world.minimap_px_per_m_at_1080p, 9) << ",\n"
        << "    \"seed\": " << context_.world.seed << ",\n"
        << "    \"repeated_texture\": "
        << (context_.world.repeated_texture ? "true" : "false") << ",\n"
        << "    \"low_texture\": "
        << (context_.world.low_texture ? "true" : "false") << "\n"
        << "  },\n"
        << "  \"outputs\": {\n"
        << "    \"frames\": "
        << (context_.save_frames ? "true" : "false") << ",\n"
        << "    \"videos\": "
        << (context_.write_videos ? "true" : "false") << ",\n"
        << "    \"truth\": \"truth/poses.jsonl\"\n"
        << "  }\n"
        << "}\n";
    return true;
}

void SimGroundTruthWriter::writeFrame(const SimFrameTruth& frame) {
    if (!opened_) return;
    const SimPose& pose = frame.pose;
    const Eigen::Vector3d t = pose.T_mw.translation();
    const double yaw = pose.yaw();
    poses_ << "{\"frame\":" << pose.frame_index
           << ",\"video_frame\":" << frame.video_frame
           << ",\"timestamp\":" << jsonNumber(pose.timestamp, 12)
           << ",\"observed_timestamp\":"
           << jsonNumber(frame.observed_timestamp, 12)
           << ",\"segment_id\":" << pose.segment_id
           << ",\"valid\":" << (frame.valid ? "true" : "false")
           << ",\"dropped\":" << (frame.dropped ? "true" : "false")
           << ",\"occluded\":" << (frame.occluded ? "true" : "false")
           << ",\"blackout\":" << (frame.blackout ? "true" : "false")
           << ",\"T_mw\":" << matrix4x4Json(pose.T_mw)
           << ",\"T_cw\":" << matrix4x4Json(pose.T_cw)
           << ",\"T_mc\":" << matrix4x4Json(pose.T_mc)
           << ",\"world_position\":" << vector3Json(t)
           << ",\"minimap\":{\"x\":" << jsonNumber(t.x(), 12)
           << ",\"z\":" << jsonNumber(t.z(), 12)
           << ",\"yaw\":" << jsonNumber(yaw, 12) << "}"
           << ",\"velocity\":" << vector3Json(pose.velocity)
           << ",\"angular_velocity\":"
           << vector3Json(pose.angular_velocity)
           << ",\"intrinsics\":" << intrinsicsJson(context_.camera)
           << ",\"minimap_mode\":\""
           << (context_.minimap_mode == MinimapViewMode::Follow
                   ? "follow"
                   : "locked")
           << "\",\"minimap_scale\":"
           << jsonNumber(frame.minimap_scale, 9)
           << ",\"player_uv\":["
           << jsonNumber(frame.player_uv.x, 6) << ","
           << jsonNumber(frame.player_uv.y, 6) << "]"
           << ",\"player_yaw\":" << jsonNumber(frame.player_yaw, 12)
           << "}\n";

    trajectory_ << "{\"frame\":" << pose.frame_index
                << ",\"timestamp\":" << jsonNumber(pose.timestamp, 12)
                << ",\"x\":" << jsonNumber(t.x(), 9)
                << ",\"y\":" << jsonNumber(t.y(), 9)
                << ",\"z\":" << jsonNumber(t.z(), 9)
                << ",\"yaw\":" << jsonNumber(yaw, 12)
                << ",\"segment_id\":" << pose.segment_id
                << ",\"valid\":" << (frame.valid ? "true" : "false")
                << ",\"confidence\":1.0}\n";
}

void SimGroundTruthWriter::close() {
    if (poses_.is_open()) poses_.close();
    if (trajectory_.is_open()) trajectory_.close();
    opened_ = false;
}

} // namespace sim
} // namespace slam
