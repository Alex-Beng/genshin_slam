#ifndef SLAM_RESULT_SNAPSHOT_H
#define SLAM_RESULT_SNAPSHOT_H

#include <cstdint>
#include <string>
#include <vector>

namespace slam {

constexpr uint16_t kResultProtocolVersion = 1;

enum class ResultMessageType : uint16_t {
    Hello = 1,
    FullState = 2,
    Pose = 3,
    TrajectoryAppend = 4,
    Diagnostics = 5,
    Reset = 6,
    Ping = 7,
    Pong = 8,
};

enum class PoseType : uint8_t {
    Camera = 0,
    Character = 1,
    Map = 2,
};

struct PoseMessage {
    double timestamp = 0.0;
    uint64_t sequence = 0;
    double position[3] = {0.0, 0.0, 0.0};
    double quaternion[4] = {1.0, 0.0, 0.0, 0.0};
    double velocity[3] = {0.0, 0.0, 0.0};
    uint32_t frame_id = 0;
    uint8_t pose_type = 0;
};

struct TrajectoryPointMessage {
    double timestamp = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yaw = 0.0;
    float confidence = 0.0f;
    uint32_t segment_id = 0;
    bool valid = true;
};

struct DiagnosticsMessage {
    double timestamp = 0.0;
    uint64_t sequence = 0;
    double residual = 0.0;
    double covariance_diag[12] = {};
    double covariance_min_eigenvalue = 0.0;
    double tracking_confidence = 0.0;
    double frame_quality = 0.0;
    int inliers = 0;
    int graph_nodes = 0;
    int graph_iterations = 0;
    double graph_cost = 0.0;
    std::string tracking_state = "OK";
    uint32_t segment_id = 0;
    uint32_t frame_id = 0;
};

struct HelloMessage {
    std::string role = "SLAM";
    uint16_t version = kResultProtocolVersion;
    std::string encoding = "jsonl";
    std::string coordinate_frame = "local_minimap";
    std::vector<std::string> capabilities;
};

struct ResetMessage {
    std::string coordinate_frame = "local_minimap";
    uint32_t segment_id = 0;
    std::string reason;
    bool clear_trajectory = true;
};

struct ResultSnapshot {
    uint64_t sequence = 0;
    std::string coordinate_frame = "local_minimap";
    std::vector<PoseMessage> poses;
    DiagnosticsMessage diagnostics;
    std::vector<TrajectoryPointMessage> trajectory;
    bool has_pose = false;
    bool has_diagnostics = false;
};

} // namespace slam

#endif // SLAM_RESULT_SNAPSHOT_H
