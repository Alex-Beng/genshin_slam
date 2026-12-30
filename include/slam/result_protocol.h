#ifndef SLAM_RESULT_PROTOCOL_H
#define SLAM_RESULT_PROTOCOL_H

#include "slam/result_snapshot.h"
#include "slam/types.h"
#include <cstdint>
#include <string>
#include <vector>

namespace slam {

constexpr const char* kResultMagic = "GSLAM";

struct ResultEnvelope {
    std::string magic = kResultMagic;
    uint16_t version = kResultProtocolVersion;
    ResultMessageType type = ResultMessageType::Hello;
    uint64_t sequence = 0;
    double timestamp = 0.0;
    std::string payload_json = "{}";
};

const char* resultMessageTypeName(ResultMessageType type);
bool resultMessageTypeFromName(const std::string& name,
                               ResultMessageType& type);

std::string encodeEnvelope(const ResultEnvelope& envelope);
bool decodeEnvelope(const std::string& line, ResultEnvelope& envelope,
                    std::string* error = nullptr);
ResultEnvelope makeEnvelope(ResultMessageType type, uint64_t sequence,
                            double timestamp,
                            const std::string& payload_json);

std::string encodePose(const PoseMessage& pose);
bool decodePose(const std::string& json, PoseMessage& pose,
                std::string* error = nullptr);
std::string encodeTrajectoryPoint(const TrajectoryPointMessage& point);
bool decodeTrajectoryPoint(const std::string& json,
                           TrajectoryPointMessage& point,
                           std::string* error = nullptr);
std::string encodeTrajectoryAppend(
    const std::vector<TrajectoryPointMessage>& points);
bool decodeTrajectoryAppend(const std::string& json,
                            std::vector<TrajectoryPointMessage>& points,
                            std::string* error = nullptr);
std::string encodeDiagnostics(const DiagnosticsMessage& diagnostics);
bool decodeDiagnostics(const std::string& json,
                       DiagnosticsMessage& diagnostics,
                       std::string* error = nullptr);
std::string encodeFullState(const ResultSnapshot& snapshot);
bool decodeFullState(const std::string& json, ResultSnapshot& snapshot,
                     std::string* error = nullptr);
std::string encodeHello(const HelloMessage& hello);
bool decodeHello(const std::string& json, HelloMessage& hello,
                 std::string* error = nullptr);
std::string encodeReset(const ResetMessage& reset);
bool decodeReset(const std::string& json, ResetMessage& reset,
                 std::string* error = nullptr);
std::string encodePing(double client_time);
bool decodePing(const std::string& json, double& client_time);
std::string encodePong(double client_time, double server_time);
bool decodePong(const std::string& json, double& client_time,
                double& server_time);

PoseMessage poseFromSE3(const SE3& T, double timestamp, uint32_t frame_id,
                        uint8_t pose_type, uint64_t sequence = 0);

} // namespace slam

#endif // SLAM_RESULT_PROTOCOL_H
