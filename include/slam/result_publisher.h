#ifndef SLAM_RESULT_PUBLISHER_H
#define SLAM_RESULT_PUBLISHER_H

#include "slam/result_protocol.h"
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace slam {

struct ResultPublisherConfig {
    std::string host = "127.0.0.1";
    int port = 8765;
    size_t max_queue = 256;
    size_t max_trajectory = 20000;
    size_t max_clients = 8;
    size_t max_client_backlog_bytes = 4 * 1024 * 1024;
    int stop_drain_timeout_ms = 1000;
    std::string coordinate_frame = "local_minimap";
};

class ResultPublisher {
public:
    struct Stats {
        uint64_t queued = 0;
        uint64_t sent = 0;
        uint64_t dropped = 0;
        uint64_t clients_connected = 0;
        uint64_t clients_total = 0;
    };

    explicit ResultPublisher(ResultPublisherConfig config = {});
    ~ResultPublisher();

    ResultPublisher(const ResultPublisher&) = delete;
    ResultPublisher& operator=(const ResultPublisher&) = delete;

    bool start(std::string* error = nullptr);
    void stop();
    bool running() const { return running_.load(); }
    int boundPort() const { return bound_port_; }
    const ResultPublisherConfig& config() const { return config_; }

    void setCoordinateFrame(const std::string& coordinate_frame);
    void publishPose(const PoseMessage& pose);
    void publishTrajectoryPoint(const TrajectoryPointMessage& point);
    void publishTrajectoryPoints(
        const std::vector<TrajectoryPointMessage>& points);
    void publishDiagnostics(const DiagnosticsMessage& diagnostics);
    void publishReset(const ResetMessage& reset);
    void publishFullState(const ResultSnapshot& snapshot);
    void publishPing();

    ResultSnapshot latestSnapshot() const;
    Stats stats() const;

private:
    struct PublishedEvent {
        ResultMessageType type = ResultMessageType::Ping;
        uint64_t sequence = 0;
        double timestamp = 0.0;
        PoseMessage pose;
        std::vector<TrajectoryPointMessage> points;
        DiagnosticsMessage diagnostics;
        ResetMessage reset;
        std::shared_ptr<ResultSnapshot> snapshot;
        double ping_time = 0.0;
    };

    ResultPublisherConfig config_;
    std::atomic<bool> running_{false};
    int bound_port_ = 0;
    uint64_t sequence_ = 0;
    ResultSnapshot snapshot_;
    std::deque<PublishedEvent> queue_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    Stats stats_;
    std::thread network_thread_;
    uintptr_t listener_ = 0;
    bool winsock_started_ = false;

    bool initSocket(std::string* error);
    void cleanupSocket();
    void networkLoop();
    void enqueueLocked(PublishedEvent&& event);
    static std::string makeEventLine(const PublishedEvent& event);
};

} // namespace slam

#endif // SLAM_RESULT_PUBLISHER_H
