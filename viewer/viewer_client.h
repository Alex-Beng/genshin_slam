#ifndef SLAM_VIEWER_CLIENT_H
#define SLAM_VIEWER_CLIENT_H

#include "slam/result_protocol.h"
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace slam {

struct ViewerSnapshot {
    bool connected = false;
    std::string connection_state = "disconnected";
    std::string coordinate_frame = "local_minimap";
    uint64_t last_sequence = 0;
    int sequence_gaps = 0;
    int reconnect_count = 0;
    uint64_t messages_received = 0;
    double last_rtt_ms = 0.0;
    std::vector<PoseMessage> poses;
    DiagnosticsMessage diagnostics;
    std::vector<TrajectoryPointMessage> trajectory;
};

class ViewerClient {
public:
    ViewerClient(std::string host, int port, size_t max_trajectory = 50000);
    ~ViewerClient();

    ViewerClient(const ViewerClient&) = delete;
    ViewerClient& operator=(const ViewerClient&) = delete;

    void start();
    void stop();
    bool connected() const { return connected_.load(); }
    ViewerSnapshot snapshot() const;
    void requestFullState();
    void clearLocalTrajectory();

    bool waitForConnected(int timeout_ms) const;
    bool waitForMessages(uint64_t target, int timeout_ms) const;

private:
    std::string host_;
    int port_ = 0;
    size_t max_trajectory_ = 50000;
    std::atomic<bool> running_{false};
    std::atomic<bool> connected_{false};
    std::atomic<bool> request_full_state_{false};
    std::thread thread_;
    mutable std::mutex mutex_;
    mutable std::condition_variable cv_;
    ViewerSnapshot snapshot_;

    void run();
    bool connectWithTimeout(void* socket_out, int timeout_ms);
    bool sendAll(void* socket_handle, const std::string& message);
    void processLine(const std::string& line);
    void setConnectionState(bool connected, const std::string& state);
    void updateSequenceLocked(uint64_t sequence);
};

} // namespace slam

#endif // SLAM_VIEWER_CLIENT_H
