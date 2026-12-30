#include "viewer/viewer_client.h"
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <utility>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace slam {

namespace {

#ifdef _WIN32
using SocketHandle = SOCKET;
constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;
#else
using SocketHandle = int;
constexpr SocketHandle kInvalidSocket = -1;
#endif

double nowSeconds() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration<double>(now).count();
}

void closeSocketHandle(SocketHandle socket) {
    if (socket == kInvalidSocket) return;
#ifdef _WIN32
    closesocket(socket);
#else
    close(socket);
#endif
}

bool wouldBlock() {
#ifdef _WIN32
    const int error = WSAGetLastError();
    return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS;
#else
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINPROGRESS;
#endif
}

bool setNonBlocking(SocketHandle socket) {
#ifdef _WIN32
    u_long mode = 1;
    return ioctlsocket(socket, FIONBIO, &mode) == 0;
#else
    const int flags = fcntl(socket, F_GETFL, 0);
    if (flags < 0) return false;
    return fcntl(socket, F_SETFL, flags | O_NONBLOCK) == 0;
#endif
}

void sleepInterruptible(const std::atomic<bool>& running, int milliseconds) {
    const int slices = std::max(1, milliseconds / 25);
    const int slice_ms = std::max(1, milliseconds / slices);
    for (int i = 0; i < slices && running.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(slice_ms));
    }
}

} // namespace

ViewerClient::ViewerClient(std::string host, int port, size_t max_trajectory)
    : host_(std::move(host)), port_(port), max_trajectory_(max_trajectory) {}

ViewerClient::~ViewerClient() {
    stop();
}

void ViewerClient::start() {
    if (running_.exchange(true)) return;
    thread_ = std::thread(&ViewerClient::run, this);
}

void ViewerClient::stop() {
    if (!running_.exchange(false)) {
        if (thread_.joinable()) thread_.join();
        return;
    }
    cv_.notify_all();
    if (thread_.joinable()) thread_.join();
}

ViewerSnapshot ViewerClient::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return snapshot_;
}

void ViewerClient::requestFullState() {
    request_full_state_.store(true);
}

void ViewerClient::clearLocalTrajectory() {
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot_.trajectory.clear();
}

bool ViewerClient::waitForConnected(int timeout_ms) const {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                        [&] { return snapshot_.connected; });
}

bool ViewerClient::waitForMessages(uint64_t target, int timeout_ms) const {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                        [&] {
                            return snapshot_.messages_received >= target;
                        });
}

void ViewerClient::setConnectionState(bool connected,
                                      const std::string& state) {
    connected_.store(connected);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot_.connected = connected;
        snapshot_.connection_state = state;
    }
    cv_.notify_all();
}

void ViewerClient::updateSequenceLocked(uint64_t sequence) {
    if (sequence == 0) return;
    if (snapshot_.last_sequence != 0 &&
        sequence > snapshot_.last_sequence + 1) {
        snapshot_.sequence_gaps +=
            (int)(sequence - snapshot_.last_sequence - 1);
    }
    if (sequence > snapshot_.last_sequence) {
        snapshot_.last_sequence = sequence;
    }
}

bool ViewerClient::connectWithTimeout(void* socket_out, int timeout_ms) {
#ifdef _WIN32
    WSADATA data;
    const int rc = WSAStartup(MAKEWORD(2, 2), &data);
    if (rc != 0) return false;
#endif
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* results = nullptr;
    const std::string port_text = std::to_string(port_);
    if (getaddrinfo(host_.c_str(), port_text.c_str(), &hints, &results) != 0) {
#ifdef _WIN32
        WSACleanup();
#endif
        return false;
    }

    SocketHandle connected_socket = kInvalidSocket;
    for (addrinfo* ai = results; ai != nullptr; ai = ai->ai_next) {
        SocketHandle candidate =
            socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (candidate == kInvalidSocket) continue;
        setNonBlocking(candidate);
        const int rc = connect(candidate, ai->ai_addr, (int)ai->ai_addrlen);
        if (rc == 0) {
            connected_socket = candidate;
            break;
        }
        if (!wouldBlock()) {
            closeSocketHandle(candidate);
            continue;
        }

        fd_set write_fds;
        FD_ZERO(&write_fds);
        FD_SET(candidate, &write_fds);
        timeval timeout{timeout_ms / 1000,
                        (timeout_ms % 1000) * 1000};
#ifdef _WIN32
        const int ready = select(0, nullptr, &write_fds, nullptr, &timeout);
#else
        const int ready =
            select(candidate + 1, nullptr, &write_fds, nullptr, &timeout);
#endif
        if (ready <= 0) {
            closeSocketHandle(candidate);
            continue;
        }
        int socket_error = 0;
#ifdef _WIN32
        int error_len = sizeof(socket_error);
#else
        socklen_t error_len = sizeof(socket_error);
#endif
        getsockopt(candidate, SOL_SOCKET, SO_ERROR,
                   reinterpret_cast<char*>(&socket_error), &error_len);
        if (socket_error != 0) {
            closeSocketHandle(candidate);
            continue;
        }
        connected_socket = candidate;
        break;
    }
    freeaddrinfo(results);

    if (connected_socket == kInvalidSocket) {
#ifdef _WIN32
        WSACleanup();
#endif
        return false;
    }
    if (socket_out) {
        *reinterpret_cast<SocketHandle*>(socket_out) = connected_socket;
    }
    return true;
}

bool ViewerClient::sendAll(void* socket_handle, const std::string& message) {
    SocketHandle socket = *reinterpret_cast<SocketHandle*>(socket_handle);
    size_t offset = 0;
    while (offset < message.size() && running_.load()) {
#ifdef _WIN32
        const int sent =
            (int)::send(socket, message.data() + offset,
                        (int)(message.size() - offset), 0);
#else
        const int sent =
            (int)::send(socket, message.data() + offset,
                        message.size() - offset, MSG_NOSIGNAL);
#endif
        if (sent > 0) {
            offset += (size_t)sent;
            continue;
        }
        if (sent < 0 && wouldBlock()) {
            fd_set write_fds;
            FD_ZERO(&write_fds);
            FD_SET(socket, &write_fds);
            timeval timeout{0, 100000};
#ifdef _WIN32
            select(0, nullptr, &write_fds, nullptr, &timeout);
#else
            select(socket + 1, nullptr, &write_fds, nullptr, &timeout);
#endif
            continue;
        }
        return false;
    }
    return offset == message.size();
}

void ViewerClient::processLine(const std::string& line) {
    ResultEnvelope envelope;
    if (!decodeEnvelope(line, envelope, nullptr)) return;

    if (envelope.type == ResultMessageType::Hello) {
        HelloMessage hello;
        if (!decodeHello(envelope.payload_json, hello, nullptr)) return;
        std::lock_guard<std::mutex> lock(mutex_);
        if (!hello.coordinate_frame.empty()) {
            snapshot_.coordinate_frame = hello.coordinate_frame;
        }
        ++snapshot_.messages_received;
    } else if (envelope.type == ResultMessageType::FullState) {
        ResultSnapshot full;
        if (!decodeFullState(envelope.payload_json, full, nullptr)) return;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            snapshot_.coordinate_frame = full.coordinate_frame;
            snapshot_.poses = full.poses;
            snapshot_.diagnostics = full.diagnostics;
            snapshot_.trajectory = full.trajectory;
            if (snapshot_.trajectory.size() > max_trajectory_) {
                snapshot_.trajectory.erase(
                    snapshot_.trajectory.begin(),
                    snapshot_.trajectory.begin() +
                        (std::ptrdiff_t)(snapshot_.trajectory.size() -
                                         max_trajectory_));
            }
            snapshot_.last_sequence = full.sequence;
            ++snapshot_.messages_received;
        }
        cv_.notify_all();
    } else if (envelope.type == ResultMessageType::Pose) {
        PoseMessage pose;
        if (!decodePose(envelope.payload_json, pose, nullptr)) return;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            bool replaced = false;
            for (auto& existing : snapshot_.poses) {
                if (existing.pose_type == pose.pose_type) {
                    existing = pose;
                    replaced = true;
                    break;
                }
            }
            if (!replaced && snapshot_.poses.size() < 3) {
                snapshot_.poses.push_back(pose);
            }
            updateSequenceLocked(envelope.sequence);
            ++snapshot_.messages_received;
        }
        cv_.notify_all();
    } else if (envelope.type == ResultMessageType::TrajectoryAppend) {
        std::vector<TrajectoryPointMessage> points;
        if (!decodeTrajectoryAppend(envelope.payload_json, points, nullptr)) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            snapshot_.trajectory.insert(snapshot_.trajectory.end(),
                                        points.begin(), points.end());
            if (snapshot_.trajectory.size() > max_trajectory_) {
                snapshot_.trajectory.erase(
                    snapshot_.trajectory.begin(),
                    snapshot_.trajectory.begin() +
                        (std::ptrdiff_t)(snapshot_.trajectory.size() -
                                         max_trajectory_));
            }
            updateSequenceLocked(envelope.sequence);
            ++snapshot_.messages_received;
        }
        cv_.notify_all();
    } else if (envelope.type == ResultMessageType::Diagnostics) {
        DiagnosticsMessage diagnostics;
        if (!decodeDiagnostics(envelope.payload_json, diagnostics, nullptr)) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            snapshot_.diagnostics = diagnostics;
            updateSequenceLocked(envelope.sequence);
            ++snapshot_.messages_received;
        }
        cv_.notify_all();
    } else if (envelope.type == ResultMessageType::Reset) {
        ResetMessage reset;
        if (!decodeReset(envelope.payload_json, reset, nullptr)) return;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            snapshot_.coordinate_frame = reset.coordinate_frame;
            if (reset.clear_trajectory) {
                snapshot_.trajectory.clear();
                snapshot_.poses.clear();
            }
            updateSequenceLocked(envelope.sequence);
            ++snapshot_.messages_received;
        }
        request_full_state_.store(true);
        cv_.notify_all();
    } else if (envelope.type == ResultMessageType::Ping) {
        double client_time = 0.0;
        if (!decodePing(envelope.payload_json, client_time)) return;
        request_full_state_.store(false);
        std::lock_guard<std::mutex> lock(mutex_);
        updateSequenceLocked(envelope.sequence);
    } else if (envelope.type == ResultMessageType::Pong) {
        double client_time = 0.0, server_time = 0.0;
        if (!decodePong(envelope.payload_json, client_time, server_time)) {
            return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        const double sent_time = client_time;
        snapshot_.last_rtt_ms = std::max(0.0, (nowSeconds() - sent_time) * 1000.0);
    }
}

void ViewerClient::run() {
    int backoff_ms = 300;
    int successful_connections = 0;
    double last_ping = 0.0;
    while (running_.load()) {
        SocketHandle socket = kInvalidSocket;
        if (!connectWithTimeout(&socket, 1500)) {
            setConnectionState(false, "reconnecting");
            sleepInterruptible(running_, backoff_ms);
            backoff_ms = std::min(backoff_ms + 300, 1500);
            continue;
        }

        backoff_ms = 300;
        ++successful_connections;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            snapshot_.reconnect_count = successful_connections - 1;
        }
        setConnectionState(true, "connected");
        last_ping = nowSeconds();

        HelloMessage hello;
        hello.role = "VIEWER";
        hello.coordinate_frame = "";
        hello.capabilities = {"FULL_STATE", "POSE", "TRAJECTORY_APPEND",
                              "DIAGNOSTICS", "PING", "PONG"};
        std::string hello_line = encodeEnvelope(
            makeEnvelope(ResultMessageType::Hello, 0, nowSeconds(),
                         encodeHello(hello)));
        hello_line.push_back('\n');
        if (!sendAll(&socket, hello_line)) {
            closeSocketHandle(socket);
#ifdef _WIN32
            WSACleanup();
#endif
            setConnectionState(false, "reconnecting");
            continue;
        }

        std::string input;
        bool was_connected = true;
        while (running_.load() && was_connected) {
            if (request_full_state_.exchange(false)) {
                if (!sendAll(&socket, hello_line)) {
                    was_connected = false;
                    break;
                }
            }
            const double now = nowSeconds();
            if (now - last_ping > 2.0) {
                last_ping = now;
                std::string ping = encodeEnvelope(
                    makeEnvelope(ResultMessageType::Ping, 0, now,
                                 encodePing(now)));
                ping.push_back('\n');
                sendAll(&socket, ping);
            }

            fd_set read_fds;
            FD_ZERO(&read_fds);
            FD_SET(socket, &read_fds);
            timeval timeout{0, 100000};
#ifdef _WIN32
            const int ready =
                select(0, &read_fds, nullptr, nullptr, &timeout);
#else
            const int ready =
                select(socket + 1, &read_fds, nullptr, nullptr, &timeout);
#endif
            if (ready == 0) continue;
            if (ready < 0) {
                if (wouldBlock()) continue;
                was_connected = false;
                break;
            }

            char buffer[16384];
            const int received =
                recv(socket, buffer, (int)sizeof(buffer), 0);
            if (received > 0) {
                input.append(buffer, (size_t)received);
                size_t newline = std::string::npos;
                while ((newline = input.find('\n')) != std::string::npos) {
                    std::string line = input.substr(0, newline);
                    input.erase(0, newline + 1);
                    if (!line.empty() && line.back() == '\r') line.pop_back();
                    if (!line.empty()) processLine(line);
                }
            } else if (received == 0) {
                was_connected = false;
            } else if (!wouldBlock()) {
                was_connected = false;
            }
        }

        closeSocketHandle(socket);
#ifdef _WIN32
        WSACleanup();
#endif
        setConnectionState(false, "reconnecting");
    }
    setConnectionState(false, "stopped");
}

} // namespace slam
