#include "slam/result_publisher.h"
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <limits>
#include <sstream>
#include <utility>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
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

bool wouldBlock() {
#ifdef _WIN32
    const int error = WSAGetLastError();
    return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS;
#else
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINPROGRESS;
#endif
}

int sendFlags() {
#ifdef _WIN32
    return 0;
#else
    return MSG_NOSIGNAL;
#endif
}

std::string socketErrorText(const std::string& prefix) {
#ifdef _WIN32
    return prefix + " (WSA error " + std::to_string(WSAGetLastError()) + ")";
#else
    return prefix + " (errno " + std::to_string(errno) + ")";
#endif
}

} // namespace

std::string ResultPublisher::makeEventLine(const PublishedEvent& event) {
    ResultEnvelope envelope;
    envelope.magic = kResultMagic;
    envelope.version = kResultProtocolVersion;
    envelope.type = event.type;
    envelope.sequence = event.sequence;
    envelope.timestamp = event.timestamp;
    switch (event.type) {
        case ResultMessageType::Pose:
            envelope.payload_json = encodePose(event.pose);
            break;
        case ResultMessageType::TrajectoryAppend:
            envelope.payload_json = encodeTrajectoryAppend(event.points);
            break;
        case ResultMessageType::Diagnostics:
            envelope.payload_json = encodeDiagnostics(event.diagnostics);
            break;
        case ResultMessageType::Reset:
            envelope.payload_json = encodeReset(event.reset);
            break;
        case ResultMessageType::FullState:
            envelope.payload_json =
                event.snapshot ? encodeFullState(*event.snapshot) : "{}";
            break;
        case ResultMessageType::Ping:
            envelope.payload_json = encodePing(event.ping_time);
            break;
        case ResultMessageType::Pong:
            envelope.payload_json = "{}";
            break;
        case ResultMessageType::Hello:
            envelope.payload_json = "{}";
            break;
    }
    return encodeEnvelope(envelope) + "\n";
}

ResultPublisher::ResultPublisher(ResultPublisherConfig config)
    : config_(std::move(config)) {
    snapshot_.coordinate_frame = config_.coordinate_frame;
}

ResultPublisher::~ResultPublisher() {
    stop();
}

bool ResultPublisher::initSocket(std::string* error) {
#ifdef _WIN32
    WSADATA data;
    const int rc = WSAStartup(MAKEWORD(2, 2), &data);
    if (rc != 0) {
        if (error) *error = "WSAStartup failed: " + std::to_string(rc);
        return false;
    }
    winsock_started_ = true;
#endif

    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = AI_PASSIVE;
    addrinfo* results = nullptr;
    const std::string port_text = std::to_string(config_.port);
    const char* host = config_.host.empty() ? nullptr : config_.host.c_str();
    const int gai = getaddrinfo(host, port_text.c_str(), &hints, &results);
    if (gai != 0) {
        if (error) *error = "getaddrinfo failed: " + std::to_string(gai);
        cleanupSocket();
        return false;
    }

    SocketHandle listener = kInvalidSocket;
    std::string last_error;
    for (addrinfo* ai = results; ai != nullptr; ai = ai->ai_next) {
        SocketHandle candidate =
            socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (candidate == kInvalidSocket) {
            last_error = socketErrorText("socket failed");
            continue;
        }
        int yes = 1;
        setsockopt(candidate, SOL_SOCKET, SO_REUSEADDR,
                   reinterpret_cast<const char*>(&yes), sizeof(yes));
        if (bind(candidate, ai->ai_addr, (int)ai->ai_addrlen) != 0) {
            last_error = socketErrorText("bind failed");
            closeSocketHandle(candidate);
            continue;
        }
        if (listen(candidate, 8) != 0) {
            last_error = socketErrorText("listen failed");
            closeSocketHandle(candidate);
            continue;
        }
        listener = candidate;
        break;
    }
    freeaddrinfo(results);
    if (listener == kInvalidSocket) {
        if (error) {
            *error = last_error.empty() ? "could not bind listening socket"
                                        : last_error;
        }
        cleanupSocket();
        return false;
    }
    if (!setNonBlocking(listener)) {
        if (error) *error = socketErrorText("non-blocking listener failed");
        closeSocketHandle(listener);
        cleanupSocket();
        return false;
    }

    sockaddr_in bound{};
#ifdef _WIN32
    int bound_len = sizeof(bound);
#else
    socklen_t bound_len = sizeof(bound);
#endif
    if (getsockname(listener, reinterpret_cast<sockaddr*>(&bound),
                    &bound_len) == 0) {
        bound_port_ = ntohs(bound.sin_port);
    } else {
        bound_port_ = config_.port;
    }
    listener_ = static_cast<uintptr_t>(listener);
    return true;
}

void ResultPublisher::cleanupSocket() {
    if (listener_ != 0) {
        closeSocketHandle(static_cast<SocketHandle>(listener_));
        listener_ = 0;
    }
#ifdef _WIN32
    if (winsock_started_) {
        WSACleanup();
        winsock_started_ = false;
    }
#endif
}

bool ResultPublisher::start(std::string* error) {
    if (running_.load()) return true;
    if (!initSocket(error)) return false;
    running_.store(true);
    network_thread_ = std::thread(&ResultPublisher::networkLoop, this);
    return true;
}

void ResultPublisher::stop() {
    const bool was_running = running_.exchange(false);
    if (network_thread_.joinable()) network_thread_.join();
    if (was_running || listener_ != 0 || winsock_started_) cleanupSocket();
}

void ResultPublisher::setCoordinateFrame(const std::string& coordinate_frame) {
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot_.coordinate_frame = coordinate_frame;
}

void ResultPublisher::enqueueLocked(PublishedEvent&& event) {
    if (config_.max_queue == 0) {
        ++stats_.dropped;
        return;
    }
    while (queue_.size() >= config_.max_queue) {
        queue_.pop_front();
        ++stats_.dropped;
    }
    queue_.push_back(std::move(event));
    ++stats_.queued;
}

void ResultPublisher::publishPose(const PoseMessage& pose) {
    std::lock_guard<std::mutex> lock(mutex_);
    const uint64_t sequence = ++sequence_;
    PublishedEvent event;
    event.type = ResultMessageType::Pose;
    event.sequence = sequence;
    event.timestamp = pose.timestamp;
    event.pose = pose;
    event.pose.sequence = sequence;

    bool replaced = false;
    for (auto& existing : snapshot_.poses) {
        if (existing.pose_type == event.pose.pose_type) {
            existing = event.pose;
            replaced = true;
            break;
        }
    }
    if (!replaced) {
        if (snapshot_.poses.size() < 3) snapshot_.poses.push_back(event.pose);
        else snapshot_.poses.back() = event.pose;
    }
    snapshot_.has_pose = true;
    snapshot_.sequence = sequence;
    enqueueLocked(std::move(event));
    cv_.notify_one();
}

void ResultPublisher::publishTrajectoryPoint(
    const TrajectoryPointMessage& point) {
    publishTrajectoryPoints(std::vector<TrajectoryPointMessage>{point});
}

void ResultPublisher::publishTrajectoryPoints(
    const std::vector<TrajectoryPointMessage>& points) {
    if (points.empty()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    const uint64_t sequence = ++sequence_;
    PublishedEvent event;
    event.type = ResultMessageType::TrajectoryAppend;
    event.sequence = sequence;
    event.timestamp = points.back().timestamp;
    event.points = points;

    snapshot_.trajectory.insert(snapshot_.trajectory.end(), points.begin(),
                                points.end());
    if (snapshot_.trajectory.size() > config_.max_trajectory) {
        snapshot_.trajectory.erase(
            snapshot_.trajectory.begin(),
            snapshot_.trajectory.begin() +
                (std::ptrdiff_t)(snapshot_.trajectory.size() -
                                 config_.max_trajectory));
    }
    snapshot_.sequence = sequence;
    enqueueLocked(std::move(event));
    cv_.notify_one();
}

void ResultPublisher::publishDiagnostics(
    const DiagnosticsMessage& diagnostics) {
    std::lock_guard<std::mutex> lock(mutex_);
    const uint64_t sequence = ++sequence_;
    PublishedEvent event;
    event.type = ResultMessageType::Diagnostics;
    event.sequence = sequence;
    event.timestamp = diagnostics.timestamp;
    event.diagnostics = diagnostics;
    event.diagnostics.sequence = sequence;

    snapshot_.diagnostics = event.diagnostics;
    snapshot_.has_diagnostics = true;
    snapshot_.sequence = sequence;
    enqueueLocked(std::move(event));
    cv_.notify_one();
}

void ResultPublisher::publishReset(const ResetMessage& reset) {
    std::lock_guard<std::mutex> lock(mutex_);
    const uint64_t sequence = ++sequence_;
    PublishedEvent event;
    event.type = ResultMessageType::Reset;
    event.sequence = sequence;
    event.timestamp = nowSeconds();
    event.reset = reset;

    if (!reset.coordinate_frame.empty()) {
        snapshot_.coordinate_frame = reset.coordinate_frame;
    }
    snapshot_.diagnostics.segment_id = reset.segment_id;
    if (reset.clear_trajectory) {
        snapshot_.trajectory.clear();
        snapshot_.poses.clear();
        snapshot_.has_pose = false;
    }
    snapshot_.sequence = sequence;
    enqueueLocked(std::move(event));
    cv_.notify_one();
}

void ResultPublisher::publishFullState(const ResultSnapshot& snapshot) {
    std::lock_guard<std::mutex> lock(mutex_);
    const uint64_t sequence = ++sequence_;
    PublishedEvent event;
    event.type = ResultMessageType::FullState;
    event.sequence = sequence;
    event.timestamp = nowSeconds();
    event.snapshot = std::make_shared<ResultSnapshot>(snapshot);

    snapshot_ = snapshot;
    snapshot_.sequence = sequence;
    if (snapshot_.coordinate_frame.empty()) {
        snapshot_.coordinate_frame = config_.coordinate_frame;
    }
    event.snapshot->sequence = sequence;
    enqueueLocked(std::move(event));
    cv_.notify_one();
}

void ResultPublisher::publishPing() {
    std::lock_guard<std::mutex> lock(mutex_);
    const uint64_t sequence = ++sequence_;
    PublishedEvent event;
    event.type = ResultMessageType::Ping;
    event.sequence = sequence;
    event.timestamp = nowSeconds();
    event.ping_time = event.timestamp;
    enqueueLocked(std::move(event));
    cv_.notify_one();
}

ResultSnapshot ResultPublisher::latestSnapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return snapshot_;
}

ResultPublisher::Stats ResultPublisher::stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

void ResultPublisher::networkLoop() {
    struct Client {
        SocketHandle socket = kInvalidSocket;
        std::string out;
        std::string in;
        bool handshaken = false;
        uint64_t synced_sequence = 0;
    };

    std::vector<Client> clients;
    const SocketHandle listener = static_cast<SocketHandle>(listener_);
    const char* capabilities[] = {"HELLO", "FULL_STATE", "POSE",
                                  "TRAJECTORY_APPEND", "DIAGNOSTICS",
                                  "RESET", "PING", "PONG"};

    const auto disconnect = [&](size_t index) {
        closeSocketHandle(clients[index].socket);
        clients.erase(clients.begin() + (std::ptrdiff_t)index);
        std::lock_guard<std::mutex> lock(mutex_);
        if (stats_.clients_connected > 0) --stats_.clients_connected;
    };

    bool draining = false;
    std::chrono::steady_clock::time_point drain_deadline;
    while (true) {
        const auto cycle_start = std::chrono::steady_clock::now();
        if (!running_.load()) {
            if (!draining) {
                draining = true;
                drain_deadline =
                    cycle_start +
                    std::chrono::milliseconds(
                        std::max(0, config_.stop_drain_timeout_ms));
            }
            if (cycle_start >= drain_deadline) break;
        }

        while (true) {
            SocketHandle incoming = accept(listener, nullptr, nullptr);
            if (incoming == kInvalidSocket) break;
            if (clients.size() >= config_.max_clients) {
                closeSocketHandle(incoming);
                continue;
            }
            setNonBlocking(incoming);
            int yes = 1;
            setsockopt(incoming, IPPROTO_TCP, TCP_NODELAY,
                       reinterpret_cast<const char*>(&yes), sizeof(yes));
            Client client;
            client.socket = incoming;

            std::string coordinate_frame;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                coordinate_frame = snapshot_.coordinate_frame;
                ++stats_.clients_total;
                ++stats_.clients_connected;
            }
            HelloMessage hello;
            hello.role = "SLAM";
            hello.coordinate_frame = coordinate_frame;
            for (const char* capability : capabilities) {
                hello.capabilities.emplace_back(capability);
            }
            client.out += encodeEnvelope(
                makeEnvelope(ResultMessageType::Hello, 0, nowSeconds(),
                             encodeHello(hello)));
            client.out.push_back('\n');
            clients.push_back(std::move(client));
        }

        std::vector<PublishedEvent> events;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            while (!queue_.empty()) {
                events.push_back(std::move(queue_.front()));
                queue_.pop_front();
            }
        }

        struct SerializedEvent {
            uint64_t sequence = 0;
            ResultMessageType type = ResultMessageType::Ping;
            std::string line;
        };
        std::vector<SerializedEvent> serialized;
        serialized.reserve(events.size());
        for (const auto& event : events) {
            serialized.push_back(
                SerializedEvent{event.sequence, event.type,
                                makeEventLine(event)});
        }

        for (size_t ci = 0; ci < clients.size(); ++ci) {
            Client& client = clients[ci];
            if (!client.handshaken) continue;
            for (const auto& event : serialized) {
                if (event.type == ResultMessageType::FullState) {
                    if (event.sequence <= client.synced_sequence) continue;
                    client.synced_sequence = event.sequence;
                    client.out += event.line;
                    std::lock_guard<std::mutex> lock(mutex_);
                    ++stats_.sent;
                    continue;
                }
                if (event.sequence <= client.synced_sequence) continue;
                client.out += event.line;
                std::lock_guard<std::mutex> lock(mutex_);
                ++stats_.sent;
            }
        }

        for (size_t ci = 0; ci < clients.size();) {
            Client& client = clients[ci];
            char buffer[8192];
            const int received =
                recv(client.socket, buffer, (int)sizeof(buffer), 0);
            if (received > 0) {
                client.in.append(buffer, (size_t)received);
                size_t newline = std::string::npos;
                while ((newline = client.in.find('\n')) != std::string::npos) {
                    std::string line = client.in.substr(0, newline);
                    client.in.erase(0, newline + 1);
                    if (!line.empty() && line.back() == '\r') line.pop_back();
                    if (line.empty()) continue;

                    ResultEnvelope envelope;
                    std::string parse_error;
                    if (!decodeEnvelope(line, envelope, &parse_error)) {
                        continue;
                    }
                    if (envelope.type == ResultMessageType::Hello ||
                        envelope.type == ResultMessageType::FullState) {
                        client.handshaken = true;
                        ResultSnapshot snapshot;
                        {
                            std::lock_guard<std::mutex> lock(mutex_);
                            snapshot = snapshot_;
                        }
                        client.synced_sequence = snapshot.sequence;
                        client.out += encodeEnvelope(makeEnvelope(
                            ResultMessageType::FullState, snapshot.sequence,
                            nowSeconds(), encodeFullState(snapshot)));
                        client.out.push_back('\n');
                    } else if (envelope.type == ResultMessageType::Ping) {
                        double client_time = 0.0;
                        decodePing(envelope.payload_json, client_time);
                        client.out += encodeEnvelope(makeEnvelope(
                            ResultMessageType::Pong, 0, nowSeconds(),
                            encodePong(client_time, nowSeconds())));
                        client.out.push_back('\n');
                    }
                }
            } else if (received == 0) {
                disconnect(ci);
                continue;
            } else if (!wouldBlock()) {
                disconnect(ci);
                continue;
            }
            ++ci;
        }

        for (size_t ci = 0; ci < clients.size();) {
            Client& client = clients[ci];
            bool disconnect_client = false;
            while (!client.out.empty()) {
                const int chunk = (int)std::min<size_t>(
                    client.out.size(), 65536);
                const int sent =
                    (int)::send(client.socket, client.out.data(), chunk,
                                sendFlags());
                if (sent > 0) {
                    client.out.erase(0, (size_t)sent);
                } else if (sent < 0 && wouldBlock()) {
                    break;
                } else {
                    disconnect_client = true;
                    break;
                }
            }
            if (!disconnect_client &&
                client.out.size() > config_.max_client_backlog_bytes) {
                disconnect_client = true;
                std::lock_guard<std::mutex> lock(mutex_);
                ++stats_.dropped;
            }
            if (disconnect_client) {
                disconnect(ci);
                continue;
            }
            ++ci;
        }

        if (!running_.load()) {
            bool queue_empty = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                queue_empty = queue_.empty();
            }
            bool out_empty = true;
            for (const auto& client : clients) {
                if (!client.out.empty()) {
                    out_empty = false;
                    break;
                }
            }
            if (queue_empty && out_empty) break;
        }

        std::this_thread::sleep_for(
            std::chrono::milliseconds(running_.load() ? 5 : 1));
    }

    for (auto& client : clients) closeSocketHandle(client.socket);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.clients_connected = 0;
    }
    if (listener_ != 0) {
        closeSocketHandle(static_cast<SocketHandle>(listener_));
        listener_ = 0;
    }
}

} // namespace slam
