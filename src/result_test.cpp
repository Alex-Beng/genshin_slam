#include "slam/result_protocol.h"
#include "slam/result_publisher.h"
#include "viewer/viewer_client.h"
#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

using namespace slam;

namespace {

int g_failures = 0;

void check(bool ok, const std::string& name, const std::string& detail = "") {
    std::cout << "  [" << (ok ? "PASS" : "FAIL") << "] " << name;
    if (!detail.empty()) std::cout << " (" << detail << ")";
    std::cout << "\n";
    if (!ok) ++g_failures;
}

bool approx(double a, double b, double eps = 1e-9) {
    return std::abs(a - b) <= eps;
}

template <typename Predicate>
bool waitUntil(Predicate predicate, int timeout_ms) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (predicate()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return predicate();
}

PoseMessage makePose(uint8_t type, double x, double z, double timestamp) {
    PoseMessage pose;
    pose.timestamp = timestamp;
    pose.position[0] = x;
    pose.position[1] = 0.5;
    pose.position[2] = z;
    pose.quaternion[0] = 0.9238795325;
    pose.quaternion[1] = 0.0;
    pose.quaternion[2] = 0.3826834324;
    pose.quaternion[3] = 0.0;
    pose.velocity[0] = 0.1;
    pose.velocity[2] = 0.2;
    pose.frame_id = 12;
    pose.pose_type = type;
    return pose;
}

TrajectoryPointMessage makePoint(double x, double z, double timestamp,
                                 uint32_t segment = 0, bool valid = true) {
    TrajectoryPointMessage point;
    point.timestamp = timestamp;
    point.x = x;
    point.y = 0.25;
    point.z = z;
    point.yaw = 0.75;
    point.confidence = 0.75f;
    point.segment_id = segment;
    point.valid = valid;
    return point;
}

void testProtocolRoundTrip() {
    std::cout << "\nProtocol JSON round-trip\n";

    const ResultMessageType types[] = {
        ResultMessageType::Hello, ResultMessageType::FullState,
        ResultMessageType::Pose, ResultMessageType::TrajectoryAppend,
        ResultMessageType::Diagnostics, ResultMessageType::Reset,
        ResultMessageType::Ping, ResultMessageType::Pong};
    bool types_ok = true;
    for (const auto type : types) {
        ResultMessageType parsed = ResultMessageType::Hello;
        const std::string name = resultMessageTypeName(type);
        if (!resultMessageTypeFromName(name, parsed) || parsed != type) {
            types_ok = false;
        }
    }
    check(types_ok, "message type name round-trip");

    PoseMessage pose = makePose((uint8_t)PoseType::Camera, 1.5, -3.25, 12.345);
    pose.sequence = 77;
    std::string error;
    PoseMessage decoded_pose;
    check(decodePose(encodePose(pose), decoded_pose, &error),
          "decode pose", error);
    check(decoded_pose.sequence == 77 &&
              approx(decoded_pose.position[0], 1.5) &&
              approx(decoded_pose.position[2], -3.25) &&
              approx(decoded_pose.quaternion[0], 0.9238795325) &&
              decoded_pose.frame_id == 12 && decoded_pose.pose_type == 0,
          "pose fields preserved");

    TrajectoryPointMessage point =
        makePoint(4.5, -6.5, 3.25, 3, false);
    TrajectoryPointMessage decoded_point;
    check(decodeTrajectoryPoint(encodeTrajectoryPoint(point), decoded_point,
                                &error),
          "decode trajectory point", error);
    check(approx(decoded_point.x, 4.5) && approx(decoded_point.z, -6.5) &&
              approx(decoded_point.yaw, 0.75) &&
              approx(decoded_point.confidence, 0.75, 1e-6) &&
              decoded_point.segment_id == 3 && !decoded_point.valid,
          "trajectory point fields preserved");

    std::vector<TrajectoryPointMessage> points{
        makePoint(0.0, 0.0, 0.0, 1), makePoint(1.0, 2.0, 1.0, 1)};
    std::vector<TrajectoryPointMessage> decoded_points;
    check(decodeTrajectoryAppend(encodeTrajectoryAppend(points),
                                 decoded_points, &error),
          "decode trajectory append", error);
    check(decoded_points.size() == 2 && approx(decoded_points[1].x, 1.0) &&
              approx(decoded_points[1].z, 2.0),
          "trajectory append points preserved");
    std::vector<TrajectoryPointMessage> single_point;
    check(decodeTrajectoryAppend(encodeTrajectoryPoint(point), single_point,
                                 nullptr) &&
              single_point.size() == 1,
          "decode single-point trajectory append");

    DiagnosticsMessage diagnostics;
    diagnostics.timestamp = 4.5;
    diagnostics.sequence = 99;
    diagnostics.residual = 0.125;
    for (int i = 0; i < 12; ++i) {
        diagnostics.covariance_diag[i] = 0.01 * (i + 1);
    }
    diagnostics.covariance_min_eigenvalue = 0.001;
    diagnostics.tracking_confidence = 0.875;
    diagnostics.frame_quality = 0.625;
    diagnostics.inliers = 55;
    diagnostics.graph_nodes = 14;
    diagnostics.graph_iterations = 7;
    diagnostics.graph_cost = 2.5;
    diagnostics.tracking_state = "TRACK \"A\"\nOK";
    diagnostics.segment_id = 2;
    diagnostics.frame_id = 41;
    DiagnosticsMessage decoded_diag;
    check(decodeDiagnostics(encodeDiagnostics(diagnostics), decoded_diag,
                            &error),
          "decode diagnostics", error);
    check(decoded_diag.tracking_state == diagnostics.tracking_state &&
              decoded_diag.inliers == 55 && decoded_diag.graph_nodes == 14 &&
              decoded_diag.graph_iterations == 7 &&
              decoded_diag.segment_id == 2 &&
              approx(decoded_diag.covariance_diag[11], 0.12) &&
              approx(decoded_diag.graph_cost, 2.5),
          "diagnostics fields and string escapes preserved");

    HelloMessage hello;
    hello.role = "SLAM";
    hello.coordinate_frame = "local_minimap";
    hello.capabilities = {"FULL_STATE", "POSE", "PING"};
    HelloMessage decoded_hello;
    check(decodeHello(encodeHello(hello), decoded_hello, &error),
          "decode hello", error);
    check(decoded_hello.role == "SLAM" &&
              decoded_hello.capabilities.size() == 3 &&
              decoded_hello.capabilities[1] == "POSE",
          "hello fields preserved");

    ResetMessage reset;
    reset.coordinate_frame = "aligned_map";
    reset.segment_id = 4;
    reset.reason = "relocalized";
    reset.clear_trajectory = false;
    ResetMessage decoded_reset;
    check(decodeReset(encodeReset(reset), decoded_reset, &error),
          "decode reset", error);
    check(decoded_reset.coordinate_frame == "aligned_map" &&
              decoded_reset.segment_id == 4 &&
              decoded_reset.reason == "relocalized" &&
              !decoded_reset.clear_trajectory,
          "reset fields preserved");

    double client_time = 0.0, server_time = 0.0;
    check(decodePing(encodePing(123.5), client_time) &&
              approx(client_time, 123.5),
          "ping round-trip");
    check(decodePong(encodePong(1.25, 9.5), client_time, server_time) &&
              approx(client_time, 1.25) && approx(server_time, 9.5),
          "pong round-trip");

    ResultSnapshot snapshot;
    snapshot.sequence = 88;
    snapshot.coordinate_frame = "local_minimap";
    snapshot.poses = {makePose((uint8_t)PoseType::Character, 2.0, 3.0, 1.0),
                      makePose((uint8_t)PoseType::Camera, -1.0, 4.0, 1.0)};
    snapshot.diagnostics = diagnostics;
    snapshot.trajectory = points;
    snapshot.has_pose = true;
    snapshot.has_diagnostics = true;
    ResultSnapshot decoded_snapshot;
    check(decodeFullState(encodeFullState(snapshot), decoded_snapshot, &error),
          "decode full state", error);
    check(decoded_snapshot.sequence == 88 &&
              decoded_snapshot.coordinate_frame == "local_minimap" &&
              decoded_snapshot.poses.size() == 2 &&
              decoded_snapshot.trajectory.size() == 2 &&
              decoded_snapshot.has_pose &&
              decoded_snapshot.has_diagnostics &&
              decoded_snapshot.diagnostics.graph_nodes == 14,
          "full state fields preserved");

    const ResultEnvelope envelope =
        makeEnvelope(ResultMessageType::Pose, 321, 7.5, encodePose(pose));
    const std::string line = encodeEnvelope(envelope);
    ResultEnvelope decoded_envelope;
    check(decodeEnvelope(line, decoded_envelope, &error),
          "decode envelope", error);
    check(decoded_envelope.magic == kResultMagic &&
              decoded_envelope.version == kResultProtocolVersion &&
              decoded_envelope.type == ResultMessageType::Pose &&
              decoded_envelope.sequence == 321 &&
              approx(decoded_envelope.timestamp, 7.5),
          "envelope header preserved");
    PoseMessage envelope_pose;
    check(decodePose(decoded_envelope.payload_json, envelope_pose, &error) &&
              approx(envelope_pose.position[0], 1.5),
          "envelope payload preserved");

    const double yaw = 1.234;
    const SE3 T(SO3::exp(Eigen::Vector3d(0.0, yaw, 0.0)),
                Eigen::Vector3d(4.0, 5.0, 6.0));
    const PoseMessage pose_from_se3 =
        poseFromSE3(T, 2.0, 9, (uint8_t)PoseType::Character, 15);
    Eigen::Quaterniond q(pose_from_se3.quaternion[0],
                         pose_from_se3.quaternion[1],
                         pose_from_se3.quaternion[2],
                         pose_from_se3.quaternion[3]);
    const Eigen::Vector3d forward = q * Eigen::Vector3d(0.0, 0.0, 1.0);
    const double decoded_yaw = std::atan2(forward.x(), forward.z());
    check(approx(pose_from_se3.position[0], 4.0) &&
              approx(pose_from_se3.position[2], 6.0) &&
              approx(std::abs(q.norm()), 1.0, 1e-9) &&
              approx(decoded_yaw, yaw),
          "poseFromSE3 position and Y-yaw");
}

void testEnvelopeRejection() {
    std::cout << "\nMalformed envelope rejection\n";
    ResultEnvelope envelope;
    std::string error;
    check(!decodeEnvelope("", envelope, &error), "reject empty line");
    check(!decodeEnvelope("not json", envelope, &error), "reject non-JSON");
    check(!decodeEnvelope(
              "{\"magic\":\"NOPE\",\"version\":1,\"type\":\"POSE\","
              "\"sequence\":1,\"timestamp\":0,\"payload\":{}}",
              envelope, &error),
          "reject wrong magic");
    check(!decodeEnvelope(
              "{\"magic\":\"GSLAM\",\"version\":99,\"type\":\"POSE\","
              "\"sequence\":1,\"timestamp\":0,\"payload\":{}}",
              envelope, &error),
          "reject wrong version");
    check(!decodeEnvelope(
              "{\"magic\":\"GSLAM\",\"version\":1,\"type\":\"BOGUS\","
              "\"sequence\":1,\"timestamp\":0,\"payload\":{}}",
              envelope, &error),
          "reject unknown message type");
    check(!decodeEnvelope(
              "{\"magic\":\"GSLAM\",\"version\":1,\"type\":\"POSE\","
              "\"sequence\":1,\"timestamp\":0,\"payload\":{}} trailing",
              envelope, &error),
          "reject trailing characters");
    check(!decodeEnvelope(
              "{\"magic\":\"GSLAM\",\"version\":1,\"type\":\"POSE\","
              "\"sequence\":1,\"timestamp\":0,\"payload\":}",
              envelope, nullptr),
          "reject malformed payload JSON");

    PoseMessage pose;
    check(!decodePose("{\"position\":\"bad\"}", pose, &error),
          "reject malformed pose payload");
    std::vector<TrajectoryPointMessage> points;
    check(!decodeTrajectoryAppend("{\"points\":\"bad\"}", points, &error),
          "reject malformed trajectory payload");
}

void testPublisherQueueOverflow() {
    std::cout << "\nPublisher bounded queue\n";
    ResultPublisherConfig config;
    config.port = 0;
    config.max_queue = 4;
    config.max_trajectory = 10;
    ResultPublisher publisher(config);

    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 20; ++i) {
        publisher.publishPose(
            makePose((uint8_t)PoseType::Character, (double)i, 0.0, i));
    }
    for (int i = 0; i < 10; ++i) {
        publisher.publishTrajectoryPoint(
            makePoint((double)i, 0.0, i));
    }
    for (int i = 0; i < 3; ++i) {
        DiagnosticsMessage diag;
        diag.timestamp = i;
        diag.graph_nodes = i;
        publisher.publishDiagnostics(diag);
    }
    const double elapsed_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start)
            .count();

    const ResultPublisher::Stats stats = publisher.stats();
    check(stats.queued == 33 && stats.dropped == 29,
          "overflow keeps bounded queue",
          "queued=" + std::to_string(stats.queued) +
              " dropped=" + std::to_string(stats.dropped));
    check(elapsed_ms < 200.0, "overflow path does not block",
          "elapsed_ms=" + std::to_string(elapsed_ms));

    const ResultSnapshot snapshot = publisher.latestSnapshot();
    check(snapshot.sequence == 33 && snapshot.poses.size() == 1 &&
              approx(snapshot.poses[0].position[0], 19.0),
          "latest pose retained");
    check(snapshot.trajectory.size() == 10 &&
              approx(snapshot.trajectory.back().x, 9.0),
          "trajectory trimmed to max_trajectory");
    check(snapshot.diagnostics.graph_nodes == 2,
          "latest diagnostics retained");
}

void testPublisherClientFlow() {
    std::cout << "\nPublisher / viewer client flow\n";
    ResultPublisherConfig config;
    config.host = "127.0.0.1";
    config.port = 0;
    ResultPublisher publisher(config);
    std::string error;
    check(publisher.start(&error) && publisher.running() &&
              publisher.boundPort() > 0,
          "publisher starts on ephemeral port", error);

    ViewerClient client("127.0.0.1", publisher.boundPort());
    client.start();
    check(client.waitForConnected(3000), "viewer connects");
    check(waitUntil(
              [&] { return client.snapshot().messages_received >= 2; }, 2000),
          "viewer receives HELLO and FULL_STATE handshake");

    publisher.publishPose(
        makePose((uint8_t)PoseType::Character, 1.0, 2.0, 1.0));
    publisher.publishPose(
        makePose((uint8_t)PoseType::Camera, 3.0, 4.0, 1.0));
    publisher.publishTrajectoryPoints(
        {makePoint(1.0, 2.0, 1.0, 1), makePoint(2.0, 3.0, 2.0, 1),
         makePoint(3.0, 4.0, 3.0, 1)});
    DiagnosticsMessage diag;
    diag.timestamp = 3.0;
    diag.tracking_state = "OK";
    diag.tracking_confidence = 0.9;
    diag.frame_quality = 0.8;
    diag.inliers = 42;
    diag.graph_nodes = 7;
    diag.graph_iterations = 3;
    diag.graph_cost = 1.25;
    diag.segment_id = 1;
    publisher.publishDiagnostics(diag);

    const bool received =
        waitUntil(
            [&] {
                const ViewerSnapshot snapshot = client.snapshot();
                return snapshot.poses.size() == 2 &&
                       snapshot.trajectory.size() == 3 &&
                       snapshot.diagnostics.graph_nodes == 7 &&
                       snapshot.diagnostics.tracking_state == "OK";
            },
            3000);
    const ViewerSnapshot snapshot = client.snapshot();
    check(received, "viewer receives pose, trajectory and diagnostics",
          "poses=" + std::to_string(snapshot.poses.size()) +
              " traj=" + std::to_string(snapshot.trajectory.size()));
    check(snapshot.poses.size() == 2 &&
              approx(snapshot.poses[0].position[0], 1.0) &&
              approx(snapshot.poses[1].position[0], 3.0),
          "viewer stores character and camera poses");
    check(snapshot.coordinate_frame == "local_minimap" &&
              snapshot.diagnostics.inliers == 42 &&
              approx(snapshot.diagnostics.graph_cost, 1.25),
          "viewer keeps coordinate frame and diagnostics");
    check(publisher.stats().clients_connected == 1 &&
              publisher.stats().clients_total >= 1,
          "publisher tracks connected client");

    ResultSnapshot full;
    full.coordinate_frame = "aligned_map";
    full.poses = {
        makePose((uint8_t)PoseType::Character, 9.0, 8.0, 4.0)};
    full.trajectory = {makePoint(9.0, 8.0, 4.0, 2),
                       makePoint(10.0, 9.0, 5.0, 2)};
    DiagnosticsMessage full_diag;
    full_diag.tracking_state = "RELOCALIZED";
    full_diag.graph_nodes = 11;
    full.diagnostics = full_diag;
    full.has_pose = true;
    full.has_diagnostics = true;
    publisher.publishFullState(full);

    const bool full_received =
        waitUntil(
            [&] {
                const ViewerSnapshot current = client.snapshot();
                return current.coordinate_frame == "aligned_map" &&
                       current.poses.size() == 1 &&
                       current.trajectory.size() == 2 &&
                       current.diagnostics.tracking_state == "RELOCALIZED";
            },
            3000);
    const ViewerSnapshot full_snapshot = client.snapshot();
    check(full_received && approx(full_snapshot.poses[0].position[0], 9.0) &&
              approx(full_snapshot.trajectory[1].x, 10.0) &&
              full_snapshot.diagnostics.graph_nodes == 11,
          "FULL_STATE overwrites viewer state");

    client.clearLocalTrajectory();
    const ViewerSnapshot cleared = client.snapshot();
    check(cleared.trajectory.empty() && cleared.poses.size() == 1,
          "clearLocalTrajectory clears only local trajectory");
    client.requestFullState();
    const bool restored =
        waitUntil(
            [&] {
                const ViewerSnapshot current = client.snapshot();
                return current.coordinate_frame == "aligned_map" &&
                       current.trajectory.size() == 2;
            },
            3000);
    check(restored, "requestFullState restores snapshot from publisher");

    ResetMessage reset;
    reset.coordinate_frame = "local_minimap";
    reset.segment_id = 2;
    reset.reason = "test_reset";
    reset.clear_trajectory = true;
    publisher.publishReset(reset);
    const bool reset_received =
        waitUntil(
            [&] {
                const ViewerSnapshot current = client.snapshot();
                return current.coordinate_frame == "local_minimap" &&
                       current.poses.empty() &&
                       current.trajectory.empty();
            },
            3000);
    check(reset_received, "RESET clears viewer trajectory");

    client.stop();
    check(waitUntil(
              [&] { return publisher.stats().clients_connected == 0; }, 3000),
          "publisher notices client disconnect");
    publisher.stop();
    check(!publisher.running(), "publisher stops");
}

void testPublisherStopDrainsQueue() {
    std::cout << "\nPublisher stop drain\n";
    ResultPublisherConfig config;
    config.host = "127.0.0.1";
    config.port = 0;
    config.stop_drain_timeout_ms = 2000;
    ResultPublisher publisher(config);
    std::string error;
    if (!publisher.start(&error)) {
        check(false, "publisher starts for drain test", error);
        return;
    }

    ViewerClient client("127.0.0.1", publisher.boundPort());
    client.start();
    check(client.waitForConnected(3000), "viewer connects for drain test");
    check(waitUntil(
              [&] { return client.snapshot().messages_received >= 2; },
              2000),
          "viewer completes handshake before drain");

    constexpr int kPointCount = 40;
    std::vector<TrajectoryPointMessage> points;
    points.reserve(kPointCount);
    for (int i = 0; i < kPointCount; ++i) {
        points.push_back(makePoint((double)i, 0.0, (double)i));
    }
    publisher.publishTrajectoryPoints(points);
    publisher.publishPose(
        makePose((uint8_t)PoseType::Character, 39.0, 0.0, 39.0));
    publisher.stop();

    const bool drained =
        waitUntil(
            [&] {
                const ViewerSnapshot snapshot = client.snapshot();
                return snapshot.trajectory.size() >=
                           (size_t)kPointCount &&
                       !snapshot.poses.empty();
            },
            2000);
    const ViewerSnapshot snapshot = client.snapshot();
    check(drained, "stop drains queued events to connected viewer",
          "trajectory=" + std::to_string(snapshot.trajectory.size()) +
              " poses=" + std::to_string(snapshot.poses.size()));
    check(snapshot.trajectory.size() >= (size_t)kPointCount &&
              approx(snapshot.trajectory.back().x, 39.0),
          "drained tail reaches final trajectory point");
    client.stop();
}

void testReconnect() {
    std::cout << "\nPublisher / viewer reconnect\n";
    ResultPublisherConfig config;
    config.host = "127.0.0.1";
    config.port = 0;
    auto first = std::make_unique<ResultPublisher>(config);
    std::string error;
    if (!first->start(&error)) {
        check(false, "first publisher starts", error);
        return;
    }
    const int port = first->boundPort();

    ViewerClient client("127.0.0.1", port);
    client.start();
    check(client.waitForConnected(3000), "viewer connects to first publisher");
    first->publishPose(
        makePose((uint8_t)PoseType::Character, 1.0, 0.0, 1.0));
    check(waitUntil(
              [&] {
                  const ViewerSnapshot snapshot = client.snapshot();
                  return !snapshot.poses.empty() &&
                         approx(snapshot.poses[0].position[0], 1.0);
              },
              3000),
          "viewer receives first pose");

    first->stop();
    first.reset();
    check(waitUntil([&] { return !client.connected(); }, 3000),
          "viewer detects publisher shutdown");

    ResultPublisherConfig restart_config = config;
    restart_config.port = port;
    std::unique_ptr<ResultPublisher> second;
    std::string last_error;
    for (int attempt = 0; attempt < 20 && !second; ++attempt) {
        auto candidate = std::make_unique<ResultPublisher>(restart_config);
        if (candidate->start(&last_error)) {
            second = std::move(candidate);
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    check(second != nullptr, "publisher restarts on same port", last_error);
    if (!second) {
        client.stop();
        return;
    }

    second->publishPose(
        makePose((uint8_t)PoseType::Character, 5.0, 0.0, 2.0));
    const bool reconnected =
        waitUntil(
            [&] {
                const ViewerSnapshot snapshot = client.snapshot();
                return snapshot.connected && !snapshot.poses.empty() &&
                       approx(snapshot.poses[0].position[0], 5.0) &&
                       snapshot.reconnect_count >= 1;
            },
            6000);
    const ViewerSnapshot snapshot = client.snapshot();
    check(reconnected, "viewer reconnects and receives new pose",
          "state=" + snapshot.connection_state +
              " reconnects=" + std::to_string(snapshot.reconnect_count) +
              " x=" + std::to_string(snapshot.poses.empty()
                                         ? 0.0
                                         : snapshot.poses[0].position[0]));
    client.stop();
    second->stop();
}

void testSequenceGaps() {
    std::cout << "\nViewer sequence gaps and coordinate frame\n";
#ifdef _WIN32
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        check(false, "WSAStartup");
        return;
    }
    using SocketHandle = SOCKET;
    const SocketHandle invalid = INVALID_SOCKET;
    auto close_socket = [](SocketHandle s) { closesocket(s); };
    const int family = AF_INET;
#else
    using SocketHandle = int;
    const SocketHandle invalid = -1;
    auto close_socket = [](SocketHandle s) { close(s); };
    const int family = AF_INET;
#endif

    SocketHandle listener = socket(family, SOCK_STREAM, 0);
    if (listener == invalid) {
        check(false, "create raw server socket");
#ifdef _WIN32
        WSACleanup();
#endif
        return;
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    if (bind(listener, reinterpret_cast<sockaddr*>(&address),
             sizeof(address)) != 0 ||
        listen(listener, 1) != 0) {
        check(false, "bind/listen raw server");
        close_socket(listener);
#ifdef _WIN32
        WSACleanup();
#endif
        return;
    }
#ifdef _WIN32
    int address_len = sizeof(address);
#else
    socklen_t address_len = sizeof(address);
#endif
    getsockname(listener, reinterpret_cast<sockaddr*>(&address),
                &address_len);
    const int port = ntohs(address.sin_port);

    std::thread server([&] {
        SocketHandle peer = accept(listener, nullptr, nullptr);
        if (peer == invalid) return;
        std::string input;
        char buffer[1024];
        while (input.find('\n') == std::string::npos) {
            const int received = (int)recv(peer, buffer, sizeof(buffer), 0);
            if (received <= 0) break;
            input.append(buffer, (size_t)received);
        }

        HelloMessage hello;
        hello.role = "SLAM";
        hello.coordinate_frame = "test_frame";
        hello.capabilities = {"POSE"};
        DiagnosticsMessage diagnostics;
        diagnostics.tracking_state = "OK";
        const std::string payload =
            encodeEnvelope(makeEnvelope(ResultMessageType::Hello, 0, 1.0,
                                        encodeHello(hello))) +
            "\n" +
            encodeEnvelope(makeEnvelope(
                ResultMessageType::Pose, 1, 1.0,
                encodePose(makePose((uint8_t)PoseType::Character, 1.0, 0.0,
                                    1.0)))) +
            "\n" +
            encodeEnvelope(makeEnvelope(
                ResultMessageType::Pose, 4, 2.0,
                encodePose(makePose((uint8_t)PoseType::Character, 4.0, 0.0,
                                    2.0)))) +
            "\n" +
            encodeEnvelope(makeEnvelope(ResultMessageType::Diagnostics, 6, 3.0,
                                        encodeDiagnostics(diagnostics))) +
            "\n";
        size_t offset = 0;
        while (offset < payload.size()) {
            const int sent = (int)send(peer, payload.data() + offset,
                                       (int)(payload.size() - offset), 0);
            if (sent <= 0) break;
            offset += (size_t)sent;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        close_socket(peer);
        close_socket(listener);
    });

    ViewerClient client("127.0.0.1", port);
    client.start();
    const bool ok =
        waitUntil(
            [&] {
                const ViewerSnapshot snapshot = client.snapshot();
                return snapshot.messages_received >= 4 &&
                       snapshot.coordinate_frame == "test_frame" &&
                       snapshot.sequence_gaps == 3 &&
                       snapshot.last_sequence == 6;
            },
            4000);
    const ViewerSnapshot snapshot = client.snapshot();
    check(ok, "sequence gaps and hello frame applied",
          "frame=" + snapshot.coordinate_frame +
              " gaps=" + std::to_string(snapshot.sequence_gaps) +
              " last=" + std::to_string(snapshot.last_sequence) +
              " msgs=" + std::to_string(snapshot.messages_received));
    client.stop();
    server.join();
#ifdef _WIN32
    WSACleanup();
#endif
}

} // namespace

int main() {
    testProtocolRoundTrip();
    testEnvelopeRejection();
    testPublisherQueueOverflow();
    testPublisherClientFlow();
    testPublisherStopDrainsQueue();
    testReconnect();
    testSequenceGaps();
    std::cout << "\n";
    if (g_failures == 0) {
        std::cout << "All result protocol/socket checks passed.\n";
        return 0;
    }
    std::cout << g_failures << " result check(s) FAILED.\n";
    return 1;
}
