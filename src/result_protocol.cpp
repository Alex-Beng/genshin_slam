#include "slam/result_protocol.h"
#include <cctype>
#include <cstddef>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <map>
#include <sstream>
#include <utility>

namespace slam {

namespace {

struct JsonValue {
    enum class Type { Null, Bool, Number, String, Array, Object };
    Type type = Type::Null;
    bool boolean = false;
    double number = 0.0;
    std::string string;
    std::vector<JsonValue> array;
    std::map<std::string, JsonValue> object;

    const JsonValue* get(const std::string& key) const {
        if (type != Type::Object) return nullptr;
        auto it = object.find(key);
        return it == object.end() ? nullptr : &it->second;
    }
};

class JsonParser {
public:
    explicit JsonParser(const std::string& text) : text_(text) {}

    bool parse(JsonValue& value, std::string& error) {
        skipWhitespace();
        if (!parseValue(value, error)) return false;
        skipWhitespace();
        if (pos_ != text_.size()) {
            error = "unexpected trailing characters";
            return false;
        }
        return true;
    }

private:
    const std::string& text_;
    size_t pos_ = 0;

    void skipWhitespace() {
        while (pos_ < text_.size() &&
               std::isspace((unsigned char)text_[pos_])) {
            ++pos_;
        }
    }

    bool fail(const std::string& message, std::string& error) const {
        error = message + " at offset " + std::to_string(pos_);
        return false;
    }

    static void appendUtf8(std::string& out, unsigned codepoint) {
        if (codepoint <= 0x7F) {
            out.push_back((char)codepoint);
        } else if (codepoint <= 0x7FF) {
            out.push_back((char)(0xC0 | (codepoint >> 6)));
            out.push_back((char)(0x80 | (codepoint & 0x3F)));
        } else {
            out.push_back((char)(0xE0 | (codepoint >> 12)));
            out.push_back((char)(0x80 | ((codepoint >> 6) & 0x3F)));
            out.push_back((char)(0x80 | (codepoint & 0x3F)));
        }
    }

    bool parseString(std::string& out, std::string& error) {
        if (pos_ >= text_.size() || text_[pos_] != '"') {
            return fail("expected string", error);
        }
        ++pos_;
        out.clear();
        while (pos_ < text_.size()) {
            const char c = text_[pos_++];
            if (c == '"') return true;
            if ((unsigned char)c < 0x20) {
                return fail("control character in string", error);
            }
            if (c != '\\') {
                out.push_back(c);
                continue;
            }
            if (pos_ >= text_.size()) {
                return fail("unterminated escape", error);
            }
            const char esc = text_[pos_++];
            switch (esc) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'b': out.push_back('\b'); break;
                case 'f': out.push_back('\f'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case 'u': {
                    if (pos_ + 4 > text_.size()) {
                        return fail("invalid unicode escape", error);
                    }
                    unsigned codepoint = 0;
                    for (int i = 0; i < 4; ++i) {
                        const char h = text_[pos_++];
                        codepoint <<= 4;
                        if (h >= '0' && h <= '9') codepoint |= (unsigned)(h - '0');
                        else if (h >= 'a' && h <= 'f') codepoint |= (unsigned)(h - 'a' + 10);
                        else if (h >= 'A' && h <= 'F') codepoint |= (unsigned)(h - 'A' + 10);
                        else return fail("invalid unicode escape", error);
                    }
                    appendUtf8(out, codepoint);
                    break;
                }
                default:
                    return fail("unknown escape", error);
            }
        }
        return fail("unterminated string", error);
    }

    bool parseNumber(JsonValue& value, std::string& error) {
        const char* begin = text_.c_str() + pos_;
        char* end = nullptr;
        const double number = std::strtod(begin, &end);
        if (end == begin) return fail("invalid number", error);
        value.type = JsonValue::Type::Number;
        value.number = number;
        pos_ = (size_t)(end - text_.c_str());
        return true;
    }

    bool parseArray(JsonValue& value, std::string& error) {
        ++pos_;
        value.type = JsonValue::Type::Array;
        value.array.clear();
        skipWhitespace();
        if (pos_ < text_.size() && text_[pos_] == ']') {
            ++pos_;
            return true;
        }
        while (true) {
            JsonValue element;
            if (!parseValue(element, error)) return false;
            value.array.push_back(std::move(element));
            skipWhitespace();
            if (pos_ >= text_.size()) {
                return fail("unterminated array", error);
            }
            if (text_[pos_] == ']') {
                ++pos_;
                return true;
            }
            if (text_[pos_] != ',') return fail("expected comma", error);
            ++pos_;
            skipWhitespace();
        }
    }

    bool parseObject(JsonValue& value, std::string& error) {
        ++pos_;
        value.type = JsonValue::Type::Object;
        value.object.clear();
        skipWhitespace();
        if (pos_ < text_.size() && text_[pos_] == '}') {
            ++pos_;
            return true;
        }
        while (true) {
            skipWhitespace();
            std::string key;
            if (!parseString(key, error)) return false;
            skipWhitespace();
            if (pos_ >= text_.size() || text_[pos_] != ':') {
                return fail("expected colon", error);
            }
            ++pos_;
            JsonValue member;
            if (!parseValue(member, error)) return false;
            value.object[std::move(key)] = std::move(member);
            skipWhitespace();
            if (pos_ >= text_.size()) {
                return fail("unterminated object", error);
            }
            if (text_[pos_] == '}') {
                ++pos_;
                return true;
            }
            if (text_[pos_] != ',') return fail("expected comma", error);
            ++pos_;
        }
    }

    bool parseValue(JsonValue& value, std::string& error) {
        skipWhitespace();
        if (pos_ >= text_.size()) return fail("unexpected end", error);
        const char c = text_[pos_];
        if (c == '{') return parseObject(value, error);
        if (c == '[') return parseArray(value, error);
        if (c == '"') {
            value.type = JsonValue::Type::String;
            return parseString(value.string, error);
        }
        if (c == 't' && text_.compare(pos_, 4, "true") == 0) {
            value.type = JsonValue::Type::Bool;
            value.boolean = true;
            pos_ += 4;
            return true;
        }
        if (c == 'f' && text_.compare(pos_, 5, "false") == 0) {
            value.type = JsonValue::Type::Bool;
            value.boolean = false;
            pos_ += 5;
            return true;
        }
        if (c == 'n' && text_.compare(pos_, 4, "null") == 0) {
            value.type = JsonValue::Type::Null;
            pos_ += 4;
            return true;
        }
        return parseNumber(value, error);
    }
};

std::string escapeString(const std::string& text) {
    std::ostringstream out;
    out << '"';
    for (unsigned char c : text) {
        switch (c) {
            case '"': out << "\\\""; break;
            case '\\': out << "\\\\"; break;
            case '\b': out << "\\b"; break;
            case '\f': out << "\\f"; break;
            case '\n': out << "\\n"; break;
            case '\r': out << "\\r"; break;
            case '\t': out << "\\t"; break;
            default:
                if (c < 0x20) {
                    out << "\\u" << std::hex << std::setw(4)
                        << std::setfill('0') << (int)c << std::dec;
                } else {
                    out << (char)c;
                }
        }
    }
    out << '"';
    return out.str();
}

std::string numberToString(double value) {
    if (!std::isfinite(value)) return "0";
    std::ostringstream out;
    out << std::setprecision(17) << value;
    return out.str();
}

void writeJson(const JsonValue& value, std::ostringstream& out) {
    switch (value.type) {
        case JsonValue::Type::Null:
            out << "null";
            break;
        case JsonValue::Type::Bool:
            out << (value.boolean ? "true" : "false");
            break;
        case JsonValue::Type::Number:
            out << numberToString(value.number);
            break;
        case JsonValue::Type::String:
            out << escapeString(value.string);
            break;
        case JsonValue::Type::Array:
            out << '[';
            for (size_t i = 0; i < value.array.size(); ++i) {
                if (i) out << ',';
                writeJson(value.array[i], out);
            }
            out << ']';
            break;
        case JsonValue::Type::Object: {
            out << '{';
            bool first = true;
            for (const auto& kv : value.object) {
                if (!first) out << ',';
                first = false;
                out << escapeString(kv.first) << ':';
                writeJson(kv.second, out);
            }
            out << '}';
            break;
        }
    }
}

std::string jsonToString(const JsonValue& value) {
    std::ostringstream out;
    writeJson(value, out);
    return out.str();
}

bool parseJson(const std::string& text, JsonValue& value,
               std::string* error) {
    std::string local_error;
    JsonParser parser(text);
    if (parser.parse(value, local_error)) return true;
    if (error) *error = local_error;
    return false;
}

double numberOr(const JsonValue& object, const std::string& key,
                double fallback = 0.0) {
    const JsonValue* v = object.get(key);
    return v && v->type == JsonValue::Type::Number ? v->number : fallback;
}

int intOr(const JsonValue& object, const std::string& key, int fallback = 0) {
    return (int)std::llround(numberOr(object, key, (double)fallback));
}

uint64_t uint64Or(const JsonValue& object, const std::string& key,
                  uint64_t fallback = 0) {
    const double value = numberOr(object, key, (double)fallback);
    return value <= 0.0 ? 0 : (uint64_t)std::llround(value);
}

bool boolOr(const JsonValue& object, const std::string& key,
            bool fallback = false) {
    const JsonValue* v = object.get(key);
    return v && v->type == JsonValue::Type::Bool ? v->boolean : fallback;
}

std::string stringOr(const JsonValue& object, const std::string& key,
                     const std::string& fallback = "") {
    const JsonValue* v = object.get(key);
    return v && v->type == JsonValue::Type::String ? v->string : fallback;
}

bool readDoubleArray(const JsonValue& object, const std::string& key,
                     double* values, size_t count, bool required,
                     std::string* error) {
    const JsonValue* v = object.get(key);
    if (!v) {
        if (required) {
            if (error) *error = "missing array: " + key;
            return false;
        }
        return true;
    }
    if (v->type != JsonValue::Type::Array || v->array.size() != count) {
        if (error) *error = "invalid array: " + key;
        return false;
    }
    for (size_t i = 0; i < count; ++i) {
        if (v->array[i].type != JsonValue::Type::Number) {
            if (error) *error = "non-numeric entry in: " + key;
            return false;
        }
        values[i] = v->array[i].number;
    }
    return true;
}

bool requireObject(const JsonValue& value, std::string* error) {
    if (value.type == JsonValue::Type::Object) return true;
    if (error) *error = "expected JSON object";
    return false;
}

std::string pointPayload(const TrajectoryPointMessage& point) {
    std::ostringstream out;
    out << "{\"timestamp\":" << numberToString(point.timestamp)
        << ",\"x\":" << numberToString(point.x)
        << ",\"y\":" << numberToString(point.y)
        << ",\"z\":" << numberToString(point.z)
        << ",\"yaw\":" << numberToString(point.yaw)
        << ",\"confidence\":" << numberToString(point.confidence)
        << ",\"segment_id\":" << point.segment_id
        << ",\"valid\":" << (point.valid ? "true" : "false") << "}";
    return out.str();
}

std::string diagnosticsPayload(const DiagnosticsMessage& d) {
    std::ostringstream out;
    out << "{\"timestamp\":" << numberToString(d.timestamp)
        << ",\"sequence\":" << d.sequence
        << ",\"residual\":" << numberToString(d.residual)
        << ",\"covariance_diag\":[";
    for (int i = 0; i < 12; ++i) {
        if (i) out << ',';
        out << numberToString(d.covariance_diag[i]);
    }
    out << "],\"covariance_min_eigenvalue\":"
        << numberToString(d.covariance_min_eigenvalue)
        << ",\"tracking_confidence\":"
        << numberToString(d.tracking_confidence)
        << ",\"frame_quality\":" << numberToString(d.frame_quality)
        << ",\"inliers\":" << d.inliers
        << ",\"graph_nodes\":" << d.graph_nodes
        << ",\"graph_iterations\":" << d.graph_iterations
        << ",\"graph_cost\":" << numberToString(d.graph_cost)
        << ",\"tracking_state\":" << escapeString(d.tracking_state)
        << ",\"segment_id\":" << d.segment_id
        << ",\"frame_id\":" << d.frame_id << "}";
    return out.str();
}

} // namespace

const char* resultMessageTypeName(ResultMessageType type) {
    switch (type) {
        case ResultMessageType::Hello: return "HELLO";
        case ResultMessageType::FullState: return "FULL_STATE";
        case ResultMessageType::Pose: return "POSE";
        case ResultMessageType::TrajectoryAppend: return "TRAJECTORY_APPEND";
        case ResultMessageType::Diagnostics: return "DIAGNOSTICS";
        case ResultMessageType::Reset: return "RESET";
        case ResultMessageType::Ping: return "PING";
        case ResultMessageType::Pong: return "PONG";
    }
    return "UNKNOWN";
}

bool resultMessageTypeFromName(const std::string& name,
                               ResultMessageType& type) {
    if (name == "HELLO") type = ResultMessageType::Hello;
    else if (name == "FULL_STATE") type = ResultMessageType::FullState;
    else if (name == "POSE") type = ResultMessageType::Pose;
    else if (name == "TRAJECTORY_APPEND") type = ResultMessageType::TrajectoryAppend;
    else if (name == "DIAGNOSTICS") type = ResultMessageType::Diagnostics;
    else if (name == "RESET") type = ResultMessageType::Reset;
    else if (name == "PING") type = ResultMessageType::Ping;
    else if (name == "PONG") type = ResultMessageType::Pong;
    else return false;
    return true;
}

std::string encodeEnvelope(const ResultEnvelope& envelope) {
    std::ostringstream out;
    out << "{\"magic\":" << escapeString(envelope.magic)
        << ",\"version\":" << envelope.version
        << ",\"type\":" << escapeString(resultMessageTypeName(envelope.type))
        << ",\"sequence\":" << envelope.sequence
        << ",\"timestamp\":" << numberToString(envelope.timestamp)
        << ",\"payload\":"
        << (envelope.payload_json.empty() ? "{}" : envelope.payload_json)
        << "}";
    return out.str();
}

bool decodeEnvelope(const std::string& line, ResultEnvelope& envelope,
                    std::string* error) {
    JsonValue root;
    if (!parseJson(line, root, error)) return false;
    if (!requireObject(root, error)) return false;

    const std::string magic = stringOr(root, "magic");
    if (magic != kResultMagic) {
        if (error) *error = "invalid magic";
        return false;
    }
    const int version = intOr(root, "version", -1);
    if (version != (int)kResultProtocolVersion) {
        if (error) *error = "unsupported protocol version";
        return false;
    }
    ResultMessageType type;
    if (!resultMessageTypeFromName(stringOr(root, "type"), type)) {
        if (error) *error = "unknown message type";
        return false;
    }

    envelope.magic = magic;
    envelope.version = (uint16_t)version;
    envelope.type = type;
    envelope.sequence = uint64Or(root, "sequence", 0);
    envelope.timestamp = numberOr(root, "timestamp", 0.0);
    const JsonValue* payload = root.get("payload");
    envelope.payload_json = payload ? jsonToString(*payload) : "{}";
    return true;
}

ResultEnvelope makeEnvelope(ResultMessageType type, uint64_t sequence,
                            double timestamp,
                            const std::string& payload_json) {
    ResultEnvelope envelope;
    envelope.magic = kResultMagic;
    envelope.version = kResultProtocolVersion;
    envelope.type = type;
    envelope.sequence = sequence;
    envelope.timestamp = timestamp;
    envelope.payload_json = payload_json.empty() ? "{}" : payload_json;
    return envelope;
}

std::string encodePose(const PoseMessage& pose) {
    std::ostringstream out;
    out << "{\"timestamp\":" << numberToString(pose.timestamp)
        << ",\"sequence\":" << pose.sequence << ",\"position\":["
        << numberToString(pose.position[0]) << ','
        << numberToString(pose.position[1]) << ','
        << numberToString(pose.position[2]) << "],\"quaternion\":["
        << numberToString(pose.quaternion[0]) << ','
        << numberToString(pose.quaternion[1]) << ','
        << numberToString(pose.quaternion[2]) << ','
        << numberToString(pose.quaternion[3]) << "],\"velocity\":["
        << numberToString(pose.velocity[0]) << ','
        << numberToString(pose.velocity[1]) << ','
        << numberToString(pose.velocity[2]) << "],\"frame_id\":"
        << pose.frame_id << ",\"pose_type\":" << (int)pose.pose_type << "}";
    return out.str();
}

bool decodePose(const std::string& json, PoseMessage& pose,
                std::string* error) {
    JsonValue root;
    if (!parseJson(json, root, error)) return false;
    if (!requireObject(root, error)) return false;
    pose = PoseMessage{};
    pose.timestamp = numberOr(root, "timestamp", 0.0);
    pose.sequence = uint64Or(root, "sequence", 0);
    if (!readDoubleArray(root, "position", pose.position, 3, false, error)) {
        return false;
    }
    if (!readDoubleArray(root, "quaternion", pose.quaternion, 4, false, error)) {
        return false;
    }
    if (!readDoubleArray(root, "velocity", pose.velocity, 3, false, error)) {
        return false;
    }
    pose.frame_id = (uint32_t)uint64Or(root, "frame_id", 0);
    pose.pose_type = (uint8_t)intOr(root, "pose_type", 0);
    return true;
}

std::string encodeTrajectoryPoint(const TrajectoryPointMessage& point) {
    return pointPayload(point);
}

bool decodeTrajectoryPoint(const std::string& json,
                           TrajectoryPointMessage& point,
                           std::string* error) {
    JsonValue root;
    if (!parseJson(json, root, error)) return false;
    if (!requireObject(root, error)) return false;
    point = TrajectoryPointMessage{};
    point.timestamp = numberOr(root, "timestamp", 0.0);
    point.x = numberOr(root, "x", 0.0);
    point.y = numberOr(root, "y", 0.0);
    point.z = numberOr(root, "z", 0.0);
    point.yaw = numberOr(root, "yaw", 0.0);
    point.confidence = (float)numberOr(root, "confidence", 0.0);
    point.segment_id = (uint32_t)uint64Or(root, "segment_id", 0);
    point.valid = boolOr(root, "valid", true);
    return true;
}

std::string encodeTrajectoryAppend(
    const std::vector<TrajectoryPointMessage>& points) {
    std::ostringstream out;
    out << "{\"points\":[";
    for (size_t i = 0; i < points.size(); ++i) {
        if (i) out << ',';
        out << pointPayload(points[i]);
    }
    out << "]}";
    return out.str();
}

bool decodeTrajectoryAppend(const std::string& json,
                            std::vector<TrajectoryPointMessage>& points,
                            std::string* error) {
    JsonValue root;
    if (!parseJson(json, root, error)) return false;
    if (!requireObject(root, error)) return false;
    points.clear();
    const JsonValue* array = root.get("points");
    if (!array) {
        TrajectoryPointMessage point;
        if (!decodeTrajectoryPoint(json, point, error)) return false;
        points.push_back(point);
        return true;
    }
    if (array->type != JsonValue::Type::Array) {
        if (error) *error = "points must be an array";
        return false;
    }
    for (const auto& item : array->array) {
        TrajectoryPointMessage point;
        if (!decodeTrajectoryPoint(jsonToString(item), point, error)) {
            return false;
        }
        points.push_back(point);
    }
    return true;
}

std::string encodeDiagnostics(const DiagnosticsMessage& diagnostics) {
    return diagnosticsPayload(diagnostics);
}

bool decodeDiagnostics(const std::string& json,
                       DiagnosticsMessage& diagnostics,
                       std::string* error) {
    JsonValue root;
    if (!parseJson(json, root, error)) return false;
    if (!requireObject(root, error)) return false;
    diagnostics = DiagnosticsMessage{};
    diagnostics.timestamp = numberOr(root, "timestamp", 0.0);
    diagnostics.sequence = uint64Or(root, "sequence", 0);
    diagnostics.residual = numberOr(root, "residual", 0.0);
    if (!readDoubleArray(root, "covariance_diag",
                         diagnostics.covariance_diag, 12, false, error)) {
        return false;
    }
    diagnostics.covariance_min_eigenvalue =
        numberOr(root, "covariance_min_eigenvalue", 0.0);
    diagnostics.tracking_confidence =
        numberOr(root, "tracking_confidence", 0.0);
    diagnostics.frame_quality = numberOr(root, "frame_quality", 0.0);
    diagnostics.inliers = intOr(root, "inliers", 0);
    diagnostics.graph_nodes = intOr(root, "graph_nodes", 0);
    diagnostics.graph_iterations = intOr(root, "graph_iterations", 0);
    diagnostics.graph_cost = numberOr(root, "graph_cost", 0.0);
    diagnostics.tracking_state = stringOr(root, "tracking_state", "OK");
    diagnostics.segment_id = (uint32_t)uint64Or(root, "segment_id", 0);
    diagnostics.frame_id = (uint32_t)uint64Or(root, "frame_id", 0);
    return true;
}

std::string encodeFullState(const ResultSnapshot& snapshot) {
    std::ostringstream out;
    out << "{\"sequence\":" << snapshot.sequence
        << ",\"coordinate_frame\":"
        << escapeString(snapshot.coordinate_frame) << ",\"poses\":[";
    for (size_t i = 0; i < snapshot.poses.size(); ++i) {
        if (i) out << ',';
        out << encodePose(snapshot.poses[i]);
    }
    out << "],\"diagnostics\":"
        << diagnosticsPayload(snapshot.diagnostics) << ",\"trajectory\":[";
    for (size_t i = 0; i < snapshot.trajectory.size(); ++i) {
        if (i) out << ',';
        out << pointPayload(snapshot.trajectory[i]);
    }
    out << "]}";
    return out.str();
}

bool decodeFullState(const std::string& json, ResultSnapshot& snapshot,
                     std::string* error) {
    JsonValue root;
    if (!parseJson(json, root, error)) return false;
    if (!requireObject(root, error)) return false;
    snapshot = ResultSnapshot{};
    snapshot.sequence = uint64Or(root, "sequence", 0);
    snapshot.coordinate_frame =
        stringOr(root, "coordinate_frame", "local_minimap");

    const JsonValue* poses = root.get("poses");
    if (poses) {
        if (poses->type != JsonValue::Type::Array) {
            if (error) *error = "poses must be an array";
            return false;
        }
        for (const auto& item : poses->array) {
            PoseMessage pose;
            if (!decodePose(jsonToString(item), pose, error)) return false;
            snapshot.poses.push_back(pose);
        }
    }
    snapshot.has_pose = !snapshot.poses.empty();

    const JsonValue* diag = root.get("diagnostics");
    if (diag) {
        if (!decodeDiagnostics(jsonToString(*diag), snapshot.diagnostics,
                               error)) {
            return false;
        }
        snapshot.has_diagnostics = true;
    }

    const JsonValue* trajectory = root.get("trajectory");
    if (trajectory) {
        if (trajectory->type != JsonValue::Type::Array) {
            if (error) *error = "trajectory must be an array";
            return false;
        }
        for (const auto& item : trajectory->array) {
            TrajectoryPointMessage point;
            if (!decodeTrajectoryPoint(jsonToString(item), point, error)) {
                return false;
            }
            snapshot.trajectory.push_back(point);
        }
    }
    return true;
}

std::string encodeHello(const HelloMessage& hello) {
    std::ostringstream out;
    out << "{\"role\":" << escapeString(hello.role)
        << ",\"version\":" << hello.version
        << ",\"encoding\":" << escapeString(hello.encoding)
        << ",\"coordinate_frame\":" << escapeString(hello.coordinate_frame)
        << ",\"capabilities\":[";
    for (size_t i = 0; i < hello.capabilities.size(); ++i) {
        if (i) out << ',';
        out << escapeString(hello.capabilities[i]);
    }
    out << "]}";
    return out.str();
}

bool decodeHello(const std::string& json, HelloMessage& hello,
                 std::string* error) {
    JsonValue root;
    if (!parseJson(json, root, error)) return false;
    if (!requireObject(root, error)) return false;
    hello = HelloMessage{};
    hello.role = stringOr(root, "role", "SLAM");
    hello.version = (uint16_t)intOr(root, "version", 1);
    hello.encoding = stringOr(root, "encoding", "jsonl");
    hello.coordinate_frame =
        stringOr(root, "coordinate_frame", "local_minimap");
    const JsonValue* caps = root.get("capabilities");
    if (caps && caps->type == JsonValue::Type::Array) {
        for (const auto& item : caps->array) {
            if (item.type == JsonValue::Type::String) {
                hello.capabilities.push_back(item.string);
            }
        }
    }
    return true;
}

std::string encodeReset(const ResetMessage& reset) {
    std::ostringstream out;
    out << "{\"coordinate_frame\":" << escapeString(reset.coordinate_frame)
        << ",\"segment_id\":" << reset.segment_id
        << ",\"reason\":" << escapeString(reset.reason)
        << ",\"clear_trajectory\":"
        << (reset.clear_trajectory ? "true" : "false") << "}";
    return out.str();
}

bool decodeReset(const std::string& json, ResetMessage& reset,
                 std::string* error) {
    JsonValue root;
    if (!parseJson(json, root, error)) return false;
    if (!requireObject(root, error)) return false;
    reset = ResetMessage{};
    reset.coordinate_frame =
        stringOr(root, "coordinate_frame", "local_minimap");
    reset.segment_id = (uint32_t)uint64Or(root, "segment_id", 0);
    reset.reason = stringOr(root, "reason", "");
    reset.clear_trajectory = boolOr(root, "clear_trajectory", true);
    return true;
}

std::string encodePing(double client_time) {
    return "{\"client_time\":" + numberToString(client_time) + "}";
}

bool decodePing(const std::string& json, double& client_time) {
    JsonValue root;
    if (!parseJson(json, root, nullptr)) return false;
    if (root.type != JsonValue::Type::Object) return false;
    client_time = numberOr(root, "client_time", 0.0);
    return true;
}

std::string encodePong(double client_time, double server_time) {
    return "{\"client_time\":" + numberToString(client_time) +
           ",\"server_time\":" + numberToString(server_time) + "}";
}

bool decodePong(const std::string& json, double& client_time,
                double& server_time) {
    JsonValue root;
    if (!parseJson(json, root, nullptr)) return false;
    if (root.type != JsonValue::Type::Object) return false;
    client_time = numberOr(root, "client_time", 0.0);
    server_time = numberOr(root, "server_time", 0.0);
    return true;
}

PoseMessage poseFromSE3(const SE3& T, double timestamp, uint32_t frame_id,
                        uint8_t pose_type, uint64_t sequence) {
    PoseMessage pose;
    pose.timestamp = timestamp;
    pose.sequence = sequence;
    const Eigen::Vector3d t = T.translation();
    pose.position[0] = t(0);
    pose.position[1] = t(1);
    pose.position[2] = t(2);
    const Eigen::Quaterniond q = T.unit_quaternion();
    pose.quaternion[0] = q.w();
    pose.quaternion[1] = q.x();
    pose.quaternion[2] = q.y();
    pose.quaternion[3] = q.z();
    pose.frame_id = frame_id;
    pose.pose_type = pose_type;
    return pose;
}

} // namespace slam
