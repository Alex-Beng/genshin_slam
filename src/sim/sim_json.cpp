#include "slam/sim/sim_json.h"
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace slam {
namespace sim {

namespace {

void appendUtf8(std::string& out, unsigned codepoint) {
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

class Parser {
public:
    explicit Parser(const std::string& text) : text_(text) {}

    bool parse(JsonValue& value, std::string& error) {
        skipWhitespace();
        if (!parseValue(value, error)) return false;
        skipWhitespace();
        if (pos_ != text_.size()) {
            error = "unexpected trailing characters at offset " +
                    std::to_string(pos_);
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
                        if (h >= '0' && h <= '9') {
                            codepoint |= (unsigned)(h - '0');
                        } else if (h >= 'a' && h <= 'f') {
                            codepoint |= (unsigned)(h - 'a' + 10);
                        } else if (h >= 'A' && h <= 'F') {
                            codepoint |= (unsigned)(h - 'A' + 10);
                        } else {
                            return fail("invalid unicode escape", error);
                        }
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
        if (c == '-' || (c >= '0' && c <= '9')) {
            return parseNumber(value, error);
        }
        return fail("unexpected token", error);
    }
};

} // namespace

const JsonValue* JsonValue::find(const std::string& key) const {
    if (type != Type::Object) return nullptr;
    auto it = object.find(key);
    return it == object.end() ? nullptr : &it->second;
}

bool JsonValue::asBool(bool fallback) const {
    if (type == Type::Bool) return boolean;
    if (type == Type::Number) return number != 0.0;
    return fallback;
}

double JsonValue::asNumber(double fallback) const {
    return type == Type::Number ? number : fallback;
}

std::string JsonValue::asString(const std::string& fallback) const {
    return type == Type::String ? string : fallback;
}

bool parseJson(const std::string& text, JsonValue& value, std::string* error) {
    std::string local_error;
    Parser parser(text);
    const bool ok = parser.parse(value, local_error);
    if (!ok && error) *error = local_error;
    return ok;
}

bool readJsonFile(const std::string& path, JsonValue& value,
                  std::string* error) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        if (error) *error = "cannot open " + path;
        return false;
    }
    std::ostringstream buffer;
    buffer << in.rdbuf();
    return parseJson(buffer.str(), value, error);
}

bool readJsonLines(const std::string& path, std::vector<JsonValue>& values,
                   std::string* error) {
    values.clear();
    std::ifstream in(path);
    if (!in) {
        if (error) *error = "cannot open " + path;
        return false;
    }
    std::string line;
    int line_no = 0;
    while (std::getline(in, line)) {
        ++line_no;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        bool blank = true;
        for (char c : line) {
            if (!std::isspace((unsigned char)c)) {
                blank = false;
                break;
            }
        }
        if (blank) continue;
        JsonValue value;
        std::string local_error;
        if (!parseJson(line, value, &local_error)) {
            if (error) {
                *error = path + ":" + std::to_string(line_no) + ": " +
                         local_error;
            }
            return false;
        }
        values.push_back(std::move(value));
    }
    return true;
}

std::string jsonEscape(const std::string& text) {
    std::string out;
    out.reserve(text.size() + 8);
    for (unsigned char c : text) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    std::ostringstream hex;
                    hex << "\\u" << std::hex << std::setw(4)
                        << std::setfill('0') << (int)c;
                    out += hex.str();
                } else {
                    out.push_back((char)c);
                }
        }
    }
    return out;
}

std::string jsonNumber(double value, int precision) {
    if (!std::isfinite(value)) return "0";
    if (std::abs(value) < 1e-15) value = 0.0;
    std::ostringstream out;
    out << std::setprecision(precision) << value;
    return out.str();
}

} // namespace sim
} // namespace slam
