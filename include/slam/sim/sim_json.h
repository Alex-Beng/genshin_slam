#ifndef SLAM_SIM_SIM_JSON_H
#define SLAM_SIM_SIM_JSON_H

#include <map>
#include <string>
#include <vector>

namespace slam {
namespace sim {

struct JsonValue {
    enum class Type { Null, Bool, Number, String, Array, Object };

    Type type = Type::Null;
    bool boolean = false;
    double number = 0.0;
    std::string string;
    std::vector<JsonValue> array;
    std::map<std::string, JsonValue> object;

    const JsonValue* find(const std::string& key) const;
    bool asBool(bool fallback = false) const;
    double asNumber(double fallback = 0.0) const;
    std::string asString(const std::string& fallback = {}) const;
};

bool parseJson(const std::string& text, JsonValue& value,
               std::string* error = nullptr);
bool readJsonFile(const std::string& path, JsonValue& value,
                  std::string* error = nullptr);
bool readJsonLines(const std::string& path, std::vector<JsonValue>& values,
                   std::string* error = nullptr);

std::string jsonEscape(const std::string& text);
std::string jsonNumber(double value, int precision = 9);

} // namespace sim
} // namespace slam

#endif // SLAM_SIM_SIM_JSON_H
