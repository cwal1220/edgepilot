#include "hud/recording_switch.h"

#include "common/utils_json.h"

#include <utility>

bool toggle_recording_text(const std::string &text, std::string *next_text, bool *enabled, std::string *error) {
    JsonValue root;
    if (!parse_json_object(text, &root, error)) return false;
    const JsonValue *value = root.find("enabled");
    if (value == nullptr || !value->is_bool()) {
        if (error) *error = "enabled is not a boolean";
        return false;
    }
    // 평평한 객체라 키 뒤에 처음 나오는 이 글자가 그 값이다
    const bool current = value->boolean();
    const std::string literal = current ? "true" : "false";
    std::string next = text;
    next.replace(text.find(literal, text.find("\"enabled\"")), literal.size(), current ? "false" : "true");
    *next_text = std::move(next);
    *enabled = !current;
    return true;
}
