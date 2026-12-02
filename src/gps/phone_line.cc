#include "gps/phone_line.h"

#include "common/json_value.h"

#include <cmath>

namespace {

// 객체의 숫자 멤버. 없거나 숫자가 아니거나 유한하지 않으면 false.
bool number_member(const JsonValue &root, const char *key, double *out) {
    const JsonValue *value = root.find(key);
    if (value == nullptr || !value->is_number() || !std::isfinite(value->number())) return false;
    *out = value->number();
    return true;
}

PhoneLine invalid(std::string *error, const std::string &why) {
    if (error) *error = why;
    return PhoneLine::Invalid;
}

}  // namespace

PhoneLine parse_phone_line(const std::string &line, uint64_t received_ns, GpsLocation *out, std::string *error) {
    JsonValue root;
    std::string parse_error;
    if (!JsonValue::parse(line, &root, &parse_error)) return invalid(error, "bad JSON: " + parse_error);
    if (!root.is_object()) return invalid(error, "not a JSON object");
    double version = 0.0;
    if (!number_member(root, "v", &version) || version != kPhoneProtocolVersion)
        return invalid(error, "unsupported protocol version");
    double heartbeat = 0.0;
    if (number_member(root, "hb", &heartbeat)) return PhoneLine::Heartbeat;

    double seq = 0.0, fix_ms = 0.0, lat = 0.0, lon = 0.0, hacc = 0.0;
    if (!number_member(root, "seq", &seq) || !number_member(root, "t", &fix_ms) || !number_member(root, "lat", &lat) ||
        !number_member(root, "lon", &lon) || !number_member(root, "hacc", &hacc))
        return invalid(error, "missing seq, t, lat, lon or hacc");
    if (hacc < 0.0) return invalid(error, "no position (hacc < 0)");
    if (std::fabs(lat) > 90.0 || std::fabs(lon) > 180.0) return invalid(error, "latitude or longitude out of range");
    if (seq < 0.0 || seq > 4294967295.0 || fix_ms <= 0.0) return invalid(error, "bad seq or t");

    GpsLocation fix;
    fix.timestamp_ns = received_ns;
    fix.source = kGpsSourcePhone;
    fix.fix_unix_ms = static_cast<int64_t>(std::llround(fix_ms));
    fix.latitude_deg = lat;
    fix.longitude_deg = lon;
    fix.horizontal_accuracy_m = static_cast<float>(hacc);
    fix.sequence = static_cast<uint32_t>(seq);

    double alt = 0.0, vacc = -1.0;
    if (number_member(root, "alt", &alt) && number_member(root, "vacc", &vacc) && vacc > 0.0) {
        fix.altitude_m = static_cast<float>(alt);
        fix.vertical_accuracy_m = static_cast<float>(vacc);
        fix.flags |= kGpsAltitudeValid;
    }
    double speed = -1.0, speed_acc = -1.0;
    if (number_member(root, "spd", &speed) && number_member(root, "sacc", &speed_acc) && speed >= 0.0 &&
        speed_acc >= 0.0) {
        fix.speed_mps = static_cast<float>(speed);
        fix.speed_accuracy_mps = static_cast<float>(speed_acc);
        fix.flags |= kGpsSpeedValid;
    }
    double course = -1.0, course_acc = -1.0;
    if (number_member(root, "crs", &course) && number_member(root, "cacc", &course_acc) && course >= 0.0 &&
        course < 360.0 && course_acc >= 0.0) {
        fix.course_deg = static_cast<float>(course);
        fix.course_accuracy_deg = static_cast<float>(course_acc);
        fix.flags |= kGpsCourseValid;
    }
    const JsonValue *simulated = root.find("sim");
    if (simulated != nullptr && simulated->is_bool() && simulated->boolean()) fix.flags |= kGpsSimulated;

    *out = fix;
    return PhoneLine::Fix;
}
