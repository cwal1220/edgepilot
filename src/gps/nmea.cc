#include "gps/nmea.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>

namespace {

constexpr double kKnotsToMps = 1852.0 / 3600.0;
constexpr int64_t kMinGpsUnixMs = 1740096000000;  // 2025-02-21(업스트림 MIN_DATE)
constexpr int64_t kMaxGpsUnixMs = 2051222400000;  // 2035-01-01(업스트림 MAX_DATE)

int hex_digit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// 문장마다 필드 수가 다르다(NMEA 4.1 RMC는 끝에 둘이 더 있다). 없는 필드는 빈 값이다.
const std::string &field(const std::vector<std::string> &fields, size_t index) {
    static const std::string kEmpty;
    return index < fields.size() ? fields[index] : kEmpty;
}

bool parse_number(const std::string &value, double *out) {
    if (value.empty()) return false;
    char *end = nullptr;
    const double parsed = std::strtod(value.c_str(), &end);
    if (*end != '\0' || !std::isfinite(parsed)) return false;
    *out = parsed;
    return true;
}

// "ddmm.mmmm"(위도)나 "dddmm.mmmm"(경도)와 반구 글자 → 도(남·서는 음수).
bool parse_coordinate(const std::string &value, const std::string &hemisphere, double *deg) {
    double raw = 0.0;
    if (!parse_number(value, &raw)) return false;
    const double whole = std::floor(raw / 100.0);
    const double magnitude = whole + (raw - whole * 100.0) / 60.0;
    if (hemisphere == "N" || hemisphere == "E")
        *deg = magnitude;
    else if (hemisphere == "S" || hemisphere == "W")
        *deg = -magnitude;
    else
        return false;
    return true;
}

// RMC 시각 "hhmmss.sss"와 날짜 "ddmmyy" → Unix ms(UTC).
bool parse_unix_ms(const std::string &time, const std::string &date, int64_t *out) {
    int hour = 0, minute = 0, day = 0, month = 0, year = 0;
    double second = 0.0;
    if (time.size() < 6 || date.size() != 6 || std::sscanf(time.c_str(), "%2d%2d%lf", &hour, &minute, &second) != 3 ||
        std::sscanf(date.c_str(), "%2d%2d%2d", &day, &month, &year) != 3)
        return false;
    std::tm utc{};
    utc.tm_year = 100 + year;
    utc.tm_mon = month - 1;
    utc.tm_mday = day;
    utc.tm_hour = hour;
    utc.tm_min = minute;
    *out = static_cast<int64_t>(timegm(&utc)) * 1000 + std::llround(second * 1000.0);
    return true;
}

}  // namespace

std::string nmea_sentence(const std::string &body) {
    unsigned sum = 0;
    for (const char c : body) sum ^= static_cast<unsigned char>(c);
    char tail[8];
    std::snprintf(tail, sizeof(tail), "*%02X\r\n", sum);
    return "$" + body + tail;
}

bool nmea_fields(const std::string &line, std::vector<std::string> *fields) {
    size_t end = line.size();
    while (end > 0 && (line[end - 1] == '\r' || line[end - 1] == '\n')) --end;
    if (end < 4 || line[0] != '$' || line[end - 3] != '*') return false;
    const int high = hex_digit(line[end - 2]), low = hex_digit(line[end - 1]);
    if (high < 0 || low < 0) return false;
    const size_t star = end - 3;
    unsigned sum = 0;
    for (size_t i = 1; i < star; ++i) sum ^= static_cast<unsigned char>(line[i]);
    if (sum != static_cast<unsigned>(high * 16 + low)) return false;
    fields->clear();
    size_t start = 1;
    for (size_t i = 1; i <= star; ++i) {
        if (i < star && line[i] != ',') continue;
        fields->emplace_back(line, start, i - start);
        start = i + 1;
    }
    return true;
}

bool NmeaAssembler::add(const std::string &line, uint64_t received_ns, GpsLocation *out) {
    std::vector<std::string> fields;
    if (!nmea_fields(line, &fields)) {
        ++bad_lines_;
        return false;
    }
    // 머리는 말하는 이(GN, GP, BD) 두 글자와 문장 종류 세 글자다
    const std::string &head = fields[0];
    const std::string type = head.size() == 5 ? head.substr(2) : std::string();
    std::vector<std::string> *slot = type == "GGA" ? &gga_ : type == "RMC" ? &rmc_ : type == "GST" ? &gst_ : nullptr;
    if (slot == nullptr) return false;
    const bool emitted = !slot->empty() && flush(out);
    if (first_ns_ == 0) first_ns_ = received_ns;
    *slot = std::move(fields);
    return emitted;
}

bool NmeaAssembler::flush(GpsLocation *out) {
    if (first_ns_ == 0) return false;
    build(out);
    gga_.clear();
    rmc_.clear();
    gst_.clear();
    first_ns_ = 0;
    return true;
}

// RMC: 시각, 상태(A 위치 있음, V 없음), 위도, N/S, 경도, E/W, 속도(노트), 방향(도), 날짜, ...
// GGA: 시각, 위도, N/S, 경도, E/W, 품질(0 위치 없음), 위성 수, HDOP, 해발 고도, M, ...
// GST: 시각, RMS, 오차 타원 장축·단축·방향, 위도 1σ(m), 경도 1σ(m), 고도 1σ(m)
void NmeaAssembler::build(GpsLocation *out) const {
    GpsLocation fix;
    fix.timestamp_ns = first_ns_;
    fix.source = kGpsSourceNmea;
    int64_t unix_ms = 0;
    if (parse_unix_ms(field(rmc_, 1), field(rmc_, 9), &unix_ms)) fix.fix_unix_ms = unix_ms;
    double latitude = 0.0, longitude = 0.0;
    if (field(rmc_, 2) != "A" || !parse_coordinate(field(rmc_, 3), field(rmc_, 4), &latitude) ||
        !parse_coordinate(field(rmc_, 5), field(rmc_, 6), &longitude)) {
        fix.flags = kGpsNoFix;
        *out = fix;
        return;
    }
    fix.latitude_deg = latitude;
    fix.longitude_deg = longitude;
    double value = 0.0;
    if (parse_number(field(rmc_, 7), &value)) {
        fix.speed_mps = static_cast<float>(value * kKnotsToMps);
        fix.flags |= kGpsSpeedValid;
    }
    if (parse_number(field(rmc_, 8), &value)) {
        fix.course_deg = static_cast<float>(value);
        fix.flags |= kGpsCourseValid;
    }
    const bool gga_fix = !field(gga_, 6).empty() && field(gga_, 6) != "0";
    if (gga_fix && parse_number(field(gga_, 9), &value)) {
        fix.altitude_m = static_cast<float>(value);
        fix.flags |= kGpsAltitudeValid;
        if (parse_number(field(gst_, 8), &value)) fix.vertical_accuracy_m = static_cast<float>(value);
    }
    double latitude_std = 0.0, longitude_std = 0.0;
    if (parse_number(field(gst_, 6), &latitude_std) && parse_number(field(gst_, 7), &longitude_std))
        fix.horizontal_accuracy_m = static_cast<float>(std::hypot(latitude_std, longitude_std));
    *out = fix;
}

bool gps_time_valid(const GpsLocation &fix) {
    return (fix.flags & kGpsNoFix) == 0 && fix.fix_unix_ms >= kMinGpsUnixMs && fix.fix_unix_ms < kMaxGpsUnixMs;
}

bool gps_clock_step(const GpsLocation &fix, uint64_t boot_now_ns, int64_t realtime_ns, int64_t *target_ns) {
    if (!gps_time_valid(fix)) return false;
    const int64_t gps_now_ns = fix.fix_unix_ms * 1'000'000 + static_cast<int64_t>(boot_now_ns - fix.timestamp_ns);
    if (std::llabs(realtime_ns - gps_now_ns) <= kGpsClockStepNs) return false;
    *target_ns = gps_now_ns;
    return true;
}
