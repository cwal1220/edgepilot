// 아이폰 앱이 보내는 한 줄 JSON(phone_line.h)을 GpsLocation으로 푸는 규칙.

#include "gps/phone_line.h"

#include <gtest/gtest.h>

#include <string>

namespace {

const char kFixLine[] =
    R"({"v":1,"seq":12,"t":1764633600123,"lat":37.5123456,"lon":127.0654321,"alt":35.2,"hacc":4.7,"vacc":3.1,)"
    R"("spd":16.4,"sacc":0.5,"crs":182.3,"cacc":4.0,"sim":false})";

}  // namespace

TEST(PhoneLine, FullFix) {
    GpsLocation fix;
    std::string error;
    ASSERT_EQ(parse_phone_line(kFixLine, 42, &fix, &error), PhoneLine::Fix) << error;
    EXPECT_EQ(fix.timestamp_ns, 42u) << "보드가 받은 시각";
    EXPECT_EQ(fix.source, kGpsSourcePhone);
    EXPECT_EQ(fix.fix_unix_ms, 1764633600123LL);
    EXPECT_EQ(fix.sequence, 12u);
    EXPECT_DOUBLE_EQ(fix.latitude_deg, 37.5123456) << "위치는 double 그대로(1 cm 아래까지)";
    EXPECT_DOUBLE_EQ(fix.longitude_deg, 127.0654321);
    EXPECT_FLOAT_EQ(fix.horizontal_accuracy_m, 4.7f);
    EXPECT_FLOAT_EQ(fix.altitude_m, 35.2f);
    EXPECT_FLOAT_EQ(fix.vertical_accuracy_m, 3.1f);
    EXPECT_FLOAT_EQ(fix.speed_mps, 16.4f);
    EXPECT_FLOAT_EQ(fix.speed_accuracy_mps, 0.5f);
    EXPECT_FLOAT_EQ(fix.course_deg, 182.3f);
    EXPECT_FLOAT_EQ(fix.course_accuracy_deg, 4.0f);
    EXPECT_EQ(fix.flags, kGpsSpeedValid | kGpsCourseValid | kGpsAltitudeValid);
}

TEST(PhoneLine, UnknownValuesClearTheirFlags) {
    // iOS는 모르는 값을 음수로 낸다: 서 있을 때의 방향, 실내의 고도 등
    GpsLocation fix;
    std::string error;
    const std::string line = R"({"v":1,"seq":3,"t":1764633600000,"lat":37.5,"lon":127.0,"alt":0,"hacc":30,)"
                             R"("vacc":-1,"spd":-1,"sacc":-1,"crs":-1,"cacc":-1,"sim":true})";
    ASSERT_EQ(parse_phone_line(line, 7, &fix, &error), PhoneLine::Fix) << error;
    EXPECT_EQ(fix.flags, kGpsSimulated);
    EXPECT_EQ(fix.speed_mps, 0.0f);
    EXPECT_EQ(fix.course_deg, 0.0f);

    // 속도는 있는데 정확도를 모르면 쓰지 않는다
    const std::string no_accuracy =
        R"({"v":1,"seq":4,"t":1764633600000,"lat":37.5,"lon":127.0,"hacc":5,"spd":3.0,"sacc":-1})";
    ASSERT_EQ(parse_phone_line(no_accuracy, 7, &fix, &error), PhoneLine::Fix) << error;
    EXPECT_EQ(fix.flags & kGpsSpeedValid, 0u);
}

TEST(PhoneLine, Heartbeat) {
    GpsLocation fix;
    fix.sequence = 99;
    std::string error;
    ASSERT_EQ(parse_phone_line(R"({"v":1,"hb":1764633600000})", 1, &fix, &error), PhoneLine::Heartbeat);
    EXPECT_EQ(fix.sequence, 99u) << "heartbeat는 측정을 바꾸지 않는다";
}

TEST(PhoneLine, RejectsUnusableLines) {
    const char *const lines[] = {
        "",
        "not json",
        "[1,2]",
        R"({"seq":1,"t":1,"lat":1,"lon":1,"hacc":1})",               // 버전 없음
        R"({"v":2,"seq":1,"t":1,"lat":1,"lon":1,"hacc":1})",         // 모르는 버전
        R"({"v":1,"seq":1,"t":1764633600000,"lat":37.5,"hacc":5})",  // 경도 없음
        R"({"v":1,"seq":1,"t":1764633600000,"lat":95,"lon":127,"hacc":5})",
        R"({"v":1,"seq":1,"t":1764633600000,"lat":37.5,"lon":127,"hacc":-1})",  // 위치 없음
        R"({"v":1,"seq":-1,"t":1764633600000,"lat":37.5,"lon":127,"hacc":5})",
        R"({"v":1,"seq":1,"t":0,"lat":37.5,"lon":127,"hacc":5})",
        R"({"v":1,"seq":1,"t":1764633600000,"lat":"37.5","lon":127,"hacc":5})",
    };
    for (const char *line : lines) {
        GpsLocation fix;
        fix.sequence = 77;
        std::string error;
        EXPECT_EQ(parse_phone_line(line, 1, &fix, &error), PhoneLine::Invalid) << line;
        EXPECT_FALSE(error.empty()) << line;
        EXPECT_EQ(fix.sequence, 77u) << "버린 줄은 out을 건드리지 않는다: " << line;
    }
}
