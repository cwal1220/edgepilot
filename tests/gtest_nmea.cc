// GPS 모듈의 NMEA(gps/nmea.h): 체크섬, 0.1초 묶음을 GpsLocation으로 모으기(위치를 잡은 묶음과 못 잡은 묶음, 묶음
// 가르기), GPS 시각으로 시스템 시계를 옮길지. 문장은 ATGM336H가 실제로 낸 모양을 따른다.

#include "gps/nmea.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

// 본문에 '$', 체크섬, CR LF를 붙인 한 줄(모듈이 보내는 그대로)
std::string line(const std::string &body) {
    unsigned sum = 0;
    for (const char c : body) sum ^= static_cast<unsigned char>(c);
    char tail[8];
    std::snprintf(tail, sizeof(tail), "*%02X\r\n", sum);
    return "$" + body + tail;
}

// 2026-12-10 03:12:45 UTC에 서울시청 근처에서 위치를 잡은 묶음(GGA, RMC, GST 순서)
const std::string kGga = line("GNGGA,031245.000,3733.98760,N,12658.67860,E,1,09,1.1,35.2,M,18.3,M,,");
const std::string kRmc = line("GNRMC,031245.000,A,3733.98760,N,12658.67860,E,10.80,182.3,101226,,,A,V");
const std::string kGst = line("GNGST,031245.000,2.1,3.0,2.0,90.0,2.4,1.8,4.5");
constexpr int64_t kFixUnixMs = 1796872365000;  // 2026-12-10 03:12:45 UTC

}  // namespace

TEST(Nmea, ChecksumMatchesTheModule) {
    // 모듈이 보낸 문장 그대로(위의 line()도 같은 체크섬을 붙인다)
    EXPECT_EQ(line("GNRMC,,V,,,,,,,,,,N,V"), "$GNRMC,,V,,,,,,,,,,N,V*37\r\n");
    std::vector<std::string> fields;
    ASSERT_TRUE(nmea_fields("$GNRMC,,V,,,,,,,,,,N,V*37\r\n", &fields));
    ASSERT_EQ(fields.size(), 14u);
    EXPECT_EQ(fields[0], "GNRMC");
    EXPECT_EQ(fields[2], "V");
    EXPECT_EQ(fields[13], "V");
    EXPECT_FALSE(nmea_fields("$GNRMC,,V,,,,,,,,,,N,V*38\r\n", &fields)) << "체크섬이 틀렸다";
    EXPECT_FALSE(nmea_fields("NRMC,,V,,,,,,,,,,N,V*37\r\n", &fields)) << "중간부터 읽은 줄";
    EXPECT_FALSE(nmea_fields("$GNRMC,,V,,,,,,,,,,N,V\r\n", &fields)) << "체크섬이 없다";
}

TEST(Nmea, FixEpochFillsTheLocation) {
    NmeaAssembler assembler;
    GpsLocation fix;
    EXPECT_FALSE(assembler.add(kGga, 1000, &fix));
    EXPECT_FALSE(assembler.add(kRmc, 1080, &fix));
    EXPECT_FALSE(assembler.add(kGst, 1150, &fix));
    ASSERT_TRUE(assembler.flush(&fix));
    EXPECT_FALSE(assembler.pending());
    EXPECT_EQ(fix.timestamp_ns, 1000u) << "묶음 첫 바이트를 받은 시각";
    EXPECT_EQ(fix.fix_unix_ms, kFixUnixMs);
    EXPECT_EQ(fix.source, kGpsSourceNmea);
    EXPECT_EQ(fix.flags, kGpsSpeedValid | kGpsCourseValid | kGpsAltitudeValid);
    EXPECT_NEAR(fix.latitude_deg, 37.0 + 33.98760 / 60.0, 1e-9);
    EXPECT_NEAR(fix.longitude_deg, 126.0 + 58.67860 / 60.0, 1e-9);
    EXPECT_NEAR(fix.speed_mps, 10.80 * 1852.0 / 3600.0, 1e-4);
    EXPECT_FLOAT_EQ(fix.course_deg, 182.3f);
    EXPECT_FLOAT_EQ(fix.altitude_m, 35.2f);
    EXPECT_NEAR(fix.horizontal_accuracy_m, std::hypot(2.4, 1.8), 1e-5);
    EXPECT_FLOAT_EQ(fix.vertical_accuracy_m, 4.5f);
    EXPECT_EQ(assembler.bad_lines(), 0u);
}

TEST(Nmea, SouthWestAndMissingFieldsClearTheirFlags) {
    NmeaAssembler assembler;
    GpsLocation fix;
    // 멈춰 있어 방향이 빈 RMC, 고도가 빈 GGA, GST 없음
    assembler.add(line("GNGGA,120000.000,3352.00000,S,15112.00000,W,1,05,2.0,,M,,M,,"), 5, &fix);
    assembler.add(line("GNRMC,120000.000,A,3352.00000,S,15112.00000,W,0.00,,101226,,,A,V"), 6, &fix);
    ASSERT_TRUE(assembler.flush(&fix));
    EXPECT_NEAR(fix.latitude_deg, -(33.0 + 52.0 / 60.0), 1e-9);
    EXPECT_NEAR(fix.longitude_deg, -(151.0 + 12.0 / 60.0), 1e-9);
    EXPECT_EQ(fix.flags, kGpsSpeedValid);
    EXPECT_EQ(fix.horizontal_accuracy_m, 0.0f) << "GST가 없으면 모른다";
}

TEST(Nmea, EpochWithoutFixIsStillPublished) {
    NmeaAssembler assembler;
    GpsLocation fix;
    // 실내에서 위성을 못 볼 때의 묶음(시각도 모른다)
    assembler.add("$GNGGA,,,,,,0,00,25.5,,,,,,*64\r\n", 7, &fix);
    assembler.add("$GNRMC,,V,,,,,,,,,,N,V*37\r\n", 8, &fix);
    assembler.add("$GNGST,,,,,,,,*49\r\n", 9, &fix);
    ASSERT_TRUE(assembler.flush(&fix));
    EXPECT_EQ(fix.flags, kGpsNoFix);
    EXPECT_EQ(fix.fix_unix_ms, 0);
    EXPECT_EQ(fix.latitude_deg, 0.0);
    // 시각은 알지만 위치는 아직 없는 묶음
    assembler.add(line("GNRMC,031245.000,V,,,,,,,101226,,,N,V"), 10, &fix);
    ASSERT_TRUE(assembler.flush(&fix));
    EXPECT_EQ(fix.flags, kGpsNoFix);
    EXPECT_EQ(fix.fix_unix_ms, kFixUnixMs);
}

TEST(Nmea, RepeatedSentenceStartsTheNextEpoch) {
    NmeaAssembler assembler;
    GpsLocation fix;
    // 줄이 끊기지 않아도(출력 설정이 먹지 않아 문장이 많을 때) 같은 종류가 다시 오면 묶음이 끝난다
    EXPECT_FALSE(assembler.add(kGga, 100, &fix));
    EXPECT_FALSE(assembler.add(line("GPGSV,1,1,00,0"), 110, &fix)) << "모르는 문장은 넘긴다";
    EXPECT_FALSE(assembler.add(kRmc, 120, &fix));
    ASSERT_TRUE(assembler.add(kGga, 1100, &fix));
    EXPECT_EQ(fix.timestamp_ns, 100u);
    EXPECT_EQ(fix.flags & kGpsNoFix, 0u);
    ASSERT_TRUE(assembler.pending()) << "다시 온 GGA가 다음 묶음의 첫 줄";
    ASSERT_TRUE(assembler.flush(&fix));
    EXPECT_EQ(fix.timestamp_ns, 1100u);
    EXPECT_EQ(fix.flags, kGpsNoFix) << "RMC가 없는 묶음은 위치가 없다";
    EXPECT_FALSE(assembler.flush(&fix)) << "모은 것이 없다";
}

TEST(Nmea, BadLinesAreCountedAndSkipped) {
    NmeaAssembler assembler;
    GpsLocation fix;
    EXPECT_FALSE(assembler.add("C,031245.000,A,3733.98760,N*1F\r\n", 1, &fix));
    EXPECT_FALSE(assembler.add("$GNRMC,,V,,,,,,,,,,N,V*00\r\n", 2, &fix));
    EXPECT_EQ(assembler.bad_lines(), 2u);
    EXPECT_FALSE(assembler.pending());
}

TEST(Nmea, ClockStepsOnlyOnAFixFarFromTheSystemClock) {
    GpsLocation fix;
    fix.fix_unix_ms = kFixUnixMs;
    fix.timestamp_ns = 50'000'000'000ULL;
    const uint64_t boot_now = fix.timestamp_ns + 300'000'000ULL;  // 묶음을 받고 0.3초 뒤
    const int64_t gps_now = kFixUnixMs * 1'000'000 + 300'000'000;
    int64_t target = 0;
    // 시계가 1분 늦다 → GPS 시각(+ 받은 뒤 흐른 시간)으로
    ASSERT_TRUE(gps_clock_step(fix, boot_now, gps_now - 60'000'000'000, &target));
    EXPECT_EQ(target, gps_now);
    // 1초 안이면 그대로(NMEA 도착 시각의 흔들림을 쫓지 않는다)
    EXPECT_FALSE(gps_clock_step(fix, boot_now, gps_now + kGpsClockStepNs, &target));
    EXPECT_TRUE(gps_clock_step(fix, boot_now, gps_now - kGpsClockStepNs - 1, &target));
    // 위치를 못 잡았거나 시각이 업스트림 유효 범위 밖이면 옮기지 않는다
    EXPECT_TRUE(gps_time_valid(fix));
    GpsLocation no_fix = fix;
    no_fix.flags = kGpsNoFix;
    EXPECT_FALSE(gps_time_valid(no_fix));
    EXPECT_FALSE(gps_clock_step(no_fix, boot_now, 0, &target));
    GpsLocation old = fix;
    old.fix_unix_ms = 1'136'073'600'000;  // 2006-01-01(GPS 주 번호가 넘어간 수신기)
    EXPECT_FALSE(gps_time_valid(old));
    EXPECT_FALSE(gps_clock_step(old, boot_now, 0, &target));
}
