#pragma once

// UART GPS 모듈(ATGM336H-5N31, CASIC 펌웨어 URANUS5)이 내는 NMEA 0183 문장을 GpsLocation으로 모은다. gpsd는 시작할 때
// 모듈 출력을 GGA·RMC·GST로 줄이고(kNmeaOutputCommand), 모듈은 1초마다 그 셋을 한 묶음으로 낸다. 묶음 하나가
// GpsLocation 하나다: 위치를 잡았는지·위치·속도·방향·날짜는 RMC, 고도는 GGA, 위치 오차(1σ)는 GST에서. 묶음은 시각
// 필드가 아니라 도착으로 가른다(위치를 못 잡으면 시각 필드도 빈다): 이미 받은 종류의 문장이 다시 오거나, gpsd가 줄이
// 끊긴 것을 보면(flush) 한 묶음이 끝난다.

#include "common/ipc_messages.h"

#include <cstdint>
#include <string>
#include <vector>

// 모듈 출력을 GGA·RMC·GST로 줄이는 CASIC 명령의 본문. PCAS03 필드는 GGA, GLL, GSA, GSV, RMC, VTG, ZDA, ANT, DHV, LPS,
// (예비), (예비), UTC, GST의 출력 간격(묶음 수, 0은 끔)이다. 기본 출력(8가지, 위성이 많으면 9600 bps의 1초를 넘는다)을
// 줄인다. 모듈 RAM에만 남아 전원을 끄면 기본 출력으로 돌아간다.
constexpr char kNmeaOutputCommand[] = "PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,1";

// 시스템 시계를 GPS 시각으로 옮기는 차이. 업스트림 timed.py는 10초다(NTP가 주 소스라 크게 틀릴 때만 고친다). 차에서는
// GPS가 주 소스이고, NMEA 도착 시각의 흔들림(수십 ms)은 넘되 사람이 알아챌 만큼 틀리기 전에 맞춘다.
constexpr int64_t kGpsClockStepNs = 1'000'000'000;

// 본문(PCAS03,...)에 '$', 체크섬, CR LF를 붙인 문장.
std::string nmea_sentence(const std::string &body);

// 체크섬이 맞는 문장(줄 끝 CR LF는 있어도 된다)을 ','로 가른 필드. 첫 필드는 "GNRMC" 같은 머리다. 틀리면 false.
bool nmea_fields(const std::string &line, std::vector<std::string> *fields);

class NmeaAssembler {
public:
    // 한 줄과 그 첫 바이트를 받은 시각(CLOCK_BOOTTIME). 이 묶음에서 이미 받은 종류의 문장이면 그 앞까지를 한 묶음으로
    // out에 내고 true(이 줄은 다음 묶음의 첫 줄이 된다). 체크섬이 틀린 줄은 bad_lines에 세고, 모르는 문장은 넘긴다.
    bool add(const std::string &line, uint64_t received_ns, GpsLocation *out);
    // 모은 문장이 있으면 한 묶음으로 out에 내고 true.
    bool flush(GpsLocation *out);
    bool pending() const { return first_ns_ != 0; }
    uint64_t bad_lines() const { return bad_lines_; }

private:
    void build(GpsLocation *out) const;

    std::vector<std::string> gga_, rmc_, gst_;  // 이 묶음에서 받은 문장의 필드(못 받았으면 비었다)
    uint64_t first_ns_ = 0;                     // 묶음 첫 줄을 받은 시각(0이면 모은 것이 없다)
    uint64_t bad_lines_ = 0;
};

// 시계를 맞추는 데 쓸 수 있는 묶음: 위치를 잡았고 그 시각이 업스트림 timed.py의 유효 범위(2025-02-21 ~ 2035-01-01)
// 안이다.
bool gps_time_valid(const GpsLocation &fix);

// 업스트림 timed.py처럼 GPS 시각으로 시스템 시계를 옮길지 정한다: gps_time_valid인 묶음이 지금 시계(realtime_ns,
// Unix ns)와 kGpsClockStepNs 넘게 다를 때. 옮길 시각(Unix ns)을 target_ns에 둔다. 묶음 첫 바이트를 받은 때(fix.timestamp_ns)를 측정 시각으로 보므로 시계는 모듈의 출력 지연만큼
// 늦다(PPS 선이 없어 잴 수 없다).
bool gps_clock_step(const GpsLocation &fix, uint64_t boot_now_ns, int64_t realtime_ns, int64_t *target_ns);
