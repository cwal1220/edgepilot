#pragma once

// 아이폰 앱(edgepilot-gps-ios 저장소)이 TCP로 보내는 한 줄 JSON을 GpsLocation으로 푼다. 줄 하나가 측정 하나이거나
// 살아 있다는 표시(heartbeat)다. 형식은 docs/gps.md에 있다.
//   측정: {"v":1,"seq":12,"t":1764633600123,"lat":37.5,"lon":127.0,"alt":35.2,"hacc":4.7,"vacc":3.1,
//          "spd":16.4,"sacc":0.5,"crs":182.3,"cacc":4.0,"sim":false}
//   표시: {"v":1,"hb":1764633600123}
// 값이 음수면 폰이 그 값을 모른다는 뜻이다(iOS CLLocation 관례): 속도·방향·고도는 플래그를 내리고, 수평
// 정확도가 음수인 측정은 위치가 없는 것이라 버린다.

#include "common/ipc_messages.h"

#include <cstdint>
#include <string>

constexpr int kPhoneProtocolVersion = 1;

enum class PhoneLine {
    Fix,        // out을 채웠다
    Heartbeat,  // 살아 있다는 표시(out은 그대로)
    Invalid,    // 풀 수 없거나 쓸 수 없는 줄(error에 까닭)
};

// received_ns는 보드가 줄을 받은 시각(CLOCK_BOOTTIME)으로 out->timestamp_ns가 된다.
PhoneLine parse_phone_line(const std::string &line, uint64_t received_ns, GpsLocation *out, std::string *error);
