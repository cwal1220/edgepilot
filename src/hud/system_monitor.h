#pragma once

// /proc CPU/메모리/저장소, thermal zone 온도, 네트워크 상태, ELM327 연결을 읽어
// HudState에 채운다. overlayd가 1 Hz로 호출한다.

#include "common/utils_process.h"
#include "hud/hud_state.h"

#include <cstdint>
#include <string>

class SystemMonitor {
public:
    void sample(HudState *hud);

private:
    void sample_cpu(float *percent);
    void sample_memory(float *percent);
    void sample_storage(float *percent);
    void sample_temperature(float *temperature_c);
    void sample_network(HudState *hud);

    uint64_t previous_total_ = 0;
    uint64_t previous_idle_ = 0;
    // ELM327의 RFCOMM tty(obdd와 같은 변수). edgepilot-elm327.service가 붙어 있는 동안만 있다.
    std::string obd_port_ = env_string("EDGEPILOT_ELM327_PORT", "/dev/rfcomm0");
};
