#pragma once

// /proc CPU/메모리/저장소, thermal zone 온도, 네트워크 상태, ELM327 연결을 읽어
// HudState에 채운다. overlayd가 1 Hz로 호출한다.

#include "hud/hud_state.h"

#include <cstdint>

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
};
