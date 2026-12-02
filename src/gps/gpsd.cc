// GPS 소스에서 받은 측정을 공유 메모리(/edgepilot_gps_location)에 발행한다. recordd가 녹화에 남기고, 제어에는 쓰지
// 않는다. 이 토픽을 쓰는 프로세스는 gpsd 하나다(LatestChannel은 쓰는 쪽이 하나라고 본다): GPS 모듈을 붙이면 소스로
// 여기에 더한다. 지금 소스는 아이폰 앱 하나다(phone_link.h).
//
// 환경: EDGEPILOT_GPS_PHONE_PORT(앱이 접속하는 TCP 포트, 기본 8766).

#include "common/build_version.h"
#include "common/ipc_channels.h"
#include "common/ipc_messages.h"
#include "common/utils_process.h"
#include "common/utils_time.h"
#include "gps/phone_link.h"

#include <signal.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>

namespace {

volatile sig_atomic_t g_stop = 0;

constexpr uint64_t kRetryIntervalNs = 5'000'000'000ULL;  // 포트를 열지 못했을 때 다시 해 볼 때까지

void sleep_ns(uint64_t duration_ns) {
    const uint64_t end_ns = monotonic_now_ns() + duration_ns;
    while (!g_stop && monotonic_now_ns() < end_ns) std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

}  // namespace

int main() {
    install_stop_signal_handlers(&g_stop);
    log_build_version("gpsd");

    LatestChannel pub;
    if (!pub.open(kGpsLocationTopic, sizeof(GpsLocation), true)) {
        std::fprintf(stderr, "gpsd: cannot open %s\n", kGpsLocationTopic);
        return 1;
    }
    {
        PhoneLink phone([&pub](const GpsLocation &fix) { pub.publish(&fix, sizeof(fix)); });
        const unsigned port = env_unsigned("EDGEPILOT_GPS_PHONE_PORT", kPhoneLinkDefaultPort);
        // 포트를 열지 못하면(먼저 뜬 gpsd가 아직 쥐고 있을 때 등) 5초마다 다시 해 본다. 같은 오류는 한 번만 알린다.
        std::string error, last_error;
        while (!g_stop && !phone.listen(port, &error)) {
            if (error != last_error)
                std::fprintf(stderr, "gpsd: phone port %u: %s (retrying every 5 s)\n", port, error.c_str());
            last_error = error;
            sleep_ns(kRetryIntervalNs);
        }
        if (!g_stop) std::fprintf(stderr, "gpsd: phone listening on port %u\n", port);
        while (!g_stop) phone.poll(1000);
    }
    std::fprintf(stderr, "gpsd: done\n");
    return 0;
}
