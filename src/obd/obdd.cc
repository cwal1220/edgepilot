// obdd: OBD-II 포트의 ELM327(블루투스)을 맡아 차의 진단 서버를 쓰는 기능을 돌린다. ELM327은 한 번에 한 연결만
// 받으므로 OBD 기능은 모두 여기서 한다. ELM327 링크는 edgepilot-elm327.service가 /dev/rfcomm0으로 열어 두고, 여기서는
// 웹 기기 설정의 스위치(display.json obd_enabled)에 맞춰 그 서비스를 켜고 끈다: ELM327이 없는 동안 서비스가 15초마다
// 10초씩 찾느라 같은 칩을 쓰는 Wi-Fi가 75에서 10 Mbit/s로 떨어진다(2026-12-26).
// 지금 기능은 방향지시등 하나다: controlsd가 켜 달라는 쪽(ControlState hud_flags 18·19)을 통합 게이트웨이에
// 켠다(obd/gateway_lamp.h). 제어 상태가 낡거나 끝날 때는 등을 돌려주고, 링크가 끊기면 게이트웨이가 TesterPresent가
// 끊겨 스스로 끈다. 상태는 /dev/shm/edgepilot_obd.json에 낸다(웹 콘솔 차선 변경 카드가 읽는다. 끝나면 쓰지 않아
// 낡은 것으로 보인다).
#include "common/build_version.h"
#include "common/device_settings.h"
#include "common/ipc_channels.h"
#include "common/ipc_messages.h"
#include "common/utils_file.h"
#include "common/utils_process.h"
#include "common/utils_time.h"
#include "obd/gateway_lamp.h"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <thread>

namespace {

constexpr uint64_t kControlMaxAgeNs = 500'000'000ULL;  // 이보다 낡은 제어 상태면 등을 끈다
constexpr uint64_t kReopenNs = 2'000'000'000ULL;       // 링크를 다시 열어 보는 간격
constexpr uint64_t kReplyTimeoutNs = 1'000'000'000ULL;
constexpr uint64_t kResetTimeoutNs = 3'000'000'000ULL;  // ATZ는 1초 가까이 걸린다
constexpr uint64_t kStatusIntervalNs = 1'000'000'000ULL;
constexpr auto kLoopPeriod = std::chrono::milliseconds(50);
constexpr char kElm327Port[] = "/dev/rfcomm0";  // edgepilot-elm327.service가 붙여 둔다(HUD system_monitor.cc도 본다)
constexpr char kStatusPath[] = "/dev/shm/edgepilot_obd.json";  // 웹 콘솔 lane_change.py가 읽는다

volatile sig_atomic_t g_stop = 0;

// ELM327의 시리얼(RFCOMM tty). 명령 하나를 보내고 프롬프트(>)까지 읽는다.
class Elm327Port {
public:
    ~Elm327Port() { close(); }

    bool open(const std::string &path) {
        fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) return false;
        termios tio{};
        if (tcgetattr(fd_, &tio) != 0) {
            close();
            return false;
        }
        // 서비스(rfcomm -r)가 이미 raw로 열었다. 에코가 켜진 tty는 ELM327의 글을 되돌려 보내 명령으로 만든다.
        cfmakeraw(&tio);
        tcsetattr(fd_, TCSANOW, &tio);
        return true;
    }
    void close() {
        if (fd_ >= 0) ::close(fd_);
        fd_ = -1;
    }
    bool is_open() const { return fd_ >= 0; }
    // 링크가 끊겼다(동글 전원, 시동 꺼짐: rfcomm이 tty를 끊는다). 쉬는 동안에는 주고받지 않으므로 따로 본다.
    bool hung_up() const {
        pollfd state{fd_, 0, 0};
        return poll(&state, 1, 0) > 0 && (state.revents & (POLLERR | POLLHUP));
    }

    bool exchange(const std::string &command, std::string *reply) {
        tcflush(fd_, TCIFLUSH);  // 지난 명령의 늦은 글은 버린다
        const std::string line = command + "\r";
        if (::write(fd_, line.data(), line.size()) != static_cast<ssize_t>(line.size())) return false;
        reply->clear();
        const uint64_t deadline = monotonic_now_ns() + (command == "ATZ" ? kResetTimeoutNs : kReplyTimeoutNs);
        char buffer[128];
        while (monotonic_now_ns() < deadline) {
            pollfd ready{fd_, POLLIN, 0};
            const int count = poll(&ready, 1, 50);
            if (count < 0 || (ready.revents & (POLLERR | POLLHUP))) return false;
            if (count == 0) continue;
            const ssize_t got = ::read(fd_, buffer, sizeof(buffer));
            if (got <= 0) return false;
            reply->append(buffer, static_cast<size_t>(got));
            const size_t prompt = reply->find('>');
            if (prompt != std::string::npos) {
                reply->resize(prompt);
                return true;
            }
        }
        return false;
    }

private:
    int fd_ = -1;
};

// 블루투스 링크 서비스를 켜거나 끈다. 멈추라고 한 서비스는 다시 뜨지 않지만 부팅하면 뜨므로, obdd가 시작할 때마다
// 다시 맞춘다. 서비스를 설치하지 않은 보드(install_elm327.sh)에서는 systemctl이 오류 한 줄을 남기고 만다.
void set_link_service(bool on) {
    const std::string command =
        std::string("systemctl --no-block ") + (on ? "start" : "stop") + " edgepilot-elm327.service";
    const int result = std::system(command.c_str());
    std::fprintf(stderr, "obdd: OBD %s%s\n", on ? "on" : "off", result == 0 ? "" : " (systemctl failed)");
}

// link: off(웹 콘솔에서 끔), ready(맞춰 둠), absent(포트 없음: 시동 꺼짐·서비스 없음), no_answer(포트는 있는데 ELM327이
// 답하지 않음), lost(끊김). blinker는 방향지시등: wanted·lamp는 -1 왼쪽, 1 오른쪽, 0 없음, refused_*는 마지막 거절(코드, monotonic
// 시각).
std::string status_json(const char *link, int wanted, int lamp, int refused_nrc, uint64_t refused_ns, uint64_t now_ns) {
    char text[256];
    std::snprintf(text, sizeof(text),
                  "{\"stamp_ns\":%llu,\"link\":\"%s\",\"blinker\":{\"wanted\":%d,\"lamp\":%d,"
                  "\"refused_nrc\":%d,\"refused_ns\":%llu}}\n",
                  static_cast<unsigned long long>(now_ns), link, wanted, lamp, refused_nrc,
                  static_cast<unsigned long long>(refused_ns));
    return text;
}

int wanted_side(const ControlState &state, uint64_t now_ns) {
    if (state.timestamp_ns == 0 || state.timestamp_ns > now_ns || now_ns - state.timestamp_ns > kControlMaxAgeNs)
        return 0;
    return state.hud_flags & kHudFlagBlinkerRequestLeft ? -1 : state.hud_flags & kHudFlagBlinkerRequestRight ? 1 : 0;
}

}  // namespace

int main() {
    log_build_version("obdd");
    install_stop_signal_handlers(&g_stop);

    Subscription<ControlState> control;
    Elm327Port port;
    GatewayLamp lamp([&port](const std::string &command, std::string *reply) { return port.exchange(command, reply); });
    DeviceSettingsFile settings_file;
    DeviceSettings settings;
    std::optional<bool> enabled;  // 링크 서비스에 마지막으로 맞춘 스위치
    const char *link = "absent";
    int refused_nrc = 0, lamp_nrc = 0;
    uint64_t refused_ns = 0, next_open_ns = 0, status_ns = 0;
    std::string status;
    while (!g_stop) {
        const bool attached = control.attach(kControlStateTopic);
        if (attached) control.poll(0);
        // 시계는 받은 뒤에 읽는다: 먼저 읽으면 그 사이 controlsd가 낸 상태가 미래 시각이라 한 틱 버려진다
        // (overlayd와 같다)
        uint64_t now_ns = monotonic_now_ns();
        const int wanted = attached ? wanted_side(control.latest(), now_ns) : 0;
        settings_file.poll(now_ns, &settings);
        if (enabled != settings.obd_enabled) {
            enabled = settings.obd_enabled;
            if (port.is_open()) lamp.release();
            port.close();
            lamp.reset();
            set_link_service(*enabled);
            link = *enabled ? "absent" : "off";
        }
        if (*enabled && !port.is_open() && now_ns >= next_open_ns) {
            const bool opened = port.open(kElm327Port);
            if (opened && lamp.setup()) {
                link = "ready";
                std::fprintf(stderr, "obdd: ELM327 ready on %s\n", kElm327Port);
            } else {
                port.close();
                link = opened ? "no_answer" : "absent";
            }
            // 응답 없는 ELM327은 setup이 ATZ 대기(3초)로 막는다: 이 틱의 시각과 다음 시도를 그 뒤로 잡는다
            now_ns = monotonic_now_ns();
            next_open_ns = now_ns + kReopenNs;
        }
        if (port.is_open() && port.hung_up()) {
            port.close();
            lamp.reset();
            link = "lost";
            std::fprintf(stderr, "obdd: ELM327 link dropped\n");
        } else if (port.is_open() && !lamp.step(wanted, now_ns)) {
            port.close();
            link = "lost";
            next_open_ns = now_ns + kReopenNs;
            std::fprintf(stderr, "obdd: ELM327 stopped answering\n");
        }
        // 거절은 처음 받았을 때 남긴다(같은 거절로 1초마다 다시 청하는 동안은 그대로 둔다)
        if (lamp.refused_nrc() != 0 && lamp.refused_nrc() != lamp_nrc) {
            std::fprintf(stderr, "obdd: gateway refused the lamp (0x%02X)\n", lamp.refused_nrc());
            refused_nrc = lamp.refused_nrc();
            refused_ns = now_ns;
        }
        lamp_nrc = lamp.refused_nrc();
        const std::string next = status_json(link, wanted, lamp.lamp(), refused_nrc, refused_ns, 0);
        if (next != status || now_ns - status_ns >= kStatusIntervalNs) {
            // 게이트웨이와 주고받느라 틱이 늦어졌을 수 있어 쓰는 순간의 시각을 찍는다(웹 콘솔이 나이를 본다)
            const uint64_t written_ns = monotonic_now_ns();
            write_file_atomic(kStatusPath, status_json(link, wanted, lamp.lamp(), refused_nrc, refused_ns, written_ns));
            status = next;
            status_ns = written_ns;
        }
        std::this_thread::sleep_for(kLoopPeriod);
    }
    if (port.is_open()) lamp.release();
    return 0;
}
