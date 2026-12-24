// UART의 GPS 모듈(ATGM336H, 115200 8N1)이 내는 NMEA를 1초 묶음마다 GpsLocation 하나로 모아(gps/nmea.h) 공유 메모리
// (/edgepilot_gps_location)에 발행하고, 위치를 잡은 묶음으로 시스템 시계와 RTC를 맞추고(gps_clock_step) 그 시각을
// systemd-timesyncd의 저장 시각으로 남긴다(save_clock). recordd가 녹화에 남기고 overlayd가 HUD에 보이며, 제어에는
// 쓰지 않는다. 이 토픽을 쓰는 프로세스는 gpsd 하나다(LatestChannel은 쓰는 쪽이 하나라고 본다). 첫 위치, 시계를 옮긴
// 일, 모듈이 조용해진 일을 그때 로그에 남기고, 집계(묶음, 위치를 잡은 묶음, 체크섬이 틀린 줄, 수평 오차)는 60초마다
// 남긴다.
//
// 모듈 출력(GGA·RMC·GST와 수신 진단용 GSA·GSV·안테나 TXT, 115200 bps, 1 Hz)은 모듈 플래시에 저장해 두었고 보드 → 모듈
// RX선은 끊었다. 그래서 tty를 읽기만 한다(설정을 바꾸려면 docs/gps.md). 진단용 문장은 NmeaAssembler가 넘긴다.
//
// 환경: EDGEPILOT_GPS_PORT(모듈이 붙은 tty, 기본 /dev/ttyS2: 앞 2×6 헤더의 UART2).

#include "common/build_version.h"
#include "common/ipc_channels.h"
#include "common/ipc_messages.h"
#include "common/utils_process.h"
#include "common/utils_time.h"
#include "gps/nmea.h"

#include <fcntl.h>
#include <linux/rtc.h>
#include <poll.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>

namespace {

volatile sig_atomic_t g_stop = 0;

// 줄이 이만큼 끊기면 묶음이 끝났다. 보드 UART는 묶음(위성 목록까지 약 690바이트, 115200 bps로 약 60 ms)을 줄이
// 조용해진 뒤 한 번에 넘기고 묶음은 1초마다 온다.
constexpr int kBurstGapMs = 20;
constexpr size_t kMaxLineBytes = 128;             // NMEA 문장은 82바이트까지다. 줄바꿈 없이 더 길면 잡음이라 버린다
constexpr uint64_t kSilentNs = 5'000'000'000ULL;  // 이만큼 아무 바이트도 없으면 모듈이 조용하다고 알린다
constexpr uint64_t kStatsNs = 60'000'000'000ULL;
constexpr uint64_t kSaveClockNs = 60'000'000'000ULL;  // 저장 시각을 남기는 간격(systemd 250+ SaveIntervalSec 기본값)
constexpr char kSavedClockPath[] = "/var/lib/systemd/timesync/clock";

// tty를 115200 8N1 원시 모드로, 읽기만 하게 연다. 위성 목록까지 1초 약 690바이트는 9600 bps(초당 960바이트)에
// 빠듯하다. poll로 기다리므로 read는 있는 만큼만 읽고 돌아온다(VMIN = VTIME = 0).
int open_uart(const std::string &path) {
    const int fd = open(path.c_str(), O_RDONLY | O_NOCTTY | O_CLOEXEC);
    if (fd < 0) return -1;
    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
        close(fd);
        return -1;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(CSTOPB | CRTSCTS);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        close(fd);
        return -1;
    }
    tcflush(fd, TCIFLUSH);
    return fd;
}

// 시스템 시계를 옮긴 뒤 RTC(pcf8563, 초 단위)도 맞춘다. 커널은 NTP가 맞춘 시계만 RTC에 옮기고(RTC_SYSTOHC), 보드의
// /opt/scripts/rtc-time-sync.sh는 망이 없을 때 RTC가 시스템 시계보다 5초 넘게 앞서면 시스템 시계를 RTC로 옮긴다.
void write_rtc(int64_t unix_ns) {
    const time_t seconds = static_cast<time_t>((unix_ns + 500'000'000) / 1'000'000'000);
    std::tm utc{};
    gmtime_r(&seconds, &utc);
    rtc_time rtc{};
    rtc.tm_sec = utc.tm_sec;
    rtc.tm_min = utc.tm_min;
    rtc.tm_hour = utc.tm_hour;
    rtc.tm_mday = utc.tm_mday;
    rtc.tm_mon = utc.tm_mon;
    rtc.tm_year = utc.tm_year;
    const int fd = open("/dev/rtc0", O_RDONLY | O_CLOEXEC);
    if (fd < 0 || ioctl(fd, RTC_SET_TIME, &rtc) != 0)
        std::fprintf(stderr, "gpsd: cannot set the RTC: %s\n", std::strerror(errno));
    if (fd >= 0) close(fd);
}

// 위치를 잡은 묶음으로 시스템 시계를 맞춘다(gps_clock_step). 시계가 GPS 시각과 맞으면(이미 맞았거나 맞췄으면) true.
bool sync_clock(const GpsLocation &fix) {
    if (!gps_time_valid(fix)) return false;
    const int64_t realtime_ns = realtime_now_ns();
    int64_t target_ns = 0;
    if (!gps_clock_step(fix, monotonic_now_ns(), realtime_ns, &target_ns)) return true;
    const timespec target{static_cast<time_t>(target_ns / 1'000'000'000), static_cast<long>(target_ns % 1'000'000'000)};
    if (clock_settime(CLOCK_REALTIME, &target) != 0) {
        std::fprintf(stderr, "gpsd: cannot set the system clock: %s\n", std::strerror(errno));
        return false;
    }
    std::fprintf(stderr, "gpsd: system clock set from GPS (was %+.3f s off)\n",
                 static_cast<double>(realtime_ns - target_ns) / 1e9);
    write_rtc(target_ns);
    return true;
}

// GPS로 맞춘 지금 시각을 systemd-timesyncd의 저장 시각(kSavedClockPath의 수정 시각)으로 남긴다. 보드 RTC는 전원이
// 끊기면 시간을 잃어 부팅하면 timesyncd가 시계를 이 시각으로 되돌리는데, 보드의 timesyncd(systemd 249)는 NTP로 맞출
// 때만 이 시각을 남긴다. 그래서 핫스팟 없이 GPS만 쓰면 매 부팅이 같은 옛 시각에서 시작했다(route 이름이 그 시각에
// 몰린다). 이제 다음 부팅은 전원이 끊기기 1분 안쪽의 시각에서 시작한다.
void save_clock() {
    if (utimensat(AT_FDCWD, kSavedClockPath, nullptr, 0) != 0)
        std::fprintf(stderr, "gpsd: cannot save the clock to %s: %s\n", kSavedClockPath, std::strerror(errno));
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
    const std::string port = env_string("EDGEPILOT_GPS_PORT", "/dev/ttyS2");
    const int fd = open_uart(port);
    if (fd < 0) {
        std::fprintf(stderr, "gpsd: cannot open %s: %s\n", port.c_str(), std::strerror(errno));
        return 1;
    }
    std::fprintf(stderr, "gpsd: reading NMEA from %s\n", port.c_str());

    const uint64_t start_ns = monotonic_now_ns();
    NmeaAssembler assembler;
    uint32_t sequence = 0;
    unsigned epochs = 0, fixes = 0;  // 집계 창 안
    uint64_t reported_bad_lines = 0;
    bool had_fix = false;
    uint64_t next_save_ns = 0;  // 다음에 save_clock할 묶음 시각
    GpsLocation last{};
    auto publish = [&](GpsLocation fix) {
        fix.sequence = ++sequence;
        pub.publish(&fix, sizeof(fix));
        ++epochs;
        last = fix;
        if ((fix.flags & kGpsNoFix) != 0) return;
        ++fixes;
        if (!had_fix)
            std::fprintf(stderr, "gpsd: first fix %.0f s after start\n",
                         static_cast<double>(fix.timestamp_ns - start_ns) / 1e9);
        had_fix = true;
        if (sync_clock(fix) && fix.timestamp_ns >= next_save_ns) {
            save_clock();
            next_save_ns = fix.timestamp_ns + kSaveClockNs;
        }
    };

    std::string line;
    uint64_t line_ns = 0;  // 지금 줄의 첫 바이트를 받은 시각
    uint64_t last_byte_ns = start_ns;
    bool silent = false;
    StatsWindow window(start_ns, kStatsNs);
    char buffer[256];
    while (!g_stop) {
        pollfd waiting{fd, POLLIN, 0};
        const int ready = poll(&waiting, 1, assembler.pending() ? kBurstGapMs : 1000);
        const uint64_t now = monotonic_now_ns();
        GpsLocation fix;
        if (ready > 0) {
            const ssize_t count = read(fd, buffer, sizeof(buffer));
            if (count <= 0) {
                // poll이 깨웠는데 읽을 바이트가 없으면 tty가 끊겼다(hangup). 이 fd로는 다시 못 읽고 poll이 곧바로 돌아와
                // 헛돈다(2026-12-10: 세션 리더로 돈 stty가 이 tty를 잡았다 놓자 CPU 76 %). 끝내면 매니저가 다시 띄워 연다.
                std::fprintf(stderr, "gpsd: %s hung up\n", port.c_str());
                break;
            }
            for (ssize_t i = 0; i < count; ++i) {
                if (line.empty()) line_ns = now;
                line.push_back(buffer[i]);
                if (buffer[i] == '\n') {
                    if (assembler.add(line, line_ns, &fix)) publish(fix);
                    line.clear();
                } else if (line.size() > kMaxLineBytes) {
                    line.clear();
                }
            }
            if (silent) std::fprintf(stderr, "gpsd: NMEA from %s again\n", port.c_str());
            silent = false;
            last_byte_ns = now;
        } else if (ready == 0 && assembler.flush(&fix)) {
            publish(fix);
        }
        if (!silent && now - last_byte_ns >= kSilentNs) {
            std::fprintf(stderr, "gpsd: no NMEA from %s for %.0f s\n", port.c_str(), kSilentNs / 1e9);
            silent = true;
        }
        if (window.close_if_due(now)) {
            char accuracy[16] = "--";
            if ((last.flags & kGpsNoFix) == 0 && last.horizontal_accuracy_m > 0.0f)
                std::snprintf(accuracy, sizeof(accuracy), "%.1f m", last.horizontal_accuracy_m);
            std::fprintf(stderr, "gpsd: epochs=%u fixes=%u bad_lines=%llu hacc=%s\n", epochs, fixes,
                         static_cast<unsigned long long>(assembler.bad_lines() - reported_bad_lines), accuracy);
            epochs = fixes = 0;
            reported_bad_lines = assembler.bad_lines();
        }
    }
    close(fd);
    std::fprintf(stderr, "gpsd: done\n");
    return g_stop ? 0 : 1;  // tty가 끊겨 끝났으면 1
}
