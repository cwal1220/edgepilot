#pragma once

// 아이폰 앱(edgepilot-gps-ios 저장소)이 접속하는 TCP 서버로, gpsd의 폰 소스다. 앱은 사용자가 고른 보드 주소로 접속해
// 측정마다 한 줄 JSON(phone_line.h)을 보낸다. 연결은 하나만 받는다: 폰이 다시 접속하면(망이 바뀌어 옛 연결이 반쯤
// 열린 채 남았을 때 등) 새 연결로 바꾼다. 앱은 측정이 없어도 5초마다 heartbeat를 보내므로 15초 동안 아무 줄도 없으면
// 그 연결을 닫는다. 받은 측정은 on_fix로 넘기고, 집계(측정 수와 비율, heartbeat, 건너뛴 측정 번호, 못 쓴 줄)는
// 60초마다와 연결이 끝날 때 로그에 남긴다.

#include "common/ipc_messages.h"
#include "common/utils_time.h"

#include <cstdint>
#include <functional>
#include <string>
#include <utility>

constexpr unsigned kPhoneLinkDefaultPort = 8766;

class PhoneLink {
public:
    using FixHandler = std::function<void(const GpsLocation &)>;

    explicit PhoneLink(FixHandler on_fix) : on_fix_(std::move(on_fix)) {}
    ~PhoneLink();  // 연결이 있으면 집계를 남기고 닫는다
    PhoneLink(const PhoneLink &) = delete;
    PhoneLink &operator=(const PhoneLink &) = delete;

    // 모든 주소의 port에서 듣는다(0이면 빈 포트를 고른다: port()). 실패하면 false와 error.
    bool listen(unsigned port, std::string *error);
    unsigned port() const;
    // 접속과 받은 줄을 timeout_ms까지 기다려 처리한 뒤 tick을 부른다.
    void poll(int timeout_ms);
    // 무응답 연결을 닫고, 집계 창이 끝났으면 로그에 남긴다. poll이 부르고, 테스트는 시각을 앞당겨 부른다.
    void tick(uint64_t now_ns);
    bool connected() const { return client_.fd >= 0; }

private:
    struct Client {
        int fd = -1;
        std::string peer;
        std::string buffer;  // 줄바꿈이 아직 오지 않은 조각
        uint64_t last_line_ns = 0;
        uint64_t fixes = 0;
        uint64_t heartbeats = 0;
        uint64_t invalid = 0;
        uint64_t missed = 0;  // 앱의 측정 번호가 건너뛴 수
        GpsLocation last{};   // 마지막 측정(sequence가 0이면 아직 없다: 앱은 1부터 센다)
        StatsWindow window{0};
    };

    void accept_client(uint64_t now_ns);
    void read_client(uint64_t now_ns);
    void handle_line(const std::string &line, uint64_t received_ns);
    void close_client(const char *reason, uint64_t now_ns);
    void log_stats(double rate_hz) const;

    FixHandler on_fix_;
    int listener_ = -1;
    Client client_;
};
