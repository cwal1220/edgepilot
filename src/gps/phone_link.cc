#include "gps/phone_link.h"

#include "gps/phone_line.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>

namespace {

constexpr uint64_t kSilenceTimeoutNs = 15'000'000'000ULL;  // 앱의 heartbeat(5초) 세 번을 놓치면 끊긴 것으로 본다
constexpr uint64_t kStatsIntervalNs = 60'000'000'000ULL;
constexpr size_t kMaxLineBytes = 4096;

// 논블로킹과 exec 때 닫기를 켠다. 리눅스 전용 SOCK_NONBLOCK·accept4 대신 쓴다(호스트 테스트가 macOS에서도 돈다).
void set_nonblocking_cloexec(int fd) {
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    fcntl(fd, F_SETFD, FD_CLOEXEC);
}

}  // namespace

PhoneLink::~PhoneLink() {
    if (client_.fd >= 0) close_client("stopping", monotonic_now_ns());
    if (listener_ >= 0) close(listener_);
}

bool PhoneLink::listen(unsigned port, std::string *error) {
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        *error = std::string("socket: ") + std::strerror(errno);
        return false;
    }
    set_nonblocking_cloexec(fd);
    const int reuse = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (bind(fd, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) != 0 || ::listen(fd, 4) != 0) {
        *error = std::strerror(errno);
        close(fd);
        return false;
    }
    listener_ = fd;
    return true;
}

unsigned PhoneLink::port() const {
    sockaddr_in addr{};
    socklen_t length = sizeof(addr);
    getsockname(listener_, reinterpret_cast<sockaddr *>(&addr), &length);
    return ntohs(addr.sin_port);
}

void PhoneLink::poll(int timeout_ms) {
    pollfd fds[2] = {{listener_, POLLIN, 0}, {client_.fd, POLLIN, 0}};
    const int ready = ::poll(fds, client_.fd >= 0 ? 2 : 1, timeout_ms);
    const uint64_t now_ns = monotonic_now_ns();
    if (ready > 0 && (fds[0].revents & POLLIN)) {
        accept_client(now_ns);  // 연결을 바꿨으면 fds[1]은 옛 연결이다: 읽기는 다음 poll에서
    } else if (ready > 0 && (fds[1].revents & (POLLIN | POLLHUP | POLLERR))) {
        read_client(now_ns);
    }
    tick(now_ns);
}

void PhoneLink::tick(uint64_t now_ns) {
    if (client_.fd < 0) return;
    if (now_ns - client_.last_line_ns > kSilenceTimeoutNs) {
        close_client("nothing received for 15 s", now_ns);
    } else if (client_.window.close_if_due(now_ns)) {
        log_stats(client_.window.rate());
    }
}

void PhoneLink::accept_client(uint64_t now_ns) {
    sockaddr_in peer{};
    socklen_t length = sizeof(peer);
    const int fd = accept(listener_, reinterpret_cast<sockaddr *>(&peer), &length);
    if (fd < 0) return;  // 받기 전에 접속이 끊겼다
    set_nonblocking_cloexec(fd);
    if (client_.fd >= 0) close_client("replaced by a new connection", now_ns);
    char address[INET_ADDRSTRLEN] = {};
    inet_ntop(AF_INET, &peer.sin_addr, address, sizeof(address));
    client_.fd = fd;
    client_.peer = std::string(address) + ":" + std::to_string(ntohs(peer.sin_port));
    client_.last_line_ns = now_ns;
    client_.window = StatsWindow(now_ns, kStatsIntervalNs);
    std::fprintf(stderr, "gpsd: phone connected from %s\n", client_.peer.c_str());
}

void PhoneLink::read_client(uint64_t now_ns) {
    char chunk[2048];
    const ssize_t received = recv(client_.fd, chunk, sizeof(chunk), 0);
    if (received <= 0) {
        if (received == 0) {
            close_client("closed by the phone", now_ns);
        } else if (errno != EAGAIN && errno != EINTR) {
            close_client(std::strerror(errno), now_ns);
        }
        return;
    }
    client_.buffer.append(chunk, static_cast<size_t>(received));
    size_t start = 0;
    for (size_t end = client_.buffer.find('\n'); end != std::string::npos; end = client_.buffer.find('\n', start)) {
        handle_line(client_.buffer.substr(start, end - start), now_ns);
        client_.last_line_ns = now_ns;
        start = end + 1;
    }
    client_.buffer.erase(0, start);
    if (client_.buffer.size() > kMaxLineBytes) close_client("line longer than 4 KiB", now_ns);
}

void PhoneLink::handle_line(const std::string &line, uint64_t received_ns) {
    GpsLocation fix;
    std::string error;
    switch (parse_phone_line(line, received_ns, &fix, &error)) {
        case PhoneLine::Fix:
            if (client_.last.sequence != 0 && fix.sequence > client_.last.sequence + 1)
                client_.missed += fix.sequence - client_.last.sequence - 1;
            client_.last = fix;
            ++client_.fixes;
            client_.window.count();
            on_fix_(fix);
            break;
        case PhoneLine::Heartbeat:
            ++client_.heartbeats;
            break;
        case PhoneLine::Invalid:
            // 앱과 형식이 어긋났으면 줄마다 같은 오류가 나므로 연결마다 처음 것만 알린다
            if (client_.invalid++ == 0) std::fprintf(stderr, "gpsd: phone line ignored: %s\n", error.c_str());
            break;
    }
}

void PhoneLink::close_client(const char *reason, uint64_t now_ns) {
    log_stats(client_.window.total_rate(client_.fixes, now_ns));
    std::fprintf(stderr, "gpsd: phone %s disconnected: %s\n", client_.peer.c_str(), reason);
    close(client_.fd);
    client_ = Client{};
}

void PhoneLink::log_stats(double rate_hz) const {
    const GpsLocation &last = client_.last;
    std::fprintf(stderr,
                 "gpsd: phone fixes=%llu (%.2f Hz) heartbeats=%llu missed=%llu invalid=%llu last hacc=%.1f m "
                 "speed=%.1f m/s%s\n",
                 static_cast<unsigned long long>(client_.fixes), rate_hz,
                 static_cast<unsigned long long>(client_.heartbeats), static_cast<unsigned long long>(client_.missed),
                 static_cast<unsigned long long>(client_.invalid), last.horizontal_accuracy_m,
                 (last.flags & kGpsSpeedValid) ? last.speed_mps : -1.0f,
                 (last.flags & kGpsSimulated) ? " simulated" : "");
}
