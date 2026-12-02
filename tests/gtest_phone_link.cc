// 아이폰 앱이 접속하는 TCP 서버(phone_link.h): 나뉘어 온 줄 잇기, 못 쓴 줄 넘기기, 새 연결로 바꾸기, 무응답과 긴
// 줄에 끊기. 앱 대신 루프백 소켓으로 접속한다.

#include "gps/phone_link.h"

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <string>
#include <vector>

namespace {

const std::string kFixLine = R"({"v":1,"seq":1,"t":1764633600000,"lat":37.5,"lon":127.0,"hacc":5})";

// 루프백으로 서버에 접속한 앱 쪽 소켓
class FakePhone {
public:
    explicit FakePhone(unsigned port) : fd_(socket(AF_INET, SOCK_STREAM, 0)) {
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(port));
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        connected_ = connect(fd_, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) == 0;
    }
    ~FakePhone() { close(fd_); }
    FakePhone(const FakePhone &) = delete;
    FakePhone &operator=(const FakePhone &) = delete;

    bool connected() const { return connected_; }
    void send_text(const std::string &text) const { send(fd_, text.data(), text.size(), 0); }
    // 서버가 연결을 닫았다(1초 안에 끝 또는 reset)
    bool closed_by_server() const {
        pollfd readable{fd_, POLLIN, 0};
        char byte = 0;
        return poll(&readable, 1, 1000) > 0 && recv(fd_, &byte, 1, 0) <= 0;
    }

private:
    int fd_;
    bool connected_ = false;
};

class PhoneLinkTest : public ::testing::Test {
protected:
    void SetUp() override {
        std::string error;
        ASSERT_TRUE(link.listen(0, &error)) << error;
    }
    // done()이 참이 될 때까지 최대 2초 서버를 돌린다
    template <typename Done>
    bool pump(Done done) {
        for (int i = 0; i < 100 && !done(); ++i) link.poll(20);
        return done();
    }
    bool pump_until_connected() {
        return pump([&] { return link.connected(); });
    }

    std::vector<GpsLocation> fixes;
    PhoneLink link{[this](const GpsLocation &fix) { fixes.push_back(fix); }};
};

}  // namespace

TEST_F(PhoneLinkTest, JoinsALineSplitAcrossReads) {
    FakePhone phone(link.port());
    ASSERT_TRUE(phone.connected());
    ASSERT_TRUE(pump_until_connected());
    phone.send_text(kFixLine.substr(0, 20));
    link.poll(50);
    EXPECT_TRUE(fixes.empty()) << "줄바꿈이 오기 전에는 풀지 않는다";
    phone.send_text(kFixLine.substr(20) + "\n" + R"({"v":1,"hb":1764633600500})" + "\n");
    ASSERT_TRUE(pump([&] { return !fixes.empty(); }));
    EXPECT_EQ(fixes.size(), 1u) << "heartbeat는 측정이 아니다";
    EXPECT_DOUBLE_EQ(fixes[0].latitude_deg, 37.5);
    EXPECT_EQ(fixes[0].source, kGpsSourcePhone);
    EXPECT_GT(fixes[0].timestamp_ns, 0u) << "보드가 받은 시각";
}

TEST_F(PhoneLinkTest, BadLineKeepsTheConnection) {
    FakePhone phone(link.port());
    ASSERT_TRUE(pump_until_connected());
    phone.send_text("not json\n" + kFixLine + "\n");
    ASSERT_TRUE(pump([&] { return !fixes.empty(); }));
    EXPECT_TRUE(link.connected());
}

TEST_F(PhoneLinkTest, NewConnectionReplacesTheOld) {
    // 망이 바뀐 폰이 다시 접속하면 반쯤 열린 옛 연결을 기다리지 않는다
    FakePhone old_phone(link.port());
    ASSERT_TRUE(pump_until_connected());
    FakePhone new_phone(link.port());
    for (int i = 0; i < 10; ++i) link.poll(20);
    EXPECT_TRUE(old_phone.closed_by_server());
    new_phone.send_text(kFixLine + "\n");
    ASSERT_TRUE(pump([&] { return !fixes.empty(); }));
}

TEST_F(PhoneLinkTest, SilenceClosesTheConnection) {
    FakePhone phone(link.port());
    ASSERT_TRUE(pump_until_connected());
    link.tick(monotonic_now_ns() + 14'000'000'000ULL);
    EXPECT_TRUE(link.connected()) << "heartbeat(5초) 세 번까지는 기다린다";
    link.tick(monotonic_now_ns() + 16'000'000'000ULL);
    EXPECT_FALSE(link.connected());
    EXPECT_TRUE(phone.closed_by_server());
}

TEST_F(PhoneLinkTest, LineLongerThan4KiBClosesTheConnection) {
    FakePhone phone(link.port());
    ASSERT_TRUE(pump_until_connected());
    phone.send_text(std::string(5000, 'x'));
    ASSERT_TRUE(pump([&] { return !link.connected(); }));
    EXPECT_TRUE(fixes.empty());
}
