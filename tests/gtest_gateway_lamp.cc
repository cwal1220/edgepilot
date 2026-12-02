// 방향지시등을 통합 게이트웨이(0x770)에 ELM327로 켜는 부분(obd/gateway_lamp): ELM327 응답 읽기, ELM327 설정,
// 켜 달라는 쪽에 맞춘 요청 순서(세션, 켜기, 유지, 반환), 거절 뒤 1초 기다려 다시 청하기, 링크가 끊긴 경우.
#include "obd/gateway_lamp.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdio>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr uint64_t kSecond = 1'000'000'000ULL;

// 가짜 ELM327: 보낸 명령을 남기고, 정해 둔 답이 없으면 게이트웨이의 긍정 응답을 지어 낸다.
struct FakeElm {
    std::vector<std::string> sent;
    std::map<std::string, std::string> replies;
    bool alive = true;

    bool operator()(const std::string &command, std::string *reply) {
        sent.push_back(command);
        if (!alive) return false;
        const auto found = replies.find(command);
        if (found != replies.end()) {
            *reply = found->second;
            return true;
        }
        *reply = command.rfind("AT", 0) == 0 ? (command == "ATZ" ? "\rELM327 v1.5\r\r" : "OK\r\r") : positive(command);
        return true;
    }

    // "2F BC 15 03 1" → "778 04 6F BC 15 03"
    static std::string positive(const std::string &command) {
        std::istringstream in(command.substr(0, command.size() - 2));
        std::vector<int> bytes;
        std::string token;
        while (in >> token) bytes.push_back(std::stoi(token, nullptr, 16));
        char text[64];
        int length = std::snprintf(text, sizeof(text), "778 %02X %02X", static_cast<unsigned>(bytes.size()),
                                   static_cast<unsigned>(bytes[0] + 0x40));
        for (size_t i = 1; i < bytes.size(); ++i)
            length += std::snprintf(text + length, sizeof(text) - static_cast<size_t>(length), " %02X", bytes[i]);
        return std::string(text) + "\r\r";
    }

    std::vector<std::string> take() {
        std::vector<std::string> out;
        out.swap(sent);
        return out;
    }
};

GatewayLamp lamp_on(FakeElm *elm) {
    return GatewayLamp([elm](const std::string &command, std::string *reply) { return (*elm)(command, reply); });
}

TEST(GatewayLamp, ReadsGatewayReplies) {
    EXPECT_EQ(read_gateway_reply("10 03", "778 02 50 03\r\r").kind, GatewayReply::Positive);
    EXPECT_EQ(read_gateway_reply("2F BC 15 03", "778 04 6F BC 15 03\r\r").kind, GatewayReply::Positive);
    const GatewayAnswer refused = read_gateway_reply("2F BC 15 03", "778 03 7F 2F 22\r\r");
    EXPECT_EQ(refused.kind, GatewayReply::Refused);
    EXPECT_EQ(refused.nrc, 0x22);
    EXPECT_EQ(read_gateway_reply("2F BC 15 03", "778 03 7F 2F 78\r\r").kind, GatewayReply::NoReply) << "처리 중";
    EXPECT_EQ(read_gateway_reply("3E 00", "NO DATA\r\r").kind, GatewayReply::NoReply);
    EXPECT_EQ(read_gateway_reply("3E 00", "?\r\r").kind, GatewayReply::Garbled);
    EXPECT_EQ(read_gateway_reply("3E 00", "CAN ERROR\r\r").kind, GatewayReply::Garbled);
    // 다른 등, 다른 요청, 다른 주소의 답은 이 요청의 답이 아니다
    EXPECT_EQ(read_gateway_reply("2F BC 15 03", "778 04 6F BC 16 03\r\r").kind, GatewayReply::Garbled);
    EXPECT_EQ(read_gateway_reply("2F BC 15 03", "778 03 7F 10 22\r\r").kind, GatewayReply::Garbled);
    EXPECT_EQ(read_gateway_reply("10 03", "7E8 02 50 03\r\r").kind, GatewayReply::Garbled);
    // 앞에 다른 글이 있어도 게이트웨이 줄을 찾는다
    EXPECT_EQ(read_gateway_reply("10 03", "SEARCHING...\r778 02 50 03\r\r").kind, GatewayReply::Positive);
}

TEST(GatewayLamp, SetupChecksEveryElmAnswer) {
    FakeElm elm;
    GatewayLamp lamp = lamp_on(&elm);
    ASSERT_TRUE(lamp.setup());
    EXPECT_EQ(elm.take(),
              (std::vector<std::string>{"ATZ", "ATE0", "ATL0", "ATS1", "ATH1", "ATSP6", "ATSH770", "ATCRA778"}));
    elm.replies["ATSP6"] = "?\r\r";
    EXPECT_FALSE(lamp.setup());
    elm.replies.clear();
    elm.replies["ATZ"] = "\r\r";
    EXPECT_FALSE(lamp.setup()) << "ELM327이 아니다";
}

// 켜 달라면 세션을 열고 켠다. 켜 둔 동안 1.5초마다 세션을 유지하고, 끄라면 돌려주고 기본 세션으로 돌린다.
TEST(GatewayLamp, TurnsTheLampOnKeepsItAndReturnsIt) {
    FakeElm elm;
    GatewayLamp lamp = lamp_on(&elm);
    ASSERT_TRUE(lamp.step(-1, 10 * kSecond));
    EXPECT_EQ(elm.take(), (std::vector<std::string>{"10 03 1", "2F BC 15 03 1"}));
    EXPECT_EQ(lamp.lamp(), -1);
    ASSERT_TRUE(lamp.step(-1, 11 * kSecond));
    EXPECT_TRUE(elm.take().empty());
    ASSERT_TRUE(lamp.step(-1, 11 * kSecond + kSecond / 2));
    EXPECT_EQ(elm.take(), (std::vector<std::string>{"3E 00 1"}));
    ASSERT_TRUE(lamp.step(1, 12 * kSecond));
    EXPECT_EQ(elm.take(), (std::vector<std::string>{"2F BC 15 00 1", "2F BC 16 03 1"})) << "세션은 그대로 쓴다";
    EXPECT_EQ(lamp.lamp(), 1);
    ASSERT_TRUE(lamp.step(0, 13 * kSecond));
    EXPECT_EQ(elm.take(), (std::vector<std::string>{"2F BC 16 00 1", "10 01 1"}));
    EXPECT_EQ(lamp.lamp(), 0);
    ASSERT_TRUE(lamp.step(0, 14 * kSecond));
    EXPECT_TRUE(elm.take().empty());
}

// 거절되면(예: 주행 중이라 0x22) 등은 꺼진 채로 두고 1초 뒤 다시 청한다. 끄라면 거절을 잊는다.
TEST(GatewayLamp, RefusedLampIsAskedAgainAfterASecond) {
    FakeElm elm;
    GatewayLamp lamp = lamp_on(&elm);
    elm.replies["2F BC 15 03 1"] = "778 03 7F 2F 22\r\r";
    ASSERT_TRUE(lamp.step(-1, 10 * kSecond));
    EXPECT_EQ(lamp.lamp(), 0);
    EXPECT_EQ(lamp.refused_nrc(), 0x22);
    elm.take();
    ASSERT_TRUE(lamp.step(-1, 10 * kSecond + kSecond / 2));
    EXPECT_TRUE(elm.take().empty());
    elm.replies.clear();
    ASSERT_TRUE(lamp.step(-1, 11 * kSecond));
    EXPECT_EQ(elm.take(), (std::vector<std::string>{"2F BC 15 03 1"})) << "세션은 열려 있다";
    EXPECT_EQ(lamp.lamp(), -1);
    EXPECT_EQ(lamp.refused_nrc(), 0);

    FakeElm closed;
    GatewayLamp session = lamp_on(&closed);
    closed.replies["10 03 1"] = "778 03 7F 10 22\r\r";
    ASSERT_TRUE(session.step(1, 10 * kSecond));
    EXPECT_EQ(closed.take(), (std::vector<std::string>{"10 03 1"})) << "세션을 열지 못하면 켜지 않는다";
    EXPECT_EQ(session.refused_nrc(), 0x22);
    ASSERT_TRUE(session.step(0, 10 * kSecond));
    EXPECT_EQ(session.refused_nrc(), 0);
    EXPECT_TRUE(closed.take().empty()) << "열린 세션이 없다";
}

// 세션이 닫혀 있으면(TesterPresent를 놓쳤다) 등도 꺼진 것으로 보고 다시 연다.
TEST(GatewayLamp, ClosedSessionIsOpenedAgain) {
    FakeElm elm;
    GatewayLamp lamp = lamp_on(&elm);
    ASSERT_TRUE(lamp.step(-1, 10 * kSecond));
    elm.take();
    elm.replies["3E 00 1"] = "NO DATA\r\r";
    ASSERT_TRUE(lamp.step(-1, 12 * kSecond));
    EXPECT_EQ(lamp.lamp(), 0);
    elm.replies.clear();
    ASSERT_TRUE(lamp.step(-1, 12 * kSecond));
    EXPECT_EQ(elm.take(), (std::vector<std::string>{"3E 00 1", "10 03 1", "2F BC 15 03 1"}));
    EXPECT_EQ(lamp.lamp(), -1);
}

// ELM327이 답하지 않거나 알 수 없는 글을 내면 false: obdd가 링크를 다시 연다. 이 객체는 등이 꺼진 것으로 돌아간다.
TEST(GatewayLamp, LostLinkIsReported) {
    FakeElm elm;
    GatewayLamp lamp = lamp_on(&elm);
    ASSERT_TRUE(lamp.step(1, 10 * kSecond));
    elm.alive = false;
    EXPECT_FALSE(lamp.step(1, 12 * kSecond));
    EXPECT_EQ(lamp.lamp(), 0);
    elm.alive = true;
    elm.replies["10 03 1"] = "?\r\r";
    EXPECT_FALSE(lamp.step(1, 13 * kSecond));
}

TEST(GatewayLamp, ReleaseReturnsTheLampAndTheSession) {
    FakeElm elm;
    GatewayLamp lamp = lamp_on(&elm);
    ASSERT_TRUE(lamp.step(1, 10 * kSecond));
    elm.take();
    lamp.release();
    EXPECT_EQ(elm.take(), (std::vector<std::string>{"2F BC 16 00 1", "10 01 1"}));
    EXPECT_EQ(lamp.lamp(), 0);
}

}  // namespace
