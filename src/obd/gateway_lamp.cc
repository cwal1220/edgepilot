#include "obd/gateway_lamp.h"

#include <array>
#include <cstdlib>
#include <sstream>

namespace {

constexpr uint64_t kTesterPresentNs = 1'500'000'000ULL;  // 세션은 몇 초(S3) 안에 요청이 없으면 닫힌다
constexpr uint64_t kRetryNs = 1'000'000'000ULL;
constexpr uint8_t kNegativeResponse = 0x7F;
constexpr uint8_t kResponsePending = 0x78;
// 세션 밖이라 받지 않는 서비스: 세션이 닫혔다(TesterPresent를 놓쳤다)
constexpr uint8_t kServiceNotInSession = 0x7F;

std::string lamp_did(int side) { return side < 0 ? "15" : "16"; }
std::string lamp_on(int side) { return "2F BC " + lamp_did(side) + " 03"; }
std::string lamp_return(int side) { return "2F BC " + lamp_did(side) + " 00"; }

std::vector<int> hex_bytes(const std::string &text) {
    std::vector<int> bytes;
    std::istringstream in(text);
    std::string token;
    while (in >> token) {
        char *end = nullptr;
        const long value = std::strtol(token.c_str(), &end, 16);
        if (*end != '\0' || token.size() > 3) return {};
        bytes.push_back(static_cast<int>(value));
    }
    return bytes;
}

}  // namespace

GatewayAnswer read_gateway_reply(const std::string &request, const std::string &reply) {
    const std::vector<int> sent = hex_bytes(request);
    GatewayAnswer answer;
    if (sent.empty()) return answer;
    std::istringstream lines(reply);
    std::string line;
    bool no_data = false;
    while (std::getline(lines, line, '\r')) {
        if (line.find("NO DATA") != std::string::npos) no_data = true;
        // "778 <길이> <서비스+40> ..." 단일 프레임만 본다
        const std::vector<int> bytes = hex_bytes(line);
        if (bytes.size() < 3 || bytes[0] != 0x778 || bytes[1] + 2 > static_cast<int>(bytes.size())) continue;
        if (bytes[2] == kNegativeResponse && bytes.size() >= 5 && bytes[3] == sent[0]) {
            if (bytes[4] == kResponsePending) return {GatewayReply::NoReply, 0};
            return {GatewayReply::Refused, static_cast<uint8_t>(bytes[4])};
        }
        if (bytes[2] != sent[0] + 0x40 || bytes[1] != static_cast<int>(sent.size())) continue;
        bool same = true;
        for (size_t i = 1; i < sent.size(); ++i) same = same && bytes[2 + i] == sent[i];
        if (same) return {GatewayReply::Positive, 0};
    }
    if (no_data) answer.kind = GatewayReply::NoReply;
    return answer;
}

bool GatewayLamp::setup() {
    reset();
    static const std::array<const char *, 8> commands = {"ATZ",  "ATE0",  "ATL0",    "ATS1",
                                                         "ATH1", "ATSP6", "ATSH770", "ATCRA778"};
    for (const char *command : commands) {
        std::string reply;
        if (!exchange_(command, &reply)) return false;
        const char *expected = command == commands[0] ? "ELM327" : "OK";
        if (reply.find(expected) == std::string::npos) return false;
    }
    return true;
}

bool GatewayLamp::request(const std::string &request, GatewayAnswer *answer) {
    std::string reply;
    *answer = GatewayAnswer{};
    if (!exchange_(request + " 1", &reply)) return false;
    *answer = read_gateway_reply(request, reply);
    return answer->kind != GatewayReply::Garbled;
}

bool GatewayLamp::step(int wanted, uint64_t now_ns) {
    GatewayAnswer answer;
    // 끄거나 반대쪽으로 바꿀 때는 켠 등부터 돌려준다
    if (lamp_ != 0 && wanted != lamp_) {
        if (!request(lamp_return(lamp_), &answer)) return fail();
        lamp_ = 0;
        last_request_ns_ = now_ns;
    }
    if (wanted == 0) {
        if (session_ && !request("10 01", &answer)) return fail();
        session_ = false;
        refused_nrc_ = 0;
        retry_ns_ = 0;
        return true;
    }
    if (lamp_ == wanted) {
        if (now_ns - last_request_ns_ < kTesterPresentNs) return true;
        if (!request("3E 00", &answer)) return fail();
        last_request_ns_ = now_ns;
        // 세션이 닫혔으면 등도 꺼졌다: 다음 step에서 다시 켠다
        if (answer.kind != GatewayReply::Positive) {
            session_ = false;
            lamp_ = 0;
        }
        return true;
    }
    if (now_ns < retry_ns_) return true;
    if (!session_) {
        if (!request("10 03", &answer)) return fail();
        if (answer.kind != GatewayReply::Positive) {
            refused_nrc_ = answer.nrc;
            retry_ns_ = now_ns + kRetryNs;
            return true;
        }
        session_ = true;
    }
    if (!request(lamp_on(wanted), &answer)) return fail();
    last_request_ns_ = now_ns;
    if (answer.kind == GatewayReply::Positive) {
        lamp_ = wanted;
        refused_nrc_ = 0;
    } else {
        refused_nrc_ = answer.nrc;
        retry_ns_ = now_ns + kRetryNs;
        if (answer.nrc == kServiceNotInSession) session_ = false;
    }
    return true;
}

void GatewayLamp::release() {
    GatewayAnswer answer;
    if (lamp_ != 0) request(lamp_return(lamp_), &answer);
    if (session_) request("10 01", &answer);
    reset();
}

void GatewayLamp::reset() {
    lamp_ = 0;
    session_ = false;
    retry_ns_ = 0;
}

bool GatewayLamp::fail() {
    reset();
    return false;
}
