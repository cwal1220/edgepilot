#pragma once

// 통합 게이트웨이(진단 요청 0x770, 응답 0x778)의 방향지시등 출력 제어를 ELM327(블루투스, OBD 포트)로 한다. Panda
// 버스에서는 게이트웨이가 진단 요청에 답하지 않는다(2026-12-02 실차). K7 YG HEV에서 확인한 절차: 확장 세션(10 03,
// 보안 접근 없음) → 켜기(2F BC 15|16 03) → TesterPresent(3E 00)로 유지 → 반환(2F BC 15|16 00) → 기본 세션(10 01).
// TesterPresent가 몇 초 끊기면 세션이 닫히며 등도 꺼진다. 요청 끝에 " 1"을 붙여 ELM327이 첫 응답에서 바로 돌아오게
// 한다(요청당 250 → 60 ms).

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// ELM327 명령 하나의 왕복: 명령(\r 없이)을 보내고 프롬프트(>) 앞까지 받은 글을 reply에 둔다. 시간 초과나 끊김이면 false.
using ElmExchange = std::function<bool(const std::string &command, std::string *reply)>;

enum class GatewayReply : uint8_t {
    Positive,  // 요청 서비스 + 0x40, 요청한 값 그대로
    Refused,   // 7F <서비스> <거절 코드>
    NoReply,   // NO DATA, 또는 처리 중(7F xx 78)이라 답이 늦다
    Garbled,   // 게이트웨이 응답도 NO DATA도 아니다(링크를 다시 맞춘다)
};

struct GatewayAnswer {
    GatewayReply kind = GatewayReply::Garbled;
    uint8_t nrc = 0;  // Refused의 거절 코드
};

// request("2F BC 15 03")에 대한 ELM327 응답 글(헤더를 켠 "778 04 6F BC 15 03" 꼴)을 읽는다.
GatewayAnswer read_gateway_reply(const std::string &request, const std::string &reply);

// 켜 달라는 쪽에 맞춰 게이트웨이 세션과 등을 바꾼다. step()을 자주(20 Hz) 부른다. 거절되면 1초 뒤 다시 청한다.
class GatewayLamp {
public:
    explicit GatewayLamp(ElmExchange exchange) : exchange_(std::move(exchange)) {}

    // ELM327을 게이트웨이용으로 맞춘다(ATZ, 에코·줄바꿈·공백, 헤더, CAN 11비트 500k, 0x770 요청·0x778 응답).
    // 새로 연 링크마다 부른다. 하나라도 답이 틀리면 false.
    bool setup();
    // wanted: -1 왼쪽, 1 오른쪽, 0 끄기. false면 ELM327이 답하지 않았거나 알 수 없는 글을 냈다: 링크를 닫고 다시
    // 열어 setup()부터 한다(이 객체는 등이 꺼진 것으로 돌아간다. 게이트웨이는 TesterPresent가 끊겨 스스로 끈다).
    bool step(int wanted, uint64_t now_ns);
    // 켠 등을 돌려주고 기본 세션으로 돌린다(끝낼 때).
    void release();
    // 링크를 잃었다: 등이 꺼지고 세션이 닫힌 것으로 돌아간다(게이트웨이는 TesterPresent가 끊겨 스스로 끈다).
    void reset();

    int lamp() const { return lamp_; }                    // 지금 켠 쪽(-1, 0, 1)
    uint8_t refused_nrc() const { return refused_nrc_; }  // 마지막 거절 코드(0이면 거절 없음 또는 지난 일)

private:
    // 요청 하나를 보내고 답을 읽는다. 링크가 이상하면 false(*answer는 Garbled).
    bool request(const std::string &request, GatewayAnswer *answer);
    bool fail();  // reset()하고 false

    ElmExchange exchange_;
    int lamp_ = 0;
    bool session_ = false;
    uint64_t last_request_ns_ = 0;  // 세션 유지(TesterPresent) 기준
    uint64_t retry_ns_ = 0;         // 거절 뒤 다시 청할 때
    uint8_t refused_nrc_ = 0;
};
