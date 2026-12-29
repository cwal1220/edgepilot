// hud_policy: overlayd가 그리기 밖에서 정하는 것. 제어 이벤트 카운터 → 알림(첫 스냅샷은 기준값,
// 우선순위로 한 프레임에 하나, controlsd 재시작), 프레임마다 알림음 하나(해제 예고는 미루고 불가용 천이는
// 넘긴다, 결합 거부 토스트 3초), 깜빡이 단계, 터치로 여닫는 카드, 차선 위치 평활. 터치 몸짓(탭과 길게 누르기,
// touch_gesture.h)과 길게 눌러 녹화 켜고 끄기(recording_switch: recording.json의 enabled만 뒤집는다)도 본다.
#include "hud/hud_policy.h"
#include "hud/recording_switch.h"
#include "hud/touch_gesture.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <string>

namespace {

constexpr uint64_t kMs = 1'000'000ULL;

ControlState control_with_events(uint32_t engage, uint32_t disengage, uint32_t reject, uint32_t departure) {
    ControlState c;
    c.engage_event_id = engage;
    c.disengage_event_id = disengage;
    c.engage_reject_event_id = reject;
    c.departure_alert_event_id = departure;
    return c;
}

TEST(HudAlertEvents, FirstSnapshotIsABaseline) {
    HudAlertEvents events;
    const auto first = events.update(control_with_events(5, 3, 2, 1), DepartureAlertType::None);
    ASSERT_EQ(first.sound, HudSound::None) << "첫 스냅샷은 기준값만 잡는다";
    const auto same = events.update(control_with_events(5, 3, 2, 1), DepartureAlertType::None);
    ASSERT_EQ(same.sound, HudSound::None) << "그대로인 카운터는 이벤트가 아니다";
    const auto engaged = events.update(control_with_events(6, 3, 2, 1), DepartureAlertType::None);
    // 새 결합 id는 그 id로 결합 알림음을 낸다
    ASSERT_EQ(engaged.sound, HudSound::Engage);
    ASSERT_EQ(engaged.event_id, 6);
}

TEST(HudAlertEvents, OnlyTheFirstByPrioritySoundsInAFrame) {
    HudAlertEvents events;
    events.update(control_with_events(5, 3, 2, 1), DepartureAlertType::None);
    const ControlState burst = control_with_events(6, 4, 3, 2);
    const auto first = events.update(burst, DepartureAlertType::LeadDeparted);
    // 같은 프레임에서는 결합 거부가 가장 먼저다
    ASSERT_EQ(first.sound, HudSound::Unable);
    ASSERT_EQ(first.event_id, 3);
    ASSERT_EQ(events.update(burst, DepartureAlertType::LeadDeparted).sound, HudSound::None)
        << "나머지는 버린다: 다음 프레임에 내면 앞선 소리를 덮는다";
    // 그다음은 결합 > 해제 > 출발 순이다
    ASSERT_EQ(events.update(control_with_events(7, 5, 3, 3), DepartureAlertType::LeadDeparted).sound, HudSound::Engage);
    ASSERT_EQ(events.update(control_with_events(7, 6, 3, 4), DepartureAlertType::LeadDeparted).sound,
              HudSound::Disengage);
    const auto departed = events.update(control_with_events(7, 6, 3, 5), DepartureAlertType::LeadDeparted);
    ASSERT_EQ(departed.sound, HudSound::SignalChanged);
    ASSERT_EQ(departed.event_id, 5);
}

TEST(HudAlertEvents, DepartureWaitsForADisplayedType) {
    HudAlertEvents events;
    events.update(control_with_events(0, 0, 0, 0), DepartureAlertType::None);
    const ControlState departed = control_with_events(0, 0, 0, 7);
    ASSERT_EQ(events.update(departed, DepartureAlertType::None).sound, HudSound::None)
        << "표시할 알림 종류가 없으면 출발 id를 소비하지 않는다";
    const auto later = events.update(departed, DepartureAlertType::GreenLight);
    // 알림 종류가 표시되면 같은 id로 울린다
    ASSERT_EQ(later.sound, HudSound::SignalChanged);
    ASSERT_EQ(later.event_id, 7);
}

TEST(HudAlertEvents, ControlsdRestartRebaselines) {
    HudAlertEvents events;
    events.update(control_with_events(40, 39, 12, 9), DepartureAlertType::None);
    const auto restarted = events.update(control_with_events(1, 0, 0, 0), DepartureAlertType::None);
    ASSERT_EQ(restarted.sound, HudSound::None) << "카운터가 줄면 controlsd 재시작이다. 기준을 다시 잡고 울리지 않는다";
    const auto next = events.update(control_with_events(2, 0, 0, 0), DepartureAlertType::None);
    // 재시작 뒤 이벤트는 새 기준으로 잡는다
    ASSERT_EQ(next.sound, HudSound::Engage);
    ASSERT_EQ(next.event_id, 2);
}

// 신선한 제어·panda 스냅샷 한 쌍으로 정책을 돌리는 틀.
struct PolicyFrame {
    HudAlertPolicy policy;
    ControlState control = control_with_events(0, 0, 0, 0);
    PandaState panda;
    HudState hud;
    bool control_fresh = true;
    bool panda_fresh = true;

    PolicyFrame() {
        panda.timestamp_ns = 1;
        hud.panda_connected = hud.panda_healthy = true;
    }
    // 시각은 부팅 뒤 10초에서 잰다: overlayd의 시각(부팅 시계)은 시작할 때 이미 몇 초가 지나 있다
    HudSoundDecision step(uint64_t now_ns) {
        return policy.update(control, control_fresh, panda, panda_fresh, kBootNs + now_ns, &hud);
    }
    static constexpr uint64_t kBootNs = 10'000'000'000ULL;
};

TEST(HudAlertPolicy, RejectShowsItsReasonForThreeSeconds) {
    PolicyFrame f;
    ASSERT_EQ(f.step(0).sound, HudSound::None) << "첫 프레임은 기준값";
    f.control.engage_reject_event_id = 4;
    std::snprintf(f.control.engage_reject_block, sizeof(f.control.engage_reject_block), "door_open");
    const HudSoundDecision rejected = f.step(1000 * kMs);
    ASSERT_EQ(rejected.sound, HudSound::Unable);
    ASSERT_EQ(rejected.event_id, 4u);
    ASSERT_EQ(hud_sound_id(rejected.sound), AlertSoundId::Unable);
    ASSERT_STREQ(f.hud.engage_reject_label, "DOOR OPEN") << "토스트는 사유 라벨";
    f.step(3999 * kMs);
    ASSERT_STREQ(f.hud.engage_reject_label, "DOOR OPEN");
    f.step(4000 * kMs);
    ASSERT_STREQ(f.hud.engage_reject_label, "") << "3초 뒤 내린다";

    f.control.engage_reject_event_id = 5;
    f.step(5000 * kMs);
    ASSERT_STREQ(f.hud.engage_reject_label, "DOOR OPEN");
    f.hud.controller_engaged = true;
    f.step(5500 * kMs);
    ASSERT_STREQ(f.hud.engage_reject_label, "") << "그 안에 결합되면 바로 내린다";
}

TEST(HudAlertPolicy, TakeControlWaitsForAFrameWithoutAnEvent) {
    PolicyFrame f;
    f.step(0);
    f.control.disengage_event_id = 1;
    f.hud.soft_disabling = true;
    ASSERT_EQ(f.step(10 * kMs).sound, HudSound::Disengage) << "제어 이벤트가 먼저";
    const HudSoundDecision next = f.step(20 * kMs);
    ASSERT_EQ(next.sound, HudSound::TakeControl) << "해제 예고는 다음 프레임에 울려 그 소리를 대신한다";
    ASSERT_EQ(hud_sound_id(next.sound), AlertSoundId::Unable);
    ASSERT_EQ(f.step(30 * kMs).sound, HudSound::None) << "켜지는 순간 한 번";
    f.hud.soft_disabling = false;
    f.hud.steer_saturated = true;
    ASSERT_EQ(f.step(40 * kMs).sound, HudSound::TakeControl) << "조향 한계도 같은 소리";
}

// 조향 한계는 한 커브에 한 번: 포화가 잠깐씩 꺼졌다 켜져도 다시 울리지 않고, 마지막으로 켜져 있던 때부터 2초가
// 지나 다시 켜지면 새 커브로 울린다. 해제 예고는 따로 켜질 때마다 울린다.
TEST(HudAlertPolicy, SteerLimitSoundsOncePerCurve) {
    PolicyFrame f;
    f.step(0);
    f.hud.steer_saturated = true;
    ASSERT_EQ(f.step(10 * kMs).sound, HudSound::TakeControl) << "커브에서 한 번";
    ASSERT_EQ(f.step(20 * kMs).sound, HudSound::None) << "켜져 있는 동안은 조용하다";
    f.hud.steer_saturated = false;
    f.step(30 * kMs);
    f.hud.steer_saturated = true;
    ASSERT_EQ(f.step(300 * kMs).sound, HudSound::None) << "0.3초 꺼졌다 켜진 것은 같은 커브";
    f.hud.steer_saturated = false;
    f.step(310 * kMs);
    f.hud.steer_saturated = true;
    ASSERT_EQ(f.step(2299 * kMs).sound, HudSound::None) << "마지막으로 켜져 있던 때부터 2초가 안 됐다";
    f.hud.steer_saturated = false;
    f.step(2309 * kMs);
    f.hud.soft_disabling = true;
    ASSERT_EQ(f.step(2400 * kMs).sound, HudSound::TakeControl) << "해제 예고는 따로 울린다";
    f.hud.soft_disabling = false;
    f.step(2500 * kMs);
    f.hud.steer_saturated = true;
    ASSERT_EQ(f.step(4299 * kMs).sound, HudSound::TakeControl) << "2초 넘게 꺼졌다 켜지면 새 커브";

    PolicyFrame g;
    g.step(0);
    g.control.disengage_event_id = 1;
    g.hud.steer_saturated = true;
    ASSERT_EQ(g.step(10 * kMs).sound, HudSound::Disengage) << "제어 이벤트가 먼저";
    ASSERT_EQ(g.step(20 * kMs).sound, HudSound::TakeControl) << "아직 한계면 미룬 경고는 다음 프레임에 울린다";
    ASSERT_EQ(g.step(30 * kMs).sound, HudSound::None) << "한 번만";

    PolicyFrame h;
    h.step(0);
    h.control.disengage_event_id = 1;
    h.hud.steer_saturated = true;
    ASSERT_EQ(h.step(10 * kMs).sound, HudSound::Disengage);
    h.hud.steer_saturated = false;
    ASSERT_EQ(h.step(20 * kMs).sound, HudSound::None) << "해제로 한계가 풀렸으면 해제음 뒤에 덧붙이지 않는다";
    h.hud.steer_saturated = true;
    ASSERT_EQ(h.step(500 * kMs).sound, HudSound::TakeControl) << "그 커브에서 다시 걸리면 그때 한 번";
    ASSERT_EQ(h.step(510 * kMs).sound, HudSound::None);
}

TEST(HudAlertPolicy, UnavailableSoundsOnTheTransitionOnly) {
    PolicyFrame f;
    f.control_fresh = false;
    ASSERT_EQ(f.step(0).sound, HudSound::None) << "첫 프레임의 불가용은 기준값";
    f.control_fresh = true;
    ASSERT_EQ(f.step(10 * kMs).sound, HudSound::None);
    f.control.steering_fault = 1;
    ASSERT_EQ(f.step(20 * kMs).sound, HudSound::Unavailable);
    ASSERT_EQ(f.step(30 * kMs).sound, HudSound::None) << "불가용이 이어지면 다시 울리지 않는다";
    f.control.steering_fault = 0;
    ASSERT_EQ(f.step(40 * kMs).sound, HudSound::None) << "가용으로 돌아올 때는 조용하다";
    f.panda.faults = 2;
    ASSERT_EQ(f.step(50 * kMs).sound, HudSound::Unavailable) << "panda 결함도 불가용";
    f.panda.faults = 0;
    f.step(60 * kMs);
    f.hud.panda_connected = false;
    ASSERT_EQ(f.step(70 * kMs).sound, HudSound::Unavailable) << "panda 끊김도 불가용";

    PolicyFrame never;
    never.panda.timestamp_ns = 0;
    never.hud.panda_connected = false;
    never.step(0);
    ASSERT_EQ(never.step(10 * kMs).sound, HudSound::None) << "panda 스냅샷을 본 적 없으면 panda는 따지지 않는다";
}

TEST(HudAlertPolicy, UnavailableIsSkippedInAFrameThatAlreadySounded) {
    PolicyFrame f;
    f.step(0);
    f.control.disengage_event_id = 1;
    f.control.steering_fault = 1;
    ASSERT_EQ(f.step(10 * kMs).sound, HudSound::Disengage);
    ASSERT_EQ(f.step(20 * kMs).sound, HudSound::None)
        << "같은 프레임에 다른 알림이 울렸으면 불가용 천이는 미루지 않고 넘긴다";
}

// 차선 변경 시작음: 기다리는 동안은 조용하고, 넛지를 받아 변경이 시작된 순간 한 번 울린다.
TEST(HudAlertPolicy, LaneChangeSoundsOnceWhenTheChangeStarts) {
    PolicyFrame f;
    f.step(0);
    f.hud.lane_change = HudLaneChange::Pending;
    ASSERT_EQ(f.step(10 * kMs).sound, HudSound::None) << "깜빡이만 켠 기다림은 조용하다";
    f.hud.lane_change = HudLaneChange::Changing;
    const HudSoundDecision started = f.step(20 * kMs);
    ASSERT_EQ(started.sound, HudSound::LaneChange);
    ASSERT_EQ(hud_sound_id(started.sound), AlertSoundId::LaneChange);
    ASSERT_EQ(f.step(30 * kMs).sound, HudSound::None) << "변경 중에는 다시 울리지 않는다";
    f.hud.lane_change = HudLaneChange::None;
    ASSERT_EQ(f.step(40 * kMs).sound, HudSound::None) << "끝날 때는 조용하다";
    f.hud.lane_change = HudLaneChange::Changing;
    ASSERT_EQ(f.step(50 * kMs).sound, HudSound::LaneChange) << "다음 변경에 다시 울린다";
}

// 다른 알림이 같은 프레임이나 1초 안에 울렸으면 시작음은 내지 않는다: 대기 칸이 하나라 미뤄 내면 경고음을 덮는다.
TEST(HudAlertPolicy, LaneChangeSoundIsSkippedNearAnotherAlert) {
    PolicyFrame f;
    f.step(0);
    f.control.steering_fault = 1;
    f.hud.lane_change = HudLaneChange::Changing;
    ASSERT_EQ(f.step(10 * kMs).sound, HudSound::Unavailable) << "경고가 먼저";
    ASSERT_EQ(f.step(20 * kMs).sound, HudSound::None) << "같은 프레임에 시작한 변경은 소리 없이";
    f.control.steering_fault = 0;
    f.hud.lane_change = HudLaneChange::None;
    f.step(500 * kMs);
    f.hud.lane_change = HudLaneChange::Changing;
    ASSERT_EQ(f.step(900 * kMs).sound, HudSound::None) << "경고 0.89초 뒤에 시작한 변경도";
    f.hud.lane_change = HudLaneChange::None;
    f.step(1500 * kMs);
    f.hud.lane_change = HudLaneChange::Changing;
    ASSERT_EQ(f.step(1600 * kMs).sound, HudSound::LaneChange) << "1초가 지났으면 울린다";
}

TEST(HudSound, Sounds) {
    ASSERT_EQ(hud_sound_id(HudSound::Engage), AlertSoundId::Engage);
    ASSERT_EQ(hud_sound_id(HudSound::Unavailable), AlertSoundId::Unavailable);
    ASSERT_EQ(hud_sound_id(HudSound::None), AlertSoundId::Count);
}

TEST(TurnSignalClock, StepsFromTheBlinkerChange) {
    TurnSignalClock clock;
    HudState hud;
    clock.update(1000 * kMs, &hud);
    ASSERT_EQ(hud.turn_signal_step, 0);
    hud.left_blinker = true;
    clock.update(1000 * kMs, &hud);
    ASSERT_EQ(hud.turn_signal_step, 0) << "켠 순간은 단계 0";
    clock.update(1049 * kMs, &hud);
    ASSERT_EQ(hud.turn_signal_step, 0);
    clock.update(1050 * kMs, &hud);
    ASSERT_EQ(hud.turn_signal_step, 1) << "50 ms마다 한 단계";
    clock.update(1000 * kMs + 24 * 50 * kMs, &hud);
    ASSERT_EQ(hud.turn_signal_step, kTurnSignalSteps - 1);
    clock.update(1000 * kMs + 25 * 50 * kMs, &hud);
    ASSERT_EQ(hud.turn_signal_step, 0) << "kTurnSignalSteps마다 처음으로";

    hud.right_blinker = true;  // 비상등: 상태가 바뀌어 다시 센다
    clock.update(2000 * kMs, &hud);
    ASSERT_EQ(hud.turn_signal_step, 0);
    hud.left_blinker = hud.right_blinker = false;
    clock.update(2170 * kMs, &hud);
    ASSERT_EQ(hud.turn_signal_step, 0) << "깜빡이가 꺼져 있으면 단계 0";
}

TEST(HudTouch, CardsToggleAndTheNetworkCardTimesOut) {
    constexpr int kW = 640, kH = 480;
    HudTouch touch;
    HudState hud;
    ASSERT_STREQ(touch.tap(600, 20, kW, kH, 0, &hud), "network card") << "오른쪽 위 상태 알약";
    ASSERT_TRUE(hud.network_card);
    touch.expire(9999 * kMs, &hud);
    ASSERT_TRUE(hud.network_card);
    touch.expire(10000 * kMs, &hud);
    ASSERT_FALSE(hud.network_card) << "10초 뒤 저절로 닫힌다";

    ASSERT_STREQ(touch.tap(600, 20, kW, kH, 20000 * kMs, &hud), "network card");
    ASSERT_STREQ(touch.tap(600, 20, kW, kH, 21000 * kMs, &hud), "network card");
    ASSERT_FALSE(hud.network_card) << "다시 누르면 닫는다";
    touch.tap(600, 20, kW, kH, 22000 * kMs, &hud);
    ASSERT_STREQ(touch.tap(400, 300, kW, kH, 23000 * kMs, &hud), "close") << "그 밖을 누르면 닫는다";
    ASSERT_FALSE(hud.network_card);

    ASSERT_STREQ(touch.tap(100, 200, kW, kH, 24000 * kMs, &hud), "debug card") << "왼쪽 열";
    ASSERT_TRUE(hud.debug_card);
    touch.expire(60000 * kMs, &hud);
    ASSERT_TRUE(hud.debug_card) << "진단 카드는 시간으로 닫지 않는다";
    touch.tap(100, 200, kW, kH, 61000 * kMs, &hud);
    ASSERT_FALSE(hud.debug_card);
}

TEST(HudTouch, LongPressOnTheStatusPillTogglesRecording) {
    constexpr int kW = 640;
    HudTouch touch;
    ASSERT_TRUE(touch.long_press_toggles_recording(600, 20, kW)) << "오른쪽 위 상태 알약";
    ASSERT_FALSE(touch.long_press_toggles_recording(400, 300, kW)) << "그 밖은 아무것도 하지 않는다";
    ASSERT_FALSE(touch.long_press_toggles_recording(100, 200, kW)) << "왼쪽 열(진단 카드)도 길게는 아무것도 아니다";
}

constexpr uint64_t kUs = 1000ULL;  // 밀리초 → 마이크로초

TEST(TouchGesture, AShortStillPressIsATapOnRelease) {
    TouchGesture g;
    ASSERT_EQ(g.report(true, 600, 20, 0).kind, TouchGesture::Kind::None);
    ASSERT_EQ(g.report(true, 610, 25, 100 * kUs).kind, TouchGesture::Kind::None) << "40 px 안의 흔들림";
    ASSERT_EQ(g.poll(300 * kUs).kind, TouchGesture::Kind::None);
    const TouchGesture::Event tap = g.report(false, 612, 24, 300 * kUs);
    ASSERT_EQ(tap.kind, TouchGesture::Kind::Tap);
    ASSERT_EQ(tap.x, 600) << "누른 자리로 알린다";
    ASSERT_EQ(tap.y, 20);
    ASSERT_EQ(g.poll(5000 * kUs).kind, TouchGesture::Kind::None) << "뗀 뒤에는 길게 누르기가 없다";
}

TEST(TouchGesture, HoldingStillFiresOneLongPressBeforeReleaseAndNoTap) {
    TouchGesture g;
    g.report(true, 600, 20, 0);
    ASSERT_EQ(g.poll(999 * kUs).kind, TouchGesture::Kind::None);
    const TouchGesture::Event press = g.poll(1000 * kUs);
    ASSERT_EQ(press.kind, TouchGesture::Kind::LongPress) << "1초가 찬 첫 확인, 손을 떼기 전";
    ASSERT_EQ(press.x, 600);
    ASSERT_EQ(g.poll(1500 * kUs).kind, TouchGesture::Kind::None) << "한 누름에 한 번";
    g.report(true, 605, 22, 1800 * kUs);
    ASSERT_EQ(g.report(false, 605, 22, 2000 * kUs).kind, TouchGesture::Kind::None) << "떼어도 탭이 아니다";
    g.report(true, 600, 20, 3000 * kUs);
    ASSERT_EQ(g.poll(4000 * kUs).kind, TouchGesture::Kind::LongPress) << "다음 누름은 다시 센다";
}

TEST(TouchGesture, MovingOrReleasingBetweenTheLimitsIsNothing) {
    TouchGesture g;
    g.report(true, 600, 20, 0);
    g.report(true, 600, 70, 200 * kUs);  // 50 px 아래로 쓸었다
    g.report(true, 600, 20, 300 * kUs);  // 돌아와도
    ASSERT_EQ(g.poll(1500 * kUs).kind, TouchGesture::Kind::None) << "움직인 누름은 길게 누르기가 아니다";
    ASSERT_EQ(g.report(false, 600, 20, 1600 * kUs).kind, TouchGesture::Kind::None);

    g.report(true, 600, 20, 2000 * kUs);
    g.report(true, 600, 20, 2050 * kUs);  // 장치는 누르는 동안 보고를 계속 낸다
    ASSERT_EQ(g.poll(2700 * kUs).kind, TouchGesture::Kind::None);
    ASSERT_EQ(g.report(false, 600, 20, 2800 * kUs).kind, TouchGesture::Kind::None) << "0.6~1초에 뗀 누름";

    g.report(true, 600, 20, 4000 * kUs);
    g.drop();  // SYN_DROPPED
    ASSERT_EQ(g.poll(6000 * kUs).kind, TouchGesture::Kind::None) << "잃은 이벤트가 있으면 그 누름은 버린다";
    ASSERT_EQ(g.report(false, 600, 20, 6100 * kUs).kind, TouchGesture::Kind::None);
}
// 녹화 켜고 끄기: recording.json 글에서 enabled 값 글자만 뒤집는다(웹 콘솔이 쓴 모양을 그대로 둔다).
TEST(RecordingSwitch, FlipsOnlyEnabledAndKeepsTheConsoleLayout) {
    // 웹 콘솔이 쓰는 모양(json.dumps indent=2 + 줄바꿈)
    const std::string off = "{\n  \"enabled\": false,\n  \"bitrate_bps\": 8000000\n}\n";
    const std::string on = "{\n  \"enabled\": true,\n  \"bitrate_bps\": 8000000\n}\n";
    bool enabled = false;
    std::string next, error;
    ASSERT_TRUE(toggle_recording_text(off, &next, &enabled, &error)) << error;
    ASSERT_TRUE(enabled);
    ASSERT_EQ(next, on);
    std::string back;
    ASSERT_TRUE(toggle_recording_text(next, &back, &enabled, &error)) << error;
    ASSERT_FALSE(enabled);
    ASSERT_EQ(back, off) << "두 번 뒤집으면 처음 글 그대로";

    const std::string compact = "{\"bitrate_bps\": 4000000, \"enabled\" :true}";
    ASSERT_TRUE(toggle_recording_text(compact, &next, &enabled, &error)) << error;
    ASSERT_FALSE(enabled);
    ASSERT_EQ(next, "{\"bitrate_bps\": 4000000, \"enabled\" :false}") << "다른 키, 순서, 공백은 그대로";
}

TEST(RecordingSwitch, RefusesABadOrMissingFile) {
    bool enabled = true;
    std::string next = "untouched", error;
    for (const std::string &bad :
         {std::string(), std::string("{\"enabled\": 1, \"bitrate_bps\": 8000000}"),
          std::string("{\"bitrate_bps\": 8000000}"), std::string("[true]"), std::string("{\"enabled\": tru")}) {
        error.clear();
        ASSERT_FALSE(toggle_recording_text(bad, &next, &enabled, &error)) << bad;
        ASSERT_FALSE(error.empty()) << bad;
    }
    ASSERT_EQ(next, "untouched") << "실패하면 쓸 글을 만들지 않는다";
    ASSERT_TRUE(enabled) << "실패하면 enabled를 건드리지 않는다";
}

TEST(LaneCenterSmoothing, FollowsAtATenthPerFrameAndRestartsAfterALoss) {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    ASSERT_FLOAT_EQ(smooth_lane_center_offset(nan, 0.3f), 0.3f) << "처음은 그 값";
    ASSERT_FLOAT_EQ(smooth_lane_center_offset(0.3f, 0.5f), 0.32f);
    ASSERT_TRUE(std::isnan(smooth_lane_center_offset(0.3f, nan))) << "차선을 놓치면 비운다";
    float smoothed = 0.0f;
    for (int i = 0; i < 10; ++i) smoothed = smooth_lane_center_offset(smoothed, 1.0f);  // 0.5초
    ASSERT_NEAR(smoothed, 1.0f - std::pow(0.9f, 10.0f), 1e-5f);
}

}  // namespace
