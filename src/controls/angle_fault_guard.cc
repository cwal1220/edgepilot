#include "controls/angle_fault_guard.h"

#include <algorithm>
#include <cmath>

#include "car/hyundai_can.h"

namespace {

// 운전자가 넘겨받은 큰 회전에서 조향을 다시 켜는 각도(carrotpilot lat_suspend_control의 resume_angle)
constexpr float kDriverReleaseAngleDeg = 15.0f;
// 운전자가 넘겨받은 정지라도 핸들이 kHeldTurnResumeMaxAngleDeg 아래이고 계획 곡률이 지금 핸들 곡률의 ±25% 안(같은 쪽,
// LateralController::plan_vs_wheel)인 채로 1초 가면 85도 위에서도 다시 조향한다. 램프처럼 운전자가 85도를 넘긴 뒤
// 커브를 붙잡고 있는 경우다. 교차로를 빠져나오며 펴는 핸들은 계획(직진)과 어긋나 그대로 쉰다. 0.3초로는 펴다가 잠깐
// 멈춘 핸들에서도 켜졌다. 120도 위(교차로·유턴)에서는 계획이 회전을 따라와 맞아도, 다시 켰다면 운전자가 핸들을 펴며
// 계획과 반대로 민 경우가 120~180도 46번 중 18번·180도 위 105번 중 34번으로, 120도 아래(57번 중 11번)보다 많았다
// (2026-10-07~11-29 기록 331번, docs/lateral-control.md의 Large steering angles).
constexpr int kHeldTurnResumeFrames = 100;
constexpr float kHeldTurnResumeMaxAngleDeg = 120.0f;
// 요청을 끈 프레임 수의 상한(넘치지 않게만 둔다)
constexpr int kRequestOffFramesMax = 1 << 20;

}  // namespace

// avoid_lkas_fault를 끈 경우: 상류 hyundai carcontroller의 common_fault_avoidance(MAX_ANGLE, MAX_ANGLE_FRAMES,
// MAX_ANGLE_CONSECUTIVE_FRAMES). 요청을 낸 채 85도 위에 머문 프레임을 세어 89를 넘으면 2프레임 요청을 끄고
// (ToiFlt를 켜고 토크는 그대로) 다시 센다. K7은 ToiFlt를 켜고 끊은 요청을 다시 켜면 약 100 ms 뒤 고장을 내므로
// 기본값은 켠 쪽(update_hold)이다.
bool AngleFaultGuard::update_cut(const SteeringParams &params, bool steer_request, float steering_angle_deg) {
    if (params.avoid_lkas_fault_enabled) {
        angle_limit_counter_ = 0;
        return false;
    }
    const bool fault_condition = std::fabs(steering_angle_deg) >= params.avoid_lkas_fault_max_angle_deg;
    angle_limit_counter_ = steer_request && fault_condition ? angle_limit_counter_ + 1 : 0;
    const bool cut = angle_limit_counter_ > params.avoid_lkas_fault_max_frames;
    if (angle_limit_counter_ >= params.avoid_lkas_fault_max_frames + params.avoid_lkas_fault_cut_frames)
        angle_limit_counter_ = 0;
    return cut;
}

// 큰 조향각 고장 회피. K7 MDPS는 steer 요청이 켜진 채 |조향각|이 85도 위에 0.98~1.12초 머물면 토크와 무관하게
// ToiFlt+FailStat을 낸다. 요청을 내는 동안(active, 또는 정차 같은 가용성 대기) 85도 위 체류를 세어
// avoid_lkas_fault_max_frames에 닿으면 요청을 ToiFlt 없이 avoid_lkas_fault_off_frames 동안 끄고, 85도 위에서도 다시
// 켜 처음부터 센다. 그 프레임까지 토크는 torque_cap으로 0까지 내려 두어 끄고 켤 때 어시스트가 튀지 않는다. MDPS의
// 타이머는 요청을 끈 동안 켠 동안의 약 9배 빠르기로 줄어, 0.89초 켠 뒤 100 ms 끄면 처음으로 돌아갔다(2026-12-05 정차
// 실측). 끊는 동안 ToiFlt를 켜거나(상류 컷) 50~70 ms만 끄면 다시 켠 뒤 0.1~0.75초에 고장이 났다. 85도 위에서 요청을
// 새로 켤 때(결합, 고장·차단 뒤)도 그만큼 꺼져 있었어야 켠다.
// 다만 그 체류 중 운전자가 계획과 다르게 핸들을 돌렸으면(넘겨받은 회전) 끈 요청을 다시 켜지 않고, 핸들이
// kDriverReleaseAngleDeg(15도) 아래로 오고 손을 떼거나(carrotpilot lat_suspend_control과 같은 해제 조건), 120도 아래에서
// 계획이 지금 핸들과 같은 커브를 1초 가리킬 때까지(85도 위에서도) 끈 채로 둔다. 회전을 빠져나오며 핸들을 펴는 운전자를 시스템이
// 미리 밀지 않고, 85도를 넘긴 뒤 커브를 붙잡은 운전자에게는 커브가 끝날 때까지 손을 놓게 하지 않는다. 계획이 원하는
// 쪽으로 더 감아 거드는 운전자(driver_helps_plan)는 넘겨받은 것으로 보지 않고 조향을 이어간다. 측정과 사례는
// params/README.md(Steering angle and LKAS fault protection)와 docs/lateral-control.md(Large steering angles)에 있다.
bool AngleFaultGuard::update_hold(const SteeringParams &params, bool steer_requested, float steering_angle_deg,
                                  bool steering_pressed, bool driver_helps_plan, bool plan_matches_wheel,
                                  bool steer_req_sent) {
    request_off_frames_ = steer_req_sent ? 0 : std::min(request_off_frames_ + 1, kRequestOffFramesMax);
    const float angle = std::fabs(steering_angle_deg);
    const bool above = params.avoid_lkas_fault_enabled && angle >= params.avoid_lkas_fault_max_angle_deg;
    if (above && steer_requested && steering_pressed && !driver_helps_plan) driver_took_wheel_ = true;
    // 넘겨받은 정지: 120도 아래에서 계획이 핸들과 같은 커브를 1초 가리키면 풀린다(85도 위면 아래 규칙대로 다시 켠다)
    if (large_angle_hold_ && driver_took_wheel_) {
        held_turn_frames_ = plan_matches_wheel && angle < kHeldTurnResumeMaxAngleDeg ? held_turn_frames_ + 1 : 0;
        if (held_turn_frames_ >= kHeldTurnResumeFrames) driver_took_wheel_ = false;
    }
    if (!large_angle_hold_ || !driver_took_wheel_) held_turn_frames_ = 0;
    if (!above) {
        fault_angle_frames_ = 0;
        const bool centered = angle < kDriverReleaseAngleDeg && !steering_pressed;
        if (large_angle_hold_ && driver_took_wheel_ && !centered) return true;
        large_angle_hold_ = false;
        driver_took_wheel_ = false;
        held_turn_frames_ = 0;
        return false;
    }
    if (!steer_requested) {
        fault_angle_frames_ = 0;
        return large_angle_hold_;
    }
    // MDPS 타이머가 비었다(요청을 그만큼 꺼 두었다)
    const bool rested = request_off_frames_ >= params.avoid_lkas_fault_off_frames;
    if (large_angle_hold_) {
        if (!rested || driver_took_wheel_) return true;
        large_angle_hold_ = false;
        fault_angle_frames_ = 0;
    } else if (!steer_req_sent && !rested) {
        large_angle_hold_ = true;
        return true;
    }
    if (++fault_angle_frames_ >= params.avoid_lkas_fault_max_frames) large_angle_hold_ = true;
    return large_angle_hold_;
}

int AngleFaultGuard::torque_cap(const SteeringParams &params) const {
    if (large_angle_hold_) return 0;
    if (fault_angle_frames_ <= 0) return kHyundaiSteerMax;
    return std::min(kHyundaiSteerMax,
                    kHyundaiSteerDeltaDown * std::max(0, params.avoid_lkas_fault_max_frames - fault_angle_frames_));
}
