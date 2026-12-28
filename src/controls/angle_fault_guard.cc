#include "controls/angle_fault_guard.h"

#include <cmath>

namespace {

// 운전자가 넘겨받은 큰 회전에서 조향을 다시 켜는 각도(carrotpilot lat_suspend_control의 resume_angle)
constexpr float kDriverReleaseAngleDeg = 15.0f;
// 운전자가 넘겨받은 정지라도 핸들이 120도 아래이고 계획이 지금 핸들과 같은 커브(LateralController::plan_vs_wheel)를
// 1초 가리키면 85도 위에서도 다시 조향한다: 램프처럼 운전자가 커브를 붙잡고 있는 경우다. 더 짧으면 펴다가 잠깐 멈춘
// 핸들에서도 켜지고, 120도 위(교차로·유턴)에서는 핸들을 펴는 운전자와 싸운다(docs/lateral-control.md의 Large steering
// angles).
constexpr int kHeldTurnResumeFrames = 100;
constexpr float kHeldTurnResumeMaxAngleDeg = 120.0f;

}  // namespace

// avoid_lkas_fault를 끈 경우: 상류 hyundai carcontroller의 common_fault_avoidance. 요청을 낸 채 85도 위에 머문 프레임을
// 세어 89를 넘으면 2프레임 요청을 끄고(ToiFlt를 켜고 토크는 그대로) 다시 센다. K7은 그렇게 끊은 요청을 다시 켜면 약
// 100 ms 뒤 고장을 내므로 기본값은 켠 쪽(update_hold)이다.
bool AngleFaultGuard::update_cut(const SteeringParams &params, bool steer_request, float steering_angle_deg) {
    if (params.avoid_lkas_fault_enabled) {
        angle_limit_counter_ = 0;
        return false;
    }
    const bool fault_condition = std::fabs(steering_angle_deg) >= kFaultAngleDeg;
    angle_limit_counter_ = steer_request && fault_condition ? angle_limit_counter_ + 1 : 0;
    const bool cut = angle_limit_counter_ > kFaultAngleFrames;
    if (angle_limit_counter_ >= kFaultAngleFrames + kUpstreamCutFrames) angle_limit_counter_ = 0;
    return cut;
}

// 요청을 내는 동안(활성, 또는 정차 같은 가용성 대기) 85도 위 체류를 세어 kFaultAngleFrames에 닿으면 요청을 ToiFlt 없이
// kFaultRestFrames 동안 끄고, 85도 위에서도 다시 켜 처음부터 센다. 85도 위에서 요청을 새로 켤 때(결합, 고장·차단 뒤)도
// 그만큼 꺼져 있었어야 켠다. 그 체류 중 운전자가 계획과 다르게 핸들을 돌렸으면(넘겨받은 회전) 다시 켜지 않는다: 핸들을
// 펴는 운전자를 밀지 않게, 15도 아래에서 손을 떼거나 kHeldTurnResumeFrames 규칙에 맞을 때까지 끈 채로 둔다. 측정과
// 사례는 docs/lateral-control.md의 Large steering angles에 있다.
bool AngleFaultGuard::update_hold(const SteeringParams &params, bool steer_requested, float steering_angle_deg,
                                  bool steering_pressed, bool driver_helps_plan, bool plan_matches_wheel,
                                  bool steer_req_sent) {
    request_off_frames_ = steer_req_sent ? 0 : request_off_frames_ + 1;
    const float angle = std::fabs(steering_angle_deg);
    const bool above = params.avoid_lkas_fault_enabled && angle >= kFaultAngleDeg;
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
        return false;
    }
    if (!steer_requested) {
        fault_angle_frames_ = 0;
        return large_angle_hold_;
    }
    // MDPS 타이머가 비었다(요청을 그만큼 꺼 두었다)
    const bool rested = request_off_frames_ >= kFaultRestFrames;
    if (large_angle_hold_) {
        if (!rested || driver_took_wheel_) return true;
        large_angle_hold_ = false;
        fault_angle_frames_ = 0;
    } else if (!steer_req_sent && !rested) {
        large_angle_hold_ = true;
        return true;
    }
    if (++fault_angle_frames_ >= kFaultAngleFrames) large_angle_hold_ = true;
    return large_angle_hold_;
}
