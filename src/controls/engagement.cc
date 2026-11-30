#include "controls/engagement.h"

#include "car/can_frame.h"

namespace {

constexpr double kPandaEngageGraceS = 1.0;

}  // namespace

bool Engagement::on_button(int button, double now_s) {
    engage_requested_ = !force_engaged_ && !engaged_ && button == 0 && last_button_ == kCruiseButtonSet;
    if (button == last_button_) return false;
    const bool cancel = button == kCruiseButtonCancel;
    if (cancel) {
        disengage(now_s);
    } else if (button == 0 && last_button_ == kCruiseButtonSet) {
        engaged_ = true;
    }
    last_button_ = button;
    return cancel;
}

void Engagement::disengage(double now_s) {
    panda_engage_pending_ = false;
    engaged_ = false;
    last_disengage_s_ = now_s;
}

EngagementOutput Engagement::update(BlockKind kind, bool soft_condition, double now_s) {
    const bool engage_requested = engage_requested_;
    const bool logical_engaged = engaged();
    EngagementOutput out;
    out.engaged = logical_engaged;
    // SoftDisable: 결합 중 사유가 이어지는 동안 3초를 세며 경고하고, 그 뒤에는 Hard처럼 해제한다. 정차·경로 무효
    // 같은 앞선 사유가 끼어도 타이머는 이어 센다(상류 softDisabling). 그 사유가 첫 사유일 때만 조향을 이어 간다.
    // 결합 요청이 Panda 허가를 기다리는 동안은 세지 않는다: 허가가 오면 이 사유로 결합을 거부한다(상류 NO_ENTRY).
    bool soft_disable_expired = false;
    if (logical_engaged && !engage_requested && !panda_engage_pending_ && soft_condition) {
        if (soft_disable_start_s_ < 0.0) soft_disable_start_s_ = now_s;
        soft_disable_expired = now_s - soft_disable_start_s_ >= kSoftDisableS;
    } else {
        soft_disable_start_s_ = -1.0;
    }
    const bool soft_disabling = soft_disable_start_s_ >= 0.0 && !soft_disable_expired;
    // 입력 끊김(Interrupt)과 결합 중 Panda 허가 철회(핸드셰이크가 아닌 Transient): 조향은 바로 쉬고 같은 해제
    // 예고를 띄운 채 센다. 그 안에 돌아오면 다시 조향하고, 넘으면 해제한다. 예전에는 해제도 경고도 없이 쉬다가
    // 입력이 돌아오면 운전자 확인 없이 다시 조향했다.
    const bool interrupted = logical_engaged && !engage_requested &&
                             (kind == BlockKind::Interrupt || (kind == BlockKind::Transient && !panda_engage_pending_));
    bool interrupt_expired = false;
    if (interrupted) {
        if (interrupt_start_s_ < 0.0) interrupt_start_s_ = now_s;
        interrupt_expired = now_s - interrupt_start_s_ >= kInterruptDisengageS;
    } else {
        interrupt_start_s_ = -1.0;
    }
    out.soft_disabling =
        soft_disabling || (interrupted && !interrupt_expired && now_s - interrupt_start_s_ >= kInterruptAlertS);
    if (logical_engaged && (kind == BlockKind::Hard || soft_disable_expired || interrupt_expired)) {
        disengage(now_s);
        out.disengaged = true;
        out.engaged = force_engaged_;
        out.soft_disabling = false;
    }

    if (engage_requested) {
        if (kind == BlockKind::Transient) {
            panda_engage_pending_ = true;
            panda_engage_pending_s_ = now_s;
        } else {
            panda_engage_pending_ = false;
        }
    }

    // 차량/컨트롤러의 정적 gate와 SoftDisable 사유는 결합 요청 실패로 처리한다(상류 NO_ENTRY, 그 요청의 Panda
    // 유예는 위에서 내렸다). SoftDisable 사유는 정차·경로 무효(Availability)나 Panda 대기(Transient)가 앞선 사유일
    // 때도 본다: 예전에는 보정이 덜 된 채 신호 대기 중에 결합하면 받아들인 뒤 3초 해제 예고로 풀었고, Panda를
    // 기다리는 동안은 결합으로 보였다가 허가가 오면 거부했다.
    const bool waits = kind == BlockKind::None || kind == BlockKind::Transient || kind == BlockKind::Availability;
    bool rejected = engage_requested && (soft_condition || !waits);
    if (panda_engage_pending_) {
        const bool panda_waiting = kind == BlockKind::Transient;
        const bool grace_elapsed = now_s - panda_engage_pending_s_ >= kPandaEngageGraceS;
        if (kind == BlockKind::None || kind == BlockKind::Availability) {
            // Panda 허가가 도착했고 나머지는 가용성 상태뿐이면 결합을 유지한다.
            panda_engage_pending_ = false;
        } else if (!panda_waiting || grace_elapsed) {
            // 정적 실패를 저장했다가 gate가 해소되면 조용히 결합하지 않는다. Panda에는
            // 짧은 비동기 health handshake 유예만 허용하며, 완료되지 않으면 실제 차단
            // 사유를 한 번 보고한다.
            rejected = true;
        }
    }
    if (rejected) {
        disengage(now_s);
        out.disengaged = true;
        out.engaged = force_engaged_;
        out.engage_rejected = true;
    }
    out.active = kind == BlockKind::None || (kind == BlockKind::SoftDisable && soft_disabling);
    return out;
}
