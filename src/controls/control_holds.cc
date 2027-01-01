#include "controls/control_holds.h"

#include "common/utils_time.h"

PandaGateOutput PandaHealthGate::update(const PandaState &state, uint64_t now_ns, bool force_engaged) {
    PandaGateOutput out;
    out.state_fresh = timestamp_fresh_ns(state.timestamp_ns, now_ns, kPandaStateTimeoutNs);
    const bool transport_ready =
        out.state_fresh && state.connected != 0 && state.comms_healthy != 0 && state.tx_enabled != 0;
    const bool safety_ready = state.heartbeat_lost == 0 && state.safety_mode == kExpectedPandaSafetyModel &&
                              state.safety_param == kExpectedPandaSafetyParam;
    out.ready_raw = transport_ready && safety_ready;
    const bool controls_allowed_raw = out.ready_raw && state.controls_allowed != 0;
    if (out.ready_raw) {
        have_last_ready_ = true;
        last_controls_allowed_ = controls_allowed_raw;
        last_ready_ns_ = now_ns;
    }
    // 홀드는 판정 자체가 불가능할 때(!ready_raw)만 든다. 신선하고 전송 준비된
    // controls_allowed=0은 ready_raw라 여기 오지 않으므로 절대 유지되지 않는다.
    out.hold_applied =
        !out.ready_raw && have_last_ready_ && now_ns >= last_ready_ns_ && now_ns - last_ready_ns_ <= kPandaHealthHoldNs;
    out.ready = force_engaged || out.ready_raw || out.hold_applied;
    out.controls_allowed = force_engaged || controls_allowed_raw || (out.hold_applied && last_controls_allowed_);
    return out;
}

PathAvailability path_from_plan(const ModelState &state) {
    PathAvailability path;
    for (int i = 0; i < kTrajectorySize; ++i) {
        const float x = state.plan[i].x;
        if (x < 1.0f || x > 80.0f) continue;
        if (path.point_count > 0 && x <= path.reach_m) continue;
        path.reach_m = x;
        ++path.point_count;
    }

    // 점 개수만 보면 몇 미터짜리 경로도 통과한다. 그런 경로의 psi는 무의미하고
    // 저속 토크 보정이 그걸 상한까지 키운다.
    constexpr float kMinPathReachM = 5.0f;
    path.usable_for_steering = path.point_count >= 4 && path.reach_m >= kMinPathReachM;
    return path;
}

PathAvailability path_from_model_state(const ModelState &state, uint64_t now_ns, uint64_t timeout_ns) {
    // modeld는 유효한 출력만 낸다. 무효(valid 0)는 시작할 때의 빈 상태뿐이고 그 시각은 0이라 여기서 걸린다.
    if (!timestamp_fresh_ns(state.model_timestamp_ns, now_ns, timeout_ns)) {
        PathAvailability path;
        path.model_lost = true;
        return path;
    }
    return path_from_plan(state);
}

PathHoldOutput PathHoldGate::update(const ModelState &model, uint64_t now_ns, uint64_t model_timeout_ns) {
    PathHoldOutput out;
    out.raw = path_from_model_state(model, now_ns, model_timeout_ns);
    out.path = out.raw;
    if (out.raw.usable_for_steering) {
        last_usable_ = out.raw;
        last_usable_model_timestamp_ns_ = model.model_timestamp_ns;
    } else if (!out.raw.model_lost && last_usable_.usable_for_steering &&
               now_ns - last_usable_model_timestamp_ns_ <= kPathInvalidHoldNs) {
        // 모델은 신선한데(그 시각은 마지막으로 쓸 수 있던 모델 시각 뒤다) 경로가 짧다: 마지막 경로를 잠깐 둔다
        out.path = last_usable_;
        out.hold_applied = true;
    }
    return out;
}
