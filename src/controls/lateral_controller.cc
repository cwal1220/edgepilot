#include "controls/lateral_controller.h"

#include "common/model_output.h"
#include "common/utils_math.h"
#include "common/utils_time.h"

#include <algorithm>
#include <cmath>

namespace {

// 운전자가 넘겨받은 정지에서 다시 조향할 때 계획 곡률이 지금 핸들 곡률과 맞다고 보는 폭(±25 %, 같은 쪽).
// AngleFaultGuard가 이것으로 1초를 센다. 85도 위에서 핸들을 더 감는 운전자는 계획이 핸들 곡률의 75 % 이상을 원하면
// 거드는 것으로 본다.
constexpr float kHeldTurnPlanTolerance = 0.25f;

// 학습한 토크 모델 피드포워드를 섞는 무게의 틱당 변화(100 Hz에서 1초 램프)
constexpr float kNnBlendStep = 0.01f;
// 학습 데이터는 3 m/s 위만 썼다(nnlc csvdata.usable_mask). 그 아래에서는 선형 피드포워드로 돌아간다.
constexpr float kNnMinSpeedMps = 3.0f;
// 연이은 계획을 섞는 틱 수(50 ms, update_target_blend)
constexpr int kTargetBlendTicks = 5;
// 모델이 읽는 가장 먼 시각에 계획 나이 보정을 더해도 계획 격자 끝(model_t_idx(kLateralControlN - 1) = 2.5 s) 안이다
static_assert(kLateralNnLatestS + kMaxPlanAgeCompS <= 10.0f * (kLateralControlN - 1) * (kLateralControlN - 1) /
                                                              ((kTrajectorySize - 1.0f) * (kTrajectorySize - 1.0f)) +
                                                          1e-4f,
              "lateral NN inputs must stay inside the plan");

// plan 나이: 근거 프레임 캡처 시각부터 now_ns까지. lag 보상과 staleness gate가 함께 쓴다. 타임스탬프가 없으면(테스트,
// 초기값) 0으로 둔다.
float plan_age_s(const LateralTarget &target, uint64_t now_ns) {
    if (!target.valid || target.capture_timestamp_ns == 0 || now_ns <= target.capture_timestamp_ns) return 0.0f;
    return static_cast<float>(static_cast<double>(now_ns - target.capture_timestamp_ns) * 1e-9);
}

}  // namespace

LateralController::LateralController(LateralControllerConfig config)
    : config_(config), engagement_(config.force_engaged) {}

// 제어 상태를 유지한 채 런타임 파라미터를 즉시 교체한다.
void LateralController::update_params(const SteeringParams &steering_params) {
    config_.steering_params = steering_params;
}

void LateralController::set_live_params(const LiveLateralParams &live, bool vehicle_valid) {
    live_ = live;
    live_vehicle_valid_ = vehicle_valid;
}

void LateralController::set_live_delay(float delay_s, bool valid) {
    live_delay_s_ = delay_s;
    live_delay_valid_ = valid;
}

bool LateralController::live_delay_in_use() const {
    return config_.steering_params.use_live_delay && live_delay_valid_;
}

float LateralController::plan_delay_s() const {
    // lagd가 지연을 min_lag~max_lag(0.15~0.65 s)로 묶는다(lateral_lag.cc)
    return live_delay_in_use() ? live_delay_s_ : config_.steering_params.steer_actuator_delay;
}

float LateralController::torque_compare_delay_s() const {
    const float compare = config_.steering_params.torque_compare_delay;
    return compare > 0.0f ? compare : plan_delay_s();
}

LiveLateralParams LateralController::live_params() const {
    LiveLateralParams live = live_;
    live.vehicle_learned = live_.vehicle_learned && config_.steering_params.use_live_vehicle_params;
    live.torque_learned = live_.torque_learned && config_.steering_params.use_live_torque_params;
    return live;
}

// 차량 버튼/상태와 lane path를 바탕으로 LKAS 제어 결과와 CAN frame을 만든다.
LateralControlOutput LateralController::update(const PathAvailability &path, const LateralTarget &target,
                                               const VehicleCanState &vehicle_state, double now_s, int frame,
                                               const PandaGateOutput &panda, uint64_t now_ns) {
    nn_evaluated_ = false;
    // CLU 버튼으로 결합·해제한다. CANCEL로 해제했으면 제어 상태를 처음으로 돌린다.
    if (engagement_.on_button(vehicle_state.clu_button, now_s)) reset_control_state();

    LateralControlOutput result;
    const PathAvailability gated_path = debounce_path(path, now_s);
    result.path_usable = gated_path.usable_for_steering;
    result.seeds_ready = seed_frames_ready(vehicle_state);
    result.vehicle_fresh = vehicle_state_fresh(vehicle_state, now_s, kVehicleStateTimeoutS);
    result.esp12_fresh = signal_time_fresh(vehicle_state.esp12_time_s, now_s, kVehicleStateTimeoutS);
    result.cluster_speed_kph = cluster_speed_kph(vehicle_state);
    const float raw_speed_kph = vehicle_speed_kph(vehicle_state, now_s, kVehicleStateTimeoutS);
    result.control_speed_kph = static_cast<float>(v_ego_filter_.update(raw_speed_kph / 3.6) * 3.6);
    const float speed_mps = result.control_speed_kph / 3.6f;
    const LiveLateralParams live = live_params();
    const float plan_age = plan_age_s(target, now_ns);
    // 노이즈가 있는 운전자 조향 토크를 openpilot 방식으로 거른다
    const bool steering_pressed =
        steering_pressed_.update(vehicle_state.driver_torque, config_.steering_params.steering_pressed_threshold);
    result.steering_pressed = steering_pressed;
    if (steering_pressed) last_steering_pressed_s_ = now_s;
    const bool wheels_stopped = vehicle_standstill(vehicle_state);
    result.steer_fault = vehicle_state.steer_fault_temporary;
    const BlockReason soft_reason =
        soft_disable_reason(update_steer_fault_alert(result.steer_fault, steering_pressed, wheels_stopped));
    result.active_block =
        active_block_reason(gated_path, target, vehicle_state, result.seeds_ready, result.vehicle_fresh, panda,
                            result.control_speed_kph, plan_age, soft_reason);
    const BlockKind kind = block_kind(result.active_block);
    // 해제·결합 거부·Panda 허가 유예·해제 예고(Engagement). 해제했으면 제어 상태를 처음으로 돌린다.
    const EngagementOutput engagement = engagement_.update(kind, soft_reason != BlockReason::None, now_s);
    if (engagement.disengaged) reset_control_state();
    result.engaged = engagement.engaged;
    result.active = engagement.active;
    result.soft_disabling = engagement.soft_disabling;
    result.engage_rejected = engagement.engage_rejected;
    // 앞선 사유(정차, Panda 대기)는 혼자서는 거부하지 않으므로 거부 알림에는 실제 이유를 보인다
    if (engagement.engage_rejected && soft_reason != BlockReason::None &&
        (kind == BlockKind::Availability || kind == BlockKind::Transient))
        result.active_block = soft_reason;
    // 가용성 대기와 입력 끊김 동안에는 토크만 0으로 하고 steer_req/MDPS 속도 스푸프는
    // 유지한다 — 매 정차마다 끊기면 MDPS/클러스터가 천이 경보를 낸다.
    // 결함/해제는 즉시 끊는다.
    const bool steer_availability_hold =
        result.engaged && !result.active && (kind == BlockKind::Availability || kind == BlockKind::Interrupt);
    // LKAS가 켜져 있다(MDPS 속도 스푸프): 활성이거나 가용성 대기
    const bool lkas_active = result.active || steer_availability_hold;
    // MDPS가 고장을 알리는 동안은 요청 비트를 끈다(상류 latActive=false면 요청 비트도 0)
    const bool steer_request = lkas_active && !result.steer_fault;
    const SteeringParams &params = config_.steering_params;
    result.cut_steer_temp = angle_guard_.update_cut(params, steer_request, vehicle_state.steering_angle_deg);
    // 운전자가 넘겨받은 큰 회전 규칙: 쉬는 중이면 계획이 핸들과 맞는지, 핸들을 돌리면 계획이 원하는 쪽으로
    // 거드는지(운전자 토크가 조향각과 같은 쪽 = 더 감는다) 본다
    const PlanVsWheel plan_wheel =
        angle_guard_.held_by_driver() || steering_pressed
            ? plan_vs_wheel(target, speed_mps, plan_age, vehicle_state.steering_angle_deg, live)
            : PlanVsWheel();
    const bool driver_helps_plan =
        steering_pressed && plan_wheel.wants_turn &&
        static_cast<float>(vehicle_state.driver_torque) * vehicle_state.steering_angle_deg > 0.0f;
    const bool request_off =
        angle_guard_.update_hold(params, steer_request, vehicle_state.steering_angle_deg, steering_pressed,
                                 driver_helps_plan, plan_wheel.matches, steer_req_sent_);
    result.large_angle_rest = request_off && angle_guard_.resting();
    result.large_angle_hold = request_off && !result.large_angle_rest;
    // 상류 latActive: 정차(최소 조향 속도·0.3 m/s 이하 또는 바퀴 정지)와 MDPS 일시 고장에서는 조향하지 않는다.
    // 운전자가 넘겨받은 큰 회전에서 요청을 끈 동안도 활성이라도 조향을 쉰다. 85도 위의 120 ms 끊기는 조향을 이어가고
    // 토크만 0으로 둔다(steer()): 쉬면 토크 제어기가 지워져 다시 켤 때마다 지연 시간 동안 피드포워드만 낸다.
    const bool standstill =
        !(speed_mps > std::max(config_.steering_params.min_steer_speed_mps, kStandstillSteerSpeedMps)) ||
        wheels_stopped;
    const bool steering = result.active && !result.large_angle_hold && !result.steer_fault && !standstill;
    result.lat_active = steering;
    const bool yaw_rate_valid = result.esp12_fresh && vehicle_state.yaw_rate_valid;
    road_bank_.update(kDtCtrlF, speed_mps, vehicle_state.lat_accel_mps2, vehicle_state.lat_accel_valid,
                      vehicle_state.yaw_rate_rad_s, yaw_rate_valid);

    const CurvatureBounds nn_bounds = nn_angle_bounds(speed_mps, steering, live);
    update_target_blend(target);
    bool curvature_limited = false;
    float plan_curvature = 0.0f;
    result.desired_curvature = clip_curvature(speed_mps, prev_desired_curvature_,
                                              requested_curvature(target, vehicle_state, speed_mps, plan_age, steering,
                                                                  yaw_rate_valid, live, &plan_curvature),
                                              live.vehicle_learned ? live.roll_rad : 0.0f, &curvature_limited);
    prev_desired_curvature_ = result.desired_curvature;
    TorqueController::NnFeedforward nn;
    nn.torque = lateral_nn_feedforward(target, vehicle_state, speed_mps, plan_age, steering, live, nn_bounds);
    nn.weight = nn_weight_;
    nn.curve_friction = lateral_nn_ && lateral_nn_->spec().friction_free;
    // 모델 입력은 85도 곡률에서 멈추므로 요청이 그 너머로 간 몫은 선형 피드포워드처럼 더한다(외삽하지 않는다)
    nn.beyond_bound_lat_accel =
        (result.desired_curvature - std::clamp(result.desired_curvature, nn_bounds.lo, nn_bounds.hi)) * speed_mps *
        speed_mps;

    // 토크 제어기의 측정과 요청(조향하지 않는 틱에도 요청 버퍼와 저크 필터를 갱신한다)
    TorqueController::Input torque_in;
    torque_in.speed_mps = speed_mps;
    torque_in.desired_curvature = result.desired_curvature;
    torque_in.steering_angle_deg = vehicle_state.steering_angle_deg;
    torque_in.steer_limited_by_safety = steer_limited_by_safety_;
    torque_in.lat_delay_s = torque_compare_delay_s();
    torque_in.yaw_rate_rad_s = vehicle_state.yaw_rate_rad_s;
    torque_in.yaw_rate_valid = yaw_rate_valid;
    torque_in.road_bank_lat_accel = road_bank_.lat_accel();
    torque_in.live = live;
    if (steering) {
        steer(vehicle_state, torque_in, now_s, steering_pressed, curvature_limited, plan_curvature, nn, &result);
    } else {
        // 상류 LaC.reset(): 포화 시간을 지운다(PID는 토크 제어기가 비활성 틱에 지운다)
        sat_time_ = 0.0f;
        // 0을 넘기면 커브 중 결합할 때 지연 버퍼가 0-setpoint로 P를 튀게 한다
        torque_controller_.update(torque_in, config_.steering_params);
        copy_torque_state(&result);
        result.desired_torque = 0;
        result.apply_torque = 0;
    }

    // 결합 중이거나 해제 직후(kInactiveReleaseS) 동안은 토크 0으로 계속 보내 MDPS가 부드럽게 놓게 한다(활성이면 결합 중이다).
    result.should_send =
        result.seeds_ready && (result.engaged || now_s - engagement_.last_disengage_s() < kInactiveReleaseS);
    // 보내는 요청 비트: 큰 조향각에서 요청을 끈 동안은 내리고, cut_steer_temp(상류 2프레임 컷)는 패커가 내린다
    const bool steer_req_bit = steer_request && !result.large_angle_hold && !result.large_angle_rest;
    if (result.should_send) {
        result.frames = build_frames(vehicle_state, result, steer_req_bit, lkas_active, frame);
    } else {
        lkas11_counter_valid_ = false;
    }

    steer_req_sent_ = result.should_send && steer_req_bit && !result.cut_steer_temp;
    last_torque_ = result.apply_torque;
    // 상류는 컨트롤러 출력(CC.actuators.torque)과 보낸 토크(actuatorsOutput.torque)를 정규화해 비교한다
    const float steer_max = static_cast<float>(kHyundaiSteerMax);
    // 조향하지 않는 틱은 토크와 출력이 0이라 둘 다 0·거짓이 된다
    steer_limited_by_safety_ =
        std::fabs(result.normalized_output * steer_max - static_cast<float>(result.apply_torque)) >
        kSteerLimitedBySafetyThreshold * steer_max;
    return result;
}

// path 복귀 디바운스: 무효는 즉시 반영, 무효를 겪은 뒤의 복귀는 0.5s
// 연속 유효를 요구한다(경계 깜빡임 차단). 최초 유효는 바로 통과.
PathAvailability LateralController::debounce_path(const PathAvailability &path, double now_s) {
    if (!path.usable_for_steering) {
        path_valid_since_s_ = -1.0;
        path_usable_debounced_ = false;
        path_seen_invalid_ = true;
    } else if (!path_usable_debounced_) {
        if (path_valid_since_s_ < 0.0) path_valid_since_s_ = now_s;
        if (!path_seen_invalid_ || now_s - path_valid_since_s_ >= 0.5) path_usable_debounced_ = true;
    }
    PathAvailability gated_path = path;
    gated_path.usable_for_steering = path_usable_debounced_;
    return gated_path;
}

// 연이은 계획 사이의 출력 섞기. 계획은 20 Hz로 바뀌는데 목표 곡률은 100 Hz 틱마다 새 계획 위로 계단처럼 뛰고, 토크
// 변화율 한계(올림 3, 내림 7)가 그 계단에 비대칭으로 걸려 곡선에서 보낸 토크가 요구에 못 미쳤다. 상류 modeld의
// LAT_SMOOTH_SECONDS 거르기가 같은 자리였는데 2026-01부터 0이다. 50 ms에 걸쳐 섞는다(docs/lateral-control.md의
// Request between plans).
void LateralController::update_target_blend(const LateralTarget &target) {
    TargetBlend &blend = target_blend_;
    if (!blend.have_current || target.capture_timestamp_ns != blend.current.capture_timestamp_ns) {
        // 조향을 막았던 계획(MPC 무효, LateralPlanInvalid)에서는 섞어 오지 않는다
        blend.have_previous = blend.have_current && blend.current.valid && blend.current.mpc_solution_valid;
        if (blend.have_previous) blend.previous = blend.current;
        blend.current = target;
        blend.have_current = true;
        blend.ticks = 0;
    } else {
        ++blend.ticks;
    }
    blend.previous_extra_age_s =
        blend.have_previous
            ? static_cast<float>(static_cast<double>(static_cast<int64_t>(blend.current.capture_timestamp_ns -
                                                                          blend.previous.capture_timestamp_ns)) *
                                 1e-9)
            : 0.0f;
    blend.weight = blend.have_previous
                       ? std::min(1.0f, static_cast<float>(blend.ticks + 1) / static_cast<float>(kTargetBlendTicks))
                       : 1.0f;
}

// 클립 전 목표 곡률. 상류 controlsd: 활성이면 plan, 비활성이면 실제 곡률을 클립에 넣는다. 재활성 때
// 목표가 실제 곡률에서 한계 안으로 출발하고, 비활성 중의 잘못된 plan 값이 넘어오지 않는다.
float LateralController::requested_curvature(const LateralTarget &target, const VehicleCanState &vehicle_state,
                                             float speed_mps, float plan_age_s, bool steering, bool yaw_rate_valid,
                                             const LiveLateralParams &live, float *plan_curvature) {
    const SteeringParams &control_params = config_.steering_params;
    // 모델 경로(plan 방향각을 그대로 쓰는 목표)만 model_path_read_lead_s만큼 더 앞에서 읽는다. 차선 MPC 경로는 그대로다.
    const auto read_delay = [&](const LateralTarget &t) {
        return plan_delay_s() + (t.uses_model_path ? control_params.model_path_read_lead_s : 0.0f);
    };
    float requested_curvature =
        steering ? lag_adjusted_curvature(target, speed_mps, plan_age_s, read_delay(target))
                 : torque_controller_.estimate_actual_curvature(speed_mps, vehicle_state.steering_angle_deg,
                                                                VehicleModel::make(control_params, live),
                                                                vehicle_state.yaw_rate_rad_s, yaw_rate_valid);
    const TargetBlend &blend = target_blend_;
    if (steering && blend.weight < 1.0f) {
        const float previous = lag_adjusted_curvature(
            blend.previous, speed_mps, plan_age_s + blend.previous_extra_age_s, read_delay(blend.previous));
        if (std::isfinite(previous)) requested_curvature = previous + blend.weight * (requested_curvature - previous);
    }
    if (steering && control_params.laneless_min_lookahead_m > 0.0f && target.has_model_psis)
        requested_curvature = laneless_min_lookahead(target, speed_mps, plan_age_s, read_delay(target),
                                                     read_delay(blend.previous), requested_curvature);
    else
        lookahead_history_ = LookaheadHistory();
    *plan_curvature = requested_curvature;
    return requested_curvature;
}

// 저속 직진의 떨림은 차 지연과 작은 명령의 되돌림이 만든다(2026-11-30 진단). 그 명령만 더 앞(최소 거리 m)에서 읽어
// 누그러뜨리고, 최근 0.5초 원래 목표 곡률의 평균이 크면 원래 명령으로 옮겨 간다: 곡률 0.03 /m 또는 횡가속
// laneless_lookahead_keep_accel에서 옮기기 시작해 그 두 배에서 다 옮긴다(둘 중 많이 옮기는 쪽). 출구 뒤 재중앙(약
// 0.15 m/s²)과 회전은 원래 명령이고, 직진 떨림(0.01~0.02 m/s²)은 앞보기 명령이다. 2026-12-06 서버 시뮬레이션
// (outputs/lowspeed_cmd.py의 A<m>a<A0>, 0.5초 평균은 이번 틱 포함 50틱)과 같다. 앞보기가 원래와 같은 속도(m / v가
// 읽는 지연보다 짧다) 위에서는 원래 값 그대로다.
float LateralController::laneless_min_lookahead(const LateralTarget &target, float speed_mps, float plan_age_s,
                                                float delay, float previous_delay, float plain) {
    // 시뮬레이션의 곡률 문턱(1/m). 0.5초 평균 곡률이 이 값에서 두 배 사이면 원래 명령으로 옮겨 간다.
    constexpr float kKeepCurvature = 0.03f;
    const SteeringParams &control_params = config_.steering_params;
    const float lookahead_m = control_params.laneless_min_lookahead_m;
    float lookahead = min_lookahead_curvature(target, speed_mps, plan_age_s, delay, lookahead_m);
    const TargetBlend &blend = target_blend_;
    if (blend.weight < 1.0f) {
        const float previous = min_lookahead_curvature(blend.previous, speed_mps,
                                                       plan_age_s + blend.previous_extra_age_s, previous_delay,
                                                       lookahead_m);
        if (std::isfinite(previous)) lookahead = previous + blend.weight * (lookahead - previous);
    }
    LookaheadHistory &history = lookahead_history_;
    history.values[history.next] = plain;
    history.next = (history.next + 1) % kLookaheadAverageTicks;
    history.count = std::min(history.count + 1, kLookaheadAverageTicks);
    float sum = 0.0f;
    for (int i = 0; i < history.count; ++i) sum += history.values[i];
    const float mean = std::fabs(sum / static_cast<float>(history.count));
    const float speed = std::max(speed_mps, kMinCurvatureSpeedMps);
    const float keep_accel = control_params.laneless_lookahead_keep_accel;
    const float keep = std::max(clamp_float((mean - kKeepCurvature) / kKeepCurvature, 0.0f, 1.0f),
                                clamp_float((mean * speed * speed - keep_accel) / keep_accel, 0.0f, 1.0f));
    // 앞보기가 원래와 같으면 원래 값 그대로다(lookahead - plain이 0)
    return plain + (1.0f - keep) * (lookahead - plain);
}

LateralController::CurvatureBounds LateralController::nn_angle_bounds(float speed_mps, bool steering,
                                                                      const LiveLateralParams &live) {
    const SteeringParams &control_params = config_.steering_params;
    const float max_angle_deg = control_params.avoid_lkas_fault_max_angle_deg;
    CurvatureBounds bounds;
    // 조향 중이면 바퀴 속도가 유효하다(낡으면 vehicle_state_stale로 조향하지 않는다). 운전자가 핸들을 돌려도 묶는다:
    // 85도 위에서 계획 쪽으로 거드는 운전자와도 조향을 이어가므로, 묶지 않으면 그때 학습 밖으로 외삽한다.
    if (!steering) return bounds;
    const VehicleModel model = VehicleModel::make(control_params, live);
    const float left = model.curvature_at_angle(speed_mps, max_angle_deg);
    const float right = model.curvature_at_angle(speed_mps, -max_angle_deg);
    bounds.active = true;
    bounds.lo = std::min(left, right);
    bounds.hi = std::max(left, right);
    return bounds;
}

// 토크 제어기의 진단값을 결과에 옮긴다.
void LateralController::copy_torque_state(LateralControlOutput *result) const {
    result->actual_curvature = torque_controller_.actual_curvature();
    result->actual_curvature_vm = torque_controller_.actual_curvature_vm();
    result->actual_curvature_yaw = torque_controller_.actual_curvature_yaw();
    result->curvature_error = result->desired_curvature - result->actual_curvature;
    result->normalized_output = torque_controller_.normalized_output();
    result->feedforward = torque_controller_.feedforward();
    result->friction_torque = torque_controller_.friction_torque();
    result->nn_feedforward_used = torque_controller_.nn_feedforward_used();
}

// 실행 중 다른 모델로 갈아 끼울 때(웹 콘솔 고르기)는 이력과 섞기 무게를 둔다: 이력은 모델과 상관없는 목표
// 궤적이라, 피드포워드는 선형으로 떨어졌다 다시 오르지 않고 두 모델 출력의 차이만큼만 움직인다.
void LateralController::set_lateral_nn(std::shared_ptr<const LateralNnModel> model) {
    const bool swap = lateral_nn_ && model && model->loaded();
    lateral_nn_ = model && model->loaded() ? std::move(model) : nullptr;
    if (swap) return;
    nn_inputs_.reset();
    nn_weight_ = 0.0f;
}

// 학습한 토크 모델의 입력은 목표 궤적이다(학습은 v3이 실제 궤적, v4가 이 운용 입력이다. docs/lateral-nn.md).
// - la(δ): 계획 곡률(MPC 궤적을 계획 나이만큼 앞으로 보간) × v². PID가 따르는 요청과 같은 횡가속·곡률 상한
//   (limit_curvature)으로 묶고, 조향 중이면 85도가 내는 곡률(nn_angle_bounds)에서도 멈춘다(학습 범위 밖으로 외삽하지
//   않게. 그 너머 몫은 update가 선형으로 더한다). 계획이 NaN이면 그 틱은 모델도 NaN이라 선형 피드포워드를 쓴다.
//   조향각(δ): 그 곡률을 차량 모델로 뒤집은 각도(학습 SR·강성·영점).
// - roll: 편경사 추정 / g(학습 데이터와 같은 추정기). long: ESP12 종가속.
float LateralController::lateral_nn_feedforward(const LateralTarget &target, const VehicleCanState &vehicle_state,
                                                float speed_mps, float plan_age_s, bool steering,
                                                const LiveLateralParams &live, const CurvatureBounds &bounds) {
    if (!lateral_nn_) return NAN;
    const float speed = std::isfinite(speed_mps) ? std::max(speed_mps, 0.0f) : 0.0f;
    const float age = clamp_float(plan_age_s, 0.0f, kMaxPlanAgeCompS);
    const float roll_rad = live.vehicle_learned ? live.roll_rad : 0.0f;
    const TargetBlend &blend = target_blend_;
    const auto curvature_at = [&](float delta_s) {
        float curvature = interp_lateral(delta_s + age, target.curvatures);
        if (blend.weight < 1.0f) {
            const float previous =
                interp_lateral(delta_s + age + blend.previous_extra_age_s, blend.previous.curvatures);
            if (std::isfinite(previous) && std::isfinite(curvature))
                curvature = previous + blend.weight * (curvature - previous);
        }
        if (!std::isfinite(curvature)) return NAN;
        return limit_curvature(speed, std::clamp(curvature, bounds.lo, bounds.hi), roll_rad);
    };
    const float speed_sq = speed * speed;
    const AngleMap angle = VehicleModel::make(config_.steering_params, live).angle_map(speed);
    const auto la_at = [&](float delta_s) { return curvature_at(delta_s) * speed_sq; };
    const auto angle_at = [&](float delta_s) { return angle(curvature_at(delta_s)); };
    nn_inputs_.push(la_at(0.0f), angle_at(0.0f));
    // 켜고 끌 때, 그리고 조향을 시작할 때 피드포워드가 건너뛰지 않게 1초에 걸쳐 섞는다(설정은 주행 중에도 바뀐다).
    // 학습에서 뺀 순간(desire가 있거나 깜빡이가 켜진 차선 변경·회전, nnlc csvdata)에는 선형으로 돌아간다.
    const bool trained_situation =
        target.desire == Desire::None && !vehicle_state.left_blinker && !vehicle_state.right_blinker;
    const bool wanted = steering && config_.steering_params.nn_feedforward && target.valid && speed > kNnMinSpeedMps &&
                        trained_situation;
    nn_weight_ = clamp_float(nn_weight_ + (wanted ? kNnBlendStep : -kNnBlendStep), 0.0f, 1.0f);
    if (!steering || !target.valid || nn_weight_ <= 0.0f) return NAN;
    nn_evaluated_ = true;
    return nn_inputs_.evaluate(*lateral_nn_, speed, road_bank_.lat_accel() / 9.81f, vehicle_state.long_accel_mps2,
                               la_at, angle_at);
}

// 조향 중: 토크를 계산하고 85도 고장 회피와 Panda 한계를 적용한 뒤 포화를 본다.
void LateralController::steer(const VehicleCanState &vehicle_state, const TorqueController::Input &torque_in,
                              double now_s, bool steering_pressed, bool curvature_limited, float plan_curvature,
                              const TorqueController::NnFeedforward &nn, LateralControlOutput *result) {
    const SteeringParams &control_params = config_.steering_params;
    const float speed_mps = torque_in.speed_mps;
    // 85도 위에서는 적분기를 얼린다. 120 ms 끊기(large_angle_rest)는 요청을 끄는 프레임에 토크를 레이트 한계 없이 바로
    // 0으로 떨어뜨리고 끈 동안 0으로 둔다. Panda는 0으로 바로 내리는 것을 허용하고(해제와 운전자가 넘겨받은 정지도
    // 그렇다), MDPS는 요청을 끄면 10~20 ms 안에 어시스트를 뺀다. 끊기 전에 steer_delta_down으로 미리 내리면 85도 위
    // 평균 토크가 원한 만큼의 약 31 %였다(2026-12-05/06 주행, 바로 떨어뜨리면 약 44 %). 끈 동안 토크 값을 그대로
    // 두면 MDPS가 끈 지 52~64 ms에 ToiFlt를 냈다(2026-12-07 정차 시험, 14번 중 14번).
    const bool above_fault_angle =
        control_params.avoid_lkas_fault_enabled &&
        std::fabs(vehicle_state.steering_angle_deg) >= control_params.avoid_lkas_fault_max_angle_deg;
    // steer()는 조향 중(운전자가 넘겨받은 큰 회전에서 요청을 끈 동안이 아닐 때)에만 불린다
    const bool cut = result->large_angle_rest;
    TorqueController::Input in = torque_in;
    in.active = true;
    in.steering_pressed = steering_pressed;
    in.steer_limited_by_safety = steer_limited_by_safety_ || above_fault_angle;
    const int raw_torque = torque_controller_.update(in, control_params, nn);
    const int torque_max = std::clamp(control_params.steer_torque_max, 0, kHyundaiSteerMax);
    result->desired_torque = cut ? 0 : std::clamp(raw_torque, -torque_max, torque_max);
    copy_torque_state(result);
    result->apply_torque =
        cut ? 0 : apply_hyundai_steer_torque_limits(result->desired_torque, last_torque_, vehicle_state.driver_torque);
    update_saturation(plan_curvature, speed_mps, now_s, steering_pressed, curvature_limited, result);
}

// openpilot LatControl._check_saturation + selfdrived steerSaturated. 출력이 한계에
// 붙었거나 곡률이 횡가속 한계에 잘렸는데, 안전 한계(토크 레이트)나 운전자 때문이
// 아닐 때 0.4초 누적되면 포화다. 커브에서 plan 목표 횡가속(클립 전, 상류는 모델의
// desiredCurvature)이 실제의 1.2배를 넘고 1 m/s² 이상이며 최근 2초 안에 핸들을 잡지
// 않았으면 경고한다.
void LateralController::update_saturation(float plan_curvature, float speed_mps, double now_s, bool steering_pressed,
                                          bool curvature_limited, LateralControlOutput *result) {
    // 출력 한계는 steer_torque_max(MDPS가 따르는 최대)다
    const bool saturated_now =
        std::fabs(result->normalized_output) > torque_output_limit(config_.steering_params) - 1e-3f ||
        curvature_limited;
    if (saturated_now && speed_mps > kSatCheckMinSpeedMps && !steer_limited_by_safety_ && !steering_pressed)
        sat_time_ += kDtCtrlF;
    else
        sat_time_ -= kDtCtrlF;
    sat_time_ = clamp_float(sat_time_, 0.0f, kSteerLimitTimerS);
    const bool lac_saturated = sat_time_ > kSteerLimitTimerS - 1e-3f;
    result->lat_saturated = lac_saturated;
    const bool recent_steer_pressed = now_s - last_steering_pressed_s_ < 2.0;
    const float clipped_speed = std::max(speed_mps, 0.3f);
    const float desired_lat_accel = plan_curvature * clipped_speed * clipped_speed;
    const float actual_lat_accel = result->actual_curvature * clipped_speed * clipped_speed;
    const bool undershooting = std::fabs(desired_lat_accel) / std::fabs(1e-3f + actual_lat_accel) > 1.2f;
    const bool turning = std::fabs(desired_lat_accel) > 1.0f;
    result->steer_saturated = !recent_steer_pressed && undershooting && turning && lac_saturated;
}

// 상류 car_events: MDPS 일시 고장이 운전자가 핸들을 잡은 채 시작했으면 경고하지 않고, 운전자가 놓은 지
// 1.5초가 안 됐거나 정차면 조용한 경고(그 고장 동안 유지), 그 밖에는 steerTempUnavailable이다. 어느 쪽이든
// 고장 동안 조향은 쉰다.
bool LateralController::update_steer_fault_alert(bool steer_fault, bool steering_pressed, bool standstill) {
    steering_unpressed_frames_ =
        steering_pressed ? 0 : std::min(steering_unpressed_frames_ + 1, kSilentSteerWarningFrames);
    bool alert = false;
    if (steer_fault) {
        if (steering_pressed && (!last_steer_fault_ || no_steer_warning_)) {
            no_steer_warning_ = true;
        } else {
            no_steer_warning_ = false;
            if (silent_steer_warning_ || standstill || steering_unpressed_frames_ < kSilentSteerWarningFrames)
                silent_steer_warning_ = true;
            else
                alert = true;
        }
    } else {
        no_steer_warning_ = false;
        silent_steer_warning_ = false;
    }
    last_steer_fault_ = steer_fault;
    return alert;
}

// 제어 내부 상태를 초기값으로 되돌린다. 토크 PID는 해제 뒤 첫 비활성 틱에 토크 제어기가 지운다.
void LateralController::reset_control_state() {
    last_torque_ = 0;
    steer_limited_by_safety_ = false;
    angle_guard_.reset();
}

LateralController::PlanVsWheel LateralController::plan_vs_wheel(const LateralTarget &target, float speed_mps,
                                                                float plan_age_s, float steering_angle_deg,
                                                                const LiveLateralParams &live) {
    PlanVsWheel result;
    if (!target.valid || !std::isfinite(speed_mps)) return result;
    const float plan = lag_adjusted_curvature(target, speed_mps, plan_age_s, plan_delay_s());
    const float wheel =
        VehicleModel::make(config_.steering_params, live).curvature_at_angle(speed_mps, steering_angle_deg);
    if (!(plan * wheel > 0.0f)) return result;
    result.matches = std::fabs(plan - wheel) <= kHeldTurnPlanTolerance * std::fabs(wheel);
    result.wants_turn = std::fabs(plan) >= (1.0f - kHeldTurnPlanTolerance) * std::fabs(wheel);
    return result;
}

// active를 막는 현재 gate reason을 계산한다.
BlockReason LateralController::active_block_reason(const PathAvailability &path, const LateralTarget &target,
                                                   const VehicleCanState &vehicle_state, bool seeds_ready,
                                                   bool vehicle_fresh, const PandaGateOutput &panda, float speed_kph,
                                                   float plan_age_s, BlockReason soft_reason) const {
    // 순서 규칙: 데이터 유효성 -> 차량 결함(즉시 해제) -> 핸드셰이크 ->
    // 가용성 대기. 결함이 뒤로 밀리면 앞선 일시적 사유가 결함을 가리고, 그
    // 사이 결합이 유예되어 톤만 울렸다가 해제된다.
    if (!engagement_.engaged()) return BlockReason::NotEngaged;
    if (!config_.steering_params.enabled) return BlockReason::ControllerDisabled;
    if (!seeds_ready) return BlockReason::SeedsMissing;
    if (!vehicle_fresh) return BlockReason::VehicleStateStale;  // 바퀴 속도도 같은 시간 안에 왔다(유한하다)
    if (vehicle_state.door_open) return BlockReason::DoorOpen;
    if (vehicle_state.seatbelt_unlatched) return BlockReason::SeatbeltUnlatched;
    if (vehicle_state.esp_disabled) return BlockReason::EspDisabled;
    if (vehicle_state.park_brake) return BlockReason::ParkBrake;
    if (vehicle_state.brake_error) return BlockReason::BrakeError;
    if (vehicle_state.gear != kGearDrive) return BlockReason::GearNotDrive;
    // Panda 핸드셰이크는 차량 결함 뒤에 온다. 앞에 두면 시동 직후 health가
    // 도착하기 전의 결합 요청이 panda_not_ready(일시적)로 분류되어 유예되고,
    // 안전벨트/기어 같은 하드 결함이 가려진 채 결합 톤이 울린 뒤 해제된다.
    if (!panda.ready) return BlockReason::PandaNotReady;
    if (!panda.controls_allowed) return BlockReason::PandaControlsOff;
    if (!path.usable_for_steering) {
        // 모델이 낡았거나 무효면 속도와 상관없이 입력이 끊긴 것이다(해제 예고 뒤 해제).
        if (path.model_lost) return BlockReason::ModelLost;
        // 정지에서는 plan이 원래 짧아 path 무효가 정상이다. 오류가 아니라
        // 대기로 보고한다. 이 속도 밑은 min_steer_speed로 토크도 0이다.
        if (speed_kph / 3.6f < config_.steering_params.min_steer_speed_mps) return BlockReason::Stopped;
        return BlockReason::PathInvalid;
    }
    if (!target.valid || !target.mpc_solution_valid) return BlockReason::LateralPlanInvalid;
    // 모델 경로 gate는 모델 발행 시각만 본다. 플랜은 근거 프레임 캡처 시각으로도 막아, 늦게 발행된
    // 낡은 프레임의 플랜도 쓰지 않는다.
    if (target.capture_timestamp_ns != 0 && plan_age_s > static_cast<float>(kModelTimeoutS))
        return BlockReason::LateralPlanStale;
    // SoftDisable 사유는 맨 끝에 둔다.
    return soft_reason;
}

// openpilot steerTempUnavailable, calibrationIncomplete/Recalibrating/Invalid, paramsdTemporaryError. MDPS 고장
// 동안 조향을 쉬는 것은 이 사유와 따로 update가 정한다(조용한 경고일 때도 쉰다). paramsd는 쓰는 중이고 보정이
// 끝났을 때만 본다(상류 sm.seen·cal_status 검사: 보정 사유가 먼저 돌아간다).
BlockReason LateralController::soft_disable_reason(bool steer_fault_alert) const {
    if (steer_fault_alert) return BlockReason::SteerTempUnavailable;
    if (calibration_status_ == CalibrationStatus::Uncalibrated) return BlockReason::CalibrationIncomplete;
    if (calibration_status_ == CalibrationStatus::Recalibrating) return BlockReason::CalibrationRecalibrating;
    if (calibration_status_ != CalibrationStatus::Calibrated) return BlockReason::CalibrationInvalid;
    if (live_params().vehicle_learned && !live_vehicle_valid_) return BlockReason::ParamsdInvalid;
    return BlockReason::None;
}

// 최종 송신 frame 묶음을 만든다.
std::vector<CanFrame> LateralController::build_frames(const VehicleCanState &vehicle_state,
                                                      const LateralControlOutput &result, bool steer_req,
                                                      bool lkas_active, int frame) {
    HyundaiLkasCommand command;
    command.apply_steer = result.apply_torque;
    command.steer_req = steer_req;
    command.cut_steer_temp = result.cut_steer_temp;
    // 클러스터 LKAS 표시(양쪽 차선 보임): 3 작동, 4 대기. 클러스터는 sys_state 천이마다 부저를
    // 울리므로 active(정차 대기 등 가용성)가 아니라 결합(engaged)을 따라 enable/disable에서만 울린다.
    // steer_req는 별도 비트로 매 프레임 정확히 나간다.
    command.sys_state = result.engaged ? 3 : 4;
    command.sys_warning = false;
    command.lkas_msg_count = next_lkas11_counter(vehicle_state);

    // should_send면 세 seed가 다 있다(seed_frames_ready).
    return build_lateral_can_frames(decode_lkas11(vehicle_state.lkas11_seed), decode_clu11(vehicle_state.clu11_seed),
                                    vehicle_state.mdps12_seed, command, lkas_active, vehicle_state.speed_unit_mph,
                                    frame);
}

int LateralController::next_lkas11_counter(const VehicleCanState &vehicle_state) {
    if (!lkas11_counter_valid_) {
        const HyundaiLkas11Values seed = decode_lkas11(vehicle_state.lkas11_seed);
        lkas11_counter_ = (seed.msg_count + 1) & 0xf;
        lkas11_counter_valid_ = true;
    }
    const int counter = lkas11_counter_ & 0xf;
    lkas11_counter_ = (lkas11_counter_ + 1) & 0xf;
    return counter;
}
