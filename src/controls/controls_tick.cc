#include "controls/controls_tick.h"

#include "car/hyundai_can.h"
#include "common/model_output.h"
#include "common/utils_time.h"
#include "learners/localizer_inputs.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <utility>

namespace {

constexpr uint64_t kAlertModelTimeoutNs = 500'000'000ULL;
constexpr uint64_t kMaxCanRxAgeNs = 100'000'000ULL;
constexpr double kRadarLeadTimeoutS = 0.5;  // SCC11 레이더 앞차
// 모델이 짐작한 자차 속도는 plan의 처음 0.35초(kEgoPlanIdx까지)에서 읽는다. 이보다(m/s) 느리면 앞차 속도와의 비를 믿지 않는다.
constexpr int kEgoPlanIdx = 6;
constexpr float kMinModelEgoMps = 3.0f;
// 비전 크루즈의 앞차 속도를 모델의 값에서 추적의 값 쪽으로 옮기는 몫과 그 한계(m/s)
constexpr float kTrackShare = 0.35f;
constexpr float kMostFromTrackMps = 1.0f;
// 비전 크루즈가 따를 계획의 점(5.2, 6.1, 7.1, 8.2, 10초)과 곧 낼 속도(3.5초)
constexpr std::array<int, 5> kRoadPlanIdx = {23, 25, 27, 29, kTrajectorySize - 1};
constexpr int kRoadSoonIdx = 19;

// 플래너가 읽는 모델 값이 모두 쓸 만한가. 깨진 값 하나가 요청을 끝까지 꺾은 채로 두거나 차선 필터에 남을 수 있다.
// action은 플래너가 따로 본다.
bool readable(const ModelState &model) {
    const auto sound = [](float value) { return std::fabs(value) < 1000.0f; };  // 녹화의 가장 큰 값은 계획의 329 m다
    for (int i = 0; i < kTrajectorySize; ++i)
        for (const float value : {model.plan[i].x, model.plan[i].y, model.plan_yaw[i], model.plan_yaw_rate[i],
                                  model.lanes[1][i].y, model.lanes[2][i].y})
            if (!sound(value)) return false;
    return std::all_of(std::begin(model.lane_probabilities), std::end(model.lane_probabilities), sound) &&
           std::all_of(std::begin(model.road_edge_stds), std::end(model.road_edge_stds), sound) &&
           std::all_of(std::begin(model.desire_state), std::end(model.desire_state), sound) &&
           sound(model.lane_stds[1]) && sound(model.lane_stds[2]);
}

// 배치는 신선함(valid 포함)을 본 뒤에 들어오고, 프레임 수는 큐에서 꺼낼 때 이미 묶였다.
void apply_can_batch(const CanBatch &batch, double now_s, VehicleCanState *vehicle) {
    for (uint32_t i = 0; i < batch.count; ++i) {
        const IpcCanFrame &frame = batch.frames[i];
        if (!is_vehicle_rx_frame(frame.flags, frame.data_len, frame.src)) continue;
        // 8바이트를 통째로 옮긴다: data_len 뒤는 0이다(fill_can_batch가 프레임을 비우고 채운다)
        std::array<uint8_t, 8> data;
        std::copy_n(frame.data, data.size(), data.begin());
        update_vehicle_can_state(vehicle, frame.address, data, static_cast<uint8_t>(frame.data_len),
                                 static_cast<uint8_t>(frame.src), now_s);
    }
}

// 모델 lead 출력을 알림/크루즈 입력으로 환산한다. signal_valid는 값이 유효한지,
// valid는 확률 문턱까지 넘었는지. 거리는 레이더 기준점으로 옮긴다.
struct VisionLead {
    bool model_fresh = false;
    bool signal_valid = false;
    bool valid = false;
    float distance_m = 0.0f;
    float relative_speed_mps = 0.0f;
    float accel_mps2 = 0.0f;
};

VisionLead observe_vision_lead(const ModelState &model, uint64_t now_ns, float ego_speed_mps) {
    VisionLead lead;
    lead.model_fresh = model.valid != 0 && timestamp_fresh_ns(model.model_timestamp_ns, now_ns, kAlertModelTimeoutNs);
    lead.signal_valid =
        lead.model_fresh && model.lead.valid != 0 && std::isfinite(model.lead.x) && std::isfinite(model.lead.velocity);
    lead.valid = lead.model_fresh && lead_usable(model.lead);
    lead.distance_m = lead.signal_valid ? model.lead.x - kRadarToCameraDistanceM : 0.0f;
    lead.relative_speed_mps = lead.signal_valid ? model.lead.velocity - ego_speed_mps : 0.0f;
    lead.accel_mps2 = lead.signal_valid ? model.lead.acceleration : 0.0f;
    return lead;
}

float plan_way_m(const ModelState &model, int from, int to) {
    return std::hypot(model.plan[to].x - model.plan[from].x, model.plan[to].y - model.plan[from].y);
}

// 모델이 짐작한 자차 속도(m/s)
float model_ego_mps(const ModelState &model) {
    return plan_way_m(model, 0, kEgoPlanIdx) / (model_t_idx(kEgoPlanIdx) - model_t_idx(0));
}

// 모델이 본 앞차의 상대 속도(m/s). 모델은 속도를 받지 않고 영상으로 짐작하므로 자차 속도를 1~2 m/s씩 틀리고, 모델 앞차
// 속도도 같은 만큼 틀린다. 그래서 휠 속도를 빼지 않고 모델이 짐작한 자차 속도와의 비를 휠 속도에 곱한다(서 있는 앞차는 비가
// 0이라 어느 쪽이 틀려도 맞는다).
float model_relative_speed_mps(const ModelState &model, float ego_speed_mps) {
    const float guess_mps = model_ego_mps(model);
    if (!(guess_mps > kMinModelEgoMps)) return model.lead.velocity - ego_speed_mps;
    return ego_speed_mps * (model.lead.velocity / guess_mps - 1.0f);
}

// 모델이 계획한 길과 속도(follow_model_slowdown). 속도와 거리는 앞차 속도처럼 모델이 짐작한 자차 속도와의 비로 휠 속도에
// 맞춘다. 속도는 웹 BEV처럼 위치에서 구한다: ModelState에는 모델의 속도 출력이 없다.
RoadPlan observe_road_plan(const ModelState &model, bool model_fresh, float ego_speed_mps) {
    RoadPlan road;
    const float guess_mps = model_ego_mps(model);
    if (!model_fresh || !(guess_mps > kMinModelEgoMps) || !std::isfinite(ego_speed_mps)) return road;
    const float scale = ego_speed_mps / guess_mps;
    float way_m = 0.0f;
    size_t point = 0;
    for (int i = 1; i < kTrajectorySize; ++i) {
        const int next = std::min(i + 1, kTrajectorySize - 1);
        const float speed_mps = plan_way_m(model, i - 1, next) / (model_t_idx(next) - model_t_idx(i - 1));
        way_m += plan_way_m(model, i - 1, i);
        road.curvature = std::max(road.curvature, std::fabs(model.plan_yaw_rate[i]) / std::max(1.0f, speed_mps));
        if (i == kRoadSoonIdx) road.soon_mps = scale * speed_mps;
        if (i == kRoadPlanIdx[point]) {
            road.speed_mps[point] = scale * speed_mps;
            road.distance_m[point] = scale * way_m;
            ++point;
        }
    }
    road.valid = std::isfinite(way_m);  // 점 하나라도 깨지면 합이 깨진다
    return road;
}

// 비전 크루즈의 앞차. 거리는 modeld의 앞차 추적(model/lead_tracker: 모델 거리와 광류 확대율을 섞은 값)이고, 추적이 없으면
// 모델 거리다. 상대 속도는 모델의 것을 추적 쪽으로 조금(kTrackShare, kMostFromTrackMps까지) 옮긴 것이다: 추적은 멀거나 앞차가
// 바뀔 때 모델 거리가 움직이는 것을 속도로 읽는다(docs/lead-flow.md의 Which lead to trust). 쓸지 말지(확률 문턱)는 모델 앞차
// 그대로 정한다. 출발 알림은 늦으면 안 되고 정차 중 모델 앞차가 이미 고르므로 observe_vision_lead를 그대로 쓴다.
VisionLead observe_cruise_lead(VisionLead lead, const ModelState &model, float ego_speed_mps) {
    if (!lead.signal_valid) return lead;
    lead.relative_speed_mps = model_relative_speed_mps(model, ego_speed_mps);
    const LeadTrackState &track = model.lead_track;
    if (track.valid == 0 || !std::isfinite(track.distance_m) || !std::isfinite(track.relative_speed_mps)) return lead;
    lead.distance_m = track.distance_m - kRadarToCameraDistanceM;
    if (!std::isfinite(lead.relative_speed_mps)) {  // 자차 속도를 모른다
        lead.relative_speed_mps = track.relative_speed_mps;
        return lead;
    }
    lead.relative_speed_mps += clamp_float(kTrackShare * (track.relative_speed_mps - lead.relative_speed_mps),
                                           -kMostFromTrackMps, kMostFromTrackMps);
    return lead;
}

DepartureAlertInput make_alert_input(double now_s, const VehicleCanState &vehicle, const LateralControlOutput &result,
                                     const ModelState &model, bool model_updated, const VisionLead &lead,
                                     float ego_speed_mps) {
    DepartureAlertInput input;
    input.now_s = now_s;
    input.vehicle_valid = result.vehicle_fresh;
    input.gear = vehicle.gear;
    input.speed_mps = ego_speed_mps;
    input.gas_pressed = vehicle.gas_pressed;
    input.lead_updated = model_updated;
    input.lead_valid = lead.valid;
    input.lead_distance_m = lead.valid ? lead.distance_m : 0.0f;
    input.lead_relative_speed_mps = lead.valid ? lead.relative_speed_mps : 0.0f;
    input.model_updated = model_updated;
    input.model_valid = lead.model_fresh;
    input.plan_distance_m = lead.model_fresh ? model.plan[kTrajectorySize - 1].x : 0.0f;
    input.gas_press_prob = lead.model_fresh ? model.gas_press_probs[1] : 0.0f;  // 2초 뒤
    input.turn_signal_on = vehicle.left_blinker || vehicle.right_blinker;
    return input;
}

AdaptiveCruiseInput make_adaptive_input(double now_s, const VehicleCanState &vehicle,
                                        const LateralControlOutput &result, const PandaGateOutput &panda,
                                        bool model_updated, const VisionLead &lead, const RoadPlan &road,
                                        float ego_speed_kph) {
    AdaptiveCruiseInput input;
    input.now_s = now_s;
    // 속도가 낮아 조향만 쉬는 동안에도 크루즈는 앞차를 따라간다
    const bool controls = result.active || result.active_block == BlockReason::SpeedTooLow;
    input.controls_ready = controls && panda.ready && panda.controls_allowed && vehicle.has_clu11_seed;
    input.cruise_active = vehicle.cruise_active;
    input.brake_pressed = vehicle.brake_pressed;
    // 페달 메시지가 끊기면 마지막 값을 믿지 않는다: 닿은 채 끊기면 영영 올리지 않는다
    input.brake_touched = vehicle.brake_pressed ||
                          (vehicle.brake_touched && signal_time_fresh(vehicle.ahb1_time_s, now_s, kVehicleStateTimeoutS));
    input.gas_pressed = vehicle.gas_pressed;
    input.driver_accelerator_override = vehicle.driver_override != 0;
    input.speed_unit_mph = vehicle.speed_unit_mph;
    input.driver_button = vehicle.clu_button;
    input.driver_main_button = vehicle.clu_main_button;
    input.ego_speed_kph = ego_speed_kph;
    input.cluster_speed_kph = result.cluster_speed_kph;
    input.body_accel_mps2 = result.esp12_fresh ? vehicle.long_accel_mps2 : std::numeric_limits<float>::quiet_NaN();
    input.driver_set_speed_kph = cruise_set_speed_kph(vehicle);
    input.vision_lead_updated = model_updated;
    input.vision_lead_valid = lead.valid;
    input.vision_lead_distance_m = lead.distance_m;
    input.vision_lead_relative_speed_mps = lead.relative_speed_mps;
    input.vision_lead_accel_mps2 = lead.accel_mps2;
    input.road = road;
    return input;
}

// 학습 파일 내용이 마지막으로 넘긴 것과 다르면 그것을 기억하고 out에 담는다. torqued 캐시는 첫 갱신 전에는 비어 있다.
void emit_if_changed(const std::string &content, std::string *saved, std::optional<std::string> *out) {
    if (content.empty() || content == *saved) return;
    *saved = content;
    *out = content;
}

}  // namespace

// 필드 순서는 ipc_messages.h가 고정한다. timestamp_ns는 main이 찍는다.
ControlState ControlsTick::make_control_state(const DepartureAlertOutput &departure_alert, bool radar_lead_fresh,
                                              float ego_speed_kph, double now_s) const {
    const LateralControlOutput &result = last_result_;
    const LateralTarget &target = lateral_target_;
    const VehicleCanState &vehicle = vehicle_;
    const EngageEvents &events = events_;
    ControlState state;
    state.enabled = steering().enabled ? 1U : 0U;
    state.engaged = result.engaged ? 1U : 0U;
    state.active = result.active ? 1U : 0U;
    state.should_send = result.should_send ? 1U : 0U;
    state.path_usable = result.path_usable ? 1U : 0U;
    state.hud_flags = (target.uses_model_path ? kHudFlagLaneless : 0U) | (target.uses_action ? kHudFlagAction : 0U) |
                      (result.vehicle_fresh && vehicle.brake_hold ? kHudFlagBrakeHold : 0U) |
                      (result.soft_disabling ? kHudFlagSoftDisabling : 0U) |
                      (result.steer_saturated ? kHudFlagSteerSaturated : 0U) |
                      (target.lane_change_state == LaneChangeState::PreLaneChange ? kHudFlagLaneChangePending : 0U) |
                      (target.lane_change_state >= LaneChangeState::Starting ? kHudFlagLaneChanging : 0U) |
                      (target.lane_change_direction > 0 ? kHudFlagLaneChangeRight : 0U) |
                      (result.large_angle_hold ? kHudFlagSteerPaused | kHudFlagSteerPausedByDriver : 0U) |
                      (result.vehicle_fresh && brake_lights_on(vehicle, now_s) ? kHudFlagBrakeLights : 0U) |
                      (result.lat_active && target.inverse_torque_share > 0.0f ? kHudFlagLaneKeeping : 0U) |
                      (result.steering_pressed ? kHudFlagSteeringPressed : 0U) |
                      (result.lat_saturated ? kHudFlagLatSaturated : 0U) | kHudFlagLagInputs |
                      (learners_.steering_pressed() ? kHudFlagLearnerSteeringPressed : 0U) | kHudFlagLearnerInputs;
    // 켜 달라는 방향지시등(obdd가 켠다). 결합을 풀면 끈다.
    if (result.engaged && target.blinker_request != 0)
        state.hud_flags |= target.blinker_request < 0 ? kHudFlagBlinkerRequestLeft : kHudFlagBlinkerRequestRight;
    state.seeds_ready = result.seeds_ready ? 1U : 0U;
    state.vehicle_fresh = result.vehicle_fresh ? 1U : 0U;
    // 결합 중 MDPS 일시 고장(상류도 결합 중에만 경고한다)
    state.steering_fault = result.engaged && result.steer_fault ? 1U : 0U;
    state.left_blinker = vehicle.left_blinker ? 1U : 0U;
    state.right_blinker = vehicle.right_blinker ? 1U : 0U;
    state.cruise_active = vehicle.cruise_active ? 1U : 0U;
    state.gear = vehicle.gear;
    state.cluster_speed_kph = result.cluster_speed_kph;
    const float driver_set_speed_kph = cruise_set_speed_kph(vehicle);
    state.cruise_max_speed_kph =
        adaptive_cruise_.session_valid ? adaptive_cruise_.maximum_speed_kph : driver_set_speed_kph;
    state.cruise_command_speed_kph =
        adaptive_cruise_.session_valid ? adaptive_cruise_.commanded_speed_kph : driver_set_speed_kph;
    state.steering_angle_deg = vehicle.steering_angle_deg;
    state.desired_curvature = result.desired_curvature;
    state.actual_curvature = result.actual_curvature;
    state.normalized_output = result.normalized_output;
    state.desired_torque = result.desired_torque;
    state.apply_torque = result.apply_torque;
    state.steer_torque_limit = steering().steer_torque_max;
    state.driver_torque = vehicle.driver_torque;
    state.desire = static_cast<uint32_t>(target.desire);
    // 새 스냅샷(0으로 채워짐)이라 끝의 NUL은 그대로다. 매 틱 snprintf보다 싸다.
    std::strncpy(state.active_block, block_reason_name(result.active_block), sizeof(state.active_block) - 1);
    state.radar_lead_valid = radar_lead_fresh && vehicle.radar_lead_valid ? 1U : 0U;
    state.radar_lead_distance_m = vehicle.radar_lead_distance_m;
    state.radar_lead_relative_speed_mps = vehicle.radar_lead_relative_speed_mps;
    state.departure_alert_type = static_cast<uint32_t>(departure_alert.type);
    state.departure_alert_event_id = departure_alert.event_id;
    state.green_light_alert_armed = departure_alert.green_light_armed ? 1U : 0U;
    state.tpms_valid = tpms_state_fresh(vehicle, now_s) ? 1U : 0U;
    state.tpms_unit = static_cast<uint32_t>(vehicle.tpms_unit);
    state.tpms_pressure_fl = vehicle.tpms_pressure_fl;
    state.tpms_pressure_fr = vehicle.tpms_pressure_fr;
    state.tpms_pressure_rl = vehicle.tpms_pressure_rl;
    state.tpms_pressure_rr = vehicle.tpms_pressure_rr;
    state.tpms_warning = vehicle.tpms_warning ? 1U : 0U;
    state.engage_event_id = events.engage_id;
    state.disengage_event_id = events.disengage_id;
    state.engage_reject_event_id = events.reject_id;
    std::memcpy(state.engage_reject_block, events.reject_block, sizeof(state.engage_reject_block));
    state.ego_speed_kph = ego_speed_kph;
    return state;
}

// 결합·해제·거부 이벤트 id를 올리고 결합·활성 전이를 로그에 남긴다.
void ControlsTick::update_events(const PathHoldOutput &held, uint64_t now_ns) {
    const LateralControlOutput &result = last_result_;
    const VehicleCanState &vehicle = vehicle_;
    const PandaGateOutput &panda = panda_;
    const PandaState &panda_state = panda_state_;
    const ModelState &model = model_;
    EngageEvents &e = events_;
    if (result.engage_rejected) {
        ++e.reject_id;
        // 녹화 바이트가 직전 이름의 꼬리를 남기지 않게 비우고 쓴다
        std::memset(e.reject_block, 0, sizeof(e.reject_block));
        std::snprintf(e.reject_block, sizeof(e.reject_block), "%s", block_reason_name(result.active_block));
        std::fprintf(stderr, "controlsd: engage rejected block=%s event=%u\n", e.reject_block, e.reject_id);
    } else if (e.have_previous && result.engaged != e.previous_engaged) {
        ++(result.engaged ? e.engage_id : e.disengage_id);
        std::fprintf(stderr,
                     "controlsd: engaged transition %u->%u "
                     "active=%u block=%s button=%d gear=%d "
                     "panda=%u/%u\n",
                     e.previous_engaged ? 1U : 0U, result.engaged ? 1U : 0U, result.active ? 1U : 0U,
                     block_reason_name(result.active_block), vehicle.clu_button, vehicle.gear, panda.ready ? 1U : 0U,
                     panda.controls_allowed ? 1U : 0U);
    }
    if (e.have_previous && result.active != e.previous_active) {
        std::fprintf(stderr,
                     "controlsd: active transition %u->%u "
                     "engaged=%u block=%s raw=%s rawPoints=%d rawReachM=%.1f "
                     "pathPoints=%d hold=%u modelAgeMs=%llu panda=%u/%u "
                     "state=%u/%u/%u/%u safety=%u:%u hb=%u fresh=%u\n",
                     e.previous_active ? 1U : 0U, result.active ? 1U : 0U, result.engaged ? 1U : 0U,
                     block_reason_name(result.active_block),
                     held.raw.usable_for_steering ? "none"
                     : held.raw.model_lost        ? "model_stale"
                                                  : "path_invalid",
                     held.raw.point_count, static_cast<double>(held.raw.reach_m), held.path.point_count,
                     held.hold_applied ? 1U : 0U,
                     model.model_timestamp_ns != 0 && now_ns >= model.model_timestamp_ns
                         ? static_cast<unsigned long long>((now_ns - model.model_timestamp_ns) / 1'000'000ULL)
                         : 0ULL,
                     panda.ready ? 1U : 0U, panda.controls_allowed ? 1U : 0U, panda_state.connected,
                     panda_state.comms_healthy, panda_state.tx_enabled, panda_state.controls_allowed,
                     panda_state.safety_mode, panda_state.safety_param, panda_state.heartbeat_lost,
                     panda.state_fresh ? 1U : 0U);
    }
    e.previous_engaged = result.engaged;
    e.previous_active = result.active;
    e.have_previous = true;
}

LearnerState ControlsTick::make_learner_state() const {
    const LateralLearners &learners = learners_;
    const VehicleParams &v = learners.vehicle_params();
    const TorqueParams &t = learners.torque_params();
    const LiveLateralParams live = controller_.live_params();
    LearnerState state;
    state.flags = (v.inputs_ok ? kLearnerVehicleInputsOk : 0U) | (v.valid ? kLearnerVehicleValid : 0U) |
                  (v.sensor_valid ? kLearnerSensorValid : 0U) | (v.steer_ratio_valid ? kLearnerSteerRatioValid : 0U) |
                  (v.stiffness_factor_valid ? kLearnerStiffnessValid : 0U) |
                  (v.angle_offset_average_valid ? kLearnerOffsetAverageValid : 0U) |
                  (v.angle_offset_valid ? kLearnerOffsetValid : 0U) | (t.inputs_ok ? kLearnerTorqueInputsOk : 0U) |
                  (t.valid ? kLearnerTorqueValid : 0U) | (live.vehicle_learned ? kLearnerUseVehicle : 0U) |
                  (live.torque_learned ? kLearnerUseTorque : 0U) |
                  (learners.vehicle_restored() ? kLearnerVehicleRestored : 0U) |
                  (learners.torque_restore_status() == TorqueRestore::Restored ? kLearnerTorqueRestored : 0U) |
                  (controller_.live_delay_in_use() ? kLearnerUseDelay : 0U) |
                  (learners.localizer_inputs() ? kLearnerLocalizerInputs : 0U);
    state.steer_ratio = static_cast<float>(v.steer_ratio);
    state.stiffness_factor = static_cast<float>(v.stiffness_factor);
    state.roll_rad = static_cast<float>(v.roll_rad);
    state.angle_offset_average_deg = static_cast<float>(v.angle_offset_average_deg);
    state.angle_offset_deg = static_cast<float>(v.angle_offset_deg);
    state.steer_ratio_std = static_cast<float>(v.steer_ratio_std);
    state.stiffness_factor_std = static_cast<float>(v.stiffness_factor_std);
    state.angle_offset_average_std = static_cast<float>(v.angle_offset_average_std);
    state.angle_offset_fast_std = static_cast<float>(v.angle_offset_fast_std);
    state.yaw_bias_rad_s = static_cast<float>(learners.yaw_bias_rad_s());
    state.lat_accel_factor_raw = static_cast<float>(t.lat_accel_factor_raw);
    state.lat_accel_offset_raw = static_cast<float>(t.lat_accel_offset_raw);
    state.friction_raw = static_cast<float>(t.friction_raw);
    state.lat_accel_factor = static_cast<float>(t.lat_accel_factor);
    state.lat_accel_offset = static_cast<float>(t.lat_accel_offset);
    state.friction = static_cast<float>(t.friction);
    state.decay = static_cast<float>(t.decay);
    state.max_resets = static_cast<float>(t.max_resets);
    state.total_bucket_points = t.total_bucket_points;
    state.cal_perc = t.cal_perc;
    state.prior_steer_ratio = static_cast<float>(learners.prior_steer_ratio());
    state.prior_lat_accel_factor = static_cast<float>(learners.torque_estimator().tuning().lat_accel_factor);
    state.prior_friction = static_cast<float>(learners.torque_estimator().tuning().friction);
    for (int i = 0; i < TorqueEstimator::kBuckets; ++i)
        state.bucket_points[i] = static_cast<int16_t>(learners.torque_estimator().bucket_size(i));
    state.plan_delay_s = controller_.plan_delay_s();
    return state;
}

ControlsTick::ControlsTick(const ControlParams &params, bool force_engaged, const std::string &vehicle_learn_json,
                           const std::string &torque_learn_cache)
    : planner_(params.steering),
      controller_(LateralControllerConfig{force_engaged, params.steering}),
      learners_(params.steering, vehicle_learn_json, torque_learn_cache),
      adaptive_cruise_controller_(params.cruise),
      saved_vehicle_data_(vehicle_learn_json),
      saved_torque_data_(torque_learn_cache) {}

void ControlsTick::update_params(const ControlParams &params) {
    controller_.update_params(params.steering);
    planner_.update_params(params.steering);
    adaptive_cruise_controller_.update_params(params.cruise);
}

bool ControlsTick::on_can_batch(const CanBatch &batch, uint64_t now_ns, double now_s) {
    if (!can_batch_is_fresh(batch, now_ns, kMaxCanRxAgeNs)) return false;
    apply_can_batch(batch, now_s, &vehicle_);
    return true;
}

void ControlsTick::on_model(const ModelState &model) {
    // 깨진 프레임은 오지 않은 것이다: 직전 계획으로 이어 가고, 계속되면 모델이 끊긴 것이 된다
    if (!readable(model)) {
        std::fprintf(stderr, "controlsd: model frame with a broken value, dropped (%llu so far)\n",
                     static_cast<unsigned long long>(++broken_models_));
        return;
    }
    model_ = model;
    model_updated_ = true;
    // 상류 플래너처럼 거른 vEgo를 준다(직전 틱 값). 휠 속도가 낡았으면 0이다. 결과는 이번 틱 update가 쓴다.
    LateralPlannerInput planner_in;
    planner_in.v_ego = std::max(0.0f, last_result_.control_speed_kph / 3.6f);
    planner_in.measured_curvature = last_result_.actual_curvature;
    planner_in.yaw_curvature = last_result_.actual_curvature_yaw;
    planner_in.desired_curvature = last_result_.desired_curvature;
    planner_in.lat_active = last_result_.lat_active;
    planner_in.steering_pressed = last_result_.steering_pressed;
    planner_in.lane_change_request = std::exchange(lane_change_request_, 0);
    lateral_target_ = planner_.update(model_, vehicle_, planner_in);
}

void ControlsTick::on_localization(const LocalizationRead &localization, double now_s) {
    // lagd(locationd) 추정 지연. 확정(5블록)인 값을 쓴다. 상류처럼 locationd가 멈춰도 마지막 값을 쓴다.
    if (!localization.open) {
        learners_.set_localizer(false, LocalizerSample{});
        return;
    }
    // 읽기가 쓰기와 겹쳐 실패한 틱은 상류 SubMaster처럼 마지막으로 온전히 읽은 상태를 쓴다. 그 틱에 lagd
    // 지연을 버리면 토크 요청 버퍼를 읽는 위치가 바뀌어 보낸 토크가 튄다.
    if (localization.read) {
        localization_ = localization.state;
        localization_seen_ = true;
    }
    if (!localization_seen_) return;
    const LocalizationState &state = localization_;
    controller_.set_live_delay(state.lateral_delay_s,
                               state.lag_status == static_cast<uint32_t>(LateralLagStatus::Estimated));
    // 상류 paramsd·torqued 입력(localizer_sample_from). 표본 시각은 학습기 시계(now_s)로
    // 옮긴다. 새로 읽은 틱에만 넘기고, 못 읽은 틱은 학습기가 직전 표본을 그대로 쓴다.
    if (localization.read) {
        const double age_s =
            static_cast<double>(static_cast<int64_t>(localization.read_ns - state.timestamp_ns)) * 1e-9;
        LocalizerSample sample;
        const bool use = localizer_sample_from(state, age_s, now_s - age_s, &sample);
        learners_.set_localizer(use, sample);
    }
}

ControlState ControlsTick::update(double now_s, uint64_t now_ns) {
    panda_ = panda_gate_.update(panda_state_, now_ns, controller_.config().force_engaged);
    const PathHoldOutput held = path_gate_.update(model_, now_ns, kModelTimeoutNs);
    const int frame = control_frame_++;
    last_result_ = controller_.update(held.path, lateral_target_, vehicle_, now_s, frame, panda_, now_ns);
    update_events(held, now_ns);

    const bool radar_lead_fresh = signal_time_fresh(vehicle_.scc11_time_s, now_s, kRadarLeadTimeoutS);
    // 크루즈·출발 알림·발행 속도(modeld 보정, locationd도 읽는다)도 컨트롤러가 거른 vEgo를 쓴다. 휠 속도가
    // kVehicleStateTimeoutS(0.5 s)보다 낡으면 NaN이다.
    const float ego_speed_kph = last_result_.control_speed_kph;
    const float ego_speed_mps = ego_speed_kph / 3.6f;
    const VisionLead lead = observe_vision_lead(model_, now_ns, ego_speed_mps);
    alert_input_ = make_alert_input(now_s, vehicle_, last_result_, model_, model_updated_, lead, ego_speed_mps);
    cruise_input_ = make_adaptive_input(now_s, vehicle_, last_result_, panda_, model_updated_,
                                        observe_cruise_lead(lead, model_, ego_speed_mps),
                                        observe_road_plan(model_, lead.model_fresh, ego_speed_mps), ego_speed_kph);
    adaptive_cruise_ = adaptive_cruise_controller_.update(cruise_input_);

    if (adaptive_cruise_.command_button != 0) {
        last_result_.frames.push_back(
            create_cruise_button_frame(decode_clu11(vehicle_.clu11_seed), adaptive_cruise_.command_button, frame));
        last_result_.should_send = true;
    }

    const DepartureAlertOutput departure_alert = departure_alert_detector_.update(alert_input_);
    if (departure_alert.event_id != 0 && departure_alert.event_id != last_logged_alert_event_id_) {
        last_logged_alert_event_id_ = departure_alert.event_id;
        std::fprintf(stderr,
                     "controlsd: departure alert=%s event=%u "
                     "visionLead=%.1fm rel=%.1fm/s p=%.2f plan=%.1fm gas2=%.2f\n",
                     departure_alert_name(departure_alert.type), departure_alert.event_id, alert_input_.lead_distance_m,
                     alert_input_.lead_relative_speed_mps, model_.lead.probability, alert_input_.plan_distance_m,
                     alert_input_.gas_press_prob);
    }
    // 유한하지 않은 입력으로 토크를 0으로 낸 틱이 늘면 한 번 남긴다(원인은 학습값·모델·차량 상태 쪽에 있다)
    const uint64_t nonfinite = controller_.torque_nonfinite_ticks();
    if (nonfinite != logged_nonfinite_ticks_) {
        std::fprintf(stderr, "controlsd: non-finite torque input, torque 0 (%llu ticks so far)\n",
                     static_cast<unsigned long long>(nonfinite));
        logged_nonfinite_ticks_ = nonfinite;
    }
    model_updated_ = false;
    return make_control_state(departure_alert, radar_lead_fresh, ego_speed_kph, now_s);
}

LearnerOutput ControlsTick::update_learners(double now_s) {
    // 학습기는 이번 틱에 실제로 보낸 토크로 갱신하고, 컨트롤러는 다음 틱에 쓴다. torqued 지연은
    // 컨트롤러와 같은 조향 지연(상류는 lateralDelay). 조향 여부는 상류 latActive다: MDPS 일시 고장·정차·큰 조향각
    // 요청 끔 동안의 점은 torqued가 거른다.
    learners_.set_lateral_delay(controller_.plan_delay_s());
    learners_.update(vehicle_, now_s, last_result_.vehicle_fresh, last_result_.esp12_fresh,
                     last_result_.control_speed_kph / 3.6f, last_result_.lat_active, last_result_.apply_torque);
    controller_.set_live_params(learners_.live(), learners_.vehicle_valid());
    controller_.set_calibration_status(static_cast<CalibrationStatus>(model_.calibration.status));
    LearnerOutput out;
    if (learners_.vehicle_persist_due()) {
        emit_if_changed(learners_.vehicle_persist_data(), &saved_vehicle_data_, &out.vehicle_persist_data);
        const VehicleParams &v = learners_.vehicle_params();
        const TorqueParams &t = learners_.torque_params();
        std::fprintf(stderr,
                     "controlsd: learners sr=%.2f stiffness=%.2f offset=%.2f/%.2f "
                     "roll=%.2f valid=%d | torque points=%d cal=%d%% factor=%.2f/%.2f "
                     "offset=%.3f friction=%.3f/%.3f valid=%d\n",
                     v.steer_ratio, v.stiffness_factor, v.angle_offset_average_deg, v.angle_offset_deg,
                     v.roll_rad * 57.29577951308232, v.valid ? 1 : 0, t.total_bucket_points, t.cal_perc,
                     t.lat_accel_factor_raw, t.lat_accel_factor, t.lat_accel_offset, t.friction_raw, t.friction,
                     t.valid ? 1 : 0);
    }
    if (learners_.torque_persist_due())
        emit_if_changed(learners_.torque_persist_data(), &saved_torque_data_, &out.torque_persist_data);
    if (learners_.vehicle_published()) out.learner_state = make_learner_state();
    return out;
}

LearnerOutput ControlsTick::final_learner_outputs() {
    LearnerOutput out;
    emit_if_changed(learners_.vehicle_persist_data(), &saved_vehicle_data_, &out.vehicle_persist_data);
    emit_if_changed(learners_.torque_persist_data(), &saved_torque_data_, &out.torque_persist_data);
    return out;
}
