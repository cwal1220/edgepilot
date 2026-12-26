#include "controls/lateral_torque.h"

#include <algorithm>
#include <cmath>

#include "car/car_specs.h"
#include "car/hyundai_can.h"
#include "common/utils_math.h"
#include "common/utils_time.h"  // kDtCtrlF
#include "controls/drive_helpers.h"

namespace {

constexpr float kFrictionThreshold = 0.2f;
// 저크 선행 마찰: 0.19s 앞의 요청 저크를 1.2Hz LP로 걸러 미리 반영한다.
constexpr int kJerkLookaheadFrames = 19;
constexpr float kJerkGain = 0.3f;
constexpr float kJerkFilterAlpha = 1.0f / (1.0f + 1.0f / (2.0f * kPiF * 1.2f * kDtCtrlF));
// openpilot INTERP_SPEEDS. 저속 이득은 이 곡선이 담당하고 LOW_SPEED_Y 곡률항은
// 쓰지 않는다(상류 PR #36364). 마지막 점만 파라미터(torque_kp)다.
constexpr float kKpSpeedsMps[] = {1.0f, 1.5f, 2.0f, 3.0f, 5.0f, 7.5f, 10.0f, 15.0f, 30.0f};
constexpr float kKpValues[] = {250.0f, 120.0f, 65.0f, 30.0f, 11.5f, 5.5f, 3.5f, 2.0f};
// 저속 떨림 대책. 20~50 km/h 직선에서 핸들이 약 2 Hz로 떨렸다: 요청 곡률은 평평한데 P항과 마찰 보상이 조향각을
// 되밀고, 그 요청이 토크 변화율 한계(3/7)에 걸려 늦게 나가 루프가 스스로 돈다. 핸들이 가벼운 저속일수록 루프 이득이
// 크다. 마찰 보상 deadzone과 직선 이득 배율을 저속에만 건다(params/README.md의 Low-speed wheel shake).
// 조향각 deadzone은 횡가속으로 v^2에 비례해 커진다. 그대로 두면 80 km/h 위에서 마찰 보상의 90%가 사라지므로
// 40 km/h부터 줄여 60 km/h에서 끈다.
constexpr float kDeadzoneFullSpeedMps = 40.0f / 3.6f;
constexpr float kDeadzoneOffSpeedMps = 60.0f / 3.6f;
// 직선 이득 배율은 10 m/s까지 다 쓰고 15 m/s에서 1로 돌린다.
constexpr float kStraightKpFullSpeedMps = 10.0f;
constexpr float kStraightKpOffSpeedMps = 15.0f;
// 요청 곡률(지금 요청과 지연 비교 대상 중 큰 쪽)이 이보다 작으면 직선, kTurnCurvature 위면 회전이라 배율이 1이다.
// 저속 회전은 P항이 토크 대부분을 낸다(10~30 km/h 회전에서 |P| 평균 312~646, FF 78~103).
constexpr float kStraightCurvature = 0.003f;
constexpr float kTurnCurvature = 0.008f;
constexpr float kGravity = 9.81f;

// 차로 유지 법칙의 토크(inverse_torque)가 되돌리는 핸들 플랜트. 토크 384(raw)가 만드는 조향각의 횡가속(m/s²)은 속도에
// 따라 다르고, 도로 기울기의 0.71배와 -0.11 m/s²가 더해지며, 마찰은 횡가속의 25 %와 토크 3이다(2026-12-24 녹화에서
// 쟀다, docs/lateral-control.md의 Lane keeping law). 힘은 잰 것의 0.84배로 본다: 법칙과 함께 맞춘 값이다.
float plant_lat_accel(float speed_mps) {
    return 0.84f * interp(speed_mps * 3.6f, {28.0f, 40.0f, 50.0f, 60.0f, 70.0f, 80.0f, 90.0f, 99.0f, 115.0f},
                          {1.8f, 2.6f, 3.4f, 3.6f, 3.8f, 3.9f, 4.3f, 4.5f, 4.9f});
}
constexpr float kPlantRoll = 0.71f;
constexpr float kPlantOffset = -0.11f;
constexpr float kPlantFrictionShare = 0.25f;
constexpr float kPlantFrictionTorque = 3.0f / static_cast<float>(kHyundaiSteerMax);

// inverse_torque의 이득. 저속과 고속 벌을 lane_keeping_high_speed_share로 섞는다. 저속의 kp가 2를 넘으면 요철 뒤에
// 핸들이 2~3 Hz로 떤다(docs/lateral-control.md의 Lane keeping law).
struct InverseGains {
    float kp;        // 오차 이득
    float ki;        // 적분 이득(1/s)
    float lead_s;    // 미리 더하는 핸들의 늦음(s)
    float friction;  // 미리 더하는 마찰의 몫
    float p_limit;   // 비례항의 한계(m/s²). 운전자의 손과 싸우지 않게 한다
};
constexpr InverseGains kInverseLowSpeed = {1.74f, 0.07f, 0.177f, 0.58f, 0.42f};
constexpr InverseGains kInverseHighSpeed = {3.8f, 0.22f, 0.15f, 0.22f, 0.75f};
constexpr float kInverseSlopeFilterS = 0.015f;      // 요청 기울기의 저역통과(s)
constexpr float kInverseFrictionSlope = 0.2f;       // 마찰을 다 더하는 요청 기울기(m/s³)
constexpr int kInverseCompareTicks = 8;             // 지금 핸들과 비교하는 요청의 나이(틱)
constexpr float kInverseIntegralErrorLimit = 0.3f;  // 적분기가 보는 오차의 한계(m/s²)
constexpr float kInverseIntegralLimit = 0.6f;       // 적분항의 한계(m/s²)
// PID와 역의 적분항은 상대가 조향하는 몫만큼 나가는 토크를 이 시정수(s)로 따라간다. PID는 천천히 따라간다: 2초로 두면
// 커브로 들어갈 때의 토크까지 쌓여, 돌려받은 뒤 차를 옆으로 민다(docs/lateral-control.md의 Lane keeping law).
constexpr float kInverseFollowS = 0.5f;
constexpr float kPidFollowS = 30.0f;

InverseGains inverse_gains(float speed_mps) {
    const float high = lane_keeping_high_speed_share(speed_mps);
    const auto mix = [high](float low_speed, float high_speed) { return low_speed + high * (high_speed - low_speed); };
    const InverseGains &a = kInverseLowSpeed, &b = kInverseHighSpeed;
    return {mix(a.kp, b.kp), mix(a.ki, b.ki), mix(a.lead_s, b.lead_s), mix(a.friction, b.friction),
            mix(a.p_limit, b.p_limit)};
}

// openpilot KP_INTERP. 마지막 점만 파라미터라 interp를 펼쳐 쓴다.
float scheduled_kp(float speed_mps, float kp_top) {
    constexpr int n = static_cast<int>(sizeof(kKpSpeedsMps) / sizeof(kKpSpeedsMps[0]));
    if (speed_mps <= kKpSpeedsMps[0]) return kKpValues[0];
    if (speed_mps >= kKpSpeedsMps[n - 1]) return kp_top;
    for (int i = 1; i < n; ++i) {
        if (speed_mps <= kKpSpeedsMps[i]) {
            const float hi_y = i == n - 1 ? kp_top : kKpValues[i];
            const float p = (speed_mps - kKpSpeedsMps[i - 1]) / (kKpSpeedsMps[i] - kKpSpeedsMps[i - 1]);
            return kKpValues[i - 1] + p * (hi_y - kKpValues[i - 1]);
        }
    }
    return kp_top;
}

float apply_deadzone(float error, float deadzone) {
    if (error > deadzone) return error - deadzone;
    if (error < -deadzone) return error + deadzone;
    return 0.0f;
}

}  // namespace

float torque_output_limit(const SteeringParams &params) {
    // steer_torque_max는 로더가 100~384로 자른다
    return static_cast<float>(params.steer_torque_max) / static_cast<float>(kHyundaiSteerMax);
}

// openpilot LatControlTorque와 같은 형태로 조향 토크를 계산한다.
int TorqueController::update(const Input &in, const SteeringParams &params) {
    const float speed_mps = in.speed_mps;
    const LiveLateralParams &live = in.live;
    const VehicleModel model = VehicleModel::make(params, live);
    const float actual_curvature =
        estimate_actual_curvature(speed_mps, in.steering_angle_deg, model, in.yaw_rate_rad_s, in.yaw_rate_valid);

    const float speed_sq = speed_mps * speed_mps;
    const float desired_lat_accel = in.desired_curvature * speed_sq;
    const float actual_lat_accel = actual_curvature * speed_sq;
    // 버퍼/저크 필터는 active와 무관하게 매 프레임 갱신한다. inactive에서
    // 얼리면 다시 결합한 뒤 첫 delay 구간에 낡은 요청과 비교되어 토크가 튄다.
    request_head_ = (request_head_ + 1) % kRequestBufferLen;
    lat_accel_request_[request_head_] = std::isfinite(desired_lat_accel) ? desired_lat_accel : 0.0f;
    // 상류: delay_frames = int(clip(lat_delay / dt + 1, 1, buffer_len))
    const int delay_frames = clamp_int(static_cast<int>(in.lat_delay_s / kDtCtrlF) + 1, 1, kRequestBufferLen);
    const float expected_lat_accel = request_before(delay_frames - 1);

    const int lookahead_back = clamp_int(delay_frames - 1 - kJerkLookaheadFrames, 1, kRequestBufferLen - 2);
    const float raw_jerk =
        (request_before(lookahead_back - 1) - request_before(lookahead_back + 1)) / (2.0f * kDtCtrlF);
    jerk_filtered_ += kJerkFilterAlpha * (raw_jerk - jerk_filtered_);

    // 오차는 횡가속도만으로 낸다. 저속 보강은 LOW_SPEED_Y 곡률항이 아니라
    // 속도별 비례 이득이 맡는다(openpilot PR #36364).
    const float setpoint = expected_lat_accel;
    const float measurement = actual_lat_accel;
    const float error = setpoint - measurement;
    actual_curvature_ = actual_curvature;
    error_ = error;

    if (!in.active) {  // 비활성(컨트롤러를 끈 것 포함)
        // 상류(#24606)는 적분기를 지우지 않지만 여기서는 지운다. 남긴 적분이 정차 뒤 출발에서 차선 중심 오차를 키웠다
        // (docs/lateral-control.md의 Integrator).
        p_ = i_ = f_ = 0.0f;
        normalized_output_ = 0.0f;
        feedforward_ = 0.0f;
        active_ticks_ = 0;
        ignores_error_ = true;
        inverse_i_ = 0.0f;
        return 0;
    }
    // 조향을 다시 시작한 뒤 지연 틱 수 동안 비교 대상은 쉬는 동안 버퍼에 넣은 요청(측정 곡률, LateralController)이라
    // 조향의 응답이 아니다. 그 오차는 쓰지 않고 피드포워드만 낸다(P·I·마찰 0). 85도 일시정지가 15도에서 풀릴 때 비교
    // 대상은 조금 전 핸들이 약 45도였을 때의 곡률이라, 계획은 직진인데 P가 회전 쪽으로 밀었다(운전자는 반대로 잡고
    // 있었다. params/README.md의 Steering angle and LKAS fault protection).
    if (active_ticks_ < kRequestBufferLen) ++active_ticks_;
    ignores_error_ = active_ticks_ < delay_frames;
    const float control_error = ignores_error_ ? 0.0f : error;

    // 상류처럼 deadzone 조향각을 차량 모델 곡률(학습 SR·강성)로 바꿔 횡가속으로 쓴다. 저속에만 건다(속도가 NaN이면
    // interp가 0을 준다). 상류 apply_center_deadzone은 안쪽만 0으로 하고 밖은 그대로 두지만, 여기는 밖에서 deadzone만큼
    // 줄여(apply_deadzone) 경계에서 마찰 보상이 끊기지 않는다.
    const float deadzone_deg = params.steering_angle_deadzone_deg *
                               interp(speed_mps, {kDeadzoneFullSpeedMps, kDeadzoneOffSpeedMps}, {1.0f, 0.0f});
    const float curvature_deadzone =
        deadzone_deg > 0.0f ? std::fabs(model.curvature(deg_to_rad(deadzone_deg), speed_mps)) : 0.0f;
    const float lat_accel_deadzone = curvature_deadzone * speed_sq;

    const TorqueTuning tuning = torque_tuning(params, live);
    float feedforward = desired_lat_accel;
    // 상수 편향(offset)은 FF에서 뺀다. bank = -g*sin(도로기울기)이므로
    // 중력의 횡가속 기여(-bank)를 빼려면 bank를 더한다 (2026-08-30 부호 수정)
    feedforward -= tuning.lat_accel_offset;
    // 학습 롤을 쓰면 상류처럼 roll·g를 빼고, 같은 몫인 편향 추정은 쓰지 않는다
    if (live.vehicle_learned)
        feedforward -= live.roll_rad * kGravity;
    else if (params.live_bank_compensation)
        feedforward += in.road_bank_lat_accel;
    // opendbc get_friction: 토크 공간 마찰 계수를 latAccelFactor로 횡가속 공간에 옮긴다
    const float friction = tuning.friction * tuning.lat_accel_factor;
    feedforward += interp(apply_deadzone(control_error + kJerkGain * jerk_filtered_, lat_accel_deadzone),
                          {-kFrictionThreshold, kFrictionThreshold}, {-friction, friction});

    // 저속 직선에서만 비례 이득을 torque_straight_kp_scale배로 낮춘다. 회전 진입은 지금 요청이, 회전 탈출은 지연
    // 비교 대상이 곡률을 들고 있어 회전 내내 원래 이득이다.
    const float request_curvature =
        std::max(std::fabs(in.desired_curvature), std::fabs(expected_lat_accel) / std::max(speed_sq, 1.0f));
    const float straight = interp(request_curvature, {kStraightCurvature, kTurnCurvature}, {1.0f, 0.0f}) *
                           interp(speed_mps, {kStraightKpFullSpeedMps, kStraightKpOffSpeedMps}, {1.0f, 0.0f});
    const float kp =
        scheduled_kp(speed_mps, params.torque_kp) * (1.0f - (1.0f - params.torque_straight_kp_scale) * straight);

    const bool freeze_integrator = in.steer_limited_by_safety || in.steering_pressed || speed_mps < 5.0f;
    // 상류 controlsd처럼 유한하지 않은 값은 0 토크로 바꾼다. clamp_float는 NaN을 하한으로 돌려주므로 그대로 두면
    // 한쪽 최대 토크(kHyundaiSteerMax)가 나간다. NaN이 적분기에 남지 않게 PID 상태도 지운다.
    if (!std::isfinite(error) || !std::isfinite(feedforward) || !std::isfinite(kp) ||
        !std::isfinite(tuning.lat_accel_factor) || tuning.lat_accel_factor <= 0.0f) {
        ++nonfinite_ticks_;
        p_ = i_ = f_ = 0.0f;
        normalized_output_ = 0.0f;
        feedforward_ = 0.0f;
        return 0;
    }
    // 출력과 적분기는 MDPS가 실제로 따르는 토크(steer_torque_max)에서 묶는다. 정규화는 384 기준 그대로라 한계는
    // 1 이하다(torque_output_limit).
    const float output_limit = torque_output_limit(params);
    const float accel_limit = tuning.lat_accel_factor * output_limit;
    const float pid_i = i_;
    const float output_lat_accel =
        pid_update(control_error, feedforward, freeze_integrator, kp, params.torque_ki, accel_limit);
    // opendbc torque_from_lateral_accel_linear
    const float pid_torque = output_lat_accel / tuning.lat_accel_factor;
    float output_torque = pid_torque;
    // 끈 뒤에도 돌려주는 동안(몫이 남아 있는 동안)은 섞는다
    const float share = in.lane_keeping_share;
    if (params.lane_keeping_law || share > 0.0f) {
        const float inverse = inverse_torque(in, params, actual_lat_accel, freeze_integrator, output_limit, pid_torque);
        output_torque += share * (inverse - pid_torque);
        // PID는 자기 몫만큼만 스스로 적분한다. 법칙의 몫까지 적분하면 자신이 지우지 못하는 오차가 쌓인다
        if (share > 0.0f)
            i_ = clamp_float(
                pid_i + (1.0f - share) * (i_ - pid_i) +
                    kDtCtrlF / (kPidFollowS + kDtCtrlF) * (output_torque - pid_torque) * tuning.lat_accel_factor,
                -accel_limit, accel_limit);
    }

    normalized_output_ =
        clamp_float(static_cast<float>(kTorqueOutputSign) * output_torque, -output_limit, output_limit);
    feedforward_ = feedforward;
    // 상류 carcontroller int(round(torque * STEER_MAX)): 파이썬 round는 반올림 짝수다
    return static_cast<int>(std::nearbyint(normalized_output_ * static_cast<float>(kHyundaiSteerMax)));
}

float TorqueController::inverse_torque(const Input &in, const SteeringParams &params, float actual_lat_accel,
                                       bool freeze_integrator, float limit, float pid_torque) {
    const InverseGains gains = inverse_gains(in.speed_mps);
    const float plant = plant_lat_accel(in.speed_mps);
    const float slope = (request_before(0) - request_before(2)) / (2.0f * kDtCtrlF);
    inverse_slope_ += kDtCtrlF / (kInverseSlopeFilterS + kDtCtrlF) * (slope - inverse_slope_);
    const float road_lat_accel = in.live.vehicle_learned         ? in.live.roll_rad * kGravity
                                 : params.live_bank_compensation ? -in.road_bank_lat_accel
                                                                 : 0.0f;
    const float load = request_before(0) - kPlantRoll * road_lat_accel - kPlantOffset;
    const float friction = (kPlantFrictionShare * std::fabs(load) + kPlantFrictionTorque * plant) * gains.friction *
                           clamp_float(inverse_slope_ / kInverseFrictionSlope, -1.0f, 1.0f);
    const float feedforward = load + gains.lead_s * inverse_slope_ + friction;
    const float error = ignores_error_ ? 0.0f : request_before(kInverseCompareTicks) - actual_lat_accel;
    if (!freeze_integrator) {
        const float seen = clamp_float(error, -kInverseIntegralErrorLimit, kInverseIntegralErrorLimit);
        inverse_i_ =
            clamp_float(inverse_i_ + gains.ki * kDtCtrlF * seen, -kInverseIntegralLimit, kInverseIntegralLimit);
    }
    const float correction = clamp_float(gains.kp * error, -gains.p_limit, gains.p_limit) + inverse_i_;
    const float torque = clamp_float((feedforward + correction) / plant, -limit, limit);
    // PID의 몫만큼 그 토크를 따라가, 넘겨받는 순간 토크가 뛰지 않는다
    inverse_i_ = clamp_float(inverse_i_ + kDtCtrlF / (kInverseFollowS + kDtCtrlF) * (1.0f - in.lane_keeping_share) *
                                              (pid_torque - torque) * plant,
                             -kInverseIntegralLimit, kInverseIntegralLimit);
    return torque;
}

// 상류 VM.update_params(max(x, 0.1), max(sr, 0.1)). 강성 배율은 타이어 계수에 곱해진다.
VehicleModel VehicleModel::make(const SteeringParams &params, const LiveLateralParams &live) {
    VehicleModel model;
    const float tire_stiffness_factor = live.vehicle_learned
                                            ? params.tire_stiffness_factor * std::max(live.stiffness_factor, 0.1f)
                                            : params.tire_stiffness_factor;
    model.steer_ratio = live.vehicle_learned ? std::max(live.steer_ratio, 0.1f) : params.steer_ratio;
    model.angle_offset_deg = live.vehicle_learned ? live.angle_offset_deg : params.angle_offset_deg;
    model.use_roll = live.vehicle_learned;
    model.roll_rad = live.roll_rad;
    constexpr float center_to_rear = kWheelbaseM - kCenterToFrontM;
    const auto stiffness = scale_tire_stiffness_per_mass(kWheelbaseM, kCenterToFrontM, tire_stiffness_factor);
    // 앞뒤 강성이 양수라 slip factor는 늘 음수다(아래 분모들이 0에 가까워지지 않는다)
    model.slip_factor = (stiffness.first * kCenterToFrontM - stiffness.second * center_to_rear) /
                        (kWheelbaseM * kWheelbaseM * stiffness.first * stiffness.second);
    return model;
}

float VehicleModel::curvature(float steering_angle_rad, float speed_mps) const {
    const float denom = 1.0f - slip_factor * speed_mps * speed_mps;
    // 상류 curvature_factor의 (1 - steerRatioRear)는 1이다: 후륜 조향이 있는 차를 다루지 않는다(상류도 모두 0)
    const float curvature_factor = 1.0f / denom / kWheelbaseM;
    return curvature_factor * steering_angle_rad / steer_ratio;
}

float VehicleModel::roll_compensation(float speed_mps) const {
    return kGravity * roll_rad / ((1.0f / slip_factor) - speed_mps * speed_mps);
}

float VehicleModel::curvature_at_angle(float speed_mps, float steering_angle_deg) const {
    // 부호 반전은 openpilot latcontrol_torque와 같다
    float result = curvature(deg_to_rad(steering_angle_deg - angle_offset_deg), speed_mps);
    if (use_roll) result += roll_compensation(speed_mps);
    return -result;
}

// 현재 조향각·속도에서 차량 모델로 실제 곡률을 낸다(상류 controlsd self.curvature, 현대·기아와 같음). 상류처럼
// 속도와 무관하게 계산하므로 정차 중에도 핸들 각도의 곡률이 나온다. ESP12 요레이트 곡률은 주행 로그(curveYaw)에
// 남기려고 함께 계산한다.
float TorqueController::estimate_actual_curvature(float speed_mps, float steering_angle_deg, const VehicleModel &model,
                                                  float yaw_rate_rad_s, bool yaw_rate_valid) {
    actual_curvature_vm_ = 0.0f;
    actual_curvature_yaw_ = 0.0f;
    if (!std::isfinite(speed_mps)) return 0.0f;  // 바퀴 속도가 끊겼다(조향각·요레이트는 정수 CAN 값이다)
    const float actual_curvature_vm = model.curvature_at_angle(speed_mps, steering_angle_deg);
    actual_curvature_vm_ = actual_curvature_vm;
    float actual_curvature_yaw = actual_curvature_vm;
    if (yaw_rate_valid) {
        // K7 ESP12 YAW_RATE는 제어 관례와 부호가 반대라 반전한다. 2026-08-15
        // 실차 수동 주행의 커브 53샘플에서 curveVm/curveYaw 부호가 96% 반대,
        // 크기 비율 평균 1.15로 확인했다.
        actual_curvature_yaw = -yaw_rate_rad_s / std::max(speed_mps, 1e-3f);
    }
    actual_curvature_yaw_ = actual_curvature_yaw;
    return actual_curvature_vm;
}

TorqueController::TorqueTuning TorqueController::torque_tuning(const SteeringParams &params,
                                                               const LiveLateralParams &live) {
    const bool learned = live.torque_learned;  // torqued가 사전값 ±30 %로 묶고 NaN이면 사전값으로 되돌린다
    TorqueTuning tuning;
    tuning.lat_accel_factor = learned ? live.lat_accel_factor : params.torque_lat_accel_factor;
    tuning.friction = learned ? live.friction : params.torque_friction;
    tuning.lat_accel_offset = learned ? live.lat_accel_offset : params.torque_lat_accel_offset;
    return tuning;
}

// PID 한 스텝을 계산한다.
float TorqueController::pid_update(float error, float feedforward, bool freeze_integrator, float kp, float ki,
                                   float limit) {
    p_ = kp * error;
    f_ = feedforward;
    // 한계가 줄었으면(steer_torque_max를 낮춤, 학습한 토크 배율이 줄어듦) 적분기도 그 안으로 넣는다. 아래 windup
    // 방지는 한계에 걸린 동안 적분기를 그대로 두므로, 넣지 않으면 옛 한계 근처의 적분기가 출력을 새 한계에 더 오래
    // 붙잡는다. 한계가 그대로면 적분기는 이미 그 안이라 바뀌지 않는다.
    i_ = std::clamp(i_, -limit, limit);
    if (!freeze_integrator) {
        const float i = i_ + ki * kDtCtrlF * error;
        // 이미 한계에 걸려 있으면 그 방향으로는 더 감지 않는다(상류 "Don't allow windup if already clipping")
        const float test_control = p_ + i + f_;
        const float i_upper = test_control > limit ? i_ : limit;
        const float i_lower = test_control < -limit ? i_ : -limit;
        i_ = std::min(std::max(i, i_lower), i_upper);  // np.clip
    }
    return clamp_float(p_ + i_ + f_, -limit, limit);
}
