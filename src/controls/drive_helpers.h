#pragma once

// 계획을 조향 요청 곡률로 바꾸는 상류 openpilot drive_helpers의 함수와 한계: plan을 지연만큼 앞에서 읽고
// (get_curvature_from_plan) 횡저크·횡가속·최대 곡률로 자른다(clip_curvature). 상태가 없어 컨트롤러, replay_planner,
// 검사가 같은 구현을 쓴다.

#include "common/model_output.h"
#include "common/utils_math.h"
#include "controls/lateral_target.h"

#include <algorithm>
#include <cmath>

// 목표 곡률의 고정 한계(설정이 아니다). 직전 출력 대비 틱당 변화율 창은 openpilot clip_curvature의 DT_CTRL이다.
constexpr float kCurvatureRateWindowS = 0.01f;
// openpilot MAX_CURVATURE. 12 km/h 아래에서만 횡가속 한계보다 먼저 문다.
constexpr float kMaxCurvature = 0.2f;
// openpilot drive_helpers.MIN_SPEED
constexpr float kMinCurvatureSpeedMps = 1.0f;
// EU 안전 한계(openpilot drive_helpers MAX_LATERAL_JERK, MAX_LATERAL_ACCEL_NO_ROLL).
constexpr float kMaxLateralJerk = 5.0f;
constexpr float kMaxLateralAccel = 3.0f;
// openpilot drive_helpers.MIN_STABLE_DELAY: 이보다 짧은 지연으로 plan을 읽으면 2·ψ/(v·t) 식이 잡음을
// 키우므로 이 지점의 yaw를 지연 비율만큼 줄여 쓴다(get_curvature_from_plan).
constexpr float kMinStableDelayS = 0.3f;
// lag 보상에 더하는 plan 나이의 상한. 이 이상 낡은 plan은 staleness gate가
// 별도로 차단한다.
constexpr float kMaxPlanAgeCompS = 0.25f;

// 계획의 시간 격자(model_t_idx의 앞 kLateralControlN개) 위의 값을 시각 x(s)에서 선형 보간한다. 0 이하는 첫 값, 끝
// 너머는 마지막 값이다.
inline float interp_lateral(float x, const float *values) {
    float times[kLateralControlN];
    for (int i = 0; i < kLateralControlN; ++i) times[i] = model_t_idx(i);
    return interp(x, times, values, kLateralControlN);
}

// 계획을 읽는 시각에 더하는 앞섬(초). lead_s(SteeringParams::path_read_lead_s)가 짧으면 주기 2~3초의 옆 교란을 더
// 키우고 길면 커브 안쪽으로 더 들어간다. 차선 경로에는 kLaneLeadStartKph부터 더하기 시작해 kLaneLeadFullKph부터 다
// 더한다: 저속 급커브에서는 일찍 꺾은 만큼 안쪽 선에 붙는다(docs/lateral-control.md의 Read lead). 두 경로를 섞은
// 계획(그 사이를 오가는 동안, Laneless 모드의 왼쪽 포켓)에는 두 앞섬도 그 몫대로 섞는다.
constexpr float kLaneLeadStartKph = 50.0f;
constexpr float kLaneLeadFullKph = 80.0f;
inline float path_read_lead(const LateralTarget &target, float speed_mps, float lead_s) {
    const float lane_lead_s = lead_s * interp(speed_mps * 3.6f, {kLaneLeadStartKph, kLaneLeadFullKph}, {0.0f, 1.0f});
    return lane_lead_s + target.model_path_share * (lead_s - lane_lead_s);
}

// 차로 유지 법칙(planning/lane_keeping_law)의 가중치와 그 토크(TorqueController::inverse_torque)의 이득은 저속과
// 고속에서 따로 맞춘 두 벌이다. 저속 벌은 52 km/h까지, 고속 벌은 60 km/h부터 쓰고 그 사이는 섞는다. 고속 벌의 몫(0~1).
inline float lane_keeping_high_speed_share(float speed_mps) {
    return interp(speed_mps * 3.6f, {52.0f, 60.0f}, {0.0f, 1.0f});
}

// 계획을 steer_actuator_delay_s + plan 나이만큼 앞에서 읽은 곡률(상류 get_lag_adjusted_curvature의 식). 목표 곡률을 낼
// 때는 경로 지연에 path_read_lead를 더해 넘긴다. 상류에선 modeld의 action.desiredCurvature 자리다.
inline float lag_adjusted_curvature(const LateralTarget &target, float speed_mps, float plan_age_s,
                                    float steer_actuator_delay_s) {
    // plan은 카메라 캡처 시점 기준이므로 소비 시점까지의 나이를 더해 읽는다. 그래서 목표 곡률이 틱마다 plan 위를 따라
    // 나아간다.
    const float delay = std::max(0.01f, steer_actuator_delay_s) + clamp_float(plan_age_s, 0.0f, kMaxPlanAgeCompS);
    // kMinStableDelayS보다 짧으면 그 시각의 방향각을 비례로 줄여 읽는다
    const float psi = delay < kMinStableDelayS
                          ? delay / kMinStableDelayS * interp_lateral(kMinStableDelayS, target.psis)
                          : interp_lateral(delay, target.psis);
    // openpilot drive_helpers.MIN_SPEED. 하한이 낮으면 psi/(v*delay)가 정지 부근에서 발산해 작은 plan 오차가 곡률
    // 상한까지 증폭된다.
    const float speed = std::max(speed_mps, kMinCurvatureSpeedMps);
    return target.curvatures[0] + 2.0f * (psi / (speed * delay) - target.curvatures[0]);
}

// openpilot drive_helpers.clip_curvature: 직전 출력 기준 횡저크, 횡가속(롤만큼 이동), 최대 곡률.
// limited가 있으면 횡가속·최대 곡률 한계에 걸렸는지 적는다(저크 제한은 치지 않는다, 상류와 같음).
inline float clip_curvature(float speed_mps, float prev_curvature, float new_curvature, float roll_rad = 0.0f,
                            bool *limited = nullptr) {
    if (limited) *limited = false;
    // 바퀴 속도가 끊기면 NaN이다. 그대로 두면 clamp_float가 -kMaxCurvature를 낸다.
    if (!std::isfinite(speed_mps)) return prev_curvature;
    const float speed = std::max(speed_mps, kMinCurvatureSpeedMps);
    // ISO 횡저크 한계를 직전 출력 기준 틱당 변화율로 건다.
    const float max_curvature_rate = kMaxLateralJerk / (speed * speed);
    const float rate_limited = clamp_float(new_curvature, prev_curvature - max_curvature_rate * kCurvatureRateWindowS,
                                           prev_curvature + max_curvature_rate * kCurvatureRateWindowS);
    const float roll_lat_accel = roll_rad * kGravityF;
    const float accel_limited = clamp_float(rate_limited, (-kMaxLateralAccel + roll_lat_accel) / (speed * speed),
                                            (kMaxLateralAccel + roll_lat_accel) / (speed * speed));
    const float curvature = clamp_float(accel_limited, -kMaxCurvature, kMaxCurvature);
    if (limited) *limited = curvature != rate_limited;
    return curvature;
}
