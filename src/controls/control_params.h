#pragma once

// controlsd가 읽는 조향 런타임 파라미터(params/steering.json). 항목마다 하는 일은 params/README.md, 측정은
// docs/lateral-control.md에 있다. 조향 토크 한계는 상류처럼 상수다(car/hyundai_can.h의 kHyundaiSteer*).

#include "common/utils_file.h"
#include "controls/adaptive_cruise.h"

#include <cstdint>
#include <string>

constexpr float kStandstillSpeedMps = 0.5f;  // 이 속도 이하는 정차로 보고 조향하지 않는다

// 구르는 차가 시속 18 km보다 느린가. 이때 짧은 계획은 서려는 것이고, 더 빠를 때 짧은 계획은 모델이 틀린 것이다.
constexpr float kShortPlanMaxSpeedMps = 5.0f;
inline bool rolls_slowly(float speed_mps) {
    return speed_mps > kStandstillSpeedMps && speed_mps < kShortPlanMaxSpeedMps;
}

// 기본값은 params/steering.json과 같다. JSON에 키가 빠졌을 때와 호스트 검사·재생 도구가 쓴다(파일을 못 읽으면
// controlsd는 멈춘다).
struct SteeringParams {
    bool enabled = true;
    int steering_pressed_threshold = 200;  // 상류는 150

    // openpilot 토크 튜닝 그대로(횡가속도 공간). 토크 = (FF + P + I) / 배율 + 마찰. 배율과 마찰은 torqued가 이 값에서
    // 시작해 학습한다.
    float torque_lat_accel_factor = 2.66f;
    float torque_kp = 0.8f;  // 속도별 비례 이득(KP_INTERP)의 30 m/s 끝점. 나머지 점은 상류 고정값이다
    float torque_ki = 0.3f;
    float torque_friction = 0.1f;  // 토크 공간
    // 저속 떨림 대책(lateral_torque.cc): 마찰 보상을 넣지 않는 조향각(상류 steeringAngleDeadzoneDeg)과 저속 직선의 비례
    // 이득 배율. 0도와 1배가 상류다.
    float steering_angle_deadzone_deg = 1.0f;
    float torque_straight_kp_scale = 0.7f;
    // 지금 측정과 비교하는 요청의 나이(s). 0이면 상류처럼 경로 지연(lagd)이다. 그보다 짧으면 PID가 핸들을 더 일찍
    // 돌린다: 직선의 느린 흔들림이 줄고 잔 핸들 움직임이 는다.
    float torque_compare_delay = 0.3f;

    // 조향비·타이어 강성·영점은 paramsd가 이 값에서 시작해 학습한다.
    float steer_ratio = 16.23f;
    float tire_stiffness_factor = 0.83f;
    float steer_actuator_delay = 0.42f;
    // 경로 지연에 더해 계획을 더 앞에서 읽는 시간(s). 차선 경로에는 고속에서만 더한다(drive_helpers.h의 path_read_lead)
    float path_read_lead_s = 0.2f;
    float min_steer_speed_mps = 0.5f;  // 이 속도 이하에서는 조향을 쉰다(상류 CP.minSteerSpeed)
    // 큰 조향각의 MDPS 고장 회피(angle_fault_guard.h). 끄면 상류의 2프레임 컷이라 K7은 고장을 낸다.
    bool avoid_lkas_fault_enabled = true;
    // 토크 컨트롤러가 내는 최대 토크(MDPS raw, 100~384): 이 차의 MDPS가 실제로 따르는 최대다. 그 위로 내면 힘은 같고
    // 커브 끝에서 늦게 빠진다. 출력과 적분기를 이 값에서 묶고 포화도 여기서 본다. 정규화는 kHyundaiSteerMax(384)
    // 기준이다.
    int steer_torque_max = 280;
    float angle_offset_deg = -1.77f;
    // openpilot latAccelOffset(m/s^2). 상수 횡가속 편향을 FF에서 뺀다. 양수 = 우측 쏠림 보정(+y = 오른쪽)
    float torque_lat_accel_offset = -0.23f;
    // paramsd·torqued 학습값 사용. 끄면 학습기는 계산·기록만 한다.
    bool use_live_vehicle_params = true;
    bool use_live_torque_params = true;
    // lagd(locationd) 조향 지연 사용(상류 lat_delay). lagd가 확정(5블록)되기 전에는 steer_actuator_delay를 쓴다.
    bool use_live_delay = true;
    // Lane 모드에서 30 km/h 위의 차로 유지를 MPC와 PID 대신 차로 유지 법칙(planning/lane_keeping_law)과 핸들 플랜트의
    // 역(TorqueController::inverse_torque)이 맡는다. 이 차에 맞춘 상수다.
    bool lane_keeping_law = false;
    // Lane MPC의 경로(횡위치) 가중치. 상류 0.9.4 PATH_COST는 1이다. 크면 곡선 안쪽 치우침이 줄고 횡저크가 는다.
    float lane_path_weight = 3.0f;
    // 경로 모드. false면 Lane 모드(차선이 보이면 차선 경로, 아니면 모델 경로), true면 Laneless 모드다: 상류처럼 모델의
    // action이 낸 곡률로 조향한다. 30 km/h 위의 토크는 PID 대신 핸들 플랜트의 역(TorqueController::inverse_torque)이
    // 낸다. 모델의 action도 그 역도 이 차에 맞춘 것이다.
    bool laneless_mode = false;
    // 도로 끝 차로가 넓어지며 갈라질 때 두 선의 가운데 대신 이어지는 선을, 그쪽 깜빡이를 켰으면 갈라지는 쪽 선을 따른다.
    // Laneless 모드에서는 왼쪽 깜빡이를 켜고 왼쪽 포켓으로 들어갈 때만 쓴다
    bool lane_split_anchor = true;
};

// 제어 타이밍(파일에서 읽지 않는 고정값). 낡음 판정은 상류도 고정 규칙이다(메시지 주기의 10배, CAN 버스는 0.5초).
// 모델 경로는 그보다 엄격하게 250 ms다. 차량 CAN 상태는 버스와 같은 500 ms다(car/vehicle_can.h).
constexpr double kModelTimeoutS = 0.25;
constexpr uint64_t kModelTimeoutNs = static_cast<uint64_t>(kModelTimeoutS * 1e9);
// 해제 뒤 순정 LKAS로 넘기기 전에 0 토크 프레임을 이어 보내는 시간(openpilot_c2의 기본 인계 시간과 같다). 상류는
// LKAS11을 늘 보내므로 대응 값이 없다.
constexpr double kInactiveReleaseS = 3.0;

// params/steering.json을 읽어 SteeringParams에 반영한다.
bool load_steering_params(const std::string &path, SteeringParams *params, std::string *error);
// steering.json에서 읽는 키 가운데 a와 b가 다른 첫 키. 같으면 빈 문자열(기본값이 파일과 같은지 보는 테스트용).
std::string first_steering_param_difference(const SteeringParams &a, const SteeringParams &b);

// controlsd의 런타임 파라미터 두 파일(steering/adaptive_cruise.json). 한꺼번에 읽고 한꺼번에 바꾼다.
struct ControlParams {
    SteeringParams steering;
    AdaptiveCruiseParams cruise;
};

struct ControlParamPaths {
    std::string steering;
    std::string cruise;
};

// 둘 다 읽어야 true. 하나라도 거부되면 params는 그대로이고 error에 사유를 쓴다.
bool load_control_params(const ControlParamPaths &paths, ControlParams *params, std::string *error);
// 시작·재적용 로그의 꼬리: 비전 크루즈 설정.
std::string control_params_summary(const ControlParams &params);

// 두 파일을 1초마다 stat으로 보고, 바뀌었으면 둘을 다시 읽는다(웹 콘솔이 쓴 것도 손으로 고친 것도). 하나라도
// 거부되면 둘 다 이전 값을 유지한다.
class ControlParamsWatcher {
public:
    // now_ns(monotonic_now_ns)에 시작 값을 이미 읽었다고 보고 첫 확인을 1초 뒤로 둔다.
    ControlParamsWatcher(const ControlParamPaths &paths, uint64_t now_ns);

    // 새로 적용했으면 true와 그 값. 바뀐 게 없거나 거부됐으면(로그를 남긴다) false이고 params는 그대로다.
    bool poll(uint64_t now_ns, ControlParams *params);
    unsigned generation() const { return generation_; }

private:
    ControlParamPaths paths_;
    FileWatch steering_;
    FileWatch cruise_;
    unsigned generation_ = 1;
};
