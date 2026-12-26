#pragma once

// controlsd가 읽는 조향 런타임 파라미터. params/steering.json이 출처다. 다만 상류(opendbc
// CarControllerParams, 모듈 상수)에서도 코드에 박힌 차량·통신 상수는 여기 필드로만 두고 파일에서 읽지
// 않는다(필드마다 적었다). 테스트와 재생 도구는 이 필드를 바꿔 쓴다. 조향 토크 한계는 상류처럼 상수다
// (car/hyundai_can.h의 kHyundaiSteer*).

#include "common/utils_file.h"
#include "controls/adaptive_cruise.h"

#include <cstdint>
#include <string>

// 기본값은 params/steering.json(K7 YG HEV 실차 검증값)과 일치시킨다. 로드 실패는
// controlsd가 throw하므로 이 값은 파일 폴백이 아니라, JSON에 키가 빠졌을 때와
// 호스트 검사·재생 도구가 실제로 쓰는 값이다.
struct SteeringParams {
    bool enabled = true;
    int steering_pressed_threshold = 200;  // 상류는 150

    // openpilot 토크 튜닝 그대로(횡가속도 공간). 토크 = (FF + P + I) / 배율 + 마찰.
    // 배율·편향·마찰은 보드 설정과 같다. torqued가 이 값에서 시작해 학습한다.
    float torque_lat_accel_factor = 2.66f;
    // KP_INTERP의 30 m/s 끝점. 나머지 점은 상류 고정값이다.
    float torque_kp = 0.8f;
    float torque_ki = 0.15f;
    float torque_friction = 0.1f;  // 토크 공간
    // 상류 steeringAngleDeadzoneDeg: 오차가 이 조향각만큼의 횡가속 안이면 마찰 보상을 넣지 않는다. 상류는 일부
    // Toyota만 0.2도를 쓰고, openpilot_c2(TorqueAngDeadZone)는 1도였다. 상류와 달리 40 km/h 위에서 줄여
    // 60 km/h에서 0으로 만든다(lateral_torque.cc).
    float steering_angle_deadzone_deg = 1.0f;
    // 저속 직선의 비례 이득 배율. 36 km/h 아래 직선(요청 곡률 0.003 미만)에서 KP_INTERP에 곱하고, 54 km/h와
    // 곡률 0.008 쪽으로 가며 1로 돌린다(lateral_torque.cc). 1이면 상류 그대로다.
    float torque_straight_kp_scale = 0.7f;

    // 조향비·타이어 강성·영점은 보드 설정과 같다. paramsd가 이 값에서 시작해 학습한다.
    float steer_ratio = 16.23f;
    float tire_stiffness_factor = 0.83f;
    float steer_actuator_delay = 0.42f;
    bool avoid_lkas_fault_enabled = true;
    // MDPS 고장 한계: 85도 위에 0.98~1.12초 머물면 고장(K7 실측). 상류 hyundai carcontroller의
    // MAX_ANGLE·MAX_ANGLE_FRAMES와 같은 값이고, 상류처럼 차량 상수라 파일에서 읽지 않는다.
    float avoid_lkas_fault_max_angle_deg = 85.0f;
    int avoid_lkas_fault_max_frames = 89;
    // avoid_lkas_fault_enabled를 켠 경우: 85도 위에서 요청을 max_frames - 1(88) 프레임 낸 뒤 ToiFlt 없이 끄는 프레임
    // 수. 끈 뒤에는 85도 위에서도 다시 켜고 조향한다. K7 MDPS의 85도 타이머는 요청을 끈 동안 켠 동안의 약 9배
    // 빠르기로 줄어, 0.89초 켠 뒤 100 ms 끄면 처음으로 돌아갔다(2026-12-05 정차 실측: 100 ms 13번 이상 통과, 70 ms는
    // 750 ms 뒤·50 ms는 550~650 ms 뒤 고장). 120 ms는 그 100 ms에 여유를 둔 값이다. 차량 상수라 파일에서 읽지 않는다.
    int avoid_lkas_fault_off_frames = 12;
    // 토크 컨트롤러가 내는 최대 토크(MDPS raw, 100~384). MDPS마다 LKAS 요청을 따르는 최대가 다르다. K7 MDPS는 출력
    // 토크(MDPS12 CR_Mdps_OutTq)가 명령 270~290에서 약 10.4로 차고 384까지 더 오르지 않는다(2026-12-08 산길 주행,
    // 운전자 손 가벼울 때, 모든 속도·양쪽 같음. 운전자가 돌리면 같은 출력이 48까지 오른다). 그 위로 내면 힘은 같고, 커브
    // 끝에서 384에서 이 값 아래로 내려오는 동안(중앙값 0.5초) 힘이 빠지지 않는다. 출력과 적분기를 이 값에서 묶고 포화도
    // 여기서 본다. 정규화(학습한 토크 배율·마찰)는 kHyundaiSteerMax(384) 기준 그대로이고, Panda 안전 한계
    // 384는 상수라 이 값으로 넘지 못한다. 384면 예전과 같다(384까지 따르는 차).
    int steer_torque_max = 290;
    // avoid_lkas_fault_enabled를 끈 경우에만: 85도 위에서 요청을 max_frames 낸 뒤 끊는 프레임 수. 상류
    // MAX_ANGLE_CONSECUTIVE_FRAMES와 같은 값이고 파일에서 읽지 않는다. 상류처럼 끊는 동안 ToiFlt를 켜는데, K7은
    // 그러면 다시 켠 뒤 약 100 ms에 고장을 낸다(2026-10-03, 2026-12-05).
    int avoid_lkas_fault_cut_frames = 2;
    float angle_offset_deg = -1.77f;
    // openpilot latAccelOffset(m/s^2). 상수 횡가속 편향을 FF에서 뺀다.
    // +y=오른쪽 관례라 양수 = 우측 쏠림 보정.
    float torque_lat_accel_offset = -0.23f;
    // ESP12 실측으로 직선에서 추정한 도로 편경사(뱅크)를 FF에서 보정한다. 커브에서는 직전 값을
    // 유지하고 30초 넘게 갱신이 없으면 0으로 줄인다(controls/road_bank.h의 RoadBankEstimator).
    bool live_bank_compensation = true;
    // paramsd·torqued 학습값 사용. 끄면 학습기는 계산·기록만 한다. 차량 값을 켜면
    // 롤 보정이 live_bank_compensation을 대신한다.
    bool use_live_vehicle_params = true;
    bool use_live_torque_params = true;
    // lagd(locationd) 조향 지연 사용. 켜고 lagd가 확정(5블록)되면 경로 지연(목표 곡률을 읽는
    // 시점), 토크 컨트롤러의 요청 지연(torque_compare_delay가 0일 때), torqued 지연에 추정값을 쓴다(상류 lat_delay).
    bool use_live_delay = true;
    // 토크 컨트롤러가 현재 측정(조향각 곡률)과 비교하는 요청의 지연(초). 0이면 경로 지연(lagd 또는 steer_actuator_delay)을
    // 그대로 쓴다(상류). 조향각이 요청을 따르는 지연보다 짧게 비교하면 요청 변화의 일부가 오차에 남아 PID가 핸들을 더
    // 일찍 돌린다(앞섬): 직선의 느린 흔들림이 줄고 잔 핸들 움직임이 는다. 경로 지연은 바꾸지 않는다. 측정은
    // params/README.md의 torque_compare_delay에 있다.
    float torque_compare_delay = 0.3f;
    // 경로를 읽는 시점에 더하는 앞섬(초). 목표 곡률은 경로 지연 + plan 나이 + 이 값에서 읽는다. 차선 경로에는
    // 50~80 km/h에서 서서히 더한다(drive_helpers.h의 path_read_lead). 짧으면 주기 2~3초의 옆 교란(바람, 노면 기울기)을
    // 더 키우고, 길면 커브 안쪽으로 더 들어간다. 측정은 docs/lateral-control.md의 Read lead에 있다.
    float path_read_lead_s = 0.2f;
    // Laneless 모드 저속의 최소 앞보기(m). 0이면 끈다(2026-12-06부터 4 m로 켠다). 목표 곡률을 읽는 시각을 이 거리를
    // 가는 시간(m / v)보다 짧게 두지 않는다. 경로 지연 + plan 나이 + 앞섬(실차 약 0.7 s)이 더 길면 그대로라 4 m면 약
    // 20 km/h, 6 m면 약 30 km/h 아래에서만 달라진다. 저속 직진의 작은 명령(차 지연과 되돌림이 만드는 떨림)만
    // 누그러뜨리고, 최근 0.5초 목표 곡률이 크면(출구 뒤 재중앙, 회전) 원래 명령으로 옮겨 간다. params/README.md의
    // laneless_min_lookahead_m.
    float laneless_min_lookahead_m = 4.0f;
    // 최소 앞보기를 덜 쓰는 명령의 크기(m/s²): 최근 0.5초 목표 곡률 평균의 횡가속이 이 값에서 원래 명령으로 옮기기
    // 시작해 두 배에서 다 옮긴다.
    float laneless_lookahead_keep_accel = 0.05f;
    // Lane 모드 MPC의 경로(횡위치) 가중치. 상류 0.9.4 PATH_COST는 1이다. 올리면 곡선 안쪽 치우침이 줄고 횡저크가
    // 는다(params/README.md의 lane_path_weight). Laneless 모드에서는 왼쪽 포켓에서만 쓴다.
    float lane_path_weight = 3.0f;
    // Lane 모드에서 30 km/h 위의 차로 유지를 MPC와 PID 대신 차로 유지 법칙(planning/lane_keeping_law)과 핸들 플랜트의
    // 역(TorqueController::inverse_torque)이 맡는다. 차선 변경, 모델 경로, 급커브에서는 켜도 MPC와 PID가 조향한다
    // (params/README.md의 lane_keeping_law).
    bool lane_keeping_law = false;
    float min_steer_speed_mps = 0.5f;
    // 경로 모드. false면 Lane 모드로 차선 확률이 높으면 차선 중심 경로를 섞고 낮으면 모델 경로만 쓴다. true면
    // Laneless 모드로 openpilot 메인처럼 모델 경로만 쓴다(get_curvature_from_plan).
    bool laneless_mode = false;
    // 이 속도 미만에서는 깜빡이를 켜도 차선 변경을 시작하지 않는다(상류 LANE_CHANGE_SPEED_MIN은 20 mph).
    float lane_change_min_speed_kph = 30.0f;
    // Lane 모드에서 도로 끝 차로가 넓어지며 갈라질 때(좌회전 포켓, 우회전 차로, 버스베이) 두 선의 가운데 대신 이어지는
    // 선(가장 왼쪽 차로는 오른쪽 선, 가장 오른쪽 차로는 왼쪽 선)에서 넓어지기 전 폭의 절반을 따른다
    // (params/README.md의 lane_split_anchor, planning/lateral_planner.h의 LaneSplitConfig). Laneless 모드에서는 왼쪽
    // 포켓에서만, 그동안만 모델 경로 대신 이렇게 간다.
    bool lane_split_anchor = true;
    // lane_split_anchor가 켜져 있을 때, 아직 쓰지 않은 깜빡이를 도로 끝 쪽으로 켜면 이어지는 선 대신 그쪽 선을 따라
    // 갈라지는 차로(포켓, 우회전 차로, 출구)로 간다. 차선 변경이나 회전에 쓴 깜빡이를 켜 둔 것은 보지 않는다
    // (params/README.md의 lane_split_follow_blinker).
    bool lane_split_follow_blinker = true;
};

// 제어 타이밍(파일에서 읽지 않는 고정값). 낡음 판정은 상류도 고정 규칙이다(메시지 주기의 10배, CAN 버스는 0.5초).
// 모델 경로는 그보다 엄격하게 250 ms, 차량 CAN 상태는 버스와 같은 500 ms를 쓴다.
constexpr double kModelTimeoutS = 0.25;
constexpr uint64_t kModelTimeoutNs = static_cast<uint64_t>(kModelTimeoutS * 1e9);
constexpr double kVehicleStateTimeoutS = 0.5;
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
// 시작·재적용 로그의 꼬리: MDPS 속도 바꿔치기와 비전 크루즈 설정.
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
