#pragma once

// LateralController의 틱 입력 둘: LateralPlanner(횡방향 MPC와 차로 유지 법칙)가 만드는 횡방향 계획(LateralTarget,
// 생산자는 controlsd의 플래너 하나뿐이다)과 모델 plan의 조향 가용성(PathAvailability).

#include <cstdint>

constexpr int kLateralControlN = 17;
// 모델 plan 시각 격자 전체(model_t_idx(0..32), 10 s까지). kTrajectorySize와 같다(drive_helpers.h가 확인한다).
constexpr int kLateralModelPsiN = 33;

// 차선 변경 단계(상류 LaneChangeState, planning/desire_helper가 정한다). 정수 값은 ControlState·HUD 플래그에 그대로
// 쓰인다.
enum class LaneChangeState : int {
    Off = 0,
    PreLaneChange = 1,  // 깜빡이를 켰고 운전자가 핸들을 밀기를 기다린다
    Starting = 2,       // 변경 중: 차선선을 빼며 모델 desire를 준다
    Finishing = 3,      // 끝나 가는 중: 차선선을 되돌린다
};

// 모델 desire 입력(0.9.4·master DESIRES).
enum class Desire : int {
    None = 0,
    TurnLeft = 1,
    TurnRight = 2,
    LaneChangeLeft = 3,
    LaneChangeRight = 4,
};

// 모델 plan을 조향 가용성 gate로만 환산한 것(control_holds.h path_from_model_state). 목표 곡률은 MPC(LateralTarget)가
// 내므로 경로 기하는 없다. 쓸 수 없으면 모델이 낡았거나(model_lost) 경로가 짧다.
struct PathAvailability {
    int point_count = 0;
    float reach_m = 0.0f;
    bool usable_for_steering = false;
    // 모델 상태가 낡았다(경로 기하와 별개로 입력이 끊긴 것이다). 시작할 때의 빈 상태(시각 0)도 여기에 든다.
    bool model_lost = false;
};

struct LateralTarget {
    bool valid = false;
    // 이 계획의 근거가 된 카메라 프레임 캡처 시각(monotonic_now_ns 기준).
    // 컨트롤러가 lag 보상과 staleness gate에 쓴다. 0이면 미상(테스트 등)으로
    // 취급해 나이 보정을 건너뛴다.
    uint64_t capture_timestamp_ns = 0;
    bool mpc_solution_valid = false;
    // 이 계획이 모델 경로(plan 방향각)에서 왔다: Laneless 모드이거나, Lane 모드에서 차선이 흐려 모델 경로로 간
    // 구간이다. 설정(SteeringParams::laneless_mode)과 다르다. Laneless 모드가 왼쪽 포켓에서 차선 경로를 섞는 동안에도
    // 참이다(LaneSplitConfig::laneless, 섞은 몫은 lane_d_prob).
    bool uses_model_path = false;
    float target_y_m = 0.0f;
    Desire desire = Desire::None;
    // 차선 변경 단계와 방향(-1 왼쪽, 1 오른쪽). HUD 표시용.
    LaneChangeState lane_change_state = LaneChangeState::Off;
    int lane_change_direction = 0;
    // 켜 달라는 방향지시등(-1 왼쪽, 1 오른쪽, 0 없음, DesireHelper::blinker_request). obdd가 켠다.
    int blinker_request = 0;
    // 경로 노드의 방향각(rad)과 곡률(1/m). [0]이 지금이다.
    float psis[kLateralControlN] = {};
    float curvatures[kLateralControlN] = {};
    // 차로 유지 법칙이 조향하는 몫(0~1)과 그 요청(1/m). 나머지 몫은 psis·curvatures가 낸다. 토크도 같은 몫만큼 핸들
    // 플랜트의 역으로 낸다(TorqueController::inverse_torque).
    float lane_keeping_share = 0.0f;
    float lane_keeping_curvature = 0.0f;
    // Laneless 모드 계획(모델 plan의 방향각을 그대로 쓴 것)이면 참이고, model_psis에 모델 plan 방향각(rad)을 격자
    // 전체로 담는다. psis는 2.5 s까지라 저속의 최소 앞보기(SteeringParams::laneless_min_lookahead_m)가 이것을 읽는다.
    // 앞 kLateralControlN개는 psis와 같다.
    bool has_model_psis = false;
    float model_psis[kLateralModelPsiN] = {};
    // 차선 관측값(lane_d_prob 말고는 로그 전용). 모델 좌표계(+y=오른쪽), 오프셋 미적용.
    float lane_left_y_m = 0.0f;
    float lane_right_y_m = 0.0f;
    float lane_width_m = 0.0f;
    float lane_left_prob = 0.0f;
    float lane_right_prob = 0.0f;
    float lane_left_std = 0.0f;
    float lane_right_std = 0.0f;
    // 경로에서 차선의 몫(0~1). 모델 경로(uses_model_path)면 0이고, Laneless 모드가 왼쪽 포켓에서 차선 경로를 섞는
    // 동안만 0보다 크다. 읽기 앞섬(drive_helpers.h의 path_read_lead)도 이것을 쓴다.
    float lane_d_prob = 0.0f;
    // 차로 갈라짐 붙이기(LaneSplitConfig)의 가중(0~1)과 붙인 쪽(+1 오른쪽 선, -1 왼쪽 선, 0 없음). 제어에는 쓰지 않는다
    // (replay_closed_loop CSV의 spw, sps, sref).
    float lane_split_weight = 0.0f;
    int lane_split_side = 0;
    float lane_split_ref_m = 0.0f;  // 갈라짐을 재는 기준 폭(m)
};
