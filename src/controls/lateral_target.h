#pragma once

// LateralController의 틱 입력 둘: LateralPlanner(횡방향 MPC와 차로 유지 법칙)가 만드는 횡방향 계획(LateralTarget,
// 생산자는 controlsd의 플래너 하나뿐이다)과 모델 plan의 조향 가용성(PathAvailability).

#include "common/model_output.h"  // kTrajectorySize, Desire

#include <cstdint>

constexpr int kLateralControlN = 17;

// 차선 변경 단계(상류 LaneChangeState, planning/desire_helper가 정한다). 정수 값은 ControlState·HUD 플래그에 그대로
// 쓰인다.
enum class LaneChangeState : int {
    Off = 0,
    PreLaneChange = 1,  // 깜빡이를 켰고 운전자가 핸들을 밀기를 기다린다
    Starting = 2,       // 변경 중: 차선선을 빼며 모델 desire를 준다
    Finishing = 3,      // 끝나 가는 중: 차선선을 되돌린다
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
    // 이 계획이 모델 경로(plan 방향각)에서 왔다: Laneless·Action 모드이거나, Lane 모드에서 차선이 흐려 모델 경로로 간
    // 구간이다. 설정(SteeringParams::laneless_mode)과 다르다. 두 모드가 왼쪽 포켓에서 차선 경로를 섞는 동안에도
    // 참이다.
    bool uses_model_path = false;
    // 모델의 action으로 낸 계획이다(Action 모드). 방향각과 곡률이 action의 곡률로 도는 원호다.
    bool uses_action = false;
    // psis와 curvatures에서 모델 경로의 몫(0~1). 나머지는 차선 경로다. 두 경로를 오가는 동안과 왼쪽 포켓에서만 0과 1
    // 사이다. 읽기 앞섬(drive_helpers.h의 path_read_lead)이 쓴다.
    float model_path_share = 0.0f;
    // 모델 계획이 짧아 쓸 수 없어도(PathAvailability) 이 목표로 조향할 수 있다: 아주 느릴 때 기억한 길로 가거나
    // (planning/path_memory) 또렷한 차선으로 간다.
    bool steers_without_plan = false;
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
    // 차로 유지 법칙이 조향하는 몫(0~1)과 그 요청(1/m). 나머지 몫은 psis·curvatures가 낸다.
    float lane_keeping_share = 0.0f;
    float lane_keeping_curvature = 0.0f;
    // 토크를 핸들 플랜트의 역(TorqueController::inverse_torque)으로 내는 몫(0~1). 나머지는 PID가 낸다. 차로 유지 법칙이
    // 조향하면 그 몫과 같고, 모델 경로나 action이 조향할 때는 Action 모드에서만 0보다 크다.
    float inverse_torque_share = 0.0f;
    // Action 모드에서 플랜트의 역이 토크를 내는 만큼 계획을 덜 앞에서 읽는 시간(s)
    float read_earlier_s = 0.0f;
    // 차선 관측값(로그 전용). 모델 좌표계(+y=오른쪽).
    float lane_left_y_m = 0.0f;
    float lane_right_y_m = 0.0f;
    float lane_width_m = 0.0f;
    float lane_left_prob = 0.0f;
    float lane_right_prob = 0.0f;
    float lane_left_std = 0.0f;
    float lane_right_std = 0.0f;
    // 경로에서 차선의 몫(0~1). 모델 경로(uses_model_path)면 0이고, Laneless 모드가 왼쪽 포켓에서 차선 경로를 섞는
    // 동안만 0보다 크다.
    float lane_d_prob = 0.0f;
    // 차로 갈라짐 붙이기의 가중(0~1)과 붙인 쪽(+1 오른쪽 선, -1 왼쪽 선, 0 없음). 제어에는 쓰지 않는다
    // (replay_closed_loop CSV의 spw, sps, sref).
    float lane_split_weight = 0.0f;
    int lane_split_side = 0;
    float lane_split_ref_m = 0.0f;  // 갈라짐을 재는 기준 폭(m)
};
