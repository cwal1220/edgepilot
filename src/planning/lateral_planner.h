#pragma once

// 횡방향 계획. 모델 출력의 차선 확률·폭(상류 lateral_planner)과 횡방향 MPC로 목표 곡률(LateralTarget)을 만든다.
// Laneless 모드와 Lane 모드의 모델 경로 구간은 plan의 방향각을 쓰고, 차선 변경은 desire_helper가 정한다.
// LateralTarget을 만드는 곳은 이것뿐이다.

#include "controls/lateral_target.h"

#include <memory>

struct ModelState;
struct SteeringParams;
struct VehicleCanState;

// 플래너가 컨트롤러에서 받는 값(직전 틱). 상류 lateral_planner·desire_helper가 carState·carControl에서 읽는 것들이다.
struct LateralPlannerInput {
    float v_ego = 0.0f;               // 거른 vEgo(m/s)
    float measured_curvature = 0.0f;  // 실제 곡률(1/m)
    bool lat_active = false;          // 지금 조향하는가(상류 latActive). 차선 변경 판단(DesireHelper)에 쓴다
    bool steering_pressed = false;    // 컨트롤러가 거른 운전자 조향. 차선 변경 판단에 쓴다
    int lane_change_request = 0;      // 웹 콘솔의 차선 변경 명령(-1 왼쪽, 1 오른쪽). 이 프레임에만 준다
};

// Lane 모드에서 도로 끝 차로가 넓어지며 갈라질 때(좌회전 포켓, 우회전 차로, 출구, 버스베이) 경로를 어느 선에 붙일지.
// 가장 왼쪽 차로(바깥 왼쪽 선이 없다)가 기준 폭보다 넓어지면 오른쪽 선 − 기준 폭/2를, 가장 오른쪽 차로면 왼쪽 선 +
// 기준 폭/2를 따른다. 두 선의 가운데를 따르면 갈라지는 동안 두 차로 사이로 가다가 경계선이 그어질 때 뒤늦게 옮긴다.
// 기준 폭은 가까운 폭을 거른 값이다: 좁아지면 0.5초, 넓어지면 ref_rc_s로 따르고, 갈라지는 동안과 차선 변경 중에는
// 멈춘다. 그래서 차선 변경 직후 좁은 끝 차로에 앞 차로의 폭을 끌고 오지 않고, 완만한 테이퍼에서 기준이 같이 넓어지지
// 않는다.
struct LaneSplitConfig {
    bool enabled = true;          // steering.json의 lane_split_anchor
    double excess_start_m = 0.2;  // 앞 폭이 기준 폭보다 이만큼 넓으면 붙이기 시작한다
    double excess_full_m = 0.5;   // 이만큼 넓으면 다 붙인다
    double lookahead_s = 1.5;     // 폭을 재는 앞 시간(최소 10 m)
    double ref_rc_s = 3.0;        // 기준 폭이 넓어지는 쪽을 따르는 시정수(s, 0보다 크다)
    // 아직 쓰지 않은 깜빡이를 켠 쪽이 도로 끝이면, 그쪽으로 갈라지는 차로를 따른다(그쪽 선 ± 기준 폭/2): 좌회전 포켓,
    // 우회전 차로, 출구. 차선 변경이나 회전에 쓴 깜빡이를 켜 둔 것은 보지 않는다. steering.json의
    // lane_split_follow_blinker.
    bool follow_blinker = true;
};

// 설정 파일의 두 키(lane_split_anchor, lane_split_follow_blinker)를 넣은 갈라짐 설정. 나머지는 기본값이다.
LaneSplitConfig lane_split_config(const SteeringParams &steering);

class LateralPlanner {
public:
    explicit LateralPlanner(const SteeringParams &params);
    ~LateralPlanner();

    LateralPlanner(const LateralPlanner &) = delete;
    LateralPlanner &operator=(const LateralPlanner &) = delete;

    void update_params(const SteeringParams &params);
    // 차선선 시간 필터의 새 측정 가중(planning/lane_line_filter). 재생 도구가 비교할 때 바꾼다. 1이면 끈다.
    void set_lane_filter_weight(double weight);
    // 차로가 갈라질 때의 경로(LaneSplitConfig). 재생 도구가 후보를 비교할 때 바꾼다. update_params는 설정 파일 값으로
    // 되돌린다.
    void set_lane_split(const LaneSplitConfig &config);

    LateralTarget update(const ModelState &model, const VehicleCanState &vehicle, const LateralPlannerInput &in);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
