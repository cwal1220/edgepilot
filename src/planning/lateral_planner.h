#pragma once

// 횡방향 계획. 모델 출력의 차선 확률·폭(상류 lateral_planner)과 횡방향 MPC로 목표 곡률(LateralTarget)을 만든다.
// Laneless 모드와 Lane 모드의 모델 경로 구간은 plan의 방향각을, Action 모드는 모델의 action을 쓰고, 차선 변경은
// desire_helper가 정한다.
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
    float yaw_curvature = 0.0f;       // 요레이트로 잰 곡률. 요레이트가 없으면 measured_curvature와 같다
    float desired_curvature = 0.0f;   // 낸 목표 곡률. 조향하지 않으면 잰 곡률을 따른다
    bool lat_active = false;          // 지금 조향하는가(상류 latActive). 차선 변경과 차로 유지 법칙의 판단에 쓴다
    bool steering_pressed = false;    // 컨트롤러가 거른 운전자 조향. 쓰는 곳은 lat_active와 같다
    int lane_change_request = 0;      // 웹 콘솔의 차선 변경 명령(-1 왼쪽, 1 오른쪽). 이 프레임에만 준다
};

class LateralPlanner {
public:
    explicit LateralPlanner(const SteeringParams &params);
    ~LateralPlanner();

    LateralPlanner(const LateralPlanner &) = delete;
    LateralPlanner &operator=(const LateralPlanner &) = delete;

    void update_params(const SteeringParams &params);
    // 차선선 시간 필터의 새 측정 가중(planning/lane_line_filter). 재생 도구가 비교할 때 바꾼다. 1이면 끈다.
    void set_lane_filter_weight(double weight);

    LateralTarget update(const ModelState &model, const VehicleCanState &vehicle, const LateralPlannerInput &in);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
