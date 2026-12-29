#pragma once

// 차선선 시간 필터. 모델 차선은 프레임마다 흔들리고, 그 흔들림이 조향 지령 잔떨림의 대부분이다. 직전 프레임에 거른
// 선을 그 사이 자차가 움직인 만큼(속도와 실측 곡률의 원호) 옮겨 지금 차체 좌표로 예측하고, 새 측정과 섞는다. 도로에
// 고정된 선은 차가 움직여도 예측이 맞으므로 차의 움직임에는 늦지 않고, 모델이 제 추정을 고치는 것만 천천히 따라간다.
// 가까운 점이 예측에서 크게 벗어나면(차로 변경으로 선의 이름이 바뀜, 선이 다시 잡힘) 측정에서 다시 시작한다
// (docs/lane-line-filter.md).

#include "common/model_output.h"  // kTrajectorySize

#include <array>

// 새 측정의 가중. 작으면 잔떨림이 더 줄고 차선 중앙 오차가 는다(docs/lane-line-filter.md).
constexpr double kLaneLineFilterWeight = 0.5;

// 거리 x에서 선(px는 늘기만 하는 점의 거리, py는 옆 위치)을 읽는다. x를 감싼 두 점에 더 가까운 이웃을 더한 세 점의 2차
// 보간이다: 직선 보간은 굽은 선의 현을 읽어 선을 커브 안쪽으로 당긴다(docs/lane-line-filter.md). 점이 거의 겹치면(1 cm)
// 직선 보간이고, 양 끝 너머는 끝 값이다.
double read_line(const std::array<double, kTrajectorySize> &px, const std::array<double, kTrajectorySize> &py,
                 double x);

class LaneLineFilter {
public:
    // 가중 1이면 거르지 않는다(재생 도구의 --lane-filter)
    void set_measurement_weight(double weight) { weight_ = weight; }

    // x는 점의 거리(앞이 +, 증가), y는 측정 횡위치(오른쪽이 +), t_s는 촬영 시각, speed_mps는 자차 속도,
    // curvature는 실측 곡률(오른쪽이 +). 거른 횡위치를 out에 쓴다(y와 같은 배열이어도 된다).
    void update(double t_s, const float *x, const float *y, double speed_mps, double curvature, float *out);

private:
    double weight_ = kLaneLineFilterWeight;
    bool have_ = false;
    double t_s_ = 0.0;
    std::array<double, kTrajectorySize> x_{}, y_{};  // 직전 프레임 차체 좌표의 거른 선
};
