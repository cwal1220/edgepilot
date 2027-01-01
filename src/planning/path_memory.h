#pragma once

// 아주 느릴 때의 경로 기억. 서려고 늦추는 차의 모델 계획은 원래 짧아지고, 5 m보다 짧으면 조향에 쓸 수 없다
// (control_holds.h path_from_plan). 그동안 조향을 쉬면 회전 중에도 핸들이 풀린다. 그래서 짧아지기 직전에 따르던 계획을
// 차가 움직인 만큼 옮겨 두었다가, 계획을 쓸 수 없는 동안 그 길을 따라간다(docs/lateral-control.md의 Path memory).
//
// 플래너가 모델 프레임마다 update를 부른다. 좌표는 모델과 같다(원점 카메라, x 앞, y 오른쪽, 곡률은 오른쪽이 양수).

#include "common/model_output.h"  // kTrajectorySize, Desire

#include <array>
#include <cstdint>

struct ModelState;

struct PathMemoryInput {
    double v_ego = 0.0;              // m/s
    double wheel_curvature = 0.0;    // 핸들각으로 잰, 차가 도는 곡률(1/m)
    double desired_curvature = 0.0;  // 지금 내고 있는 목표 곡률(1/m)
    Desire desire = Desire::None;
    bool hands_away = false;  // 운전자가 다른 데로 돌렸다: 기억을 버린다
};

class PathMemory {
public:
    void update(const ModelState &model, const PathMemoryInput &in);

    // 서려는 차의 계획이 원래 짧은 속도다. 서 있으면 아니다(그때는 조향을 쉬고 토크도 0이다).
    static bool slow(double v_ego);

    // 이번 프레임의 모델 계획은 짧아서 조향에 쓸 수 없다
    bool plan_short() const { return usable_frames_ == 0; }
    // 이번 프레임의 모델 경로에서 기억한 길이 갖는 몫(0~1). 0이면 모델 계획만 쓴다.
    double share() const { return share_; }
    // 기억한 길로 가는 곡률(1/m): 그 길의 kLookaheadM 앞 점을 지나는 원호다
    double curvature() const { return curvature_; }
    // 그 원호의 distance_m 앞 옆 위치(m)
    double y_at(double distance_m) const;
    // 기억한 길이 있고 차가 그 위에 있다. 그때 겨누는 점(m)
    bool followable() const { return followable_; }
    double aim_x() const { return aim_x_; }
    double aim_y() const { return aim_y_; }

private:
    void move(double distance_m, double turn_rad);
    void store(const ModelState &model, Desire desire);
    bool find_aim(double wheel_curvature);
    void forget();

    // 지금 차에서 본 기억한 길. 마지막 점은 계획의 끝 너머로 곧게 이은 것이다.
    std::array<double, kTrajectorySize + 1> x_{};
    std::array<double, kTrajectorySize + 1> y_{};
    int count_ = 0;  // 0이면 기억이 없다
    Desire desire_ = Desire::None;
    uint64_t capture_ns_ = 0;
    int usable_frames_ = 0;  // 계획을 쓸 수 있던 연속 프레임
    bool followable_ = false;
    double aim_x_ = 0.0;
    double aim_y_ = 0.0;
    double share_ = 0.0;
    double curvature_ = 0.0;
};
