#pragma once

// Lane 모드에서 차로를 따라가는 조향 법칙. MPC는 지금 프레임의 차선만 보고 요청을 정하지만, 이 법칙은 지난 1초의 차선,
// 핸들, 요레이트와 그 느린 평균, 지난 0.25초의 요청을 함께 본다. 그래서 이미 냈지만 아직 차를 움직이지 않은 요청과,
// 노면이 차를 미는 몫을 알고 다음 요청을 정한다. 언제 조향하는지는 LateralPlanner가 정한다(docs/lateral-control.md의
// Lane keeping law).

#include <array>

// 차로 가운데를 읽는 앞 시각(s). 속도를 곱한 거리에서 읽는다.
constexpr std::array<double, 12> kLaneKeepingTimesS = {0.0, 0.15, 0.3, 0.45, 0.6, 0.8, 1.0, 1.25, 1.5, 1.8, 2.1, 2.5};

// 프레임마다 법칙에 주는 값. 거리(m)와 횡가속(m/s²)은 오른쪽이 +다. 횡가속은 직전 컨트롤러 틱의 것이다.
struct LaneKeepingInput {
    std::array<double, kLaneKeepingTimesS.size()> middle{};  // 차로 가운데(kLaneKeepingTimesS)
    double v_ego = 0.0;
    double wheel_lat_accel = 0.0;    // 조향각이 만드는 것
    double yaw_lat_accel = 0.0;      // 요레이트 x 속도
    double desired_lat_accel = 0.0;  // 컨트롤러가 한계로 자르고 실제로 낸 요청
    bool steering = false;           // 이 법칙이 조향하는가
};

// 차로 가운데가 차에서 떨어진 거리(m): 차 바로 앞(0~0.45초) 네 곳의 평균
inline double lane_keeping_offset(const std::array<double, kLaneKeepingTimesS.size()> &middle) {
    return 0.25 * (middle[0] + middle[1] + middle[2] + middle[3]);
}

class LaneKeepingLaw {
public:
    // 프레임마다(50 ms) 한 번 부르고, 낼 요청(횡가속 m/s²)을 돌려준다. 다른 제어가 조향하는 동안에도 불러 지난 값을
    // 이어 둔다.
    double update(const LaneKeepingInput &in);

private:
    static constexpr int kKeep = 21;  // 1초
    static constexpr std::array<double, 3> kSlowS = {1.0, 3.0, 8.0};

    struct Weights;
    static const Weights kLowSpeed, kHighSpeed;
    double request(const Weights &w) const;

    // 지난 1초. [0]이 지금이다. push는 핸들로 설명되지 않는 요레이트(노면이 미는 몫)다.
    std::array<std::array<double, kLaneKeepingTimesS.size()>, kKeep> middle_{};
    std::array<double, kKeep> desired_{}, wheel_{}, push_{};
    // 옆 거리, 핸들, 노면이 미는 몫의 느린 평균(kSlowS). 옆 거리는 이 법칙이 조향하는 동안에만 모은다: 다른 제어가 남긴
    // 거리를 갚으려 들면 넘겨받은 뒤 몇 초 동안 차를 옆으로 민다.
    std::array<std::array<double, 3>, kSlowS.size()> slow_{};
    bool started_ = false;
};
