#include "planning/lane_keeping_law.h"

#include "common/utils_time.h"  // kDtMdl
#include "controls/drive_helpers.h"

#include <algorithm>

namespace {

// 지난 값을 읽는 자리(프레임, 50 ms). 0은 지금이고, 지난 차로 가운데는 앞 시각 다섯 곳만 읽는다(kLaneKeepingTimesS의
// 자리: 0, 0.3, 0.6, 1.0, 1.5 s).
constexpr std::array<int, 5> kDesiredLags = {0, 1, 2, 3, 5};
constexpr std::array<int, 6> kMiddleLags = {1, 2, 4, 7, 12, 20};
constexpr std::array<int, 5> kPastTimes = {0, 2, 4, 6, 8};
constexpr std::array<int, 8> kMotionLags = {0, 1, 2, 3, 4, 7, 12, 20};
// 옆 거리의 느린 평균에 들어가는 거리의 한계(m). 크게 벗어난 몇 초가 평균에 오래 남지 않게 한다.
constexpr double kSlowOffsetLimitM = 0.15;

}  // namespace

// 요청(m/s²) = 가중치 x 값의 합
struct LaneKeepingLaw::Weights {
    std::array<double, kLaneKeepingTimesS.size()> middle;                               // 지금의 차로 가운데
    std::array<double, kDesiredLags.size()> desired;                                    // 낸 요청
    std::array<std::array<double, kPastTimes.size()>, kMiddleLags.size()> past_middle;  // 지난 차로 가운데
    std::array<double, kMotionLags.size()> wheel;                                       // 핸들
    std::array<double, kMotionLags.size()> push;                                        // 노면이 미는 몫
    std::array<std::array<double, 3>, kSlowS.size()> slow;                              // 느린 평균(slow_의 순서)
    double constant;
};

const LaneKeepingLaw::Weights LaneKeepingLaw::kLowSpeed = {
    {-0.043456, 0.17068, 0.17837, -0.30509, -0.050691, 0.019018, -0.16564, 0.52838, -0.21478, 0.10129, 0.080224,
     -0.044549},
    {-0.22398, 0.23622, 0.34258, 0.10385, 0.16405},
    {{{0.076996, 0.060652, -0.0731, -0.028352, 0.040408},
      {-0.0013092, -0.024452, -0.081688, -0.0057617, 0.071438},
      {0.066003, 0.0096801, -0.069006, 0.013407, 0.1282},
      {-0.077345, -0.033606, -0.02279, 0.080831, 0.13398},
      {0.060758, -0.067664, -0.061889, 0.054367, 0.098513},
      {0.12112, -0.1229, -0.092521, 0.044045, 0.015807}}},
    {-0.28268, 0.075939, -0.039458, -0.00079768, -0.042293, -0.1149, -0.03948, 0.05377},
    {-0.11015, -0.0032148, 0.0025378, -0.018293, -0.079817, -0.062464, 0.030068, -0.0048706},
    {{{-0.20503, -0.17145, -0.21533}, {0.31503, 0.0065531, 0.17369}, {0.27158, -0.0084484, 0.27842}}},
    -0.0016427,
};

const LaneKeepingLaw::Weights LaneKeepingLaw::kHighSpeed = {
    {0.1085, 0.16242, -0.0188, -0.15874, -0.23566, -0.12207, -0.059404, 1.0675, -0.080787, -0.029923, -0.036265,
     0.0031888},
    {-0.010788, 0.13898, 0.26389, 0.068868, 0.074295},
    {{{0.078153, -0.0093003, -0.11452, -0.01206, -0.017555},
      {-0.0032231, -0.033475, -0.098202, 0.039778, 0.056251},
      {-0.036059, 0.030852, -0.03998, 0.060607, 0.078377},
      {-0.088521, 0.048037, -0.0084225, 0.070847, 0.098136},
      {-0.082055, -0.043179, -0.11574, -0.012328, 0.016375},
      {0.0039459, -0.038255, -0.06521, 0.01412, -0.0061612}}},
    {-0.15281, -0.016253, -0.054886, -0.028678, -0.016202, -0.028923, -0.010314, 0.10536},
    {-0.24247, -0.012827, 0.021166, -0.010663, -0.096463, -0.050745, -0.0059309, 0.015062},
    {{{-0.14283, -0.10213, -0.0065422}, {0.45053, -0.065084, 0.18491}, {0.87446, -0.00047534, 0.18674}}},
    0.0036054,
};

double LaneKeepingLaw::request(const Weights &w) const {
    double u = w.constant;
    for (size_t i = 0; i < w.middle.size(); ++i) u += w.middle[i] * middle_[0][i];
    for (size_t i = 0; i < kDesiredLags.size(); ++i) u += w.desired[i] * desired_[kDesiredLags[i]];
    for (size_t i = 0; i < kMiddleLags.size(); ++i)
        for (size_t k = 0; k < kPastTimes.size(); ++k)
            u += w.past_middle[i][k] * middle_[kMiddleLags[i]][kPastTimes[k]];
    for (size_t i = 0; i < kMotionLags.size(); ++i)
        u += w.wheel[i] * wheel_[kMotionLags[i]] + w.push[i] * push_[kMotionLags[i]];
    for (size_t i = 0; i < slow_.size(); ++i)
        for (size_t k = 0; k < slow_[i].size(); ++k) u += w.slow[i][k] * slow_[i][k];
    return u;
}

double LaneKeepingLaw::update(const LaneKeepingInput &in) {
    const double wheel = in.wheel_lat_accel, yaw = in.yaw_lat_accel;
    if (!started_) {  // 첫 프레임에는 지난 1초도 지금과 같았던 것으로 둔다
        started_ = true;
        middle_.fill(in.middle);
        desired_.fill(in.desired_lat_accel);
        wheel_.fill(wheel);
        push_.fill(yaw - wheel);
        slow_.fill({0.0, wheel, yaw - wheel});
    }
    const auto shift = [](auto &history) { std::copy_backward(history.begin(), history.end() - 1, history.end()); };
    shift(middle_);
    shift(desired_);
    shift(wheel_);
    shift(push_);
    middle_[0] = in.middle;
    desired_[0] = in.desired_lat_accel;
    wheel_[0] = wheel;
    // 차는 핸들을 약 0.11초 늦게 따른다
    push_[0] = yaw - (0.8 * wheel_[2] + 0.2 * wheel_[3]);

    const double offset = std::clamp(lane_keeping_offset(in.middle), -kSlowOffsetLimitM, kSlowOffsetLimitM);
    const std::array<double, 3> now = {offset, wheel, push_[0]};
    for (size_t i = 0; i < slow_.size(); ++i) {
        for (size_t k = 0; k < now.size(); ++k) slow_[i][k] += kDtMdl / kSlowS[i] * (now[k] - slow_[i][k]);
        if (!in.steering) slow_[i][0] = 0.0;
    }

    const double high = lane_keeping_high_speed_share(static_cast<float>(in.v_ego));
    return (1.0 - high) * request(kLowSpeed) + high * request(kHighSpeed);
}
