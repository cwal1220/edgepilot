// 차로 유지 법칙(planning/lane_keeping_law): 정해 둔 입력에 정해 둔 요청을 내는지(가중치 두 벌과 지난 값을 읽는 자리),
// 핸들과 차체의 늦음이 있는 단순한 차를 가운데로 돌려놓고 옆 밀림과 커브에서 지키는지, 다른 제어가 조향한 뒤나 깨진
// 프레임 뒤에 지난 값에 끌려가지 않는지 본다. 언제 조향하는지는 gtest_lateral_planner가, 실제 주행에서의 성능은 폐루프
// 재생이 본다.
#include "car/car_specs.h"
#include "planning/lane_keeping_law.h"

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <deque>
#include <utility>
#include <vector>

namespace {

constexpr double kDt = 0.01;

LaneKeepingInput law_input(double middle, double v_ego, bool steering = true) {
    LaneKeepingInput in;
    in.middle.fill(middle);
    in.v_ego = v_ego;
    in.steering = steering;
    return in;
}

// 모든 입력이 서로 다른 빠르기로 흔들리는 3초를 준 뒤의 요청. 가중치 하나나 읽는 자리 하나만 바뀌어도 값이 달라진다.
// 가중치를 다시 맞추면 실패 메시지에 나온 새 값으로 바꾼다.
TEST(LaneKeepingLaw, AnswersFixedInputs) {
    const auto requests = [](double v_ego) {
        LaneKeepingLaw law;
        std::vector<double> out;
        for (int k = 0; k < 60; ++k) {
            LaneKeepingInput in = law_input(0.0, v_ego);
            for (size_t i = 0; i < in.middle.size(); ++i) {
                const double n = static_cast<double>(i);
                in.middle[i] = 0.3 * std::sin(0.31 * k + 0.9 * n) + 0.2 * std::sin(0.83 * k + 0.13 * n * n);
            }
            in.wheel_lat_accel = 0.4 * std::sin(0.47 * k + 1.0) + 0.1;
            in.yaw_lat_accel = 0.5 * std::sin(0.59 * k + 2.0) - 0.1;
            in.desired_lat_accel = 0.6 * std::sin(0.71 * k + 3.0) + 0.05;
            const double request = law.update(in);
            if (k % 12 == 11) out.push_back(request);
        }
        return out;
    };
    const std::vector<double> low = requests(12.0), high = requests(25.0);
    const std::vector<double> expected_low = {0.060986, 0.015378, -0.096574, 0.605169, -0.534040};
    const std::vector<double> expected_high = {-0.088046, 0.314985, -0.452364, 0.965399, -0.621360};
    ASSERT_EQ(low.size(), expected_low.size());
    for (size_t i = 0; i < low.size(); ++i) {
        EXPECT_NEAR(low[i], expected_low[i], 1e-5) << i;
        EXPECT_NEAR(high[i], expected_high[i], 1e-5) << i;
    }
}

// 요청이 핸들에 0.2초, 핸들이 차체에 0.11초 늦게 닿는 차. 오른쪽이 +다. 프레임은 0.04초 늦게 온다. 커브에서 차체는
// 카메라 점이 가는 쪽보다 카메라 레버 x 곡률만큼 바깥을 본다.
class SimpleCar {
public:
    SimpleCar(double speed_kph, double start_offset_m) : v_(speed_kph / 3.6), y_(start_offset_m) {}

    double road_curvature = 0.0;  // 1/m
    double push = 0.0;            // 노면이 차를 미는 횡가속(m/s²)
    bool steering = true;         // 거짓이면 다른 제어(요청 0)가 조향한다

    // seconds 동안 달리고, 차로 가운데에서 벗어난 거리(m)를 틱마다 돌려준다
    std::vector<double> drive(double seconds) {
        std::vector<double> offsets;
        for (int i = 0; i < static_cast<int>(std::lround(seconds / kDt)); ++i) {
            if (tick_ % 5 == 0) see();
            const double arrived = std::min(1.0, (tick_ % 5 + 1) / 5.0);
            sent_ = steering ? from_ + arrived * (to_ - from_) : 0.0;
            requests_.push_front(sent_);
            wheels_.push_front(back(requests_, 20));
            yaw_accel_ = back(wheels_, 11) + push;
            heading_ += (yaw_accel_ / v_ - v_ * road_curvature) * kDt;
            y_ += v_ * (heading_ + camera_lever_m(v_) * yaw_accel_ / (v_ * v_)) * kDt;
            places_.push_front({y_, heading_});
            offsets.push_back(y_);
            ++tick_;
        }
        return offsets;
    }

private:
    static double back(const std::deque<double> &values, size_t ticks) {
        return ticks < values.size() ? values[ticks] : 0.0;
    }
    void see() {
        const std::pair<double, double> place =
            places_.empty() ? std::pair<double, double>{y_, 0.0} : places_[std::min<size_t>(4, places_.size() - 1)];
        LaneKeepingInput in = law_input(0.0, v_, steering);
        for (size_t i = 0; i < in.middle.size(); ++i) {
            const double x = v_ * kLaneKeepingTimesS[i];
            in.middle[i] = -place.first - place.second * x + 0.5 * road_curvature * x * x;
        }
        in.wheel_lat_accel = back(wheels_, 0);
        in.yaw_lat_accel = yaw_accel_;
        in.desired_lat_accel = sent_;
        from_ = sent_;
        to_ = law_.update(in);
    }

    LaneKeepingLaw law_;
    double v_, y_, heading_ = 0.0, yaw_accel_ = 0.0, sent_ = 0.0, from_ = 0.0, to_ = 0.0;
    long tick_ = 0;
    std::deque<double> requests_, wheels_;
    std::deque<std::pair<double, double>> places_;
};

double largest(const std::vector<double> &values, double from_s, double to_s) {
    double most = 0.0;
    for (int i = static_cast<int>(from_s / kDt); i < static_cast<int>(to_s / kDt); ++i)
        most = std::max(most, std::fabs(values[i]));
    return most;
}

// 다른 제어가 20 cm 옆에 세워 둔 차를 넘겨받아 3초 뒤에는 8 cm 안에 두고, 크게 넘어가거나 흔들리지 않는다
TEST(LaneKeepingLaw, ReturnsToTheMiddle) {
    for (const double kph : {35.0, 50.0, 56.0, 70.0, 90.0, 115.0}) {
        SimpleCar car(kph, 0.2);
        car.steering = false;
        car.drive(3.0);
        car.steering = true;
        const std::vector<double> y = car.drive(40.0);
        EXPECT_LT(largest(y, 0.0, 3.0), 0.205) << kph << ": 처음부터 가운데 쪽으로 간다";
        EXPECT_LT(largest(y, 3.0, 40.0), 0.08) << kph;
        EXPECT_LT(largest(y, 20.0, 40.0), 0.02) << kph;
    }
}

// 노면이 0.1 m/s²로 계속 밀어도(좌우 기울기 약 1 %) 가운데 가까이에 머문다
TEST(LaneKeepingLaw, HoldsAgainstAStandingPush) {
    for (const double kph : {40.0, 50.0, 70.0, 90.0, 110.0}) {
        SimpleCar car(kph, 0.0);
        car.push = 0.1;
        EXPECT_LT(largest(car.drive(60.0), 0.0, 60.0), 0.15) << kph;
    }
}

// 횡가속 1 m/s²의 커브를 따라간다
TEST(LaneKeepingLaw, FollowsABend) {
    for (const double kph : {40.0, 50.0, 70.0, 90.0, 110.0}) {
        SimpleCar car(kph, 0.0);
        car.drive(10.0);
        car.road_curvature = 1.0 / (kph / 3.6 * kph / 3.6);
        const std::vector<double> y = car.drive(40.0);
        EXPECT_LT(largest(y, 10.0, 40.0), 0.15) << kph;
    }
}

// 깨진 프레임 하나(1.25초 앞의 점이 1 km 옆)가 지나가면 요청은 바로 제자리로 온다: 법칙은 자신이 정한 값이 아니라
// 컨트롤러가 한계로 자르고 실제로 낸 요청을 기억한다
TEST(LaneKeepingLaw, AnAbsurdFrameDoesNotStay) {
    LaneKeepingLaw law;
    for (int i = 0; i < 100; ++i) law.update(law_input(0.0, 20.0));
    LaneKeepingInput absurd = law_input(0.0, 20.0);
    absurd.middle[7] = 1000.0;
    EXPECT_GT(law.update(absurd), 10.0);
    LaneKeepingInput after = law_input(0.0, 20.0);
    after.desired_lat_accel = 0.25;  // 횡저크 한계 안에서 프레임 하나 동안 는 만큼
    EXPECT_LT(std::fabs(law.update(after)), 0.2);
}

// 다른 제어가 오래 10 cm 옆으로 달린 뒤 가운데에서 넘겨받으면, 그 10 cm를 갚으려고 핸들을 밀지 않는다
TEST(LaneKeepingLaw, OffsetLeftByAnotherControllerIsNotRemembered) {
    for (const double v : {12.0, 22.0}) {
        LaneKeepingLaw law, fresh;
        for (int i = 0; i < 400; ++i) law.update(law_input(0.1, v, false));
        for (int i = 0; i < 40; ++i) law.update(law_input(0.0, v, false));
        for (int i = 0; i < 40; ++i) fresh.update(law_input(0.0, v, false));
        EXPECT_NEAR(law.update(law_input(0.0, v)), fresh.update(law_input(0.0, v)), 1e-6);
    }
}

// 저속 벌과 고속 벌 사이(52~60 km/h)에서 요청이 끊기지 않는다
TEST(LaneKeepingLaw, SpeedsBlendWithoutAStep) {
    double previous = 0.0;
    for (int i = 0; i <= 120; ++i) {
        LaneKeepingLaw law;
        const double request = law.update(law_input(0.2, (50.0 + 0.1 * i) / 3.6));
        EXPECT_GT(request, 0.0) << "가운데가 오른쪽이면 오른쪽으로 간다";
        if (i > 0) {
            EXPECT_NEAR(request, previous, 0.005) << 50.0 + 0.1 * i;
        }
        previous = request;
    }
}

}  // namespace
