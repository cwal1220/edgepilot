// 순정 고정형 크루즈의 답(stock_pull_kph_per_s)과 설정 속도의 짐작(SetSpeedBelief). 설정 속도는 CAN에 없으므로, 버튼이
// 세였는지와 어디서 세였는지를 차의 움직임만 보고 알아내야 한다.
#include "controls/stock_cruise.h"

#include "car/can_frame.h"

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <functional>

namespace {

constexpr double kDt = 0.01;

// 이 차: 설정 속도에 1.7초 늦게 답한다. 누르면 짐작에도 알리고, count가 거짓이면 차는 세지 않는다.
struct Car {
    float speed_kph = 80.0f, set_kph = 80.0f;
    float pull = 0.0f, seen = 0.0f;  // 가감속과 그 1초 필터(km/h/s)
    float grade = 0.0f;              // 오르막이 +(km/h/s). 순정이 메우는 몫 밖의 것만 속도에 남는다
    SetSpeedStep step;
    SetSpeedBelief belief;

    explicit Car(float kph) : speed_kph(kph), set_kph(kph) { belief.reset(kph); }

    void press(int button, bool count = true, int times = 1) {
        belief.press(button, speed_kph, step, 0.25f);
        for (int i = 0; count && i < times; ++i) {
            const bool up = button == kCruiseButtonResume;
            if (up ? set_kph < speed_kph - step.step_kph : set_kph > speed_kph + step.step_kph) set_kph = speed_kph;
            set_kph += up ? step.step_kph : -step.step_kph;
        }
    }
    void run(double seconds) {
        for (double t = 0.0; t < seconds; t += kDt) {
            pull += (stock_pull_kph_per_s(set_kph - speed_kph) - pull) * static_cast<float>(kDt) / 1.7f;
            const float change = pull + 0.2f * grade;
            speed_kph += change * static_cast<float>(kDt);
            seen += (change - seen) * static_cast<float>(kDt);
            belief.update(speed_kph, seen, grade, step, kDt);
        }
    }
};

TEST(StockCruise, ItPullsHarderTheFurtherTheSetSpeedIsAndDistanceIsTheInverse) {
    EXPECT_FLOAT_EQ(stock_pull_kph_per_s(0.0f), 0.0f);
    EXPECT_FLOAT_EQ(stock_pull_kph_per_s(-0.6f), 0.0f) << "조금 빠른 것은 내버려 둔다";
    EXPECT_NEAR(stock_pull_kph_per_s(5.0f), 1.0f, 0.05f);
    EXPECT_NEAR(stock_pull_kph_per_s(-5.0f), -1.45f, 0.05f) << "줄이는 쪽이 세다";
    EXPECT_NEAR(stock_pull_kph_per_s(-30.0f), -4.6f, 0.1f) << "더 벌려도 더 세지지 않는다";
    for (const float pull : {-4.3f, -3.0f, -1.0f, -0.2f, 0.2f, 1.0f, 2.0f, 4.0f})
        EXPECT_NEAR(stock_pull_kph_per_s(stock_distance_kph(pull)), pull, 0.001f);
    EXPECT_GT(stock_distance_kph(-100.0f), -60.0f) << "낼 수 없는 세기에도 끝이 있다";
}

// 세인 것과 안 세인 것을 몇 초 안에 안다: 누른 여섯 번 가운데 몇 번이 세였든 따라간다.
TEST(StockCruise, TheBeliefFindsOutHowManyPressesCounted) {
    for (const int counted : {0, 2, 4, 6}) {
        Car car(80.0f);
        for (int i = 0; i < 6; ++i) {
            car.press(kCruiseButtonSet, i < counted);
            car.run(0.2);
        }
        car.run(4.0);
        EXPECT_NEAR(car.belief.set_kph(), car.set_kph, counted < 6 ? 2.1f : 4.1f) << counted;
        EXPECT_NEAR(car.belief.pull_kph_per_s(), car.pull, 0.7f) << counted;
    }
}

// 차가 설정보다 한 칸 넘게 빠르면 RES+는 지금 속도에서, 느리면 SET-도 지금 속도에서 센다(2026-12-31~2027-01-01의 버튼 34번).
// 한 칸 안이면 설정에서 센다.
TEST(StockCruise, APressAgainstTheMotionIsCountedFromTheSpeed) {
    Car car(80.0f);
    for (int i = 0; i < 8; ++i) {
        car.press(kCruiseButtonSet);
        car.run(0.2);
    }
    car.run(2.0);
    ASSERT_LT(car.set_kph, car.speed_kph - 8.0f);
    car.press(kCruiseButtonResume);
    EXPECT_NEAR(car.belief.set_kph(), car.speed_kph + 2.0f, 0.01f);
    EXPECT_NEAR(car.belief.set_kph(), car.set_kph, 0.01f);

    for (int i = 0; i < 5; ++i) car.press(kCruiseButtonResume);
    car.run(1.0);
    ASSERT_GT(car.set_kph, car.speed_kph + 6.0f);
    car.press(kCruiseButtonSet);
    EXPECT_NEAR(car.belief.set_kph(), car.speed_kph - 2.0f, 0.01f);

    SetSpeedBelief near;
    near.reset(80.0f);
    near.press(kCruiseButtonResume, 81.5f, SetSpeedStep(), 0.0f);
    EXPECT_NEAR(near.set_kph(), 82.0f, 0.01f);
}

// 설정에서만 세는 차라도 몇 초 안에 안다.
TEST(StockCruise, ACarThatCountsFromTheSetSpeedIsFoundOut) {
    Car car(80.0f);
    for (int i = 0; i < 8; ++i) {
        car.press(kCruiseButtonSet);
        car.run(0.2);
    }
    car.run(1.0);
    const float set_kph = car.set_kph + 2.0f;
    car.press(kCruiseButtonResume, false);
    car.set_kph = set_kph;
    car.run(4.0);
    EXPECT_NEAR(car.belief.set_kph(), car.set_kph, 4.1f);
}

// 한 번을 두 번으로 센 것, 짐작에 없는 설정도 따라잡는다.
TEST(StockCruise, TheBeliefFindsASetSpeedNobodyToldItAbout) {
    for (const float real_kph : {60.0f, 66.0f, 74.0f, 86.0f, 95.0f}) {
        Car car(80.0f);
        car.set_kph = real_kph;
        car.run(7.0);
        EXPECT_NEAR(car.belief.set_kph(), real_kph, std::fabs(real_kph - 80.0f) > 10.0f ? 4.1f : 2.1f) << real_kph;
    }
    Car twice(80.0f);
    for (int i = 0; i < 4; ++i) {
        twice.press(kCruiseButtonSet, true, 2);
        twice.run(0.3);
    }
    twice.run(5.0);
    EXPECT_NEAR(twice.belief.set_kph(), twice.set_kph, 4.1f);
}

// 근거가 없으면 짐작을 바꾸지 않는다: 설정을 붙잡은 차, 막 누른 버튼, 순정이 못 버티는 비탈.
TEST(StockCruise, WithoutEvidenceTheBeliefStays) {
    Car car(80.0f);
    car.run(120.0);
    EXPECT_NEAR(car.belief.set_kph(), 80.0f, 0.01f);
    car.press(kCruiseButtonResume, false);
    car.run(0.2);
    EXPECT_NEAR(car.belief.set_kph(), 82.0f, 0.01f) << "아직 모른다";
    car.run(6.0);
    EXPECT_NEAR(car.belief.set_kph(), 80.0f, 0.01f) << "안 세였다";

    Car hill(80.0f);
    hill.grade = -2.5f;  // 7 % 내리막
    hill.run(60.0);
    EXPECT_NEAR(hill.belief.set_kph(), 80.0f, 2.1f);
}

// 길게 가도 갈래의 무게가 깨지지 않는다: 아무 때나 눌러도 추정은 바닥과 유한한 값 안에 있고, 누르기를 멈추면 맞는다.
TEST(StockCruise, ManyPressesLeaveAFiniteBelief) {
    Car car(90.0f);
    for (int i = 0; i < 4000; ++i) {
        const bool up = std::sin(0.011 * i) + 0.4 * std::sin(0.37 * i) > 0.0;
        if (i % 3 == 0) car.press(up ? kCruiseButtonResume : kCruiseButtonSet, i % 4 != 0);
        car.run(0.1);
        ASSERT_TRUE(std::isfinite(car.belief.set_kph())) << i;
        ASSERT_TRUE(std::isfinite(car.belief.pull_kph_per_s())) << i;
        ASSERT_GE(car.belief.set_kph(), car.step.minimum_kph) << i;
        car.set_kph = std::clamp(car.set_kph, 30.0f, 140.0f);
    }
    car.run(20.0);
    EXPECT_NEAR(car.belief.set_kph(), car.set_kph, 2.1f);
}

// 버튼의 값어치: 더 줄여야 하면 SET-가, 더 올려야 하면 RES+가 빗나감을 줄이고, 맞으면 둘 다 늘린다. 줄여야 할 때 덜 줄이는 것이
// 더 무겁다.
TEST(StockCruise, ExpectedMissRanksTheButtons) {
    SetSpeedBelief belief;
    const SetSpeedStep step;
    belief.reset(80.0f);
    const auto miss = [&](int button, float wanted) { return belief.expected_miss(button, 80.0f, wanted, step); };
    EXPECT_LT(miss(kCruiseButtonSet, -2.0f), miss(0, -2.0f));
    EXPECT_GT(miss(kCruiseButtonResume, -2.0f), miss(0, -2.0f));
    EXPECT_LT(miss(kCruiseButtonResume, 1.0f), miss(0, 1.0f));
    EXPECT_GT(miss(kCruiseButtonSet, 0.0f), miss(0, 0.0f));
    EXPECT_GT(miss(kCruiseButtonResume, 0.0f), miss(0, 0.0f));
    belief.reset(stock_distance_kph(-3.0f) + 80.0f);
    const float weak = miss(0, -4.0f), strong = miss(0, -2.0f);  // 둘 다 1 km/h/s 빗나간다
    EXPECT_NEAR(strong, 1.0f, 0.01f);
    EXPECT_NEAR(weak, 1.6f, 0.01f);
    EXPECT_FLOAT_EQ(belief.likely_miss(0, 80.0f, -2.0f, step), strong) << "갈래가 하나면 같다";
}

}  // namespace
