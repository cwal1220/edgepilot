// 토크 횡제어기(TorqueController, openpilot LatControlTorque 이식): 0.3초 전 요청과의 비교, 속도별 비례
// 이득(KP_INTERP), latAccelOffset·롤 feedforward, 그리고 학습값 소비.
// 실제 곡률은 opendbc calc_curvature의 독립 전사본과, 출력 구조는 상류의 횡가속 공간 PID와 대조한다.
#include "car/car_specs.h"
#include "car/hyundai_can.h"
#include "controls/control_params.h"
#include "controls/lateral_torque.h"

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace {

constexpr int kCompareTicks = 30;  // 기본 비교 지연(torque_compare_delay 0.3초)

// 토크 제어기 입력: 앞쪽 넷과 학습값. 핸들 조작·안전 한계·요레이트는 기본값(없음)이다.
TorqueController::Input torque_in(bool active, float speed_mps, float curvature, float angle_deg,
                                  const LiveLateralParams &live = LiveLateralParams{}) {
    TorqueController::Input in;
    in.active = active;
    in.speed_mps = speed_mps;
    in.desired_curvature = curvature;
    in.steering_angle_deg = angle_deg;
    in.live = live;
    return in;
}

// v0.11식 지연 보정: 요청 스텝 직후 delay 동안은 P가 과거 요청(0)과 현재
// 측정(0)을 비교해 오차가 없어야 하고, 토크는 FF만으로 나와야 한다.
TEST(LateralTorque, DelayCompensatedError) {
    TorqueController torque;
    SteeringParams params;
    params.enabled = true;
    // 검증 대상은 요청 버퍼/지연 보상이다. 차량별 센서 트림은 배제한다.
    params.angle_offset_deg = 0.0f;
    const float v = 20.0f;

    // 요청 0으로 버퍼를 채운다
    for (int i = 0; i < 120; ++i) torque.update(torque_in(true, v, 0.0f, 0.0f), params);
    ASSERT_LT(std::fabs(torque.error()), 1e-6f) << "0 요청이 이어지면 오차가 없다";

    // 곡률 스텝. 조향각은 아직 0(차가 반응 전).
    torque.update(torque_in(true, v, 0.01f, 0.0f), params);
    ASSERT_LT(std::fabs(torque.error()), 1e-4f) << "스텝 직후 오차는 거의 0이다(지연 보상)";
    ASSERT_GT(torque.feedforward(), 1.0f) << "스텝은 feedforward가 바로 싣는다";

    // delay(31프레임)를 넘겨도 차가 반응하지 않으면 그때 오차가 나타난다
    for (int i = 0; i < 40; ++i) torque.update(torque_in(true, v, 0.01f, 0.0f), params);
    ASSERT_GT(torque.error(), 1.0f) << "지연이 지나도 못 따라간 만큼은 오차로 나타난다";
}

// inactive 동안에도 요청 버퍼가 갱신되어야 다시 결합할 때 낡은 요청과 비교되지 않는다.
TEST(LateralTorque, ReengageHasNoStaleBufferSpike) {
    TorqueController torque;
    SteeringParams params;
    params.enabled = true;
    // 검증 대상은 요청 버퍼/지연 보상이다. 차량별 센서 트림은 배제한다.
    params.angle_offset_deg = 0.0f;
    const float v = 20.0f;

    // 커브 요청으로 버퍼를 채운 뒤 해제
    for (int i = 0; i < 120; ++i) torque.update(torque_in(true, v, 0.01f, 0.0f), params);
    // inactive 동안 요청은 0으로 돌아간다 (직선 수동 주행)
    for (int i = 0; i < 120; ++i) torque.update(torque_in(false, v, 0.0f, 0.0f), params);
    // 직선에서 다시 결합: 버퍼가 신선하면 오차 ~0, 얼었다면 큰 스파이크
    torque.update(torque_in(true, v, 0.0f, 0.0f), params);
    ASSERT_LT(std::fabs(torque.error()), 1e-4f) << "다시 결합할 때 해제 전의 낡은 요청과 비교하지 않는다";
}

// 85도 일시정지가 풀릴 때처럼, 쉬는 동안(LateralController가 측정 곡률을 요청으로 넣는다) 핸들이 45도에서 풀리다가
// 조향을 다시 시작하면 0.3초(kCompareTicks) 동안의 비교 대상은 그때의 곡률이라 오차가 회전 쪽으로 크다. 그 동안은
// 오차를 쓰지 않는다: 다시 시작할 때 조향각만 다른 두 제어기의 토크가 그동안 같고, 그 뒤에는 갈린다.
TEST(LateralTorque, RestartUsesFeedforwardOnlyForTheDelay) {
    SteeringParams params;
    params.enabled = true;
    params.angle_offset_deg = 0.0f;
    const float v = 8.0f;
    TorqueController a, b;
    float angle = 45.0f;
    for (int i = 0; i < 150; ++i) {
        if (i >= 120) angle = 45.0f - 30.0f * static_cast<float>(i - 119) / 30.0f;  // 마지막 0.3초에 15도까지 푼다
        const float measured = VehicleModel::make(params).curvature_at_angle(v, angle);
        a.update(torque_in(false, v, measured, angle), params);
        b.update(torque_in(false, v, measured, angle), params);
    }
    int first_split = -1;
    for (int i = 0; i < 100; ++i) {
        // 계획은 직진. b만 조향각이 다르다(측정만 다른 같은 기록).
        const int ta = a.update(torque_in(true, v, 0.0f, 15.0f), params);
        const int tb = b.update(torque_in(true, v, 0.0f, 5.0f), params);
        if (i == 0) ASSERT_GT(std::fabs(a.error()), 0.5f) << "비교 대상은 핸들을 풀기 전의 곡률이다";
        // 그 오차를 쓰면 P가 회전 쪽 최대 토크로 민다. 피드포워드(직진 요청, 편향, 저크 마찰)만이면 작다.
        if (i < kCompareTicks) EXPECT_LT(std::fabs(a.normalized_output()), 0.2f) << "tick " << i;
        if (first_split < 0 && ta != tb) first_split = i;
    }
    EXPECT_EQ(first_split, kCompareTicks) << "그동안은 측정을 보지 않고 그 뒤부터 오차로 따른다";
}

// 토크 컨트롤러는 torque_compare_delay(0.3초) 전의 요청을 지금 측정과 비교한다: 계단 요청이 30틱 뒤에 오차로 나타난다.
// 0이면 상류처럼 경로 지연 전의 요청이다.
TEST(LateralTorque, ComparesTheRequestOfTheCompareDelayAgo) {
    const auto first_error = [](float compare_delay_s) {
        SteeringParams params;
        params.angle_offset_deg = 0.0f;  // 조향각 0이면 측정 곡률 0
        params.torque_compare_delay = compare_delay_s;
        TorqueController torque;
        for (int i = -20; i < 130; ++i) {
            TorqueController::Input in = torque_in(true, 20.0f, i >= 0 ? 0.002f : 0.0f, 0.0f);
            in.path_delay_s = 0.5f;
            torque.update(in, params);
            if (std::fabs(torque.error()) > 1e-6f) return i;
        }
        return -1;
    };
    EXPECT_EQ(first_error(SteeringParams{}.torque_compare_delay), kCompareTicks);
    EXPECT_EQ(first_error(0.1f), 10);
    EXPECT_EQ(first_error(0.0f), 50) << "경로 지연";
}

// 요청과 조향각을 붙잡아 둔 채 1.2초 뒤의 비례 이득(P / 오차). 적분, 마찰, 편향은 0으로 두고 출력에서 FF를 뺀다.
float held_gain(float speed_mps, float curvature, float angle_deg, SteeringParams params = {}) {
    params.angle_offset_deg = 0.0f;
    params.torque_ki = 0.0f;
    params.torque_friction = 0.0f;
    params.torque_lat_accel_offset = 0.0f;
    TorqueController torque;
    for (int i = 0; i < 120; ++i) torque.update(torque_in(true, speed_mps, curvature, angle_deg), params);
    EXPECT_LT(std::fabs(torque.normalized_output()), torque_output_limit(params)) << "포화하지 않는 경우여야 한다";
    const float pid =
        static_cast<float>(kTorqueOutputSign) * torque.normalized_output() * params.torque_lat_accel_factor;
    return (pid - torque.feedforward()) / torque.error();
}

// 속도별 비례 이득(openpilot KP_INTERP)과 저속 직선 배율: 36 km/h 아래 직선에서만 0.7배이고, 회전(요청 곡률 0.008 위)과
// 54 km/h 위는 원래 이득이다. 오차는 횡가속도뿐이고 저속 곡률 항(LOW_SPEED_Y)은 없다.
TEST(LateralTorque, GainFollowsSpeedAndSoftensOnSlowStraights) {
    EXPECT_NEAR(held_gain(35.0f, 0.0f, 1.0f), 0.8f, 1e-3f) << "30 m/s 위는 마지막 점";
    EXPECT_NEAR(held_gain(16.0f, 0.0f, 1.0f), 2.0f - 1.2f / 15.0f, 1e-3f) << "직선이라도 54 km/h 위는 그대로";
    EXPECT_NEAR(held_gain(12.5f, 0.0f, 1.0f), 2.75f * 0.85f, 1e-3f) << "10~15 m/s 사이는 배율의 절반";
    EXPECT_NEAR(held_gain(10.0f, 0.0f, 1.0f), 3.5f * 0.7f, 1e-3f) << "저속 직선";
    EXPECT_NEAR(held_gain(5.0f, 0.0f, 1.0f), 11.5f * 0.7f, 1e-2f);
    // 양의 곡률은 음의 조향각이다: 거의 따라가 출력이 포화하지 않는다
    EXPECT_NEAR(held_gain(10.0f, 0.009f, -26.0f), 3.5f, 1e-2f) << "회전은 저속이어도 원래 이득";
    SteeringParams other;
    other.torque_kp = 1.4f;
    other.torque_straight_kp_scale = 1.0f;
    EXPECT_NEAR(held_gain(35.0f, 0.0f, 1.0f, other), 1.4f, 1e-3f) << "torque_kp는 곡선의 마지막 점";
    EXPECT_NEAR(held_gain(10.0f, 0.0f, 1.0f, other), 3.5f, 1e-3f) << "배율 1은 상류";

    // 회전에서 직선으로: 요청이 0이 된 뒤에도 비교 대상이 곡률을 들고 있는 0.3초 동안은 원래 이득이다
    SteeringParams params;
    params.angle_offset_deg = 0.0f;
    params.torque_ki = 0.0f;
    params.torque_friction = 0.0f;
    params.torque_lat_accel_offset = 0.0f;
    TorqueController torque;
    const float v = 10.0f;
    for (int i = 0; i < 120; ++i) torque.update(torque_in(true, v, 0.009f, -26.0f), params);
    for (int i = 0; i < 40; ++i) {
        torque.update(torque_in(true, v, 0.0f, -12.0f), params);
        const float pid =
            static_cast<float>(kTorqueOutputSign) * torque.normalized_output() * params.torque_lat_accel_factor;
        ASSERT_LT(std::fabs(torque.normalized_output()), torque_output_limit(params)) << i;
        const bool turning = i < kCompareTicks;
        ASSERT_NEAR((pid - torque.feedforward()) / torque.error(), turning ? 3.5f : 3.5f * 0.7f, 0.05f) << i;
    }

    // 오차가 순수 횡가속도인지 확인한다(LOW_SPEED_Y가 있으면 저속에서 수십 배로 커진다)
    TorqueController slow;
    for (int i = 0; i < 120; ++i) slow.update(torque_in(true, 4.0f, 0.002f, 3.0f), params);
    ASSERT_NEAR(slow.error(), (0.002f - slow.actual_curvature()) * 16.0f, 1e-4f);
}

// latAccelOffset: 상수 편향이 FF에서 그대로 빠져야 한다.
TEST(LateralTorque, LatAccelOffsetShiftsFeedforward) {
    TorqueController a, b;
    SteeringParams params;
    params.enabled = true;
    params.torque_lat_accel_offset = 0.0f;
    SteeringParams offset_params = params;
    offset_params.torque_lat_accel_offset = 0.25f;
    for (int i = 0; i < 120; ++i) {
        a.update(torque_in(true, 20.0f, 0.002f, 1.0f), params);
        b.update(torque_in(true, 20.0f, 0.002f, 1.0f), offset_params);
    }
    const float diff = a.feedforward() - b.feedforward();
    ASSERT_NEAR(diff, 0.25f, 1e-3f) << "lat_accel_offset은 feedforward에서 정확히 빠진다";
}

LiveLateralParams odd_live_params() {
    LiveLateralParams live;
    live.vehicle_learned = true;
    live.steer_ratio = 13.1f;
    live.stiffness_factor = 0.7f;
    live.angle_offset_deg = 2.5f;
    live.roll_rad = 0.04f;
    live.torque_learned = true;
    live.lat_accel_factor = 3.0f;
    live.lat_accel_offset = 0.2f;
    live.friction = 0.05f;
    return live;
}

// 켜면 실제 곡률은 opendbc VehicleModel(update_params(x, sr) → calc_curvature(sa, u, roll))을
// 부호 반전한 값이다. double 독립 전사본과 비교한다. 강성은 질량당 값이고 질량은 1이다(opendbc 2026-10-12).
double upstream_measured_curvature(const SteeringParams &p, const LiveLateralParams &live, double angle_deg, double u) {
    const double civic_m = 1462.0, civic_l = 2.70, civic_af = civic_l * 0.4;
    const double civic_ar = civic_l - civic_af;
    const double m = 1.0, l = kWheelbaseM, af = kCenterToFrontM, ar = l - af;
    const double tsf = p.tire_stiffness_factor, x = std::max<double>(live.stiffness_factor, 0.1);
    const double cf = 192150.0 * tsf / civic_m * (ar / l) / (civic_ar / civic_l) * x;
    const double cr = 202500.0 * tsf / civic_m * (af / l) / (civic_af / civic_l) * x;
    const double sf = m * (cf * af - cr * ar) / (l * l * cf * cr);
    const double factor = 1.0 / (1.0 - sf * u * u) / l;  // 상류 (1 - steerRatioRear) = 1
    const double sa = (angle_deg - live.angle_offset_deg) * 3.14159265358979323846 / 180.0;
    const double roll = std::fabs(sf) < 1e-6 ? 0.0 : 9.81 * live.roll_rad / ((1.0 / sf) - u * u);
    return -(factor * sa / std::max<double>(live.steer_ratio, 0.1) + roll);
}

TEST(LateralTorque, LiveVehicleParamsFollowVehicleModel) {
    SteeringParams params;
    params.enabled = true;
    LiveLateralParams live = odd_live_params();
    live.torque_learned = false;
    for (float u : {3.0f, 12.0f, 27.0f}) {
        for (float angle : {-30.0f, 0.0f, 4.0f}) {
            TorqueController torque;
            const float got = torque.estimate_actual_curvature(u, angle, VehicleModel::make(params, live));
            const double want = upstream_measured_curvature(params, live, angle, u);
            ASSERT_NEAR(got, want, 2e-6 * std::fabs(want) + 1e-9)
                << "실시간 SR·강성·오프셋·롤이 opendbc calc_curvature를 따른다";
        }
    }
    // 롤은 FF에서 roll·g를 뺀다(마찰은 포화 구간이라 같다)
    TorqueController with_roll, without_roll;
    LiveLateralParams flat = live;
    flat.roll_rad = 0.0f;
    for (int i = 0; i < 150; ++i) {
        with_roll.update(torque_in(true, 20.0f, 0.004f, 1.0f, live), params);
        without_roll.update(torque_in(true, 20.0f, 0.004f, 1.0f, flat), params);
    }
    ASSERT_NEAR(with_roll.feedforward() - without_roll.feedforward(), -live.roll_rad * 9.81f, 1e-4f)
        << "실시간 롤은 feedforward에서 roll*g를 뺀다";
}

// 상류는 PID를 횡가속 공간에서 돌리고 끝에서 latAccelFactor로 나눈다. 그러면 마찰이 없을 때
// 출력 × latAccelFactor가 배율과 무관하다(사전값 경로 포함). 마찰은 토크 공간에 그대로,
// 절편은 −offset/latAccelFactor로 더해진다.
TEST(LateralTorque, LiveTorqueParamsMatchUpstreamStructure) {
    SteeringParams params;
    params.enabled = true;
    params.torque_friction = 0.0f;
    params.torque_lat_accel_offset = 0.0f;  // 사전값 경로도 절편 없이 비교한다
    const float prior = params.torque_lat_accel_factor;
    auto run = [&](bool use, float factor, float offset, float friction, std::vector<float> *out) {
        TorqueController torque;
        LiveLateralParams live;
        live.torque_learned = use;
        live.lat_accel_factor = factor;
        live.lat_accel_offset = offset;
        live.friction = friction;
        for (int i = 0; i < 300; ++i) {
            const float desired = 0.0015f * std::sin(0.03f * i);
            const float angle = -1.5f * std::sin(0.03f * i - 0.4f);  // 양의 곡률은 음의 조향각이다
            torque.update(torque_in(true, 20.0f, desired, angle, live), params);
            out->push_back(torque.normalized_output());
        }
    };
    std::vector<float> base, low, high, offset, friction;
    run(false, 0.0f, 0.0f, 0.0f, &base);
    run(true, 3.0f, 0.0f, 0.0f, &low);
    run(true, 5.5f, 0.0f, 0.0f, &high);
    run(true, 3.0f, 0.1f, 0.0f, &offset);
    run(true, 3.0f, 0.0f, 0.05f, &friction);
    float worst_scale = 0.0f, worst_offset = 0.0f, worst_friction = 0.0f;
    for (size_t i = 0; i < base.size(); ++i) {
        // 출력이 포화하지 않는다
        ASSERT_LT(std::fabs(base[i]), torque_output_limit(params));
        ASSERT_LT(std::fabs(low[i]), torque_output_limit(params));
        const float ref = base[i] * prior;
        worst_scale = std::max({worst_scale, std::fabs(low[i] * 3.0f - ref), std::fabs(high[i] * 5.5f - ref)});
        worst_offset = std::max(worst_offset, std::fabs((offset[i] - low[i]) * 3.0f + kTorqueOutputSign * 0.1f));
        // 마찰은 |오차| < 0.2에서 선형이라 차이가 토크 공간 0.05 이하, 부호는 오차를 따른다
        worst_friction = std::max(worst_friction, std::fabs(friction[i] - low[i]) - 0.05f);
    }
    ASSERT_LT(worst_scale, 2e-5f) << "출력×latAccelFactor는 배율과 무관하다";
    ASSERT_LT(worst_offset, 2e-5f) << "학습한 오프셋은 -offset/latAccelFactor로 들어간다";
    ASSERT_LT(worst_friction, 1e-6f) << "마찰은 토크 공간의 항이고 계수로 제한된다";
}

// 비활성이면 토크 0을 내고 적분기를 지운다. 상류(#24606)는 남기지만, 녹화 폐루프 재생에서 남긴 적분이 정차 뒤
// 출발의 차선 오차를 키웠다(lateral_torque.cc). 다시 켜면 새로 쌓는다.
TEST(LateralTorque, IntegratorResetsWhenInactive) {
    SteeringParams params;
    params.enabled = true;
    params.angle_offset_deg = 0.0f;
    params.torque_friction = 0.0f;
    TorqueController torque;
    for (int i = 0; i < 300; ++i) torque.update(torque_in(true, 20.0f, 0.001f, 0.0f), params);
    ASSERT_GT(torque.integral(), 0.05f) << "오차가 이어지면 적분이 쌓인다";
    ASSERT_EQ(torque.update(torque_in(false, 20.0f, 0.001f, 0.0f), params), 0);
    EXPECT_EQ(torque.normalized_output(), 0.0f);
    EXPECT_EQ(torque.integral(), 0.0f) << "비활성 틱에 적분기를 지운다";
}

// 상류 common/pid.py: 이미 한계에 걸린 방향으로는 적분이 움직이지 않는다(적분이 음수여도 양의 오차로 0 쪽으로
// 풀지 않는다). 적분 자체도 ±latAccelFactor 안이다. 예전 이식(0.8 PIController)은 한계에서도 0 쪽이면 풀었다.
TEST(LateralTorque, IntegratorDoesNotMoveWhileClipping) {
    SteeringParams params;
    params.enabled = true;
    params.angle_offset_deg = 0.0f;
    params.torque_friction = 0.0f;
    params.torque_lat_accel_offset = 0.0f;
    // 한계는 steer_torque_max(280)다: 정규화 280/384
    const float limit = torque_output_limit(params);
    ASSERT_NEAR(limit, 280.0f / 384.0f, 1e-6f);
    TorqueController torque;
    for (int i = 0; i < 1500; ++i) torque.update(torque_in(true, 20.0f, -0.0008f, 0.0f), params);
    const float negative = torque.integral();
    ASSERT_LT(negative, -0.1f);
    ASSERT_GT(negative, -params.torque_lat_accel_factor * limit);
    // 요청을 크게 바꾸면 FF가 바로 출력을 양의 한계에 붙인다. 오차는 조향 지연만큼 뒤에 양수가 된다.
    float held = 0.0f;
    int positive_frames = 0;
    for (int i = 0; i < 300; ++i) {
        torque.update(torque_in(true, 20.0f, 0.03f, 0.0f), params);
        ASSERT_GE(std::fabs(torque.normalized_output()), limit - 1e-6f);
        if (torque.error() <= 0.0f) continue;
        if (positive_frames++ == 0) held = torque.integral();
        ASSERT_EQ(torque.integral(), held) << "출력이 양의 한계에 붙어 있으면 양의 오차로 적분을 풀지 않는다 " << i;
    }
    ASSERT_GT(positive_frames, 100);
    EXPECT_LT(held, 0.0f) << "적분은 음수인 채다";

    TorqueController bounded;
    for (int i = 0; i < 20000; ++i) bounded.update(torque_in(true, 35.0f, 0.0004f, 0.0f), params);
    // 출력이 한계를 넘기 직전 값에서 적분이 멈춘다: P + 적분 + FF <= 한계(30 m/s 위의 kp는 0.8)
    const float desired = 0.0004f * 35.0f * 35.0f;
    EXPECT_LE(bounded.integral() + (1.0f + 0.8f) * desired, params.torque_lat_accel_factor * limit + 1e-3f);
    EXPECT_GT(std::fabs(bounded.normalized_output()), limit - 0.01f);
}

// 출력은 steer_torque_max에서 멈춘다(K7 MDPS는 LKAS 명령 약 290 위로 힘을 더 내지 않는다). 정규화는 384 기준
// 그대로라 같은 횡가속 요청의 토크는 한계 아래에서 같다. 384면 예전과 같다.
TEST(LateralTorque, OutputStopsAtSteerTorqueMax) {
    SteeringParams params;
    params.angle_offset_deg = 0.0f;
    params.torque_lat_accel_offset = 0.0f;
    ASSERT_EQ(params.steer_torque_max, 280);
    SteeringParams old = params;
    old.steer_torque_max = 384;
    const auto run = [](const SteeringParams &p, float curvature, int ticks) {
        TorqueController torque;
        int peak = 0, last = 0;
        for (int i = 0; i < ticks; ++i) {
            last = torque.update(torque_in(true, 20.0f, curvature, 0.0f), p);
            peak = std::max(peak, std::abs(last));
        }
        return std::make_pair(peak, last);
    };
    // 20 m/s에서 3 m/s²를 요구하고 차는 따르지 않는다(조향각 0): 출력이 한계에 붙는다
    EXPECT_EQ(run(params, 0.0075f, 300), std::make_pair(280, -280)) << "280에서 멈춘다(제어 부호 오른쪽 = MDPS 음수)";
    EXPECT_EQ(run(old, 0.0075f, 300), std::make_pair(384, -384)) << "384면 예전 한계";
    EXPECT_EQ(run(params, -0.0075f, 300).first, 280) << "양쪽 같다";
    // 한계 아래에서는 P·I·FF가 다 같은 토크를 낸다: 0.4 m/s²를 3초 요구하고 차는 따르지 않아 적분기도 자란다
    const auto trace = [](const SteeringParams &p) {
        TorqueController torque;
        std::vector<int> out;
        for (int i = 0; i < 300; ++i) out.push_back(torque.update(torque_in(true, 20.0f, 0.001f, 0.0f), p));
        return out;
    };
    const std::vector<int> below = trace(params);
    EXPECT_EQ(below, trace(old));
    const auto peak =
        std::abs(*std::max_element(below.begin(), below.end(), [](int a, int b) { return std::abs(a) < std::abs(b); }));
    EXPECT_LT(peak, 280) << "한계에 닿지 않은 구간이다";
    EXPECT_GT(std::abs(below.back()), std::abs(below[50]) + 10) << "P·I가 FF 위로 토크를 더했다";
}

// 달리는 중에 한계를 낮추면(웹 콘솔 384 → 290) 적분기도 다음 틱에 새 한계 안으로 들어간다. windup 방지는 한계에 걸린
// 동안 적분기를 그대로 두므로, 그러지 않으면 옛 한계 근처의 적분기가 출력을 새 한계에 더 오래 붙잡는다.
TEST(LateralTorque, LoweringTheLimitPullsTheIntegratorIn) {
    SteeringParams params;
    params.angle_offset_deg = 0.0f;
    params.torque_lat_accel_offset = 0.0f;
    params.torque_ki = 3.0f;
    params.torque_friction = 0.0f;
    params.steer_torque_max = kHyundaiSteerMax;
    const float laf = params.torque_lat_accel_factor;
    SteeringParams lowered = params;
    lowered.steer_torque_max = 290;
    const float limit = laf * torque_output_limit(lowered);
    // 요구는 직진인데 차가 조금 돌고 있다(조향각 -1도): 작은 오차가 쌓여 적분기가 새 한계 너머까지 찬다
    const auto in = torque_in(true, 20.0f, 0.0f, -1.0f);
    TorqueController torque;
    for (int i = 0; i < 2000; ++i) torque.update(in, params);
    ASSERT_GT(std::fabs(torque.integral()), limit + 0.3f) << "적분기가 새 한계 너머에 있다";
    for (int i = 0; i < 5; ++i) {
        EXPECT_LE(std::abs(torque.update(in, lowered)), 290) << "tick " << i;
        EXPECT_LE(std::fabs(torque.integral()), limit + 1e-5f) << "tick " << i;
    }
}

// 마찰 보상 deadzone(steering_angle_deadzone_deg, 1도): 그 조향각이 만드는 횡가속 안의 오차에는 마찰 보상이 없고,
// 밖은 그만큼 줄인 오차로 보상한다. 40 km/h부터 줄여 60 km/h 위에서는 꺼진다.
TEST(LateralTorque, FrictionDeadzoneOnlyAtLowSpeed) {
    SteeringParams params;
    params.angle_offset_deg = 0.0f;
    params.torque_ki = 0.0f;
    params.torque_lat_accel_offset = 0.0f;
    // 요청 0에서 조향각을 붙잡은 채의 FF는 마찰 보상뿐이다. |오차| < 0.2에서 오차에 비례한다
    const auto friction = [&](float v, float angle_deg) {
        TorqueController torque;
        for (int i = 0; i < 120; ++i) torque.update(torque_in(true, v, 0.0f, angle_deg), params);
        EXPECT_LT(std::fabs(torque.error()), 0.2f);
        return torque.feedforward() / (torque.error() / 0.2f * params.torque_friction * params.torque_lat_accel_factor);
    };
    EXPECT_NEAR(friction(8.0f, 0.5f), 0.0f, 1e-6f) << "1도 안의 오차";
    EXPECT_NEAR(friction(8.0f, 2.0f), 0.5f, 0.01f) << "2도의 오차는 1도만큼 줄어든다";
    EXPECT_NEAR(friction(50.0f / 3.6f, 0.4f), 0.0f, 1e-6f) << "50 km/h에서는 0.5도만 쓴다";
    EXPECT_GT(friction(50.0f / 3.6f, 0.6f), 0.1f);
    EXPECT_NEAR(friction(20.0f, 0.2f), 1.0f, 0.01f) << "60 km/h 위에는 없다";
    params.steering_angle_deadzone_deg = 0.0f;
    EXPECT_NEAR(friction(8.0f, 0.5f), 1.0f, 0.01f) << "0이면 상류";
}

// 유한하지 않은 값이 들어와도 한쪽 최대 토크가 아니라 0을 낸다(상류 controlsd: 유한하지 않은 actuator 값은 0).
// clamp_float는 NaN을 하한으로 돌려주므로 막지 않으면 PID가 -한계를 내고 +steer_max가 나갔다(2026-09-24 NaN 속도).
TEST(LateralTorque, NonFiniteInputsGiveZeroTorque) {
    SteeringParams params;
    // 학습 조향비가 NaN이면 실제 곡률이 NaN이 된다: 토크는 0이고 적분기에 NaN이 남지 않는다
    LiveLateralParams nan_ratio;
    nan_ratio.vehicle_learned = true;
    nan_ratio.steer_ratio = NAN;
    TorqueController torque;
    for (int i = 0; i < 100; ++i) {
        ASSERT_EQ(torque.update(torque_in(true, 20.0f, 0.001f, 1.0f, nan_ratio), params), 0) << "틱 " << i;
        ASSERT_TRUE(std::isfinite(torque.integral()));
    }
    EXPECT_EQ(torque.nonfinite_ticks(), 100u);
    EXPECT_EQ(torque.normalized_output(), 0.0f);
    // 값이 돌아오면 다음 틱부터 다시 계산한다
    EXPECT_NE(torque.update(torque_in(true, 20.0f, 0.001f, 1.0f), params), 0);
}

// 역을 쓰는 설정을 켜도 역의 몫이 0이면 토크는 끈 것과 같다
TEST(LateralTorque, InverseShareZeroIsThePid) {
    for (bool SteeringParams::*setting : {&SteeringParams::lane_keeping_law, &SteeringParams::action_mode}) {
        SteeringParams on, off;
        on.*setting = true;
        TorqueController a, b;
        for (int i = 0; i < 1000; ++i) {
            const float t = 0.01f * static_cast<float>(i);
            const TorqueController::Input in =
                torque_in(i % 400 > 30, 20.0f, 0.002f * std::sin(1.3f * t), -10.0f * std::sin(1.3f * t - 0.4f));
            ASSERT_EQ(a.update(in, on), b.update(in, off)) << i;
        }
    }
}

// 이 속도에서 횡가속 accel(오른쪽이 +)을 만드는 조향각(도)
float angle_for(const SteeringParams &params, const LiveLateralParams &live, float v, float accel) {
    const VehicleModel model = VehicleModel::make(params, live);
    const float at_one = model.curvature_at_angle(v, 1.0f) - model.curvature_at_angle(v, 0.0f);
    return (accel / (v * v) - model.curvature_at_angle(v, 0.0f)) / at_one;
}

// 요청이 늘고 있으면 마찰 보상을 미리 낸다: 비교하는 요청(0.3초 전)보다 0.19초 뒤에 낸 요청의 저크 0.4 m/s³에 0.3을
// 곱해 오차 0.12 m/s²처럼 센다(보상은 0.2에서 다 찬다). 핸들은 비교하는 요청 그대로라 오차는 0이다.
TEST(LateralTorque, FrictionLeadsWithTheRequestsJerk) {
    SteeringParams params;
    params.angle_offset_deg = 0.0f;
    params.torque_ki = 0.0f;
    params.torque_lat_accel_offset = 0.0f;
    const float v = 20.0f;
    const auto request = [](int i) { return 0.004f * static_cast<float>(std::max(0, i - 100)); };
    TorqueController torque;
    int first = -1;
    float lead = 0.0f;
    for (int i = 0; i < 300; ++i) {
        const float wheel = angle_for(params, LiveLateralParams{}, v, request(i - kCompareTicks));
        torque.update(torque_in(true, v, request(i) / (v * v), wheel), params);
        lead = (torque.feedforward() - request(i)) / (params.torque_friction * params.torque_lat_accel_factor);
        if (first < 0 && lead > 1e-3f) first = i - 101;  // 101에서 늘기 시작한다
    }
    EXPECT_EQ(first, 10) << "11틱 전 요청의 앞뒤를 뺀다";
    EXPECT_NEAR(lead, 0.6f, 0.01f);
}

// 법칙이 다 맡은 채 요청과 핸들이 seconds 동안 이어진 뒤의 토크(raw, 오른쪽이 +). 핸들은 요청보다 short만큼 덜 돌아
// 있다. in의 나머지는 부르는 쪽이 정한다.
struct Steady {
    float kph = 80.0f, request = 0.0f, slope = 0.0f, short_of = 0.0f, seconds = 1.0f;
    float roll_rad = 0.0f;
    bool pressed = false;
    int slope_ticks = 1000;  // 기울기는 마지막 이만큼만 있고 그 전에는 요청이 그대로다
};
float inverse_raw(const Steady &s, TorqueController *torque = nullptr, float share = 1.0f) {
    SteeringParams params;
    params.lane_keeping_law = true;
    params.angle_offset_deg = 0.0f;
    params.torque_lat_accel_offset = 0.0f;
    TorqueController own;
    if (torque == nullptr) torque = &own;
    LiveLateralParams live;
    live.vehicle_learned = s.roll_rad != 0.0f;
    live.steer_ratio = params.steer_ratio;
    live.roll_rad = s.roll_rad;
    const float v = s.kph / 3.6f;
    const int ticks = static_cast<int>(std::lround(s.seconds * 100.0f));
    for (int i = 1 - ticks; i <= 0; ++i) {
        const float request = s.request + s.slope * 0.01f * static_cast<float>(std::max(i, -s.slope_ticks));
        TorqueController::Input in =
            torque_in(true, v, request / (v * v), angle_for(params, live, v, request - s.short_of), live);
        in.steering_pressed = s.pressed;
        in.inverse_share = share;
        torque->update(in, params);
    }
    return static_cast<float>(kTorqueOutputSign * kHyundaiSteerMax) * torque->normalized_output();
}

// 핸들 플랜트의 역(inverse_torque)은 요청대로 핸들을 두는 데 드는 토크를 낸다. 80 km/h에서 384 raw는 3.28 m/s²(잰 3.9의
// 0.84배)이고, 핸들은 -0.11 m/s² 쪽으로, 도로 기울기에는 그 0.71배만큼 쏠린다. 40 km/h에서는 2.18 m/s²다.
TEST(LateralTorque, InverseTorqueCarriesTheLoad) {
    EXPECT_NEAR(inverse_raw({80.0f, 1.0f}), 384.0f * (1.0f + 0.11f) / 3.276f, 2.0f);
    EXPECT_NEAR(inverse_raw({80.0f, -1.0f}), 384.0f * (-1.0f + 0.11f) / 3.276f, 2.0f);
    EXPECT_NEAR(inverse_raw({40.0f, 0.5f}), 384.0f * (0.5f + 0.11f) / 2.184f, 2.0f);
    Steady banked{80.0f, 1.0f};
    banked.roll_rad = 0.03f;
    EXPECT_NEAR(inverse_raw(banked) - inverse_raw({80.0f, 1.0f}), -384.0f * 0.71f * 0.03f * 9.81f / 3.276f, 2.0f);
    const std::pair<float, float> plant[] = {{28.0f, 1.8f}, {50.0f, 3.4f}, {60.0f, 3.6f}, {70.0f, 3.8f},
                                             {90.0f, 4.3f}, {99.0f, 4.5f}, {115.0f, 4.9f}};
    for (const auto &[kph, accel] : plant)
        EXPECT_NEAR(inverse_raw({kph, 0.5f}) - inverse_raw({kph, 0.0f}), 384.0f * 0.5f / (0.84f * accel), 1.0f) << kph;
}

// 요청이 늘고 있으면 핸들의 늦음과 마찰만큼 미리 더 낸다. 남은 오차에는 비례 토크를 더하고(이득은 저속과 고속이
// 다르다), 오래 남으면 적분항이 조금씩 지운다. 운전자가 핸들을 쥔 동안에는 적분하지 않는다.
TEST(LateralTorque, InverseTorqueCorrectsTheWheel) {
    for (const auto &[kph, more] : {std::pair{40.0f, 39.4f}, std::pair{80.0f, 13.1f}}) {
        Steady rising{kph, 1.0f, 0.3f};
        rising.short_of = 0.08f * 0.3f;  // 비교하는 요청은 0.08초 전 것이라 오차는 0이다
        EXPECT_NEAR(inverse_raw(rising) - inverse_raw({kph, 1.0f}), more, 2.0f) << kph;
    }

    const auto extra = [](float kph, float seconds, bool pressed) {
        Steady s{kph, 1.0f};
        s.short_of = 0.05f;
        s.seconds = seconds;
        s.pressed = pressed;
        const float steady = inverse_raw({kph, 1.0f});
        return (inverse_raw(s) - steady) / (steady - inverse_raw({kph, 0.0f})) / 0.05f;
    };
    const float low = extra(40.0f, 0.5f, false), high = extra(80.0f, 0.5f, false);
    EXPECT_NEAR(low, 1.74f, 0.15f);
    EXPECT_NEAR(high, 3.8f, 0.25f);
    EXPECT_NEAR(extra(52.0f, 0.5f, false), low, 0.1f) << "52 km/h까지는 저속 벌";
    EXPECT_NEAR(extra(40.0f, 20.5f, false) - low, 20.0f * 0.07f, 0.3f) << "적분항";
    EXPECT_NEAR(extra(80.0f, 20.5f, false) - high, 20.0f * 0.22f, 0.5f) << "적분항";
    EXPECT_NEAR(extra(80.0f, 20.5f, true), high, 0.2f) << "운전자가 쥔 동안";
}

// 요청의 기울기는 계획이 바뀔 때마다 꺾이므로 50 ms로 거른다: 0.05초째 늘고 있는 요청에는 미리 내는 토크(39.4 raw)를
// 아직 다 내지 않는다
TEST(LateralTorque, InverseTorqueSmoothsTheRequestsSlope) {
    Steady rising{40.0f, 1.0f, 0.3f};
    rising.slope_ticks = 5;
    rising.short_of = 0.05f * 0.3f;
    const float ahead = inverse_raw(rising) - inverse_raw({40.0f, 1.0f});
    EXPECT_GT(ahead, 0.5f * 39.4f);
    EXPECT_LT(ahead, 0.9f * 39.4f);
}

// 비례항에는 한계가 있어, 요청과 크게 어긋난 핸들(운전자의 손)과 힘껏 싸우지 않는다
TEST(LateralTorque, InverseTorqueDoesNotFightALargeError) {
    for (const float kph : {40.0f, 90.0f}) {
        Steady held{kph};
        held.pressed = true;
        held.short_of = 1.0f;
        const float torque = inverse_raw(held);
        EXPECT_GT(torque, 38.0f) << "제자리로 되돌리려는 토크는 낸다";
        EXPECT_LT(torque, 135.0f);
        held.short_of = 2.0f;
        EXPECT_NEAR(inverse_raw(held), torque, 1.0f) << "두 배로 어긋나도 더 세게 밀지 않는다";
    }
}

// 쉬는 쪽의 적분항은 나가는 토크를 따라간다. 그래서 법칙이 넘겨받을 때도, 법칙이 2분 동안 지우지 못한 오차를 안고
// 있다가 PID에 돌려줄 때도 토크가 뛰지 않는다. PID가 혼자 적분하게 두면 그동안 쌓인 만큼 차를 옆으로 민다.
TEST(LateralTorque, HandingOverDoesNotStepTheTorque) {
    for (const float kph : {45.0f, 90.0f}) {
        Steady s{kph, 0.3f};
        s.short_of = 0.05f;
        TorqueController torque;
        s.seconds = 5.0f;
        const float pid = inverse_raw(s, &torque, 0.0f);
        s.seconds = 0.01f;
        EXPECT_NEAR(inverse_raw(s, &torque, 1.0f), pid, 3.0f) << kph;
        s.seconds = 120.0f;
        const float law = inverse_raw(s, &torque, 1.0f);
        s.seconds = 0.01f;
        EXPECT_NEAR(inverse_raw(s, &torque, 0.0f), law, 20.0f) << kph;
    }
}

// 법칙이 커브로 들어가며 낸 토크는 PID의 적분항에 쌓이지 않는다: 커브에서 돌려받고 직선으로 나온 PID의 토크는 내내
// PID가 조향한 것과 같다. 쌓이면 직선에서 차를 커브 안쪽으로 민다.
TEST(LateralTorque, ABendOnTheLawDoesNotChargeThePid) {
    SteeringParams params;
    params.lane_keeping_law = true;
    params.angle_offset_deg = 0.0f;
    params.torque_lat_accel_offset = 0.0f;
    const float v = 40.0f / 3.6f;
    // t초의 요청(m/s²): 1초에 직선에서 1.3 m/s²까지 들어가 2초를 돌고 1초에 나온다
    const auto request = [](float t) { return 1.3f * std::clamp(std::min(t - 1.0f, 5.0f - t), 0.0f, 1.0f); };
    TorqueController handed_back, pid;
    for (int i = 0; i < 700; ++i) {
        const float t = 0.01f * static_cast<float>(i);
        // 핸들은 요청을 0.17초 늦게 따른다
        TorqueController::Input in =
            torque_in(true, v, request(t) / (v * v), angle_for(params, LiveLateralParams{}, v, request(t - 0.17f)));
        pid.update(in, params);
        in.inverse_share = t < 3.0f ? 1.0f : 0.0f;
        handed_back.update(in, params);
    }
    EXPECT_NEAR(kHyundaiSteerMax * handed_back.normalized_output(), kHyundaiSteerMax * pid.normalized_output(), 20.0f);
}

// 몫이 일부일 때도 두 적분항이 함께 남은 오차를 지운다: 30~35 km/h에서 몫이 작다고 적분이 멈추지 않는다
TEST(LateralTorque, APartialShareStillRemovesAStandingError) {
    Steady s{31.0f, 0.3f};
    s.short_of = 0.1f;
    const auto added = [&s](float share) {
        s.seconds = 1.0f;
        const float start = inverse_raw(s, nullptr, share);
        s.seconds = 21.0f;
        return inverse_raw(s, nullptr, share) - start;
    };
    const float pid = added(0.0f), law = added(1.0f);
    for (const float share : {0.02f, 0.1f, 0.2f}) EXPECT_GT(added(share), 0.8f * std::min(pid, law)) << share;
}

// 조향을 쉬면 역의 적분항도 지운다: 다시 시작한 토크는 새로 만든 제어기와 같다
TEST(LateralTorque, InverseTorqueStartsAfreshAfterAPause) {
    SteeringParams params;
    params.lane_keeping_law = true;
    Steady s{80.0f, 0.5f};
    s.short_of = 0.1f;
    s.seconds = 20.0f;
    TorqueController used, fresh;
    inverse_raw(s, &used);
    const float v = s.kph / 3.6f;
    for (TorqueController *torque : {&used, &fresh})
        for (int i = 0; i < 200; ++i) torque->update(torque_in(false, v, 0.0f, 0.0f), params);
    s.seconds = 0.5f;
    EXPECT_NEAR(inverse_raw(s, &used), inverse_raw(s, &fresh), 0.5f);
}

// 조향하는 도중에 설정을 꺼도 남은 몫만큼은 섞어, 토크가 PID 쪽으로 한 번에 넘어가지 않는다(몫은 플래너가 0.5초에 걸쳐
// 줄인다)
TEST(LateralTorque, SwitchingTheLaneKeepingLawOffKeepsItsShare) {
    SteeringParams on, off;
    on.lane_keeping_law = true;
    TorqueController a, b;
    TorqueController::Input in = torque_in(true, 20.0f, 0.001f, 0.0f);
    in.inverse_share = 1.0f;
    for (int i = 0; i < 100; ++i) {
        a.update(in, on);
        b.update(in, on);
    }
    TorqueController none = a, all = a;
    in.inverse_share = 0.7f;
    EXPECT_EQ(a.update(in, on), b.update(in, off));
    in.inverse_share = 0.0f;
    none.update(in, on);
    in.inverse_share = 1.0f;
    all.update(in, on);
    EXPECT_NEAR(b.normalized_output(), 0.3f * none.normalized_output() + 0.7f * all.normalized_output(), 1e-5f);
}

// Action 모드만 켜도, PID가 조향하는 동안 역의 적분은 나가는 토크를 따라간다(넘겨받을 때 튀지 않게).
// 차로 유지 법칙을 켠 것과 같고 둘 다 끈 것과 다르다.
TEST(LateralTorque, ActionModeKeepsTheInverseReady) {
    SteeringParams action, law, off;
    action.action_mode = law.lane_keeping_law = true;
    TorqueController a, b, c;
    bool same = true;
    for (int i = 0; i < 600; ++i) {
        const float t = 0.01f * static_cast<float>(i);
        TorqueController::Input in = torque_in(true, 20.0f, 0.002f, -8.0f - 2.0f * std::sin(0.4f * t));
        in.inverse_share = i < 500 ? 0.0f : 1.0f;
        const auto x = a.update(in, action), y = b.update(in, law), z = c.update(in, off);
        ASSERT_EQ(x, y) << i;
        same = same && x == z;
    }
    EXPECT_FALSE(same) << "넘겨받은 뒤의 토크가 적분을 따라가게 한 것과 같으면 이 시험은 아무것도 보지 않는다";
}

}  // namespace
