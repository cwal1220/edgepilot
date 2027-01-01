// 횡 플래너(LateralPlanner): laneless는 openpilot 메인의 get_curvature_from_plan과, 차선 변경은
// 상류 desire_helper와 대조한다. MPC 자체의 최적성은 gtest_lateral_mpc가 본다.
#include "car/car_specs.h"
#include "car/vehicle_can.h"
#include "common/ipc_messages.h"
#include "common/model_output.h"
#include "controls/control_params.h"
#include "controls/drive_helpers.h"
#include "planning/lane_keeping_law.h"
#include "planning/lateral_planner.h"

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace {

// 조향 중(latActive)인 차의 플래너 입력(곡률 0). steering_pushed_input은 운전자가 핸들을 미는 중이다.
LateralPlannerInput steering_input(float v_ego) {
    LateralPlannerInput in;
    in.v_ego = v_ego;
    in.lat_active = true;
    return in;
}
LateralPlannerInput steering_pushed_input(float v_ego) {
    LateralPlannerInput in = steering_input(v_ego);
    in.steering_pressed = true;
    return in;
}

// 곧은 계획과 곧은 두 차선(차로 반폭 half_width)의 프레임
ModelState straight_lane(float v, float prob, float std = 0.05f, float half_width = 1.75f) {
    ModelState ms{};
    ms.valid = 1;
    for (int i = 0; i < kTrajectorySize; ++i) {
        ms.plan[i] = {v * model_t_idx(i), 0.0f, 0.0f};
        ms.lanes[1][i] = {-half_width, 0.0f};
        ms.lanes[2][i] = {half_width, 0.0f};
    }
    ms.lane_probabilities[1] = ms.lane_probabilities[2] = prob;
    ms.lane_stds[1] = ms.lane_stds[2] = std;
    ms.desire_state[0] = 1.0f;
    return ms;
}

// laneless 모드는 openpilot 메인의 get_curvature_from_plan이다: 모델 plan의 yaw·yaw rate만 쓰고
// plan 위치·MPC를 쓰지 않는다.
TEST(LateralPlanner, LanelessUsesPlanYawLikeUpstream) {
    SteeringParams steering;
    steering.laneless_mode = true;
    LateralPlanner planner(steering);
    const float v = 20.0f;
    auto model_for = [&](float kappa, float lateral_offset) {
        ModelState ms{};
        ms.valid = 1;
        for (int i = 0; i < kTrajectorySize; ++i) {
            const float t = model_t_idx(i);
            ms.plan[i] = {v * t, lateral_offset, 0.0f};
            ms.plan_yaw[i] = kappa * v * t;
            ms.plan_yaw_rate[i] = kappa * v;
        }
        return ms;
    };
    VehicleCanState vehicle{};
    // 일정 곡률 plan: 2·ψ(t)/(v·t) − ψ̇/v = 2κ − κ = κ
    LateralTarget turn = planner.update(model_for(0.002f, 0.0f), vehicle, steering_input(v));
    ASSERT_TRUE(turn.valid);
    ASSERT_TRUE(turn.uses_model_path);
    ASSERT_TRUE(turn.mpc_solution_valid);
    EXPECT_NEAR(lag_adjusted_curvature(turn, v, 0.0f, 0.34f), 0.002f, 1e-5f) << "일정 곡률 plan은 그 곡률";
    EXPECT_NEAR(lag_adjusted_curvature(turn, v, 0.1f, 0.34f), 0.002f, 1e-5f) << "plan 나이와 무관";
    // yaw가 0이면 plan이 옆으로 0.5 m 떨어져 있어도 목표는 직진이다
    LateralTarget straight = planner.update(model_for(0.0f, 0.5f), vehicle, steering_input(v));
    EXPECT_NEAR(lag_adjusted_curvature(straight, v, 0.05f, 0.34f), 0.0f, 1e-7f)
        << "위치는 laneless 곡률에 들어가지 않는다";
}

// 차선 변경은 openpilot desire_helper와 같다: 깜빡이 + 그 방향 핸들 토크로 시작하고, 모델이
// 끝났다고 할 때(lane_change_prob < 0.02)나 10초·비활성으로만 끝난다. 차선선은 0.2초에 뺀다.
TEST(LateralPlanner, LaneChangeFollowsUpstreamDesireHelper) {
    SteeringParams steering;
    LateralPlanner planner(steering);
    const float v = 20.0f;
    ModelState ms{};
    ms.valid = 1;
    for (int i = 0; i < kTrajectorySize; ++i) {
        const float t = model_t_idx(i);
        ms.plan[i] = {v * t, 0.0f, 0.0f};
    }
    ms.desire_state[0] = 1.0f;
    VehicleCanState vehicle{};
    LateralTarget r = planner.update(ms, vehicle, steering_input(v));
    ASSERT_EQ(r.desire, Desire::None);
    vehicle.left_blinker = true;
    r = planner.update(ms, vehicle, steering_input(v));
    EXPECT_EQ(r.desire, Desire::None) << "깜빡이만으로는 시작하지 않는다";
    EXPECT_EQ(r.lane_change_state, LaneChangeState::PreLaneChange) << "HUD: 핸들을 밀기를 기다린다";
    EXPECT_EQ(r.lane_change_direction, -1);
    vehicle.driver_torque = 300;  // 왼쪽으로 민다(컨트롤러가 거른 운전자 조향)
    r = planner.update(ms, vehicle, steering_pushed_input(v));
    EXPECT_EQ(r.desire, Desire::LaneChangeLeft) << "깜빡이 방향으로 밀면 laneChangeLeft";
    EXPECT_EQ(r.lane_change_state, LaneChangeState::Starting) << "HUD: 변경 중";
    // 모델이 차선 변경 중이라고 하는 동안(prob 높음)은 핸들을 놓아도 3초 넘게 이어진다.
    vehicle.driver_torque = 0;
    ms.desire_state[0] = 0.1f;
    ms.desire_state[3] = 0.9f;
    for (int i = 0; i < 60; ++i) r = planner.update(ms, vehicle, steering_input(v));
    EXPECT_EQ(r.desire, Desire::LaneChangeLeft) << "출력이 커져도 취소하지 않는다(예전 출력 0.8 취소 제거)";
    // 모델이 끝났다고 하면 마무리(차선선을 0.5초에 되살림) 동안은 openpilot 0.9.4 DESIRES처럼
    // laneChangeLeft를 유지하고, 끝나면 내린다.
    ms.desire_state[0] = 1.0f;
    ms.desire_state[3] = 0.0f;
    vehicle.left_blinker = false;
    r = planner.update(ms, vehicle, steering_input(v));
    EXPECT_EQ(r.desire, Desire::LaneChangeLeft) << "마무리 단계";
    for (int i = 0; i < 12; ++i) r = planner.update(ms, vehicle, steering_input(v));
    EXPECT_EQ(r.desire, Desire::None) << "차선선을 되살리면 끝난다";
    EXPECT_EQ(r.lane_change_state, LaneChangeState::Off);
}

// Lane 모드에서 깜빡이를 켜고 핸들을 크게 감으면(교차로 회전) 모델이 아직 보는 차선을 버리고 모델 경로를 따른다. 핸들을
// 풀면 차선으로 돌아온다.
TEST(LateralPlanner, ABlinkerTurnInLaneModeFollowsTheModelPath) {
    const float v = 45.0f / 3.6f;
    const ModelState ms = straight_lane(v, 0.9f);
    LateralPlanner planner{SteeringParams{}};
    VehicleCanState vehicle{};
    LateralTarget r;
    for (int i = 0; i < 40; ++i) r = planner.update(ms, vehicle, steering_input(v));
    ASSERT_FALSE(r.uses_model_path);
    vehicle.left_blinker = true;
    vehicle.steering_angle_deg = 60.0f;
    for (int i = 0; i < 12; ++i) r = planner.update(ms, vehicle, steering_input(v));
    EXPECT_EQ(r.desire, Desire::TurnLeft);
    EXPECT_TRUE(r.uses_model_path);
    vehicle.steering_angle_deg = 5.0f;
    for (int i = 0; i < 10; ++i) r = planner.update(ms, vehicle, steering_input(v));
    EXPECT_FALSE(r.uses_model_path);
}

// Starting에서 취소한 차선 변경은 차선으로 바로 돌아간다. 예전에는 페이드를 판정 확률의 변화율 제한(2/s) 앞에서
// 곱해, 페이드가 1로 돌아와도 판정 확률이 0.3 밑에 머무는 몇 프레임 동안 모델 경로로 빠졌다(10월 주행: Starting에서
// 끝난 변경 13번 중 11번). 그 순간 모델 경로는 아직 취소한 쪽으로 가려 했다.
TEST(LateralPlanner, CancelledLaneChangeKeepsTheLanes) {
    SteeringParams steering;
    LateralPlanner planner(steering);
    const float v = 20.0f;
    ModelState ms = straight_lane(v, 0.9f);
    VehicleCanState vehicle{};
    LateralTarget r;
    for (int i = 0; i < 40; ++i) r = planner.update(ms, vehicle, steering_input(v));
    ASSERT_FALSE(r.uses_model_path);
    vehicle.left_blinker = true;
    r = planner.update(ms, vehicle, steering_input(v));
    vehicle.driver_torque = 300;  // 깜빡이 쪽(왼쪽)으로 민다
    r = planner.update(ms, vehicle, steering_pushed_input(v));
    ASSERT_EQ(r.lane_change_state, LaneChangeState::Starting);
    vehicle.driver_torque = 0;
    ms.desire_state[0] = 0.1f;
    ms.desire_state[3] = 0.9f;                                                       // 모델은 변경 중이라고 한다
    for (int i = 0; i < 8; ++i) r = planner.update(ms, vehicle, steering_input(v));  // 차선을 다 뺐다
    ASSERT_EQ(r.lane_change_state, LaneChangeState::Starting);
    vehicle.driver_torque = -300;  // 반대로 밀어 취소한다
    for (int i = 0; i < 40 && r.lane_change_state == LaneChangeState::Starting; ++i)
        r = planner.update(ms, vehicle, steering_pushed_input(v));
    ASSERT_EQ(r.lane_change_state, LaneChangeState::Off);
    vehicle.driver_torque = 0;
    for (int i = 0; i < 20; ++i) {
        EXPECT_FALSE(r.uses_model_path) << "취소 뒤 " << i << "프레임: 차선이 또렷하면 모델 경로로 빠지지 않는다";
        r = planner.update(ms, vehicle, steering_input(v));
    }
}

// 차선 변경 속도 아래에서 켠 깜빡이는 desire를 주지 않는다(상류 desire_helper). 빠를 때 시작한 차선 변경은
// 그 속도 아래로 감속해도 이어진다.
TEST(LateralPlanner, SlowBlinkerGivesNoDesire) {
    SteeringParams steering;
    LateralPlanner planner(steering);
    ModelState ms{};
    ms.valid = 1;
    const float v = 5.0f;  // 18 km/h < 30
    for (int i = 0; i < kTrajectorySize; ++i) {
        const float t = model_t_idx(i);
        ms.plan[i] = {v * t, 0.0f, 0.0f};
    }
    for (int l = 0; l < 4; ++l) ms.lane_probabilities[l] = 0.9f;
    ms.desire_state[0] = 1.0f;
    VehicleCanState vehicle{};
    vehicle.left_blinker = true;
    for (int i = 0; i < 60; ++i) {  // 3초
        const LateralTarget r = planner.update(ms, vehicle, steering_input(v));
        ASSERT_EQ(r.desire, Desire::None) << i;
        ASSERT_EQ(r.lane_change_state, LaneChangeState::Off) << i;
    }

    LateralPlanner changing(steering);
    vehicle = VehicleCanState{};
    vehicle.left_blinker = true;
    changing.update(ms, vehicle, steering_input(35.0f / 3.6f));
    vehicle.driver_torque = 300;  // 왼쪽 넛지(컨트롤러가 거른 운전자 조향)
    EXPECT_EQ(changing.update(ms, vehicle, steering_pushed_input(35.0f / 3.6f)).desire, Desire::LaneChangeLeft)
        << "차선 변경 시작";
    vehicle.driver_torque = 0;
    EXPECT_EQ(changing.update(ms, vehicle, steering_input(25.0f / 3.6f)).desire, Desire::LaneChangeLeft)
        << "시작한 변경은 감속해도 이어진다";
}

// 깜빡이만 켠 단계(PreLaneChange)는 차선을 빼지 않으므로, 차선이 약하면 평소처럼 모델 경로로 대체한다. 차선을
// 실제로 빼는 단계(변경 중)에서만 대체하지 않는다. 예전에는 깜빡이를 켜면 대체가 꺼져 약한 차선이 경로에 섞였다.
TEST(LateralPlanner, BlinkerAloneKeepsTheModelPathFallback) {
    const float v = 15.0f;  // 54 km/h: 차선 변경 속도 위
    ModelState ms = straight_lane(v, 0.25f);
    for (int i = 0; i < kTrajectorySize; ++i) {
        ms.plan_yaw[i] = 0.01f * v * model_t_idx(i);
        ms.plan_yaw_rate[i] = 0.01f * v;
    }
    SteeringParams steering;
    LateralPlanner planner(steering);
    VehicleCanState vehicle{};
    LateralTarget r;
    for (int i = 0; i < 40; ++i) r = planner.update(ms, vehicle, steering_input(v));
    ASSERT_TRUE(r.uses_model_path) << "약한 차선이면 모델 경로";
    vehicle.left_blinker = true;
    for (int i = 0; i < 40; ++i) r = planner.update(ms, vehicle, steering_input(v));
    EXPECT_EQ(r.lane_change_state, LaneChangeState::PreLaneChange);
    EXPECT_TRUE(r.uses_model_path) << "깜빡이만으로는 대체를 끄지 않는다";
    vehicle.driver_torque = 300;  // 왼쪽으로 밀어 변경을 시작한다
    r = planner.update(ms, vehicle, steering_pushed_input(v));
    EXPECT_EQ(r.lane_change_state, LaneChangeState::Starting);
    EXPECT_FALSE(r.uses_model_path) << "변경 중에는 대체하지 않는다";
}

// Lane 모드에서 차선이 안 보이면(교차로) laneless 모드와 같은 openpilot 메인 계산으로 목표를 낸다:
// plan 위치가 직진이어도 plan yaw가 곡률 κ를 말하면 목표는 κ다. 차선을 잃는 순간에는 한 프레임에
// 바꾸지 않고 0.5초에 걸쳐 섞는다.
TEST(LateralPlanner, LaneModeFallbackMatchesLaneless) {
    const float v = 6.0f;
    const float kappa = 0.02f;
    auto model_for = [&](float lane_prob) {
        ModelState ms = straight_lane(v, lane_prob);
        for (int i = 0; i < kTrajectorySize; ++i) {
            ms.plan_yaw[i] = kappa * v * model_t_idx(i);  // yaw는 κ로 회전
            ms.plan_yaw_rate[i] = kappa * v;
        }
        return ms;
    };
    SteeringParams steering;
    LateralPlanner lane_mode(steering);
    steering.laneless_mode = true;
    LateralPlanner laneless(steering);
    VehicleCanState vehicle{};
    LateralTarget r;
    for (int i = 0; i < 60; ++i) r = lane_mode.update(model_for(0.99f), vehicle, steering_input(v));
    ASSERT_FALSE(r.uses_model_path);
    const float with_lanes = lag_adjusted_curvature(r, v, 0.0f, 0.42f);
    EXPECT_LT(std::fabs(with_lanes), 0.3f * kappa) << "차선이 보이면 차선(직진)을 따른다";

    std::vector<float> handoff;
    float share = 0.0f;  // 모델 경로의 몫: 인계하는 0.5초 동안 프레임마다 0.1씩 는다
    for (int i = 0; i < 40; ++i) {
        r = lane_mode.update(model_for(0.0f), vehicle, steering_input(v));
        handoff.push_back(lag_adjusted_curvature(r, v, 0.0f, 0.42f));
        if (r.uses_model_path) share = std::min(1.0f, share + 0.1f);
        EXPECT_NEAR(r.model_path_share, share, 1e-5f) << i;
    }
    ASSERT_TRUE(r.uses_model_path) << "차선을 잃으면 모델 경로 구간";
    const LateralTarget ref = laneless.update(model_for(0.0f), vehicle, steering_input(v));
    EXPECT_NEAR(handoff.back(), lag_adjusted_curvature(ref, v, 0.0f, 0.42f), 1e-6f)
        << "자리 잡은 뒤에는 laneless 모드와 같은 목표";
    EXPECT_NEAR(handoff.back(), kappa, 1e-4f);
    float max_step = 0.0f;
    for (size_t i = 1; i < handoff.size(); ++i) max_step = std::max(max_step, std::fabs(handoff[i] - handoff[i - 1]));
    EXPECT_LT(max_step, 0.25f * kappa) << "인계는 한 프레임에 넘어가지 않는다";
}

// 상류와 다르게 둔 차선 확률 보정: 폭 밴드를 [4.5, 5.5] m로 올렸고(상류 [4, 5], 국내 분기구간의 4.2~5.0 m 폭),
// std 컷오프를 0.4로 늦췄으며(상류 0.3), 유효 확률은 초당 2까지만 바뀐다(모델 경로 대체가 한 프레임에 뒤집히지 않게).
TEST(LateralPlanner, LaneProbabilityAdjustmentsDifferFromUpstream) {
    const float v = 20.0f;
    const auto model_for = [&](float half_width, float std, float prob) {
        return straight_lane(v, prob, std, half_width);
    };
    // 또렷한 차선(폭 3.5 m, std 0.05)으로 Lane 모드에 자리 잡은 뒤 model로 바뀌었을 때 차선을 따르는가
    const auto lane_mode_after = [&](const ModelState &model) {
        LateralPlanner planner{SteeringParams{}};
        LateralTarget r;
        for (int i = 0; i < 40; ++i)
            r = planner.update(model_for(1.75f, 0.05f, 0.9f), VehicleCanState{}, steering_input(v));
        for (int i = 0; i < 40; ++i) r = planner.update(model, VehicleCanState{}, steering_input(v));
        return !r.uses_model_path;
    };
    EXPECT_TRUE(lane_mode_after(model_for(2.4f, 0.05f, 0.9f))) << "4.8 m 폭은 차선을 따른다(상류는 0.2배라 대체)";
    EXPECT_FALSE(lane_mode_after(model_for(2.8f, 0.05f, 0.9f))) << "5.6 m는 차선이 아니다";
    // 대체 판정의 std 보정은 0.25~0.5(블렌드 가중치는 0.15~0.4)
    EXPECT_TRUE(lane_mode_after(model_for(1.75f, 0.3f, 0.9f))) << "std 0.3은 0.8배(0.72, 상류는 0)";
    EXPECT_TRUE(lane_mode_after(model_for(1.75f, 0.4f, 0.9f))) << "std 0.4는 0.4배(0.36)라 대체 문턱 0.3 위에 남는다";
    EXPECT_FALSE(lane_mode_after(model_for(1.75f, 0.45f, 0.9f))) << "std 0.45는 0.2배(0.18)";

    // 확률이 0.9에서 0으로 떨어져도 유효 확률이 초당 2로 내려와, 0.3 밑에서 진입을 기다리는 사이 0.15 밑에 닿을 때
    // 대체한다
    LateralPlanner planner{SteeringParams{}};
    LateralTarget r;
    for (int i = 0; i < 40; ++i)
        r = planner.update(model_for(1.75f, 0.05f, 0.9f), VehicleCanState{}, steering_input(v));
    ASSERT_FALSE(r.uses_model_path);
    int frames = 0;
    while (!r.uses_model_path && frames < 40) {
        r = planner.update(model_for(1.75f, 0.05f, 0.0f), VehicleCanState{}, steering_input(v));
        ++frames;
    }
    EXPECT_EQ(frames, 8) << "0.9에서 한 프레임 0.1씩: 여섯 번째 프레임에 0.3 밑, 여덟 번째에 0.15 밑";
}

// 모델 경로로 달리다 차선이 다시 보이면 std가 아직 높아도(0.25~0.5) 돌아온다. 판정값이 초당 2로 0에서 올라 0.4를 넘는
// 프레임에 차선으로 바꾼다. 블렌드 밴드(0.15~0.4)로 판정하던 때는 std 0.35인 차선(0.2배, 0.18)으로는 돌아오지 않았다.
TEST(LateralPlanner, ReacquiresLanesWhoseStdIsStillHigh) {
    const float v = 15.0f;
    const auto model_for = [&](float prob, float std) { return straight_lane(v, prob, std); };
    // 차선이 없는 교차로(확률 0, std 1)를 지나 std가 std_now인 차선이 나타난 뒤 Lane으로 돌아오기까지 프레임 수(없으면 -1)
    const auto frames_to_lanes = [&](float std_now) {
        LateralPlanner planner{SteeringParams{}};
        LateralTarget r;
        for (int i = 0; i < 40; ++i) r = planner.update(model_for(0.0f, 1.0f), VehicleCanState{}, steering_input(v));
        EXPECT_TRUE(r.uses_model_path);
        for (int frames = 1; frames <= 40; ++frames) {
            r = planner.update(model_for(0.9f, std_now), VehicleCanState{}, steering_input(v));
            if (!r.uses_model_path) return frames;
        }
        return -1;
    };
    EXPECT_EQ(frames_to_lanes(0.05f), 5) << "또렷한 차선: 0.1씩 올라 다섯 번째 프레임에 0.5";
    EXPECT_EQ(frames_to_lanes(0.35f), 5) << "std 0.35는 0.6배(0.54)";
    EXPECT_EQ(frames_to_lanes(0.45f), -1) << "std 0.45는 0.2배(0.18)라 모델 경로에 남는다";
}

// 모델 차선 std는 차선이 또렷해도 0.4를 잠깐 넘는다. 블렌드 가중치는 그 프레임에 내려가지만, 모델 경로 대체는
// std가 0.5초(10프레임) 넘게 높을 때만 한다(판정은 최근 10프레임 std의 최솟값을 본다).
TEST(LateralPlanner, BriefLaneStdSpikeKeepsTheLanes) {
    const float v = 20.0f;
    const auto model_for = [&](float std) { return straight_lane(v, 0.9f, std); };
    LateralPlanner planner{SteeringParams{}};
    LateralTarget r;
    for (int i = 0; i < 40; ++i) r = planner.update(model_for(0.05f), VehicleCanState{}, steering_input(v));
    ASSERT_FALSE(r.uses_model_path);
    for (int i = 0; i < 9; ++i) {
        r = planner.update(model_for(0.6f), VehicleCanState{}, steering_input(v));
        ASSERT_FALSE(r.uses_model_path) << "frame " << i;
    }
    EXPECT_LT(r.lane_d_prob, 0.1f) << "차선 가중치는 그 프레임의 std로 내려간다";
    for (int i = 0; i < 20; ++i) r = planner.update(model_for(0.05f), VehicleCanState{}, steering_input(v));
    int frames = 0;
    while (!r.uses_model_path && frames < 40) {
        r = planner.update(model_for(0.6f), VehicleCanState{}, steering_input(v));
        ++frames;
    }
    EXPECT_EQ(frames, 17)
        << "창이 높은 std로 다 차는 10번째 프레임부터 초당 2로 내려가 15번째 프레임에 0.3 밑, 17번째에 0.15 밑";
}

// 모델 경로 대체는 판정 확률이 0.3 밑에 0.3초(6프레임) 머물 때 들어간다. 그보다 짧게 내려갔다 오면 차선에 남고,
// 0.15 밑이면 기다리지 않는다.
TEST(LateralPlanner, FallbackEntryWaitsUnlessTheLanesVanish) {
    const float v = 20.0f;
    const auto model_for = [&](float prob) { return straight_lane(v, prob); };
    // 확률 0.35(대체 문턱 위)로 자리 잡은 차선에서 확률이 low로 내려간 뒤 대체까지 프레임 수(없으면 -1)
    const auto frames_to_fallback = [&](float low, int low_frames) {
        LateralPlanner planner{SteeringParams{}};
        LateralTarget r;
        for (int i = 0; i < 40; ++i) r = planner.update(model_for(0.9f), VehicleCanState{}, steering_input(v));
        for (int i = 0; i < 20; ++i) r = planner.update(model_for(0.35f), VehicleCanState{}, steering_input(v));
        EXPECT_FALSE(r.uses_model_path);
        for (int frame = 1; frame <= 40; ++frame) {
            r = planner.update(model_for(frame <= low_frames ? low : 0.35f), VehicleCanState{}, steering_input(v));
            if (r.uses_model_path) return frame;
        }
        return -1;
    };
    // 0.35에서 한 프레임 0.1씩: 첫 프레임에 0.25(0.3 밑), 둘째부터 0.2
    EXPECT_EQ(frames_to_fallback(0.2f, 5), -1) << "0.25초 내려갔다 오면 차선에 남는다";
    EXPECT_EQ(frames_to_fallback(0.2f, 40), 6) << "0.3초 머물면 대체";
    EXPECT_LE(frames_to_fallback(0.0f, 40), 3) << "0.15 밑이면 바로";
}

// Lane MPC는 직전 해의 곡률에 잰 곡률을 0.25만큼 섞어 출발한다(0.7.x는 잰 곡률, 0.8.x는 직전 해). 곧은 차로 가운데서
// 자리 잡은 뒤 차가 0.01 1/m로 돈다고 재면 다음 해의 첫 곡률은 0.0025다. 잰 곡률이 직전 해와 같으면 그대로다.
TEST(LateralPlanner, MpcStartsPartlyFromTheMeasuredCurvature) {
    const float v = 20.0f;
    ModelState ms = straight_lane(v, 0.9f);
    LateralPlanner planner{SteeringParams{}};
    LateralTarget r;
    for (int i = 0; i < 40; ++i) r = planner.update(ms, VehicleCanState{}, steering_input(v));
    ASSERT_FALSE(r.uses_model_path);
    ASSERT_NEAR(r.curvatures[0], 0.0f, 1e-6f) << "곧은 차로 가운데: 곡률 0에서 출발";
    LateralPlannerInput turning = steering_input(v);
    turning.measured_curvature = 0.01f;
    r = planner.update(ms, VehicleCanState{}, turning);
    EXPECT_NEAR(r.curvatures[0], 0.0025f, 1e-6f);
}

// Lane 모드 MPC는 차선 중심에서 벗어난 차를 되돌린다. 세기는 경로 가중치 3의 값이다(상류의 1이면 이보다 약하다).
TEST(LateralPlanner, LaneMpcReturnsTheCarToTheLaneCentre) {
    const float v = 20.0f;
    ModelState ms{};
    ms.valid = 1;
    for (int i = 0; i < kTrajectorySize; ++i) {
        ms.plan[i] = {v * model_t_idx(i), 0.0f, 0.0f};
        ms.lanes[1][i] = {-2.05f, 0.0f};  // 차가 차선 중심보다 0.3 m 오른쪽
        ms.lanes[2][i] = {1.45f, 0.0f};
    }
    ms.lane_probabilities[1] = ms.lane_probabilities[2] = 0.99f;
    ms.lane_stds[1] = ms.lane_stds[2] = 0.05f;
    ms.desire_state[0] = 1.0f;
    LateralPlanner planner{SteeringParams{}};
    LateralTarget r;
    for (int i = 0; i < 40; ++i) r = planner.update(ms, VehicleCanState{}, steering_input(v));
    EXPECT_FALSE(r.uses_model_path);
    EXPECT_NEAR(lag_adjusted_curvature(r, v, 0.0f, 0.42f), -1.102e-3f, 1e-5f);
}

// 모델이 앞에서 멈추려 해 계획이 짧아도(9 m) 차선 경로는 끝까지 읽는다: 굽은 차로를 멈추러 가며 달릴 때의 목표 곡률이
// 계획이 길 때와 같다. 예전에는 계획이 끝난 곳부터 경로가 곧아져 덜 꺾었다.
TEST(LateralPlanner, AStopAheadDoesNotCutTheLanePathShort) {
    const float v = 8.0f, curvature = 0.02f;
    const auto desired = [&](float plan_end_m) {
        ModelState model{};
        model.valid = 1;
        for (int i = 0; i < kTrajectorySize; ++i) {
            const float x = model_x_idx(i), ahead = std::min(v * model_t_idx(i), plan_end_m);
            const float middle = 0.5f * curvature * std::min(x, 40.0f) * std::min(x, 40.0f);
            model.plan[i] = {ahead, 0.5f * curvature * ahead * ahead, 0.0f};
            model.lanes[1][i] = {middle - 1.6f, 0.0f};
            model.lanes[2][i] = {middle + 1.6f, 0.0f};
        }
        for (int l = 0; l < 4; ++l) model.lane_stds[l] = 0.05f;
        model.lane_probabilities[1] = model.lane_probabilities[2] = 0.99f;
        model.desire_state[0] = 1.0f;
        LateralPlanner planner(SteeringParams{});
        LateralPlannerInput in = steering_input(v);
        in.measured_curvature = curvature;
        LateralTarget r;
        for (int i = 0; i < 40; ++i) r = planner.update(model, VehicleCanState{}, in);
        EXPECT_FALSE(r.uses_model_path);
        const float next_m = v * model_t_idx(1);  // 첫 두 차선 점(0, 0.19 m) 사이라 직선으로 읽으면 두 배 넘게 안쪽이다
        EXPECT_NEAR(r.target_y_m, 0.5f * curvature * next_m * next_m, 1e-5f);
        return lag_adjusted_curvature(r, v, 0.05f, 0.42f);
    };
    const float full = desired(1000.0f);
    EXPECT_NEAR(full, 0.833f * curvature, 0.01f * curvature);
    EXPECT_NEAR(desired(9.0f), full, 1e-3f * curvature);
}

// 교차로 앞에서 선이 흐려(확률 0.6, 계획의 몫 0.16) 모델 계획을 섞는 동안, 5 m 앞에서 오른쪽으로 꺾이는 계획은 그
// 몫만큼만 돌린다. 계획을 앞 거리로 읽으면 꺾이는 곳에서 옆으로 뛰어, 돌기 몇 m 앞에서 몇 배를 요청한다.
TEST(LateralPlanner, ATurningPlanCountsByItsShareOnFaintLines) {
    constexpr float kStraightM = 5.0f, kRadiusM = 4.0f;
    const float v = 4.0f;
    ModelState model = straight_lane(v, 0.6f, 0.05f, 1.6f);
    for (int i = 0; i < kTrajectorySize; ++i) {
        const float s = v * model_t_idx(i), yaw = std::clamp((s - kStraightM) / kRadiusM, 0.0f, 1.5708f);
        const float after = std::max(0.0f, s - kStraightM - 1.5708f * kRadiusM);  // 다 돈 뒤에는 옆으로 곧게 간다
        model.plan[i] = {std::min(s, kStraightM) + kRadiusM * std::sin(yaw), kRadiusM * (1.0f - std::cos(yaw)) + after,
                         0.0f};
        model.plan_yaw[i] = yaw;
    }
    LateralPlanner planner(SteeringParams{});
    LateralTarget r;
    for (int i = 0; i < 40; ++i) r = planner.update(model, VehicleCanState{}, steering_input(v));
    ASSERT_FALSE(r.uses_model_path);
    const float desired = lag_adjusted_curvature(r, v, 0.05f, 0.42f);
    EXPECT_GT(desired, 0.0f);
    EXPECT_LT(desired, 0.01f);
}

// 선이 더 흐려(std 0.4) 모델 계획만 남았을 때 앞에서 멈추려는 계획: 끝 점들은 제자리에서 옆과 뒤로 흐른다. 요청은
// 계획이 가는 곡률(0.0075)을 넘지 않는다.
TEST(LateralPlanner, APlanThatStopsAheadAsksForItsOwnCurvature) {
    constexpr float kCurvature = 0.0075f;
    const float v = 15.0f / 3.6f;
    ModelState model = straight_lane(v, 0.9f);
    for (int i = 0; i < kTrajectorySize; ++i) {
        const float t = model_t_idx(i), s = 8.6f * (1.0f - std::exp(-t / 2.0f));
        model.plan[i] = {s - 0.25f * std::max(0.0f, t - 7.0f),
                         0.5f * kCurvature * s * s + 0.1f * std::max(0.0f, t - 4.0f), 0.0f};
        model.plan_yaw[i] = kCurvature * s;
    }
    LateralPlanner planner(SteeringParams{});
    LateralPlannerInput in = steering_input(v);
    in.measured_curvature = kCurvature;
    LateralTarget r;
    for (int i = 0; i < 80; ++i) {
        model.lane_stds[1] = model.lane_stds[2] = i < 40 ? 0.05f : 0.4f;
        r = planner.update(model, VehicleCanState{}, in);
    }
    ASSERT_FALSE(r.uses_model_path);
    const float desired = lag_adjusted_curvature(r, v, 0.05f, 0.42f);
    EXPECT_GT(desired, 0.5f * kCurvature);
    EXPECT_LT(desired, kCurvature);
}

// 굽은 차로(곡률 0.004)를 따라 도는 차의 목표 곡률이 차로와 맞는다: MPC의 목표를 직선으로 이은 점에서 읽으면 0.5 %
// 더 꺾는다.
TEST(LateralPlanner, TheLanePathIsReadAlongTheCurve) {
    constexpr double kappa = 0.004;
    const float v = 25.0f;
    ModelState model = straight_lane(v, 0.99f);
    for (int i = 0; i < kTrajectorySize; ++i) {
        const double x = std::min<double>(model_x_idx(i), 120.0);
        const auto y = static_cast<float>((1.0 - std::sqrt(1.0 - kappa * kappa * x * x)) / kappa);
        const double yaw = kappa * v * model_t_idx_double(i);
        model.plan[i] = {static_cast<float>(std::sin(yaw) / kappa), static_cast<float>((1.0 - std::cos(yaw)) / kappa),
                         0.0f};
        model.lanes[1][i] = {y - 1.6f, 0.0f};
        model.lanes[2][i] = {y + 1.6f, 0.0f};
    }
    LateralPlanner planner(SteeringParams{});
    LateralPlannerInput in = steering_input(v);
    in.measured_curvature = static_cast<float>(kappa);
    LateralTarget r;
    for (int i = 0; i < 60; ++i) r = planner.update(model, VehicleCanState{}, in);
    EXPECT_NEAR(lag_adjusted_curvature(r, v, 0.05f, 0.62f), 0.003836f, 8e-6f);
}

// lane_path_weight: 차가 차로 가운데에서 0.3 m 오른쪽이면 3이 1보다 세게 왼쪽(음)으로 되돌린다.
TEST(LateralPlanner, LanePathWeightStrengthensCentring) {
    const float v = 20.0f;
    ModelState model = straight_lane(v, 0.99f);
    for (int i = 0; i < kTrajectorySize; ++i) {
        model.lanes[1][i].y -= 0.3f;
        model.lanes[2][i].y -= 0.3f;
    }
    const auto desired = [&](float weight) {
        SteeringParams params;
        params.lane_path_weight = weight;
        LateralPlanner planner(params);
        LateralTarget r;
        for (int i = 0; i < 40; ++i) r = planner.update(model, VehicleCanState{}, steering_input(v));
        EXPECT_FALSE(r.uses_model_path);
        return lag_adjusted_curvature(r, v, 0.0f, 0.42f);
    };
    const float upstream = desired(1.0f);
    EXPECT_LT(upstream, 0.0f);
    EXPECT_LT(desired(3.0f), 1.2f * upstream);
}

// 차로 갈라짐 테스트의 도로. 자차 차로 폭 2.6 m, 바깥 선은 3 m 더 밖이다. 차가 s m를 달렸을 때의
// 모델 출력이며, 꺾이는 쪽(side -1 왼쪽, 1 오른쪽) 선이 kSplitTaperStartM부터 kSplitTaperLengthM에 걸쳐
// kSplitTaperOutM 바깥으로 벌어진다(좌회전 포켓, 우회전 차로의 테이퍼). outer_left/outer_right는 바깥 선 확률이다
// (0.05면 그쪽이 도로 끝). out_m은 벌어지는 양이다.
constexpr float kSplitSpeedMps = 19.0f;
constexpr double kSplitTaperStartM = 150.0;
constexpr double kSplitTaperLengthM = 40.0;
constexpr double kSplitTaperOutM = 0.7;
constexpr double kSplitTaperEndM = kSplitTaperStartM + kSplitTaperLengthM;

ModelState split_road_at(double s, int side, float outer_left, float outer_right, double out_m = kSplitTaperOutM) {
    ModelState ms{};
    ms.valid = 1;
    for (int i = 0; i < kTrajectorySize; ++i) {
        const double x = 192.0 * (i / 32.0) * (i / 32.0);
        const double bend = out_m * std::clamp((s + x - kSplitTaperStartM) / kSplitTaperLengthM, 0.0, 1.0);
        const float left = static_cast<float>(-1.3 - (side < 0 ? bend : 0.0));
        const float right = static_cast<float>(1.3 + (side > 0 ? bend : 0.0));
        ms.plan[i] = {kSplitSpeedMps * model_t_idx(i), 0.0f, 0.0f};
        ms.lanes[0][i] = {left - 3.0f, 0.0f};
        ms.lanes[1][i] = {left, 0.0f};
        ms.lanes[2][i] = {right, 0.0f};
        ms.lanes[3][i] = {right + 3.0f, 0.0f};
    }
    ms.lane_probabilities[0] = outer_left;
    ms.lane_probabilities[1] = ms.lane_probabilities[2] = 0.9f;
    ms.lane_probabilities[3] = outer_right;
    for (int l = 0; l < 4; ++l) ms.lane_stds[l] = 0.05f;
    ms.desire_state[0] = 1.0f;
    return ms;
}

struct SplitRun {
    float end_y = 0.0f;     // 마지막 목표 위치(m, + 오른쪽)
    float max_step = 0.0f;  // 처음 1초 뒤 한 프레임 목표 위치 변화의 최댓값(m)
};

// 갈라지는 도로를 테이퍼 끝 + extra_m까지 달린다. blinker(-1 왼쪽, 1 오른쪽)는 blinker_from_m부터 켜 둔다.
SplitRun drive_split(const SteeringParams &steering, int side, float outer_left, float outer_right,
                     double extra_m = 0.0, int blinker = 0, double blinker_from_m = 0.0) {
    LateralPlanner planner(steering);
    SplitRun result;
    LateralTarget r;
    float prev = 0.0f;
    int frame = 0;
    for (double s = 0.0; s <= kSplitTaperEndM + extra_m; s += kSplitSpeedMps * 0.05, ++frame) {
        VehicleCanState vehicle;
        vehicle.left_blinker = blinker < 0 && s >= blinker_from_m;
        vehicle.right_blinker = blinker > 0 && s >= blinker_from_m;
        r = planner.update(split_road_at(s, side, outer_left, outer_right), vehicle, steering_input(kSplitSpeedMps));
        if (frame > 20) result.max_step = std::max(result.max_step, std::fabs(r.target_y_m - prev));
        prev = r.target_y_m;
    }
    EXPECT_FALSE(r.uses_model_path);
    result.end_y = r.target_y_m;
    return result;
}

// 차로가 갈라질 때(lane_split_anchor): 가장 왼쪽 차로(바깥 왼쪽 선 없음)의 왼쪽 선이 바깥으로 꺾이면 경로는 두 선의
// 가운데로 가지 않고 오른쪽 선에서 넓어지기 전 폭의 절반에 남는다. 가운데 차로(바깥 선이 다 보임)는 예전처럼 가운데로
// 간다. 가장 오른쪽 차로는 거울처럼 왼쪽 선에 붙는다. 넓어진 채로 150 m 넘게 이어지면 갈라짐이 아니라 넓은 차로로
// 보고 천천히 가운데로 돌아간다.
TEST(LateralPlanner, LaneSplitKeepsTheEdgeLaneOnTheContinuingLine) {
    SteeringParams anchor;
    SteeringParams off;
    off.lane_split_anchor = false;
    // 넓어진 차로의 가운데는 0.35 m 바깥이다
    EXPECT_LT(drive_split(off, -1, 0.05f, 0.9f).end_y, -0.3f) << "끄면 넓어진 차로의 가운데(왼쪽)로 간다";
    const SplitRun left_edge = drive_split(anchor, -1, 0.05f, 0.9f);
    EXPECT_NEAR(left_edge.end_y, 0.0f, 0.08f) << "가장 왼쪽 차로: 오른쪽 선에서 넓어지기 전 폭의 절반";
    EXPECT_LT(left_edge.max_step, 0.04f) << "한 번에 옮기지 않는다";
    EXPECT_LT(drive_split(anchor, -1, 0.9f, 0.9f).end_y, -0.3f) << "가운데 차로는 그대로 가운데";
    EXPECT_NEAR(drive_split(anchor, 1, 0.9f, 0.05f).end_y, 0.0f, 0.08f) << "가장 오른쪽 차로: 왼쪽 선에 붙는다";
    EXPECT_GT(drive_split(off, 1, 0.9f, 0.05f).end_y, 0.3f);
    const SplitRun stays_wide = drive_split(anchor, -1, 0.05f, 0.9f, 400.0);
    EXPECT_LT(stays_wide.end_y, -0.3f) << "150 m 넘게 넓으면 넓은 차로의 가운데로 돌아간다";
    EXPECT_LT(stays_wide.max_step, 0.04f) << "돌아갈 때도 천천히";
}

// 끝 차로가 0.2 m 넘게 벌어져야 갈라짐이고 0.5 m에서 다 붙인다: 0.17 m는 두 선의 가운데를 그대로, 0.35 m는 반만.
TEST(LateralPlanner, LaneSplitStartsPastASmallWidening) {
    const auto most = [](double out_m) {
        LateralPlanner planner(SteeringParams{});
        float weight = 0.0f;
        for (double s = 0.0; s <= kSplitTaperEndM; s += kSplitSpeedMps * 0.05) {
            const ModelState model = split_road_at(s, -1, 0.05f, 0.9f, out_m);
            weight = std::max(
                weight, planner.update(model, VehicleCanState{}, steering_input(kSplitSpeedMps)).lane_split_weight);
        }
        return weight;
    };
    EXPECT_EQ(most(0.17), 0.0f);
    EXPECT_NEAR(most(0.35), 0.5f, 0.07f);
}

// 아직 쓰지 않은 깜빡이를 갈라지는 쪽으로 켜면 그쪽 선 ± 폭/2를 따라 새 차로로 간다.
// 왼쪽 선은 0.7 m 꺾여 -2.0 m이므로 그 선에서 1.3 m 안쪽은 -0.7 m다. 붙이는 중에 깜빡이를 켜면 가중을 0까지 내린
// 뒤 새 쪽에서 올려, 경로가 두 붙일 곳 사이를 한 번에 건너뛰지 않는다.
TEST(LateralPlanner, LaneSplitFollowsAFreshBlinkerTowardTheEdge) {
    const SteeringParams follow;
    const SplitRun pocket = drive_split(follow, -1, 0.05f, 0.9f, 0.0, -1);
    EXPECT_NEAR(pocket.end_y, -0.7f, 0.1f) << "가장 왼쪽 차로 + 왼쪽 깜빡이: 꺾이는 왼쪽 선을 따른다(포켓)";
    EXPECT_LT(pocket.max_step, 0.04f);
    EXPECT_NEAR(drive_split(follow, -1, 0.05f, 0.9f, 0.0, 1).end_y, 0.0f, 0.08f) << "반대쪽 깜빡이는 그대로";
    EXPECT_NEAR(drive_split(follow, 1, 0.9f, 0.05f, 0.0, 1).end_y, 0.7f, 0.1f) << "가장 오른쪽 + 오른쪽 깜빡이";

    // 오른쪽 선에 다 붙은 뒤(테이퍼 15 m 지점) 왼쪽 깜빡이를 켠다. 0.7 m를 가중 변화율(초당 2)로만 옮겨 한 프레임에
    // 0.045 m쯤이다. 쪽을 바로 바꾸던 때는 0.27 m를 한 번에 건너뛰었다.
    const SplitRun late = drive_split(follow, -1, 0.05f, 0.9f, 20.0, -1, kSplitTaperStartM + 15.0);
    EXPECT_NEAR(late.end_y, -0.7f, 0.1f) << "붙이는 중에 켜도 깜빡이 쪽으로 간다";
    EXPECT_LT(late.max_step, 0.06f) << "쪽을 바꿀 때 경로가 건너뛰지 않는다";
}

// Laneless 모드의 갈라짐 테스트. 모델은 줄곧 왼쪽(포켓)으로 돌려 하고(model_yaw_rate), 같은 프레임을
// lane_split_anchor를 켠 플래너와 끈 플래너에 준다.
struct LanelessPair {
    explicit LanelessPair(const SteeringParams &steering = {})
        : on(laneless(steering, true)), off(laneless(steering, false)) {}

    static SteeringParams laneless(SteeringParams steering, bool split_anchor) {
        steering.laneless_mode = true;
        steering.lane_split_anchor = split_anchor;
        return steering;
    }

    void frame(ModelState model, const VehicleCanState &vehicle = {}, float v_ego = kSplitSpeedMps,
               bool pressed = false) {
        for (int i = 0; i < kTrajectorySize; ++i) {
            model.plan_yaw[i] = model_yaw_rate * model_t_idx(i);
            model.plan_yaw_rate[i] = model_yaw_rate;
        }
        const LateralPlannerInput in = pressed ? steering_pushed_input(v_ego) : steering_input(v_ego);
        const float previous = share();
        with_anchor = on.update(model, vehicle, in);
        model_only = off.update(model, vehicle, in);
        max_share_step = std::max(max_share_step, std::fabs(share() - previous));
    }

    // 가장 왼쪽 차로를 테이퍼 끝까지 달린다(왼쪽 포켓이 다 벌어져 차선 경로만 따르는 상태)
    void drive_to_pocket(const VehicleCanState &vehicle = {}, float outer_right = 0.9f) {
        for (double s = 0.0; s <= kSplitTaperEndM; s += kSplitSpeedMps * 0.05)
            frame(split_road_at(s, -1, 0.05f, outer_right), vehicle);
    }

    float share() const { return with_anchor.lane_d_prob; }

    // 끈 플래너와 명령에 쓰는 값이 모두 같은가(모델 경로 그대로)
    bool same_command() const {
        return std::equal(with_anchor.psis, with_anchor.psis + kLateralControlN, model_only.psis) &&
               std::equal(with_anchor.curvatures, with_anchor.curvatures + kLateralControlN, model_only.curvatures) &&
               with_anchor.uses_model_path == model_only.uses_model_path;
    }

    LateralPlanner on, off;
    LateralTarget with_anchor, model_only;
    float model_yaw_rate = -0.02f;
    float max_share_step = 0.0f;
};

float desired_curvature(const LateralTarget &target) {
    return lag_adjusted_curvature(target, kSplitSpeedMps, 0.0f, 0.6f);
}

// Laneless 모드의 lane_split_anchor: 가장 왼쪽 차로 옆에 왼쪽 포켓이 갈라지는 동안만 모델 경로 대신 오른쪽 선에서
// 넓어지기 전 폭의 절반을 따른다. 갈라짐이 끝나고(경계선이 보인다) 1.5초 유지한 뒤 1초에 걸쳐 모델 경로로 돌아간다.
TEST(LateralPlanner, LanelessKeepsTheThroughLaneBesideALeftPocket) {
    LanelessPair pair;
    for (double s = 0.0; s < 100.0; s += kSplitSpeedMps * 0.05) {
        pair.frame(split_road_at(s, -1, 0.05f, 0.9f));
        ASSERT_TRUE(pair.same_command()) << s << " m: 갈라지기 전에는 모델 경로 그대로";
    }
    pair.drive_to_pocket();
    EXPECT_FLOAT_EQ(pair.share(), 1.0f);
    EXPECT_LT(desired_curvature(pair.model_only), -1e-3f) << "모델은 포켓 쪽으로 돈다";
    EXPECT_NEAR(desired_curvature(pair.with_anchor), 0.0f, 1e-4f) << "직진 차로의 가운데에 있으므로 곧게 간다";
    EXPECT_TRUE(pair.with_anchor.uses_model_path) << "HUD는 그대로 LANELESS";
    EXPECT_TRUE(pair.with_anchor.mpc_solution_valid);

    // 경계선이 그어져 폭이 원래대로다. 바깥 왼쪽 선은 포켓의 왼쪽 선이다.
    int held = 0, released = 0;
    for (; held < 100; ++held) {
        pair.frame(split_road_at(0.0, 0, 0.9f, 0.9f));
        if (pair.share() < 1.0f) break;
    }
    for (; released < 100 && pair.share() > 0.0f; ++released) pair.frame(split_road_at(0.0, 0, 0.9f, 0.9f));
    EXPECT_NEAR(held * 0.05, 1.5, 0.11);
    EXPECT_NEAR(released * 0.05, 1.0, 0.11);
    EXPECT_TRUE(pair.same_command()) << "다 돌아오면 모델 경로 그대로";
    EXPECT_LE(pair.max_share_step, 0.1001f) << "들어갈 때도 나올 때도 한 번에 바꾸지 않는다";

    // 다 오르기 전에 갈라짐이 끝나도(몫 0.1, 0.2, ...) 몫이 0인 첫 프레임부터 모델 경로 그대로다. 0.05씩 뺀 몫에는
    // 부동소수 찌꺼기가 남는다.
    const ModelState straight = split_road_at(0.0, 0, 0.05f, 0.9f),
                     wide = split_road_at(kSplitTaperEndM, -1, 0.05f, 0.9f);
    for (int rising = 1; rising < 10; ++rising) {
        LanelessPair part;
        for (int i = 0; i < 60; ++i) part.frame(straight);
        for (int i = 0; i < rising; ++i) part.frame(wide);
        ASSERT_GT(part.share(), 0.0f);
        for (int i = 0; i < 80; ++i) {
            part.frame(straight);
            if (part.share() == 0.0f) ASSERT_TRUE(part.same_command()) << rising << ", " << i;
        }
    }
}

// 왼쪽 포켓이 아니면 Laneless 모드의 명령은 한 비트도 바뀌지 않는다: 오른쪽 끝 차로(출구 램프, 우회전 차로), 가운데
// 차로, 1차로 도로, 저속.
TEST(LateralPlanner, LanelessSplitActsOnlyBesideALeftPocket) {
    struct Case {
        const char *name;
        int side;
        float outer_left, outer_right;
        int blinker;
        float v_ego;
    };
    const Case cases[] = {
        {"오른쪽 끝 차로", 1, 0.9f, 0.05f, 0, kSplitSpeedMps},
        {"오른쪽 끝 차로 + 오른쪽 깜빡이", 1, 0.9f, 0.05f, 1, kSplitSpeedMps},
        {"가운데 차로", -1, 0.9f, 0.9f, 0, kSplitSpeedMps},
        {"1차로 도로", -1, 0.05f, 0.05f, 0, kSplitSpeedMps},
        {"1차로 도로 + 오른쪽 깜빡이", 1, 0.05f, 0.05f, 1, kSplitSpeedMps},
        {"오른쪽 끝 차로 + 왼쪽 깜빡이", 1, 0.9f, 0.05f, -1, kSplitSpeedMps},
        {"24 km/h", -1, 0.05f, 0.9f, 0, 24.0f / 3.6f},
    };
    for (const Case &c : cases) {
        LanelessPair pair;
        VehicleCanState vehicle;
        vehicle.left_blinker = c.blinker < 0;
        vehicle.right_blinker = c.blinker > 0;
        for (double s = 0.0; s <= kSplitTaperEndM + 20.0; s += kSplitSpeedMps * 0.05) {
            pair.frame(split_road_at(s, c.side, c.outer_left, c.outer_right), vehicle, c.v_ego);
            ASSERT_TRUE(pair.same_command()) << c.name << ", " << s << " m";
        }
    }
}

// 25 km/h에서 35 km/h까지 차선 경로의 몫이 차속을 따라 는다.
TEST(LateralPlanner, LanelessSplitFadesInWithSpeed) {
    LanelessPair pair;
    pair.drive_to_pocket();
    const ModelState pocket = split_road_at(kSplitTaperEndM, -1, 0.05f, 0.9f);
    for (const auto &[kph, share] : {std::pair{35.0f, 1.0f}, {30.0f, 0.5f}, {27.5f, 0.25f}, {25.0f, 0.0f}}) {
        pair.frame(pocket, VehicleCanState{}, kph / 3.6f);
        EXPECT_NEAR(pair.share(), share, 1e-4f) << kph << " km/h";
    }
}

// 직진 차로를 따르거나 유지하는 중이라도 차선을 바꾸거나, 두 선이나 오른쪽 선이 흐려지거나, 경계선이 그어진 뒤 왼쪽
// 깜빡이를 켜거나, 기능을 끄면 유지 시간을 기다리지 않고 모델 경로로 돌아간다. 오른쪽 선만 흐려졌을 때 기다리면 남은
// 왼쪽 선(포켓의 바깥 선)을 따라 포켓 쪽으로 0.7 m 끌려간다.
TEST(LateralPlanner, LanelessSplitLetsGoAtOnce) {
    const ModelState pocket = split_road_at(kSplitTaperEndM, -1, 0.05f, 0.9f);
    const ModelState divided = split_road_at(0.0, 0, 0.9f, 0.9f);
    ModelState faint = pocket;
    for (float &probability : faint.lane_probabilities) probability = 0.05f;
    VehicleCanState left_blinker, right_change;
    left_blinker.left_blinker = true;
    right_change.right_blinker = true;
    right_change.driver_torque = -300;
    const auto frames_to_release = [](LanelessPair &pair, const ModelState &model, const VehicleCanState &vehicle,
                                      bool pressed) {
        int frames = 0;
        for (; frames < 100 && pair.share() > 0.0f; ++frames) pair.frame(model, vehicle, kSplitSpeedMps, pressed);
        EXPECT_TRUE(pair.same_command());
        return frames;
    };
    ModelState right_faint = pocket, right_noisy = pocket;
    right_faint.lane_probabilities[2] = 0.3f;
    right_noisy.lane_stds[2] = 0.3f;
    LanelessPair holding, change, lost, right_lost, right_std, switched_off;
    for (LanelessPair *pair : {&holding, &change, &lost, &right_lost, &right_std, &switched_off}) {
        pair->drive_to_pocket();
        ASSERT_FLOAT_EQ(pair->share(), 1.0f);
    }
    for (int i = 0; i < 15; ++i) holding.frame(divided);
    ASSERT_FLOAT_EQ(holding.share(), 1.0f) << "경계선이 그어진 뒤 0.75초: 유지하는 중";
    EXPECT_LE(frames_to_release(holding, divided, left_blinker, false), 12) << "유지하는 중 왼쪽 깜빡이";
    EXPECT_LE(frames_to_release(change, pocket, right_change, true), 13) << "오른쪽으로 차선 변경";
    EXPECT_LE(frames_to_release(lost, faint, VehicleCanState{}, false), 15) << "차선이 흐려짐: 판정값이 내려간 뒤";
    EXPECT_LE(frames_to_release(right_lost, right_faint, VehicleCanState{}, false), 15) << "오른쪽 선만 흐려짐";
    EXPECT_LE(frames_to_release(right_std, right_noisy, VehicleCanState{}, false), 15) << "오른쪽 선의 std만 커짐";
    SteeringParams off;
    off.laneless_mode = true;
    off.lane_split_anchor = false;
    switched_off.on.update_params(off);
    EXPECT_LE(frames_to_release(switched_off, pocket, VehicleCanState{}, false), 11) << "기능을 끔";
}

// 왼쪽 깜빡이를 켜면 Laneless 모드도 Lane 모드처럼 왼쪽 선을 따라 포켓으로 간다. 모델은
// 곧게 가려 하므로 옮겨 가는 것은 차선 경로다.
TEST(LateralPlanner, LanelessFollowsALeftBlinkerIntoThePocket) {
    const ModelState pocket = split_road_at(kSplitTaperEndM, -1, 0.05f, 0.9f);
    VehicleCanState left_blinker;
    left_blinker.left_blinker = true;
    const auto expect_pocket = [](const LanelessPair &pair, const char *name) {
        EXPECT_FLOAT_EQ(pair.share(), 1.0f) << name;
        EXPECT_NEAR(pair.with_anchor.target_y_m, -0.7f, 0.1f) << name << ": 왼쪽 선에서 넓어지기 전 폭의 절반";
        EXPECT_LT(desired_curvature(pair.with_anchor), -1e-3f) << name;
        EXPECT_NEAR(desired_curvature(pair.model_only), 0.0f, 1e-6f) << name;
        EXPECT_LE(pair.max_share_step, 0.1001f) << name;
    };
    LanelessPair early, one_lane, late;
    for (LanelessPair *pair : {&early, &one_lane, &late}) pair->model_yaw_rate = 0.0f;
    early.drive_to_pocket(left_blinker);
    expect_pocket(early, "갈라지기 전에 켬");
    one_lane.drive_to_pocket(left_blinker, 0.05f);
    expect_pocket(one_lane, "1차로 도로");

    // 직진 차로를 따르던 중에 켠다: 0.5초에 놓고 0.5초에 왼쪽 선으로 옮긴다. 끄면 직진 차로로 되돌리지 않고 모델 경로다.
    late.drive_to_pocket();
    ASSERT_NEAR(late.with_anchor.target_y_m, 0.0f, 0.08f);
    for (int i = 0; i < 25; ++i) late.frame(pocket, left_blinker);
    expect_pocket(late, "갈라지는 중에 켬");
    for (int i = 0; i < 25; ++i) late.frame(pocket);
    EXPECT_EQ(late.share(), 0.0f) << "갈라지는 중에 끔";
    EXPECT_TRUE(late.same_command());

    // 포켓의 경계선이 보이면 유지하지 않는다: 아직 넘지 못한 차의 왼쪽 선이 그 경계선이라, 직진 차로로 되돌리게 된다
    int released = 0;
    for (; released < 100 && early.share() > 0.0f; ++released)
        early.frame(split_road_at(0.0, 0, 0.05f, 0.9f), left_blinker);
    EXPECT_LE(released, 11);

    // 왼쪽 깜빡이를 켜고 핸들을 밀어 포켓으로 간 뒤에도 차로는 넓고 깜빡이는 켜져 있다(차선 변경에 쓴 깜빡이):
    // 직진 차로로 되돌리지 않는다. 150 m 뒤에는 새 포켓에서 다시 한다.
    VehicleCanState push = left_blinker;
    push.driver_torque = 300;
    ModelState open_side = pocket;  // 왼쪽 도로 끝이 가깝지 않다
    open_side.road_edge_stds[0] = 0.9f;
    // 조금 벌어졌을 때 옮긴다: 기준 폭은 차선 변경 뒤 다시 잡으므로, 그 뒤에도 더 벌어져야 붙이려 한다
    ModelState changing = split_road_at(kSplitTaperStartM, -1, 0.05f, 0.9f);
    changing.road_edge_stds[0] = 0.9f;
    const ModelState narrow = changing;
    changing.desire_state[static_cast<int>(Desire::LaneChangeLeft)] = 0.9f;
    // 벌어지기 전에 밀기 시작한다: 왼쪽 선에 붙은 적이 없어 차선 변경만이 왼쪽으로 가려 한 표시다
    ModelState before = split_road_at(0.0, 0, 0.05f, 0.9f);
    before.road_edge_stds[0] = 0.9f;
    LanelessPair pushed;
    for (int i = 0; i < 40; ++i) pushed.frame(before);
    for (int i = 0; i < 30; ++i)
        pushed.frame(i < 4 ? before : changing, i < 8 ? push : left_blinker, kSplitSpeedMps, i < 8);
    ASSERT_EQ(pushed.with_anchor.desire, Desire::LaneChangeLeft);
    for (int i = 0; i < 60 && pushed.with_anchor.desire != Desire::None; ++i) pushed.frame(narrow, left_blinker);
    ASSERT_EQ(pushed.with_anchor.desire, Desire::None) << "차선 변경이 끝났다";
    for (int i = 0; i < 10; ++i) pushed.frame(narrow, left_blinker);
    for (int i = 0; i < 100; ++i) {
        pushed.frame(open_side, left_blinker);
        ASSERT_TRUE(pushed.same_command()) << i;
    }
    for (int i = 0; i < 100; ++i) pushed.frame(split_road_at(0.0, 0, 0.05f, 0.9f));
    pushed.drive_to_pocket();
    EXPECT_FLOAT_EQ(pushed.share(), 1.0f) << "다음 포켓";
}

// 두 선이 또렷한 직선 차로의 프레임. 차로 가운데는 차에서 middle_y만큼 오른쪽에 있고, 앞으로 1 m마다 slope만큼 더
// 오른쪽이다.
ModelState clear_lane(float v, float middle_y = 0.0f, float slope = 0.0f) {
    ModelState model{};
    model.valid = 1;
    for (int i = 0; i < kTrajectorySize; ++i) {
        const float ahead = v * model_t_idx(i), middle = middle_y + slope * model_x_idx(i);
        model.plan[i] = {ahead, middle_y + slope * ahead, 0.0f};
        model.lanes[1][i] = {middle - 1.75f, 0.0f};
        model.lanes[2][i] = {middle + 1.75f, 0.0f};
    }
    for (int l = 0; l < 4; ++l) model.lane_stds[l] = 0.05f;
    model.lane_probabilities[1] = model.lane_probabilities[2] = 0.95f;
    model.desire_state[0] = 1.0f;
    return model;
}

// 차로 유지 법칙은 차선을 따라 3초(60프레임)를 조용히 달린 뒤에 조향을 넘겨받고, 그 몫은 1초에 걸쳐 는다. 운전자의
// 손, 차선 변경, 30 km/h 아래, 가운데에서 0.4 m 너머, 2.7 m/s²가 넘는 커브에서는 0.5초에 걸쳐 MPC에 돌려주고, 끝나면
// 다시 3초를 기다린다(속도는 기다리지 않는다).
TEST(LateralPlanner, LaneKeepingLawSteersOnlyInSteadyLaneFollowing) {
    SteeringParams steering;
    steering.lane_keeping_law = true;
    const float v = 20.0f;
    const VehicleCanState vehicle{};
    // 충분히 달려 법칙이 다 맡은 플래너
    const auto settled = [&](LateralPlanner *planner) {
        LateralTarget r;
        for (int i = 0; i < 120; ++i) r = planner->update(clear_lane(v), vehicle, steering_input(v));
        EXPECT_EQ(r.lane_keeping_share, 1.0f);
    };
    // 플래너는 모델 경로에서 시작해 차선 확률이 찬 뒤 0.25초에 차선으로 넘어온다. 그 뒤부터 3초다.
    LateralPlanner first(steering);
    int started = -1;
    for (int i = 0; i < 100; ++i) {
        const float share = first.update(clear_lane(v), vehicle, steering_input(v)).lane_keeping_share;
        if (started < 0 && share > 0.0f) started = i;
        const float expected = started < 0 ? 0.0f : std::min(1.0f, 0.05f * static_cast<float>(i - started + 1));
        EXPECT_NEAR(share, expected, 1e-5f) << i;
    }
    EXPECT_GE(started, 60);
    EXPECT_LE(started, 75);

    const auto expect_handed_back = [&](const char *what, const ModelState &model, const LateralPlannerInput &in,
                                        bool waits_again) {
        LateralPlanner planner(steering);
        settled(&planner);
        for (int i = 1; i <= 10; ++i) {
            const float share = planner.update(model, vehicle, in).lane_keeping_share;
            EXPECT_NEAR(share, 1.0f - 0.1f * static_cast<float>(i), 1e-5f) << what << i;
        }
        EXPECT_EQ(planner.update(model, vehicle, in).lane_keeping_share, 0.0f) << what;
        LateralTarget r;
        for (int i = 0; i < 60; ++i) r = planner.update(clear_lane(v), vehicle, steering_input(v));
        EXPECT_EQ(r.lane_keeping_share == 0.0f, waits_again) << what << ": 3초";
        for (int i = 0; i < 30; ++i) r = planner.update(clear_lane(v), vehicle, steering_input(v));
        EXPECT_EQ(r.lane_keeping_share, 1.0f) << what << ": 다시 맡는다";
    };
    expect_handed_back("운전자의 손", clear_lane(v), steering_pushed_input(v), true);
    LateralPlannerInput idle = steering_input(v);
    idle.lat_active = false;
    expect_handed_back("조향하지 않음", clear_lane(v), idle, true);
    expect_handed_back("가운데에서 멀다", clear_lane(v, 0.6f), steering_input(v), true);
    expect_handed_back("왼쪽으로 멀다", clear_lane(v, -0.6f), steering_input(v), true);
    LateralPlannerInput bend = steering_input(v), turning_in = steering_input(v);
    bend.measured_curvature = 2.8f / (v * v);
    expect_handed_back("급커브", clear_lane(v), bend, true);
    turning_in.desired_curvature = -2.8f / (v * v);
    expect_handed_back("급커브로 들어가는 요청", clear_lane(v), turning_in, true);
    expect_handed_back("저속", clear_lane(v), steering_input(25.0f / 3.6f), false);
}

// 플래너는 차로 가운데를 차속 x 앞 시각의 거리에서 읽고 곡률을 횡가속으로 바꿔 법칙에 주며, 법칙의 요청을 곡률로 되돌려
// 낸다: 같은 값을 직접 준 법칙과 같다.
TEST(LateralPlanner, LaneKeepingLawSeesTheLaneAhead) {
    SteeringParams steering;
    steering.lane_keeping_law = true;
    const float offset = 0.05f, slope = 0.002f, wheel = 0.3f, yaw = 0.4f, desired = 0.2f;
    for (const float v : {12.0f, 25.0f}) {
        LateralPlanner planner(steering);
        LaneKeepingLaw law;
        LateralPlannerInput in = steering_input(v);
        in.measured_curvature = wheel / (v * v);
        in.yaw_curvature = yaw / (v * v);
        in.desired_curvature = desired / (v * v);
        LaneKeepingInput same;
        for (size_t i = 0; i < same.middle.size(); ++i) same.middle[i] = offset + slope * v * kLaneKeepingTimesS[i];
        same.v_ego = v;
        same.wheel_lat_accel = wheel;
        same.yaw_lat_accel = yaw;
        same.desired_lat_accel = desired;
        LateralTarget r;
        for (int i = 0; i < 120; ++i) {
            same.wheel_lat_accel =
                wheel * std::cos(0.2f * static_cast<float>(i));  // 조향하기 전의 핸들도 기억해야 같다
            in.measured_curvature = static_cast<float>(same.wheel_lat_accel) / (v * v);
            r = planner.update(clear_lane(v, offset, slope), VehicleCanState{}, in);
            same.steering = r.lane_keeping_share > 0.0f;
            const double request = law.update(same);
            if (same.steering) {
                ASSERT_NEAR(r.lane_keeping_curvature * v * v, request, 1e-3) << i;
            }
        }
        EXPECT_EQ(r.lane_keeping_share, 1.0f);
    }

    // 한쪽 선이 흐리거나 끝 차로가 갈라져도 MPC와 같은 차선 경로를 본다. 선이 앞으로 나란하면 그 경로의 옆 위치는
    // 어디서나 target_y_m이다.
    const float v = 20.0f;
    ModelState edge = clear_lane(v);
    edge.lane_probabilities[2] = 0.7f;
    edge.lane_probabilities[3] = 0.9f;  // 오른쪽에 차로가 더 있다: 가장 왼쪽 차로
    LateralPlanner planner(steering);
    LaneKeepingLaw law;
    LaneKeepingInput same;
    same.v_ego = v;
    LateralTarget r;
    for (int i = 0; i < 160; ++i) {
        if (i == 120)
            for (auto &point : edge.lanes[1]) point.y -= 0.6f;  // 왼쪽 선이 바깥으로 간다
        r = planner.update(edge, VehicleCanState{}, steering_input(v));
        same.middle.fill(r.target_y_m);
        same.steering = r.lane_keeping_share > 0.0f;
        const double request = law.update(same);
        if (same.steering) {
            ASSERT_NEAR(r.lane_keeping_curvature * v * v, request, 1e-3) << i;
        }
    }
    EXPECT_GT(r.lane_split_weight, 0.9f);
    EXPECT_GT(r.lane_keeping_share, 0.9f);
}

// 차선이 흐려져 모델 경로로 넘어가면 법칙은 물러나고, 차선을 되찾아도 3초를 기다린다. 차선 변경도 끝나는 단계
// (Finishing)까지 MPC가 맡고 그 뒤에 3초를 센다.
TEST(LateralPlanner, LaneKeepingLawWaitsForTheLane) {
    SteeringParams steering;
    steering.lane_keeping_law = true;
    const float v = 20.0f;
    LateralPlanner planner(steering);
    VehicleCanState vehicle{};
    LateralTarget r;
    // 법칙이 다시 맡을 때까지의 프레임 수
    const auto frames_until_it_steers = [&] {
        int frames = 0;
        do {
            r = planner.update(clear_lane(v), vehicle, steering_input(v));
            ++frames;
        } while (r.lane_keeping_share == 0.0f && frames < 200);
        return frames;
    };
    for (int i = 0; i < 120; ++i) r = planner.update(clear_lane(v), vehicle, steering_input(v));
    ASSERT_EQ(r.lane_keeping_share, 1.0f);
    ModelState faint = clear_lane(v);
    faint.lane_probabilities[1] = faint.lane_probabilities[2] = 0.05f;
    for (int i = 0; i < 100; ++i) {
        r = planner.update(faint, vehicle, steering_input(v));
        if (i >= 30) {
            ASSERT_TRUE(r.uses_model_path) << i;
            ASSERT_EQ(r.lane_keeping_share, 0.0f) << i;
        }
    }
    EXPECT_GT(frames_until_it_steers(), 60);

    vehicle.left_blinker = true;
    vehicle.driver_torque = 200;
    ModelState changing = clear_lane(v);
    changing.desire_state[0] = 0.1f;
    changing.desire_state[3] = 0.9f;
    for (int i = 0; i < 2; ++i) r = planner.update(changing, vehicle, steering_pushed_input(v));
    ASSERT_EQ(r.lane_change_state, LaneChangeState::Starting);
    for (int i = 0; i < 40; ++i) r = planner.update(changing, vehicle, steering_input(v));
    vehicle.left_blinker = false;
    vehicle.driver_torque = 0;
    int finishing = 0;
    while (r.lane_change_state != LaneChangeState::Off && finishing < 200) {
        r = planner.update(clear_lane(v), vehicle, steering_input(v));
        ASSERT_EQ(r.lane_keeping_share, 0.0f);
        ++finishing;
    }
    ASSERT_GT(finishing, 5) << "끝나는 단계가 있다";
    EXPECT_GE(frames_until_it_steers(), 60);
}

// 법칙이 다 맡는 때와 전혀 맡지 않는 때의 사이는 끊기지 않는다: 32.5 km/h, 가운데에서 0.3 m, 2.45 m/s²에서 절반이다
TEST(LateralPlanner, LaneKeepingLawFadesAtItsEdges) {
    SteeringParams steering;
    steering.lane_keeping_law = true;
    const VehicleCanState vehicle{};
    const auto share = [&](float v, float middle_y, float lat_accel) {
        LateralPlanner planner(steering);
        LateralPlannerInput in = steering_input(v);
        in.desired_curvature = in.measured_curvature = in.yaw_curvature = lat_accel / (v * v);
        LateralTarget r;
        for (int i = 0; i < 100; ++i) r = planner.update(clear_lane(v, middle_y), vehicle, in);
        return r.lane_keeping_share;
    };
    EXPECT_NEAR(share(32.5f / 3.6f, 0.0f, 0.0f), 0.5f, 0.01f);
    EXPECT_NEAR(share(20.0f, 0.3f, 0.0f), 0.5f, 0.01f);
    EXPECT_NEAR(share(20.0f, 0.0f, -2.45f), 0.5f, 0.01f);
}

// 켜도 MPC의 계획은 그대로다. 차선 변경은 3초보다 길어도 끝까지 MPC가 맡는다.
TEST(LateralPlanner, LaneKeepingLawLeavesTheMpcPlanAlone) {
    SteeringParams on, off;
    on.lane_keeping_law = true;
    const float v = 20.0f;
    LateralPlanner with(on), without(off);
    VehicleCanState vehicle{};
    LateralTarget a, b;
    for (int i = 0; i < 200; ++i) {
        const ModelState model = clear_lane(v, 0.1f * std::sin(0.05f * static_cast<float>(i)));
        a = with.update(model, vehicle, steering_input(v));
        b = without.update(model, vehicle, steering_input(v));
        ASSERT_EQ(b.lane_keeping_share, 0.0f);
        for (int k = 0; k < kLateralControlN; ++k) {
            ASSERT_EQ(a.psis[k], b.psis[k]) << i;
            ASSERT_EQ(a.curvatures[k], b.curvatures[k]) << i;
        }
    }
    ASSERT_EQ(a.lane_keeping_share, 1.0f);

    vehicle.left_blinker = true;
    vehicle.driver_torque = 200;
    ModelState changing = clear_lane(v);
    changing.desire_state[0] = 0.1f;
    changing.desire_state[3] = 0.9f;
    for (int i = 0; i < 2; ++i) a = with.update(changing, vehicle, steering_pushed_input(v));
    ASSERT_GE(a.lane_change_state, LaneChangeState::Starting);
    for (int i = 0; i < 100; ++i) {
        a = with.update(changing, vehicle, steering_input(v));
        ASSERT_GE(a.lane_change_state, LaneChangeState::Starting) << i;
        if (i >= 10) {
            ASSERT_EQ(a.lane_keeping_share, 0.0f) << i;
        }
    }
}

// 설정은 주행 중에도 다시 읽는다. 조향하는 도중에 끄거나 Laneless 모드로 바꾸면 몫을 한 번에 버리지 않고 0.5초에 걸쳐
// 돌려준다. 다시 켜면 3초를 기다리고, 쉬기 전의 프레임과 평균은 쓰지 않는다: 새로 만든 플래너와 같은 요청을 낸다.
TEST(LateralPlanner, SwitchingTheLaneKeepingLawWhileItSteers) {
    SteeringParams on, off, laneless;
    on.lane_keeping_law = laneless.lane_keeping_law = true;
    laneless.laneless_mode = true;
    const float v = 25.0f;
    const VehicleCanState vehicle{};
    LateralPlannerInput bend = steering_input(v);  // 1 m/s²의 오른쪽 커브를 돌며 오른쪽으로 밀린다
    bend.desired_curvature = bend.measured_curvature = 1.0f / (v * v);
    bend.yaw_curvature = 1.3f / (v * v);
    for (const SteeringParams &away : {off, laneless}) {
        LateralPlanner planner(on), fresh(on);
        LateralTarget a, b;
        for (int i = 0; i < 300; ++i) a = planner.update(clear_lane(v, 0.1f), vehicle, bend);
        ASSERT_EQ(a.lane_keeping_share, 1.0f);
        planner.update_params(away);
        for (int i = 1; i <= 20; ++i) {
            a = planner.update(clear_lane(v), vehicle, steering_input(v));
            EXPECT_NEAR(a.lane_keeping_share, std::max(0.0f, 1.0f - 0.1f * static_cast<float>(i)), 1e-5f) << i;
            EXPECT_EQ(a.uses_model_path, away.laneless_mode);
        }
        planner.update_params(on);
        for (int i = 0; i < 100; ++i) {
            const ModelState model = clear_lane(v, 0.05f * std::sin(0.1f * static_cast<float>(i)));
            a = planner.update(model, vehicle, steering_input(v));
            b = fresh.update(model, vehicle, steering_input(v));
            if (i < 60) {
                ASSERT_EQ(a.lane_keeping_share, 0.0f) << i;
            }
        }
        EXPECT_EQ(a.lane_keeping_share, 1.0f);
        EXPECT_NEAR(a.lane_keeping_curvature, b.lane_keeping_curvature, 1e-5f) << "쉬기 전의 커브가 남아 있지 않다";
    }
}

// 깨진 프레임 하나(선이나 요레이트의 NaN, 터무니없이 먼 점)가 법칙의 지난 값과 느린 평균에 남지 않는다: 법칙은 그
// 프레임부터 물러나고 새로 모아 3초 뒤에 다시 맡는다. 남으면 그 뒤의 요청이 모두 NaN이거나 1초 동안 한계까지 꺾는
// 값이고, 컨트롤러는 NaN을 한쪽 한계로 자른다(clamp_float).
TEST(LateralPlanner, LaneKeepingLawForgetsABrokenFrame) {
    SteeringParams steering;
    steering.lane_keeping_law = true;
    const float v = 20.0f, nan = std::numeric_limits<float>::quiet_NaN();
    const VehicleCanState vehicle{};
    ModelState far_point = clear_lane(v);
    far_point.lanes[1][8].y = 1e6f;
    LateralPlannerInput nan_yaw = steering_input(v);
    nan_yaw.yaw_curvature = nan;
    const std::vector<std::pair<ModelState, LateralPlannerInput>> broken = {{far_point, steering_input(v)},
                                                                            {clear_lane(v), nan_yaw}};
    for (size_t k = 0; k < broken.size(); ++k) {
        LateralPlanner planner(steering);
        LateralTarget r;
        const auto run = [&](int frames) {
            for (int i = 0; i < frames; ++i) {
                r = planner.update(clear_lane(v), vehicle, steering_input(v));
                ASSERT_LE(std::fabs(r.lane_keeping_curvature) * v * v, 0.2f) << k << " " << i;
            }
        };
        run(120);
        ASSERT_EQ(r.lane_keeping_share, 1.0f);
        r = planner.update(broken[k].first, vehicle, broken[k].second);
        EXPECT_EQ(r.lane_keeping_share, 0.0f) << k;
        run(60);
        EXPECT_EQ(r.lane_keeping_share, 0.0f) << k;
        run(40);
        EXPECT_EQ(r.lane_keeping_share, 1.0f) << k;

        // 맡기 전에 기다리는 동안 들어온 것도 조향에 들어가지 않는다
        planner.update(clear_lane(v), vehicle, steering_pushed_input(v));
        run(50);
        r = planner.update(broken[k].first, vehicle, broken[k].second);
        EXPECT_EQ(r.lane_keeping_share, 0.0f) << k;
        run(200);
        EXPECT_EQ(r.lane_keeping_share, 1.0f) << k;
    }
}

// 법칙은 지난 프레임을 스스로 보므로 차선 시간 필터를 거치지 않은 선을 읽는다: 필터를 꺼도 법칙의 요청은 같고 MPC의
// 계획만 달라진다.
TEST(LateralPlanner, LaneKeepingLawReadsTheUnfilteredLines) {
    SteeringParams steering;
    steering.lane_keeping_law = true;
    const float v = 20.0f;
    LateralPlanner filtered(steering), plain(steering);
    plain.set_lane_filter_weight(1.0);
    LateralTarget a, b;
    for (int i = 0; i < 100; ++i) {
        ModelState model = clear_lane(v, i % 2 == 0 ? 0.05f : -0.05f);
        model.capture_timestamp_ns = 1'000'000'000ULL + 50'000'000ULL * static_cast<uint64_t>(i);
        a = filtered.update(model, VehicleCanState{}, steering_input(v));
        b = plain.update(model, VehicleCanState{}, steering_input(v));
        ASSERT_EQ(a.lane_keeping_curvature, b.lane_keeping_curvature) << i;
    }
    EXPECT_NE(a.psis[5], b.psis[5]);
}

// 모델이 그리는 경로: 방향각은 heading에서 시작해 곡률 curvature로 돈다.
ModelState turning_path(float v, uint64_t capture_ns, float curvature, float heading = 0.0f) {
    ModelState model = clear_lane(v);
    model.capture_timestamp_ns = capture_ns;
    for (int i = 0; i < kTrajectorySize; ++i) {
        model.plan_yaw[i] = heading + curvature * v * model_t_idx(i);
        model.plan_yaw_rate[i] = curvature * v;
    }
    return model;
}

// Action 모드의 플랜트 역은 28~32 km/h 위에서 3초를 달린 뒤에 시작하고, 몫은 1초에 걸쳐 는다. 운전자의 손, 급커브,
// 조향하지 않을 때, 저속, 다른 모드로 바꾼 뒤에는 0.5초에 걸쳐 PID에 돌려준다. 다른 모드에서는 늘 0이다.
TEST(LateralPlanner, ActionModeInverseTorqueShare) {
    SteeringParams steering;
    steering.action_mode = true;
    const float v = 20.0f;
    const VehicleCanState vehicle{};
    const auto expect_handed_back = [&](const char *what, const LateralPlannerInput &in, const SteeringParams &then) {
        LateralPlanner planner(steering);
        for (int i = 1; i <= 85; ++i)
            EXPECT_NEAR(planner.update(clear_lane(v), vehicle, steering_input(v)).inverse_torque_share,
                        std::clamp(0.05f * static_cast<float>(i - 60), 0.0f, 1.0f), 1e-5f)
                << what << i;
        planner.update_params(then);
        for (int i = 1; i <= 12; ++i)
            EXPECT_NEAR(planner.update(clear_lane(v), vehicle, in).inverse_torque_share,
                        std::max(0.0f, 1.0f - 0.1f * static_cast<float>(i)), 1e-5f)
                << what << i;
    };
    expect_handed_back("운전자의 손", steering_pushed_input(v), steering);
    LateralPlannerInput idle = steering_input(v), bend = steering_input(v);
    idle.lat_active = false;
    expect_handed_back("조향하지 않음", idle, steering);
    bend.desired_curvature = 2.8f / (v * v);
    expect_handed_back("급커브", bend, steering);
    expect_handed_back("저속", steering_input(27.0f / 3.6f), steering);
    SteeringParams lane, off;
    off.laneless_mode = true;
    expect_handed_back("Lane 모드", steering_input(v), lane);
    expect_handed_back("Laneless 모드", steering_input(v), off);
    // 커브(0.5 m/s² 위)에서는 넘겨받지 않고, 곧은 길을 3초 달린 뒤에 넘겨받는다. 넘겨받은 뒤에는 커브에서도 이어 간다
    LateralPlanner after_bend(steering);
    LateralPlannerInput gentle = steering_input(v);
    gentle.measured_curvature = 0.6f / (v * v);
    for (int i = 0; i < 200; ++i)
        EXPECT_EQ(after_bend.update(clear_lane(v), vehicle, gentle).inverse_torque_share, 0.0f) << i;
    for (int i = 1; i <= 85; ++i)
        EXPECT_NEAR(after_bend.update(clear_lane(v), vehicle, steering_input(v)).inverse_torque_share,
                    std::clamp(0.05f * static_cast<float>(i - 60), 0.0f, 1.0f), 1e-5f)
            << i;
    gentle.measured_curvature = 1.4f / (v * v);
    for (int i = 0; i < 200; ++i)
        EXPECT_EQ(after_bend.update(clear_lane(v), vehicle, gentle).inverse_torque_share, 1.0f) << i;
    // 급해지면 2.2 m/s²부터 줄고, 2.45를 넘으면 모두 돌려주고 다시 3초를 기다린다
    for (const auto &[accel, share] : {std::make_pair(2.3f, 0.8f), {2.5f, 0.0f}, {1.4f, 0.0f}}) {
        gentle.measured_curvature = accel / (v * v);
        float last = -1.0f;
        for (int i = 0; i < 100; ++i) last = after_bend.update(clear_lane(v), vehicle, gentle).inverse_torque_share;
        EXPECT_NEAR(last, share, 1e-3f) << accel;
    }
    // 28~32 km/h에서는 3초를 달려도 몫이 덜 찬다. 그때 들어간 커브에서는 빨라져도 PID가 끝까지 내고, 커브에서 그 속도로
    // 늦춰도 PID에 돌려준다: 커브 안에서 몫이 차면 역의 적분항에 그 토크가 남아 뒤에 차를 옆으로 민다.
    for (const auto &[slow_kph, slowed_in_bend] :
         {std::make_pair(29.0f, false), {29.0f, true}, {31.0f, false}, {31.0f, true}}) {
        LateralPlanner planner(steering);
        const auto share = [&](float kph, float lat_accel) {
            const float speed = kph / 3.6f;
            LateralPlannerInput at = steering_input(speed);
            at.measured_curvature = at.desired_curvature = lat_accel / (speed * speed);
            return planner.update(clear_lane(speed), vehicle, at).inverse_torque_share;
        };
        float last = 0.0f;
        const float before = slowed_in_bend ? 1.0f : (slow_kph - 28.0f) / 4.0f;
        for (int i = 0; i < 100; ++i) last = share(slowed_in_bend ? 45.0f : slow_kph, 0.0f);
        EXPECT_NEAR(last, before, 1e-3f);
        if (slowed_in_bend)
            for (int i = 0; i < 40; ++i) last = share(45.0f, 1.0f);
        EXPECT_NEAR(last, before, 1e-3f);
        for (int i = 0; i < 40; ++i) last = share(slow_kph, 1.0f);
        EXPECT_EQ(last, 0.0f);
        for (int i = 0; i < 200; ++i) EXPECT_EQ(share(50.0f, 1.0f), 0.0f) << i;
        for (int i = 0; i < 85; ++i) last = share(50.0f, 0.0f);
        EXPECT_NEAR(last, 1.0f, 1e-3f);
    }
    // 차로 유지 법칙이 조향하던 Lane 모드에서 Action 모드로 바꾸면 기다리지 않고 그 몫에서 이어 간다
    SteeringParams law = lane;
    law.lane_keeping_law = true;
    LateralPlanner switched(law);
    for (int i = 0; i < 120; ++i) switched.update(clear_lane(v), vehicle, steering_input(v));
    law.action_mode = true;
    switched.update_params(law);
    for (int i = 0; i < 40; ++i)
        EXPECT_GE(switched.update(clear_lane(v), vehicle, steering_input(v)).inverse_torque_share, 0.89f) << i;
    LateralPlanner never(off);
    for (int i = 0; i < 100; ++i)
        EXPECT_EQ(never.update(clear_lane(v), vehicle, steering_input(v)).inverse_torque_share, 0.0f);
}

// action이 없어 모델 경로로 조향하는 Action 모드도 연이은 경로를 섞는다: 프레임마다 바뀌는 몫은 줄고, 차가 이미 도는
// 커브의 계획은 그대로다. Laneless 모드는 섞지 않는다.
TEST(LateralPlanner, ActionModeBlendsPathsOfTheSameRoad) {
    SteeringParams steering, off;
    steering.action_mode = true;
    off.laneless_mode = true;
    const float v = 20.0f, curvature = 0.001f, jitter = 0.004f;
    const int read = 8;  // 0.625초
    LateralPlanner planner(steering), plain(off);
    LateralPlannerInput in = steering_input(v);
    in.yaw_curvature = in.measured_curvature = in.desired_curvature = curvature;
    float lowest = 1.0f, highest = -1.0f;
    for (int i = 0; i < 300; ++i) {
        const float heading = i < 200 ? 0.0f : (i % 2 ? jitter : -jitter);
        const ModelState model = turning_path(v, 1'000'000'000ULL + 50'000'000ULL * i, curvature, heading);
        const LateralTarget r = planner.update(model, VehicleCanState{}, in);
        EXPECT_EQ(plain.update(model, VehicleCanState{}, in).psis[read], model.plan_yaw[read]);
        if (i > 90 && i < 200) {
            EXPECT_NEAR(r.psis[read], model.plan_yaw[read], 1e-5f) << "꾸준한 커브: 늦지도 줄지도 않는다";
            EXPECT_NEAR(r.curvatures[0], curvature, 1e-6f);
        }
        if (i > 250) lowest = std::min(lowest, r.psis[read]), highest = std::max(highest, r.psis[read]);
    }
    EXPECT_LT(highest - lowest, 0.3f * 2.0f * jitter);
    EXPECT_NEAR(0.5f * (highest + lowest), curvature * v * model_t_idx(read), 1e-4f);
}

// 섞을 때 지난 경로는 핸들이 두 프레임(0.1초) 전에 돌던 만큼 돌린다: 요레이트 센서의 어긋남은 들어오지 않는다. 많이
// 다른 새 경로는(원호끼리는 0.5 m/s² 넘게) 다른 길이므로 그 프레임부터 그대로 쓴다.
TEST(LateralPlanner, ActionModeBlendsByTheWheelAndOnlyNearPaths) {
    SteeringParams steering;
    steering.action_mode = true;
    const float v = 20.0f;
    const int read = 8;
    LateralPlanner settled(steering);
    LateralPlannerInput in = steering_input(v);
    uint64_t capture_ns = 1'000'000'000ULL;
    const auto frame = [&](LateralPlanner *planner, float curvature) {
        return planner->update(turning_path(v, capture_ns += 50'000'000ULL, curvature), VehicleCanState{}, in);
    };
    for (int i = 0; i < 100; ++i) frame(&settled, 0.0f);

    in.yaw_curvature = 0.007f / v;  // 센서가 0.4도/초 어긋났다
    for (int i = 0; i < 20; ++i) EXPECT_EQ(frame(&settled, 0.0f).psis[read], 0.0f) << i;
    in.yaw_curvature = 0.0f;

    in.measured_curvature = 1.0f / (v * v);
    for (int i = 0; i < 2; ++i) EXPECT_EQ(frame(&settled, 0.0f).psis[read], 0.0f) << i;
    const LateralTarget turned = frame(&settled, 0.0f);
    EXPECT_LT(turned.psis[read], -1e-3f) << "이제 차가 오른쪽으로 돌았다";
    EXPECT_NEAR(turned.curvatures[0], 0.25f / 1.5f * in.measured_curvature, 1e-6f) << "곡률 변화의 1/4만 따라간다";
    in.measured_curvature = 0.0f;
    for (int i = 0; i < 100; ++i) frame(&settled, 0.0f);

    for (const auto &[jump, blended] : {std::make_pair(0.45f, true), {0.55f, false}, {-0.55f, false}}) {
        const LateralTarget r = frame(&settled, jump / (v * v));
        const float drawn = jump / v * model_t_idx(read);
        EXPECT_NEAR(r.psis[read], blended ? 0.33f * drawn : drawn, 0.02f * std::fabs(drawn)) << jump;
        for (int i = 0; i < 100; ++i) frame(&settled, 0.0f);
    }
}

// 깨진 프레임 하나는 다음 프레임에 남지 않는다. 방향각이나 지금 요레이트가 유한하지 않거나 터무니없으면 섞지 않는다.
TEST(LateralPlanner, ActionModeForgetsABrokenPath) {
    SteeringParams steering;
    steering.action_mode = true;
    const float v = 20.0f, curvature = 0.001f;
    LateralPlannerInput in = steering_input(v);
    in.yaw_curvature = in.measured_curvature = in.desired_curvature = curvature;
    for (const float value : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), 1e6f}) {
        for (int at = 0; at < kTrajectorySize; ++at) {
            for (const bool rate : {false, true}) {
                LateralPlanner planner(steering);
                for (int i = 0; i < 110; ++i) {
                    ModelState model = turning_path(v, 1'000'000'000ULL + 50'000'000ULL * i, curvature);
                    if (i == 100) (rate ? model.plan_yaw_rate : model.plan_yaw)[at] = value;
                    const LateralTarget r = planner.update(model, VehicleCanState{}, in);
                    if (i == 100) continue;
                    // 계획은 1초 앞까지 읽는다
                    for (int k = 0; k <= 10; ++k)
                        ASSERT_NEAR(r.psis[k], curvature * v * model_t_idx(k), 1e-4f) << value << " " << at << " " << i;
                    ASSERT_NEAR(r.curvatures[0], curvature, 1e-5f) << value << " " << at << " " << i;
                }
            }
        }
    }
}

// Action 모드는 모델의 action(횡가속)을 상류처럼 max(2.5, v)²로 나눈 곡률로 조향한다. laneless_mode는 보지 않고, 어느
// 시각에서 읽어도 그 곡률이다.
TEST(LateralPlanner, ActionModeSteersByTheModelsAction) {
    for (const bool laneless : {false, true}) {
        SteeringParams steering;
        steering.action_mode = true;
        steering.laneless_mode = laneless;
        for (const float v : {0.5f, 2.0f, 8.0f, 30.0f}) {
            LateralPlanner planner(steering);
            ModelState model = clear_lane(v);
            const float action = 0.3f * std::min(1.0f, std::pow(std::max(v, 2.5f) / 5.0f, 2.0f));
            model.action_lat_accel = action;
            const LateralTarget r = planner.update(model, VehicleCanState{}, steering_input(v));
            ASSERT_TRUE(r.valid && r.mpc_solution_valid && r.uses_model_path && r.uses_action);
            const float expected = action / std::pow(std::max(v, 2.5f), 2.0f);
            for (const float read : {0.35f, 0.68f, 1.2f})
                EXPECT_NEAR(lag_adjusted_curvature(r, v, 0.0f, read), expected, 1e-5f * std::max(1.0f, expected)) << v;
            EXPECT_EQ(r.model_path_share, 1.0f);
        }
    }
}

// action이 없거나 깨지면 모델 경로로 조향하고, 경로가 내는 요청에서 정한 폭(0.35 m/s²와 그 요청의 10 %, 18 km/h
// 아래에서는 더 좁다)보다 멀리 벗어나지 못한다. 끄면 action을 읽지 않는다.
TEST(LateralPlanner, ActionStaysNearThePlan) {
    const float v = 20.0f, curvature = 0.001f;
    SteeringParams on, off;
    on.action_mode = true;
    off.laneless_mode = true;
    const auto request = [&](const SteeringParams &steering, float action, LateralTarget *target = nullptr) {
        LateralPlanner planner(steering);
        ModelState model = turning_path(v, 1'000'000'000ULL, curvature);
        model.action_lat_accel = action;
        const LateralTarget r = planner.update(model, VehicleCanState{}, steering_input(v));
        if (target) *target = r;
        return lag_adjusted_curvature(r, v, 0.05f, 0.6f) * v * v;
    };
    const float path = curvature * v * v;
    for (const float broken : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
                               -std::numeric_limits<float>::infinity()}) {
        LateralTarget r;
        EXPECT_NEAR(request(on, broken, &r), path, 1e-4f);
        EXPECT_FALSE(r.uses_action);
    }
    const float limit = 0.35f + 0.1f * path;
    EXPECT_NEAR(request(on, 1e30f), path + limit, 1e-4f);
    EXPECT_NEAR(request(on, -5.0f), path - limit, 1e-4f);
    EXPECT_NEAR(request(on, path + 0.3f), path + 0.3f, 1e-4f);
    LateralTarget plain;
    EXPECT_NEAR(request(off, path + 0.3f, &plain), path, 1e-4f);
    EXPECT_FALSE(plain.uses_action);
    // 경로가 깨졌으면 action도 쓰지 않는다: 어긋남을 잴 기준이 없다
    LateralPlanner planner(on);
    ModelState model = turning_path(v, 1'000'000'000ULL, std::numeric_limits<float>::quiet_NaN());
    model.action_lat_accel = 0.1f;
    EXPECT_FALSE(planner.update(model, VehicleCanState{}, steering_input(v)).uses_action);
}

// Action 모드도 30 km/h 위에서 3초를 조용히 달리면 플랜트의 역이 토크를 내고, 연이은 action은 섞인다. 끄면 바로 예전
// 모드의 계획이다.
TEST(LateralPlanner, ActionModeUsesTheInverseAndBlendsFrames) {
    SteeringParams steering;
    steering.action_mode = true;
    const float v = 20.0f;
    LateralPlanner planner(steering);
    LateralTarget r;
    const auto frame = [&](int i, float action) {
        ModelState model = turning_path(v, 1'000'000'000ULL + 50'000'000ULL * i, 0.0f);
        model.action_lat_accel = action;
        r = planner.update(model, VehicleCanState{}, steering_input(v));
        return lag_adjusted_curvature(r, v, 0.05f, 0.5f) * v * v;
    };
    for (int i = 0; i < 90; ++i) frame(i, 0.0f);
    EXPECT_EQ(r.inverse_torque_share, 1.0f);
    const float mixed = frame(90, 0.3f);
    EXPECT_GT(mixed, 0.05f);
    EXPECT_LT(mixed, 0.25f) << "지난 계획과 섞는다";
    for (const bool laneless : {true, false}) {
        SteeringParams then;
        then.laneless_mode = laneless;
        planner.update_params(then);
        frame(91 + laneless, 0.3f);
        EXPECT_FALSE(r.uses_action);
        planner.update_params(steering);
        frame(93 + laneless, 0.3f);
        EXPECT_TRUE(r.uses_action);
    }
}

// action이 0.5초 넘게 폭에 걸려 있으면 틀린 것으로 보고 경로로 조향하며, 1초 동안 맞아야 돌아온다. 짧은 어긋남은
// 폭까지만 쓰고, 그만큼 맞아야 잊는다: 맞는 프레임 하나가 다 지우면 오가며 틀리는 action은 끝내 걸리지 않는다.
TEST(LateralPlanner, ActionThatStaysFarFromThePlanIsDropped) {
    SteeringParams steering;
    steering.action_mode = true;
    const float v = 20.0f;
    struct Driven {
        LateralPlanner planner;
        float v;
        int i = 0;
        bool uses_action(float action) {
            ModelState model = turning_path(v, 1'000'000'000ULL + 50'000'000ULL * i++, 0.0f);
            model.action_lat_accel = action;
            return planner.update(model, VehicleCanState{}, steering_input(v)).uses_action;
        }
    };
    for (const float wrong : {3.0f, -3.0f, std::numeric_limits<float>::quiet_NaN()}) {
        Driven car{LateralPlanner(steering), v};
        for (int round = 0; round < 2; ++round) {
            for (int k = 0; k < 9; ++k) EXPECT_EQ(car.uses_action(wrong), std::isfinite(wrong)) << k;
            for (int k = 0; k < 9; ++k) EXPECT_TRUE(car.uses_action(0.1f)) << "0.45초의 어긋남은 그만큼 맞으면 잊는다";
        }
        for (int k = 0; k < 9; ++k) EXPECT_EQ(car.uses_action(wrong), std::isfinite(wrong)) << k;
        EXPECT_TRUE(car.uses_action(0.1f));
        for (int k = 0; k < 40; ++k) EXPECT_EQ(car.uses_action(wrong), std::isfinite(wrong) && k < 1) << k;
        for (int k = 0; k < 19; ++k) EXPECT_FALSE(car.uses_action(0.1f)) << k;
        EXPECT_TRUE(car.uses_action(0.1f));
    }
    // 1 Hz로 오가는 action은 영을 지날 때마다 한두 프레임은 맞는다
    Driven swings{LateralPlanner(steering), v};
    int used = 0;
    for (int k = 0; k < 400; ++k)
        used += swings.uses_action(static_cast<float>(1.5 * std::sin(6.283 * k * 0.05 + 0.3))) && k >= 60;
    EXPECT_EQ(used, 0);
}

// 18 km/h 아래에서는 곧은 길의 폭이 속도의 제곱으로 준다(같은 횡가속이 큰 조향각이다): 2.5 m/s 밑에서 0.09 m/s²
TEST(LateralPlanner, ActionLimitTightensAtLowSpeed) {
    SteeringParams steering;
    steering.action_mode = true;
    for (const auto &[v, limit] : {std::make_pair(1.0f, 0.0875f),
                                   {2.0f, 0.0875f},
                                   {2.5f, 0.0875f},
                                   {3.5f, 0.1715f},
                                   {5.0f, 0.35f},
                                   {12.0f, 0.35f}}) {
        for (const float side : {-1.0f, 1.0f}) {
            LateralPlanner planner(steering);
            ModelState model = clear_lane(v);
            model.action_lat_accel = side * 5.0f;
            const LateralTarget r = planner.update(model, VehicleCanState{}, steering_input(v));
            const float speed = std::max(v, 2.5f);
            EXPECT_NEAR(lag_adjusted_curvature(r, v, 0.0f, 0.68f) * speed * speed, side * limit, 1e-4f) << v;
        }
    }
}

// 경로의 요청은 0.68초 앞에서 읽는다: 그 앞에서만 굽은 경로는 폭을 옮기지 않는다.
TEST(LateralPlanner, ActionLimitReadsThePathWhereTheCarWill) {
    SteeringParams steering;
    steering.action_mode = true;
    const float v = 20.0f;
    LateralPlanner planner(steering);
    ModelState model = turning_path(v, 1'000'000'000ULL, 0.0f);
    for (int i = 0; i < kTrajectorySize; ++i)
        model.plan_yaw[i] = model_t_idx(i) > 0.5f ? 0.02f * std::min(1.0f, (model_t_idx(i) - 0.5f) / 0.12f) : 0.0f;
    model.action_lat_accel = 5.0f;
    const LateralTarget r = planner.update(model, VehicleCanState{}, steering_input(v));
    const float path = 2.0f * 0.02f / (v * 0.68f) * v * v;
    EXPECT_NEAR(lag_adjusted_curvature(r, v, 0.0f, 0.5f) * v * v, path + 0.35f + 0.1f * path, 0.01f);
}

// 왼쪽 포켓에서 섞는 차선 경로에는 플랜트 역의 덜 앞서 읽기와 섞기가 닿지 않는다: 차선 경로만 따르는 동안은 action이
// 없는 Action 모드도 Laneless 모드와 같은 경로를 같은 시각에 읽고, 토크만 역이 낸다.
TEST(LateralPlanner, ActionModeLeavesThePocketPathAlone) {
    SteeringParams laneless, action;
    laneless.laneless_mode = true;
    action.action_mode = true;
    LateralPlanner plain(laneless), inverse(action);
    const LateralPlannerInput in = steering_input(kSplitSpeedMps);
    uint64_t capture_ns = 1'000'000'000ULL;
    LateralTarget a, b;
    const auto frame = [&](double s) {
        ModelState model = split_road_at(s, -1, 0.05f, 0.9f);
        model.capture_timestamp_ns = capture_ns += 50'000'000ULL;
        a = plain.update(model, VehicleCanState{}, in);
        b = inverse.update(model, VehicleCanState{}, in);
    };
    for (int i = 0; i < 100; ++i) frame(0.0);
    EXPECT_EQ(b.inverse_torque_share, 1.0f);
    EXPECT_NEAR(b.read_earlier_s, 0.13f, 1e-6f);
    for (double s = 0.0; s <= kSplitTaperEndM; s += kSplitSpeedMps * 0.05) frame(s);
    ASSERT_EQ(b.model_path_share, 0.0f);
    EXPECT_EQ(b.inverse_torque_share, 1.0f);
    EXPECT_EQ(b.read_earlier_s, 0.0f);
    for (int k = 0; k < kLateralControlN; ++k) {
        EXPECT_EQ(a.psis[k], b.psis[k]) << k;
        EXPECT_EQ(a.curvatures[k], b.curvatures[k]) << k;
    }
}

// 왼쪽 포켓 옆의 Action 모드: 모델 경로가 포켓으로 가도 action의 한계와 대신할 길은 Laneless 모드처럼 차선 경로를 섞은
// 길이다. 직진 차로를 지키는 action은 걸리지 않고, action이 없거나 포켓으로 가면 직진 차로에서 한계만큼만 벗어난다.
TEST(LateralPlanner, ActionModeKeepsTheThroughLaneBesideALeftPocket) {
    SteeringParams steering;
    steering.action_mode = true;
    const float v_sq = kSplitSpeedMps * kSplitSpeedMps;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (const float action : {0.1f, 0.0f, -2.0f, nan}) {
        LateralPlanner planner(steering);
        LateralTarget r;
        int steered = 0, frames = 0;
        for (double s = 0.0; s <= kSplitTaperEndM; s += kSplitSpeedMps * 0.05, ++frames) {
            ModelState model = split_road_at(s, -1, 0.05f, 0.9f);
            const float pull = s < kSplitTaperStartM ? 0.0f : -0.06f;  // 갈라지면 경로가 포켓으로 돈다(1.1 m/s²)
            for (int i = 0; i < kTrajectorySize; ++i) {
                model.plan_yaw[i] = pull * model_t_idx(i);
                model.plan_yaw_rate[i] = pull;
            }
            model.action_lat_accel = action;
            r = planner.update(model, VehicleCanState{}, steering_input(kSplitSpeedMps));
            steered += r.uses_action;
        }
        EXPECT_FLOAT_EQ(r.lane_d_prob, 1.0f) << action;
        const float request = desired_curvature(r) * v_sq;
        if (std::fabs(action) < 1.0f) {
            EXPECT_EQ(steered, frames) << action;
            EXPECT_EQ(r.model_path_share, 1.0f);
            EXPECT_NEAR(request, action, 1e-3f) << action;
        } else {
            EXPECT_LT(steered, std::isnan(action) ? 1 : 20) << "내내 포켓으로 가려 하면 차선을 섞은 길이 대신한다";
            EXPECT_NEAR(request, 0.0f, 0.05f) << action;
        }
    }
}

// 왼쪽 포켓에서 차선 풀이가 실패해도(깨진 차선 점) 멀쩡한 action은 계속 조향한다
TEST(LateralPlanner, ActionModeSurvivesAFailedLaneSolveBesideAPocket) {
    SteeringParams steering;
    steering.action_mode = true;
    LateralPlanner planner(steering);
    int failed = 0;
    for (double s = 0.0; s <= kSplitTaperEndM; s += kSplitSpeedMps * 0.05) {
        ModelState model = split_road_at(s, -1, 0.05f, 0.9f);
        model.action_lat_accel = 0.0f;
        const bool broken = s > 0.5 * (kSplitTaperStartM + kSplitTaperEndM) && failed == 0;
        if (broken) model.lanes[1][10].y = std::numeric_limits<float>::infinity();
        const LateralTarget r = planner.update(model, VehicleCanState{}, steering_input(kSplitSpeedMps));
        ASSERT_TRUE(r.uses_action) << s;
        if (broken) failed += r.lane_d_prob == 0.0f;
    }
    EXPECT_EQ(failed, 1) << "풀이가 실패하지 않았으면 이 시험은 아무것도 보지 않는다";
}

// 끄면 모델의 action이 무엇이든 계획은 한 비트도 바뀌지 않고, 플랜트의 역은 차로 유지 법칙의 몫만 낸다
TEST(LateralPlanner, WithoutActionModeTheActionIsIgnored) {
    for (const bool laneless : {false, true}) {
        SteeringParams steering;
        steering.laneless_mode = laneless;
        steering.lane_keeping_law = true;
        LateralPlanner without(steering), with(steering);
        for (int i = 0; i < 200; ++i) {
            ModelState model = split_road_at(i < 100 ? 0.0 : (i - 100) * kSplitSpeedMps * 0.05, -1, 0.05f, 0.9f);
            model.capture_timestamp_ns = 1'000'000'000ULL + 50'000'000ULL * i;
            const LateralTarget a = without.update(model, VehicleCanState{}, steering_input(kSplitSpeedMps));
            model.action_lat_accel = i % 7 ? 0.3f : 1e30f;
            model.action_accel = -2.0f;
            const LateralTarget b = with.update(model, VehicleCanState{}, steering_input(kSplitSpeedMps));
            ASSERT_EQ(b.inverse_torque_share, b.lane_keeping_share) << i;
            ASSERT_EQ(b.read_earlier_s, 0.0f) << i;
            ASSERT_FALSE(b.uses_action) << i;
            ASSERT_EQ(a.lane_keeping_curvature, b.lane_keeping_curvature) << i;
            ASSERT_TRUE(std::equal(a.psis, a.psis + kLateralControlN, b.psis)) << i;
            ASSERT_TRUE(std::equal(a.curvatures, a.curvatures + kLateralControlN, b.curvatures)) << i;
        }
    }
}

// 시속 7.2 km로 구르는 차(곡률 curvature)의 프레임. 계획은 그 곡률로 reach_m까지 가고, 두 선(확률 prob)의 가운데는
// 차에서 middle_y만큼 오른쪽이다.
constexpr float kCreepMps = 2.0f;
struct Creep {
    LateralPlanner planner;
    LateralPlannerInput in = steering_input(kCreepMps);
    uint64_t capture_ns = 1'000'000'000ULL;
    float action_lat_accel = std::numeric_limits<float>::quiet_NaN();
    VehicleCanState vehicle{};
    float plan_curvature;   // 계획이 도는 곡률. 차는 in.measured_curvature로 돈다
    float lane_curvature = 0.0f;
    float short_yaw = 0.0f;  // 5 m보다 짧은 계획의 방향각과 그 변화율, 옆 위치: 아무 값이나 나온다
    float short_y = 0.0f;

    explicit Creep(const SteeringParams &steering, float curvature = 0.0f)
        : planner(steering), plan_curvature(curvature) {
        in.measured_curvature = in.yaw_curvature = in.desired_curvature = curvature;
    }
    LateralTarget frame(float reach_m, float prob, float middle_y = 0.0f) {
        ModelState model = straight_lane(kCreepMps, prob);
        model.capture_timestamp_ns = capture_ns += 50'000'000ULL;
        model.action_lat_accel = action_lat_accel;
        const float curvature = plan_curvature, ahead = static_cast<float>(kCameraAheadM);
        const float stray_yaw = reach_m < 5.0f ? short_yaw : 0.0f, stray_y = reach_m < 5.0f ? short_y : 0.0f;
        for (int i = 0; i < kTrajectorySize; ++i) {
            const float s = reach_m * model_t_idx(i) / model_t_idx(kTrajectorySize - 1);
            model.plan[i] = {s, curvature * (0.5f * s + ahead) * s + stray_y, 0.0f};
            model.plan_yaw[i] = curvature * s + stray_yaw;
            model.plan_yaw_rate[i] = curvature * reach_m / model_t_idx(kTrajectorySize - 1) + stray_yaw;
            const float x = model_x_idx(i), middle = middle_y + lane_curvature * (0.5f * x + ahead) * x;
            model.lanes[1][i].y += middle;
            model.lanes[2][i].y += middle;
        }
        return planner.update(model, vehicle, in);
    }
    LateralTarget frames(int n, float reach_m, float prob, float middle_y = 0.0f) {
        LateralTarget r;
        for (int i = 0; i < n; ++i) r = frame(reach_m, prob, middle_y);
        return r;
    }
};
float creep_request(const LateralTarget &target) { return lag_adjusted_curvature(target, kCreepMps, 0.05f, 0.62f); }

// 서려고 늦추는 차의 계획은 5 m보다 짧아진다. Laneless 모드는 그동안 두 선이 또렷하고 차로 가운데가 가던 길과 같은
// 곳이면 차선 경로로 가고(0.25초에 걸쳐 든다), 계획이 다시 길어지면 0.5초에 걸쳐 모델 경로로 돌아온다.
TEST(LateralPlanner, LanelessFollowsClearLanesWhileThePlanIsShort) {
    SteeringParams steering;
    steering.laneless_mode = true;
    Creep creep(steering);
    creep.short_yaw = 0.5f;
    LateralTarget r = creep.frames(20, 20.0f, 0.95f, 0.2f);
    EXPECT_FALSE(r.steers_without_plan);
    EXPECT_EQ(r.model_path_share, 1.0f);
    EXPECT_NEAR(creep_request(r), 0.0f, 1e-6f) << "곧은 계획은 차로 가운데가 옆에 있어도 곧게 간다";
    for (const float share : {0.8f, 0.6f, 0.4f, 0.2f, 0.0f, 0.0f}) {
        r = creep.frame(3.0f, 0.95f, 0.2f);
        ASSERT_TRUE(r.steers_without_plan);
        ASSERT_TRUE(r.uses_model_path);
        ASSERT_NEAR(r.model_path_share, share, 1e-5f);
    }
    r = creep.frames(20, 3.0f, 0.95f, 0.2f);
    EXPECT_GT(creep_request(r), 0.0025f) << "오른쪽에 있는 차로 가운데로 간다";
    Creep lane_mode{SteeringParams{}};
    lane_mode.frames(20, 20.0f, 0.95f, 0.2f);
    const LateralTarget lanes = lane_mode.frames(26, 3.0f, 0.95f, 0.2f);
    EXPECT_NEAR(creep_request(r), creep_request(lanes), 1e-4f) << "Lane 모드의 경로다";
    r = creep.frames(11, 20.0f, 0.95f, 0.2f);
    EXPECT_EQ(r.model_path_share, 1.0f);
    EXPECT_FALSE(r.steers_without_plan);
    EXPECT_NEAR(creep_request(r), 0.0f, 1e-6f);

    // 흐린 선(확률 0.35)으로는 시작하지 않지만, 가던 중에 그만큼 흐려진 것으로 그만두지는 않는다. 18 km/h보다 빠르면
    // 쓰지 않는다.
    Creep faint(steering), fades(steering), fast(steering);
    faint.frames(20, 20.0f, 0.35f);
    EXPECT_EQ(faint.frames(20, 3.0f, 0.35f).model_path_share, 1.0f);
    fades.frames(20, 20.0f, 0.95f);
    fades.frames(10, 3.0f, 0.95f);
    EXPECT_EQ(fades.frames(20, 3.0f, 0.35f).model_path_share, 0.0f);
    fast.in.v_ego = 5.5f;
    fast.frames(20, 20.0f, 0.95f);
    r = fast.frames(10, 3.0f, 0.95f);
    EXPECT_EQ(r.model_path_share, 1.0f);
    EXPECT_FALSE(r.steers_without_plan);
}

// 차로 가운데에서 떨어져 가던 길(주차된 차를 비켜 간다)이나 깜빡이를 켜고 꺾기 시작한 길에서는 선이 또렷해도 차로
// 가운데로 되돌아가지 않고 가던 길을 이어 간다.
TEST(LateralPlanner, ShortPlansDoNotBringTheCarBackToALaneItWasLeaving) {
    std::vector<SteeringParams> modes(1);
    modes[0].laneless_mode = true;
    modes.push_back({});
    modes[1].action_mode = true;
    for (const SteeringParams &steering : modes) {
        for (const float middle_y : {0.4f, 0.8f}) {
            Creep parked_car(steering);
            parked_car.frames(20, 20.0f, 0.95f, middle_y);
            for (int i = 0; i < 40; ++i) {
                const LateralTarget r = parked_car.frame(3.0f, 0.95f, middle_y);
                ASSERT_TRUE(r.steers_without_plan) << i;
                ASSERT_EQ(r.model_path_share, 1.0f) << i;
                ASSERT_NEAR(creep_request(r), 0.0f, 1e-4f) << i << ": 가운데는 오른쪽이다";
            }
        }
        const float curvature = 0.012f;  // 핸들 32도: 5 m 앞에서도 차로 가운데와 0.3 m가 안 된다
        for (const bool signal : {false, true}) {
            Creep turning_in(steering, curvature);
            turning_in.vehicle.right_blinker = signal;
            turning_in.frames(20, 20.0f, 0.95f);
            const LateralTarget r = turning_in.frames(10, 3.0f, 0.95f);
            EXPECT_TRUE(r.steers_without_plan);
            EXPECT_EQ(r.model_path_share, signal ? 1.0f : 0.0f);
            if (signal) EXPECT_NEAR(creep_request(r), curvature, 0.1f * curvature);
        }
    }
}

// 기억한 길이 다한 뒤에도 차선으로 가던 차는 그대로 가고, 그 선마저 사라지면 바로 쉰다. 그사이 쓸 수 없는 계획이
// 조향에 들지 않는다.
TEST(LateralPlanner, TheUnusablePlanNeverSteers) {
    SteeringParams steering;
    steering.laneless_mode = true;
    Creep creep(steering);
    creep.short_yaw = 0.5f;
    creep.frames(20, 6.0f, 0.95f);
    LateralTarget r;
    for (int i = 0; i < 120; ++i) {  // 12 m. 기억한 길은 6.5 m 만에 다한다
        r = creep.frame(3.0f, 0.95f);
        ASSERT_TRUE(r.steers_without_plan) << i;
        ASSERT_NEAR(creep_request(r), 0.0f, 1e-4f) << i;
    }
    for (int i = 0; i < 30; ++i) {
        r = creep.frame(3.0f, 0.0f);
        if (r.steers_without_plan) ASSERT_NEAR(creep_request(r), 0.0f, 1e-3f) << i;
    }
    EXPECT_FALSE(r.steers_without_plan);
    EXPECT_FALSE(creep.frames(20, 3.0f, 0.95f).steers_without_plan) << "가던 길을 모르면 선이 돌아와도 쉰다";

    for (const bool laneless : {true, false}) {
        SCOPED_TRACE(laneless ? "Laneless" : "Lane");
        steering.laneless_mode = laneless;
        // 기억한 길이 다하기 직전에 선이 돌아와 차선의 몫이 덜 찼을 때도 같다
        for (int seen_again = 50; seen_again < 66; ++seen_again) {
            Creep crossing(steering);
            crossing.short_yaw = 0.5f;
            crossing.frames(20, 6.0f, 0.0f);
            for (int i = 0; i < 90; ++i) {
                r = crossing.frame(3.0f, i < seen_again ? 0.0f : 0.95f);
                if (r.steers_without_plan) ASSERT_NEAR(creep_request(r), 0.0f, 1e-4f) << seen_again << ", " << i;
            }
        }
        // 선이 반쯤만 또렷해 모델 경로를 섞는 때도 같다
        Creep half_clear(steering);
        half_clear.short_y = 0.8f;
        half_clear.frames(20, 6.0f, 0.5f);
        for (int i = 0; i < 120; ++i) {
            r = half_clear.frame(3.0f, 0.5f);
            ASSERT_TRUE(r.steers_without_plan) << i;
            ASSERT_NEAR(creep_request(r), 0.0f, 1e-4f) << i;
        }
    }
    // 쉬는 동안의 계획도 남지 않는다: 선이 돌아와 0.5초 뒤 다시 조향할 때 지금 곡률에서 출발한다
    Creep resumes(steering);
    resumes.short_yaw = 0.5f;
    EXPECT_FALSE(resumes.frames(40, 3.0f, 0.2f).steers_without_plan);
    r = resumes.frames(10, 3.0f, 0.95f);
    EXPECT_TRUE(r.steers_without_plan);
    EXPECT_NEAR(creep_request(r), 0.0f, 1e-4f);
    steering.laneless_mode = true;

    // 차선으로 옮겨 가다가 기억도 차선 풀이도 잃으면(깨진 입력) 쓸 수 없는 계획이 남는다: 쉰다
    Creep lost(steering);
    lost.short_yaw = 0.5f;
    lost.frames(20, 20.0f, 0.95f);
    lost.frames(2, 3.0f, 0.95f);
    lost.in.measured_curvature = std::numeric_limits<float>::quiet_NaN();
    r = lost.frame(3.0f, 0.95f);
    EXPECT_FALSE(r.steers_without_plan);
}

// 계획이 짧은 동안 운전자가 요청과 20도 넘게 다른 데로 밀면 두 모드 모두 0.25초 만에 놓고, 손을 떼도 계획이 다시 길어질
// 때까지 쉰다. 얹은 손, 조금 다른 것, 요청 쪽으로 돕는 손에는 놓지 않는다.
TEST(LateralPlanner, LetsGoWhenTheDriverTurnsAwayOnAShortPlan) {
    for (const bool laneless : {false, true}) {
        for (const float prob : {0.0f, 0.95f}) {
            SCOPED_TRACE(testing::Message() << (laneless ? "Laneless" : "Lane") << ", " << prob);
            SteeringParams steering;
            steering.laneless_mode = laneless;
            // 요청이 0일 때 운전자 토크(왼쪽이 양수)로 핸들을 그 곡률(오른쪽이 양수)에 잡고 있으면 조향하는 프레임 수
            const auto frames_kept = [&](int driver_torque, float wheel) {
                Creep creep(steering);
                creep.frames(25, 20.0f, prob);
                creep.frames(5, 3.0f, prob);
                creep.vehicle.driver_torque = driver_torque;
                creep.in.measured_curvature = wheel;
                int kept = 0;
                while (kept < 20 && creep.frame(3.0f, prob).steers_without_plan) ++kept;
                return kept;
            };
            EXPECT_EQ(frames_kept(-150, 0.01f), 4);
            EXPECT_EQ(frames_kept(150, -0.01f), 4);
            EXPECT_EQ(frames_kept(-80, 0.01f), 20) << "얹은 손";
            EXPECT_EQ(frames_kept(-150, 0.006f), 20) << "조금 다르다";
            EXPECT_EQ(frames_kept(150, 0.01f), 20) << "요청 쪽으로 돕는 손";

            Creep creep(steering);
            creep.frames(25, 20.0f, prob);
            creep.vehicle.driver_torque = -150;
            creep.in.measured_curvature = 0.01f;
            EXPECT_FALSE(creep.frames(6, 3.0f, prob).steers_without_plan);
            creep.vehicle.driver_torque = 0;
            creep.in.measured_curvature = 0.0f;
            for (int i = 0; i < 40; ++i) ASSERT_FALSE(creep.frame(3.0f, prob).steers_without_plan) << i;
            creep.frames(1, 20.0f, prob);
            EXPECT_TRUE(creep.frame(3.0f, prob).steers_without_plan);
        }
    }
}

// 걷는 속도로 갈 때 기억한 길은 핸들각이 말하는 대로 옮긴다: 요레이트 센서는 0.1~0.4도/초 어긋나 있어, 그것으로 옮기면
// 길이 돌아가고 차가 따라 돈다(0.4도/초에 핸들 55도까지).
TEST(LateralPlanner, TheRememberedPathIgnoresTheYawRateOffset) {
    SteeringParams steering;
    steering.laneless_mode = true;
    Creep creep(steering);
    creep.in.v_ego = 0.7f;
    creep.in.yaw_curvature = 0.007f / 0.7f;
    creep.frames(20, 20.0f, 0.0f);
    for (int i = 0; i < 200; ++i) {
        const LateralTarget r = creep.frame(3.0f, 0.0f);
        ASSERT_TRUE(r.steers_without_plan) << i;
        ASSERT_NEAR(r.curvatures[0], 0.0f, 1e-5f) << i;
    }
}

// 선도 없으면(교차로) 짧아지기 전의 길을 기억해 따라간다: 회전 중에도 핸들이 풀리지 않는다. Lane 모드도 모델 경로로
// 가는 동안 같다. 서면 전처럼 쉰다.
TEST(LateralPlanner, RemembersThePathWithoutLanes) {
    const float curvature = 0.04f;
    for (const bool laneless : {false, true}) {
        SteeringParams steering;
        steering.laneless_mode = laneless;
        Creep creep(steering, curvature);
        const LateralTarget before = creep.frames(40, 20.0f, 0.0f);
        ASSERT_NEAR(creep_request(before), curvature, 1e-4f);
        for (int i = 0; i < 20; ++i) {
            const LateralTarget r = creep.frame(3.0f, 0.0f);
            ASSERT_TRUE(r.steers_without_plan) << i;
            ASSERT_TRUE(r.uses_model_path) << i;
            ASSERT_NEAR(creep_request(r), curvature, 0.1f * curvature) << i;
        }
        creep.in.v_ego = 0.4f;
        EXPECT_FALSE(creep.frame(3.0f, 0.0f).steers_without_plan);
    }
}

// Lane 모드는 선이 또렷하면 계획이 짧아도 같은 차선 경로로 계속 조향한다. 18 km/h보다 빠르면 짧은 계획은 모델이 틀린
// 것이라 전처럼 쉰다.
TEST(LateralPlanner, LaneModeKeepsTheLanesWhileThePlanIsShort) {
    Creep creep{SteeringParams{}}, full{SteeringParams{}};
    creep.frames(20, 20.0f, 0.95f, 0.2f);
    full.frames(20, 20.0f, 0.95f, 0.2f);
    for (int i = 0; i < 20; ++i) {
        const LateralTarget r = creep.frame(3.0f, 0.95f, 0.2f), same = full.frame(20.0f, 0.95f, 0.2f);
        ASSERT_TRUE(r.steers_without_plan) << i;
        ASSERT_FALSE(r.uses_model_path) << i;
        ASSERT_NEAR(creep_request(r), creep_request(same), 1e-3f) << i;
    }
    creep.in.v_ego = 5.5f;
    EXPECT_FALSE(creep.frame(3.0f, 0.95f, 0.2f).steers_without_plan);

    // 흐린 선에 섞는 모델 계획의 몫도 짧아진 계획이 아니라 기억한 길이다
    const float curvature = 0.03f;
    Creep bend(SteeringParams{}, curvature), long_plan(SteeringParams{}, curvature);
    bend.lane_curvature = long_plan.lane_curvature = curvature;
    bend.frames(40, 20.0f, 0.5f);
    long_plan.frames(40, 20.0f, 0.5f);
    for (int i = 0; i < 20; ++i) {
        const LateralTarget r = bend.frame(3.0f, 0.5f), same = long_plan.frame(20.0f, 0.5f);
        ASSERT_TRUE(r.steers_without_plan && !r.uses_model_path) << i;
        ASSERT_NEAR(creep_request(r), creep_request(same), 0.05f * curvature) << i;
    }
}

// Action 모드도 계획이 짧은 동안은 action이 아니라 기억한 길로 간다: 그때의 action은 서려는 것이다
TEST(LateralPlanner, ActionModeRemembersThePathToo) {
    const float curvature = 0.03f;
    SteeringParams steering;
    steering.action_mode = true;
    Creep creep(steering, curvature);
    creep.action_lat_accel = curvature * 2.5f * 2.5f;  // action은 2.5 m/s 밑의 속도를 2.5로 본다
    ASSERT_TRUE(creep.frames(20, 20.0f, 0.0f).uses_action);
    creep.action_lat_accel = 0.0f;
    for (int i = 0; i < 20; ++i) {
        const LateralTarget r = creep.frame(3.0f, 0.0f);
        ASSERT_TRUE(r.steers_without_plan) << i;
        ASSERT_FALSE(r.uses_action) << i;
        ASSERT_NEAR(creep_request(r), curvature, 0.1f * curvature) << i;
    }
    creep.action_lat_accel = curvature * 2.5f * 2.5f;
    EXPECT_TRUE(creep.frames(12, 20.0f, 0.0f).uses_action);
}

// Action 모드에서도 계획이 짧은 동안 운전자가 깜빡이 없이 오른쪽으로 돌려 나가면 0.3초 안에 놓는다. 손이 없으면
// 차선이든 기억한 길이든 끝까지 따라간다.
TEST(LateralPlanner, ActionModeLetsADriverTurnAwayWhileThePlanIsShort) {
    SteeringParams steering;
    steering.action_mode = true;
    for (const float lanes : {0.95f, 0.0f}) {
        for (const int hand : {0, 120, 300}) {
            Creep creep(steering);
            creep.action_lat_accel = 0.0f;
            creep.frames(30, 20.0f, lanes);
            creep.frames(10, 3.0f, lanes);
            int steered = 0, against = 0;
            float side = 0.0f, heading = 0.0f, turning = 0.0f;
            for (int i = 0; i < 80; ++i) {
                turning = std::min(0.06f, turning + 0.004f);
                heading += turning * kCreepMps * 0.05f;
                side += heading * kCreepMps * 0.05f;
                creep.in.measured_curvature = creep.in.yaw_curvature = turning;
                creep.vehicle.driver_torque = -hand;
                const LateralTarget r = creep.frame(3.0f, lanes, -side);
                const float request = creep_request(r);
                ASSERT_FALSE(r.steers_without_plan && r.uses_action) << i;
                steered += r.steers_without_plan;
                against += r.steers_without_plan && request < turning - 0.0075f;
                creep.in.desired_curvature = r.steers_without_plan ? request : turning;
            }
            if (hand == 0) {
                EXPECT_GT(against, 20) << lanes << ": 손이 없으면 길로 되돌린다";
            } else {
                EXPECT_LE(against, 6) << lanes << " " << hand;
                EXPECT_LT(steered, 20) << lanes << " " << hand;
            }
        }
    }
}

// 계획이 길면 경로 기억은 아무것도 바꾸지 않는다: 넣기 전의 출력과 같다(25 km/h는 두 선의 확률이 같을 때, 72 km/h는
// 다를 때도)
TEST(LateralPlanner, LongPlansAndSeenLanesSteerAsBefore) {
    struct Golden {
        bool laneless;
        float v, psi4, psi16, curvature0, curvature8, target_y_m;
    };
    const Golden golden[] = {
        {false, 7.0f, 0.00929248985f, 0.143276483f, 0.00839005597f, 0.00856331084f, 0.199737296f},
        {false, 20.0f, 0.00435378961f, 0.0474143252f, 0.00127081177f, 0.00131981191f, 0.206247225f},
        {true, 7.0f, 0.00892857183f, 0.142857149f, 0.00816326588f, 0.00816326588f, 0.100019075f},
        {true, 20.0f, 0.00312500005f, 0.0500000007f, 0.00100000005f, 0.00100000005f, 0.100019075f},
    };
    for (const Golden &expected : golden) {
        const float v = expected.v, curvature = 0.4f / (v * v);
        SteeringParams steering;
        steering.laneless_mode = expected.laneless;
        LateralPlanner planner(steering);
        LateralPlannerInput in = steering_input(v);
        in.measured_curvature = in.yaw_curvature = in.desired_curvature = curvature;
        LateralTarget r;
        for (int k = 0; k < 60; ++k) {
            ModelState model = straight_lane(v, 0.95f, 0.05f, 1.7f);
            model.capture_timestamp_ns = 1'000'000'000ULL + 50'000'000ULL * k;
            if (v > 10.0f) model.lane_probabilities[2] = 0.7f;
            for (int i = 0; i < kTrajectorySize; ++i) {
                const float x = model_x_idx(i), s = v * model_t_idx(i), middle = 0.2f + 0.5f * curvature * x * x;
                model.plan[i] = {s, 0.1f + 0.5f * curvature * s * s, 0.0f};
                model.plan_yaw[i] = curvature * s;
                model.plan_yaw_rate[i] = curvature * v;
                model.lanes[1][i].y = middle - 1.7f;
                model.lanes[2][i].y = middle + 1.7f;
            }
            r = planner.update(model, VehicleCanState{}, in);
            ASSERT_FALSE(r.steers_without_plan) << k;
        }
        EXPECT_NEAR(r.psis[4], expected.psi4, 1e-7f) << v;
        EXPECT_NEAR(r.psis[16], expected.psi16, 1e-6f) << v;
        EXPECT_NEAR(r.curvatures[0], expected.curvature0, 1e-7f) << v;
        EXPECT_NEAR(r.curvatures[8], expected.curvature8, 1e-7f) << v;
        EXPECT_NEAR(r.target_y_m, expected.target_y_m, 1e-6f) << v;
    }
}

}  // namespace
