// 차선 변경 상태 머신(DesireHelper, openpilot desire_helper 이식): 깜빡이 다음 운전자가 깜빡이 쪽으로
// 핸들을 밀어야 변경이 시작되고, 차선선을 0.2초에 빼고 0.5초에 되돌린다. 10초가 넘으면 끈다.
// 도로 경계 쪽으로는 시작하지 않다가 경계가 사라지면 시작한다. 깜빡이를 켠 회전은 차선 변경이 아니고, 깜빡이
// 한 번에 한 번만 바꾸며, 반대로 밀면 취소한다. 웹 명령으로 시작하는 변경은 방향지시등을 켜 달라고
// 낸다(blinker_request). 모델 프레임(20 Hz)마다 부른다.
#include "car/vehicle_can.h"
#include "planning/desire_helper.h"

#include <gtest/gtest.h>

#include <cstdlib>
#include <vector>

namespace {

constexpr float kHighwaySpeedMps = 20.0f;

// 차선선 넷이 다 보이고 도로 경계는 흐린(경계 아님) 모델 프레임.
DesireModelInput open_road(double lane_change_prob = 0.0) {
    DesireModelInput model;
    model.lane_change_prob = lane_change_prob;
    model.lane_probabilities = {0.8, 0.9, 0.9, 0.8};
    model.road_edge_stds = {1.0, 1.0};
    return model;
}

VehicleCanState with_blinker(int side, int driver_torque = 0) {
    VehicleCanState vehicle;
    vehicle.left_blinker = side < 0;
    vehicle.right_blinker = side > 0;
    vehicle.driver_torque = driver_torque;
    return vehicle;
}

// 컨트롤러가 거른 운전자 조향(steering pressed)은 토크가 기준(150)을 넘는 것으로 대신한다.
void run(DesireHelper *helper, int frames, const VehicleCanState &vehicle, const DesireModelInput &model,
         float v_ego = kHighwaySpeedMps, bool lat_active = true) {
    for (int i = 0; i < frames; ++i)
        helper->update(vehicle, v_ego, lat_active, std::abs(vehicle.driver_torque) > 150, model);
}

// 왼쪽 차선 변경을 시작해 끝까지 마친다(깜빡이는 켠 채).
void change_left(DesireHelper *helper) {
    run(helper, 1, with_blinker(-1, 300), open_road(0.9));
    run(helper, 10, with_blinker(-1), open_road(0.9));
    run(helper, 1, with_blinker(-1), open_road(0.0));
    run(helper, 10, with_blinker(-1), open_road(0.0));
}

TEST(DesireHelper, LaneChangeStartsWhenTheDriverPushesTowardTheBlinker) {
    DesireHelper helper;
    run(&helper, 1, with_blinker(-1), open_road());
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::PreLaneChange);
    ASSERT_EQ(helper.direction(), -1);
    ASSERT_EQ(helper.desire(), Desire::None) << "핸들을 밀기 전에는 모델 desire가 없다";

    run(&helper, 5, with_blinker(-1, -300), open_road());
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::PreLaneChange) << "반대로 민 토크는 무시한다";

    run(&helper, 1, with_blinker(-1, 300), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting);
    ASSERT_EQ(helper.desire(), Desire::LaneChangeLeft);
    ASSERT_TRUE(helper.changing_lanes());
    ASSERT_EQ(helper.blinker_request(), 0) << "넛지로 시작한 변경은 운전자의 깜빡이 그대로다";

    run(&helper, 3, with_blinker(-1), open_road(0.9));
    ASSERT_NEAR(helper.lane_change_lane_prob(), 0.25, 1e-9);
    run(&helper, 1, with_blinker(-1), open_road(0.9));
    ASSERT_NEAR(helper.lane_change_lane_prob(), 0.0, 1e-9) << "차선선을 0.2초에 뺀다";
    run(&helper, 6, with_blinker(-1), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting) << "모델이 변경 중이라 하면 머문다";

    DesireHelper late;  // 모델이 0.4초 늦게 답해도 그 전에 끝내지 않는다
    run(&late, 1, with_blinker(-1), open_road());
    run(&late, 1, with_blinker(-1, 300), open_road(0.0));
    run(&late, 8, with_blinker(-1), open_road(0.0));
    ASSERT_EQ(late.lane_change_state(), LaneChangeState::Starting);
    run(&late, 3, with_blinker(-1), open_road(0.0));
    ASSERT_EQ(late.lane_change_state(), LaneChangeState::Finishing) << "0.5초가 지나도 답이 없으면 끝낸다";

    run(&helper, 1, with_blinker(0), open_road(0.0));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Finishing);
    run(&helper, 10, with_blinker(0), open_road(0.0));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "0.5초에 되돌리고 깜빡이가 없으면 끝";
    ASSERT_EQ(helper.direction(), 0);
    ASSERT_EQ(helper.desire(), Desire::None);
}

// 시작 넛지는 컨트롤러의 운전자 조향 판정(설정값, 차는 200)과 따로 150을 넘으면 된다.
TEST(DesireHelper, NudgeStartsAboveItsOwnTorque) {
    DesireHelper helper;
    const DesireModelInput model = open_road(0.9);
    helper.update(with_blinker(1), kHighwaySpeedMps, true, false, model);
    helper.update(with_blinker(1, -150), kHighwaySpeedMps, true, false, model);
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::PreLaneChange) << "150은 넘지 않았다";
    helper.update(with_blinker(1, -151), kHighwaySpeedMps, true, false, model);
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting) << "거른 운전자 조향 판정 없이도 시작한다";
    ASSERT_EQ(helper.desire(), Desire::LaneChangeRight);
}

// 웹 명령을 받아 그쪽 등을 켜 달라고 내고, 등이 없으면 2초 뒤 깜빡이 없이 시작한다(ELM327이 없거나 거절).
void start_web_change(DesireHelper *helper, int side) {
    helper->update(with_blinker(0), kHighwaySpeedMps, true, false, open_road(0.9), side);
    run(helper, 40, with_blinker(0), open_road(0.9));
}

// 웹 콘솔의 명령: 그쪽 방향지시등을 켜 달라고 내고, 등이 켜진(CGW1) 지 1초 뒤에 시작해 넛지로 시작한 변경처럼
// 끝난다. 변경이 끝나면 등을 끄고, 켜 두었던 등으로는 다시 기다리지 않는다.
TEST(DesireHelper, WebRequestSignalsThenStarts) {
    DesireHelper helper;
    const VehicleCanState no_blinker = with_blinker(0);
    run(&helper, 5, no_blinker, open_road());
    helper.update(no_blinker, kHighwaySpeedMps, true, false, open_road(0.9), 1);
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "깜빡이부터 켠다";
    ASSERT_EQ(helper.blinker_request(), 1);
    run(&helper, 4, no_blinker, open_road(0.9));  // obdd와 게이트웨이가 켜는 동안
    run(&helper, 20, with_blinker(1), open_road(0.9));
    ASSERT_NE(helper.lane_change_state(), LaneChangeState::Starting) << "켜진 지 1초가 안 됐다";
    ASSERT_EQ(helper.blinker_request(), 1);
    run(&helper, 1, with_blinker(1), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting);
    ASSERT_EQ(helper.desire(), Desire::LaneChangeRight);
    ASSERT_EQ(helper.blinker_request(), 1) << "변경 중에도 켠다";
    run(&helper, 10, with_blinker(1), open_road(0.9));
    run(&helper, 1, with_blinker(1), open_road(0.0));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Finishing);
    ASSERT_EQ(helper.blinker_request(), 1) << "마무리하는 동안에도 켠다";
    run(&helper, 10, with_blinker(1), open_road(0.0));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off);
    ASSERT_EQ(helper.blinker_request(), 0) << "끝나면 끈다";
    run(&helper, 10, with_blinker(1, -300), open_road(0.9));  // 등이 마지막 점멸을 마치는 동안 그쪽으로 민다
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "켜 두었던 등으로 다시 바꾸지 않는다";

    // 반대로 밀면 넛지로 시작한 변경처럼 취소하고 등을 끈다
    DesireHelper cancel;
    start_web_change(&cancel, -1);
    ASSERT_EQ(cancel.desire(), Desire::LaneChangeLeft);
    run(&cancel, 4, with_blinker(0, -300), open_road(0.9));
    ASSERT_EQ(cancel.lane_change_state(), LaneChangeState::Off);
    ASSERT_EQ(cancel.blinker_request(), 0);
}

// 등이 2초 안에 켜지지 않으면(ELM327이 없거나 게이트웨이가 거절) 깜빡이 없이 시작한다. 그쪽 등이 이미 켜져
// 있으면 곧바로 시작한다.
TEST(DesireHelper, WebRequestStartsWithoutTheLampAfterTwoSeconds) {
    DesireHelper helper;
    helper.update(with_blinker(0), kHighwaySpeedMps, true, false, open_road(0.9), -1);
    run(&helper, 39, with_blinker(0), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off);
    ASSERT_EQ(helper.blinker_request(), -1);
    run(&helper, 1, with_blinker(0), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting);
    ASSERT_EQ(helper.desire(), Desire::LaneChangeLeft);
}

// 등이 늦게(1.5초에) 켜져도 켜진 뒤 1초를 깜빡인 다음 시작한다. 2초는 등이 끝내 켜지지 않을 때만 쓰는 한계다.
TEST(DesireHelper, WebRequestLateLampStillBlinksOneSecond) {
    DesireHelper helper;
    helper.update(with_blinker(0), kHighwaySpeedMps, true, false, open_road(0.9), 1);
    run(&helper, 29, with_blinker(0), open_road(0.9));
    run(&helper, 20, with_blinker(1), open_road(0.9));
    ASSERT_NE(helper.lane_change_state(), LaneChangeState::Starting) << "2초가 지났지만 켜진 지 1초가 안 됐다";
    ASSERT_EQ(helper.blinker_request(), 1);
    run(&helper, 1, with_blinker(1), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting);
    ASSERT_EQ(helper.desire(), Desire::LaneChangeRight);
}

// 웹 명령으로 시작한 변경에서는 그쪽 깜빡이가 모두 이 변경의 신호다: 게이트웨이로 켠 등은 꺼진 틈(0.55초)이 CGW1
// 유지(0.5초)보다 길어 새로 켠 깜빡이로 읽히지만, 마친 뒤 밀기를 기다리지 않는다. 켜고 기다리는 동안 그쪽으로 밀면
// 곧바로 시작하고 마칠 때까지 등을 켜 둔다.
TEST(DesireHelper, WebChangeOwnsItsLamp) {
    DesireHelper helper;
    helper.update(with_blinker(0), kHighwaySpeedMps, true, false, open_road(0.9), -1);
    for (int flash = 0; flash < 3; ++flash) {
        run(&helper, 9, with_blinker(-1), open_road(0.9));
        run(&helper, 11, with_blinker(0), open_road(0.9));
    }
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting);
    for (int flash = 0; flash < 2; ++flash) {
        run(&helper, 9, with_blinker(-1), open_road(0.9));
        run(&helper, 11, with_blinker(0), open_road(0.9));
    }
    run(&helper, 1, with_blinker(-1), open_road(0.0));
    run(&helper, 10, with_blinker(-1), open_road(0.0));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "켜 둔 등의 점멸로 기다리지 않는다";
    ASSERT_EQ(helper.blinker_request(), 0);
    run(&helper, 3, with_blinker(-1, 300), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "밀어도 한 번 더 바꾸지 않는다";

    DesireHelper nudged;
    nudged.update(with_blinker(0), kHighwaySpeedMps, true, false, open_road(0.9), 1);
    run(&nudged, 5, with_blinker(1), open_road(0.9));
    run(&nudged, 1, with_blinker(1, -300), open_road(0.9));  // 오른쪽으로 민다
    ASSERT_EQ(nudged.lane_change_state(), LaneChangeState::Starting);
    run(&nudged, 1, with_blinker(1), open_road(0.9));
    ASSERT_EQ(nudged.blinker_request(), 1) << "마칠 때까지 등을 켜 둔다";
}

// 기다리는 동안 조건이 깨지거나(조향이 꺼짐) 운전자가 반대로 밀면 등을 끄고 그만둔다. 기다리는 동안 다른 명령은
// 받지 않는다.
TEST(DesireHelper, WebSignalStopsWhenItCannotStart) {
    DesireHelper inactive;
    inactive.update(with_blinker(0), kHighwaySpeedMps, true, false, open_road(0.9), 1);
    run(&inactive, 5, with_blinker(1), open_road(0.9));
    run(&inactive, 1, with_blinker(1), open_road(0.9), kHighwaySpeedMps, false);
    EXPECT_EQ(inactive.blinker_request(), 0) << "조향이 꺼짐";
    run(&inactive, 40, with_blinker(1), open_road(0.9));
    EXPECT_NE(inactive.lane_change_state(), LaneChangeState::Starting) << "나중에도 시작하지 않는다";

    DesireHelper against;
    against.update(with_blinker(0), kHighwaySpeedMps, true, false, open_road(0.9), 1);
    run(&against, 5, with_blinker(1), open_road(0.9));
    run(&against, 1, with_blinker(1, 300), open_road(0.9));  // 왼쪽으로 민다
    EXPECT_EQ(against.blinker_request(), 0) << "반대로 밀었다";

    DesireHelper other_side;
    other_side.update(with_blinker(0), kHighwaySpeedMps, true, false, open_road(0.9), 1);
    other_side.update(with_blinker(0), kHighwaySpeedMps, true, false, open_road(0.9), -1);
    EXPECT_EQ(other_side.blinker_request(), 1) << "기다리는 동안 반대쪽 명령은 받지 않는다";
}

// 받을 수 없는 명령은 버린다: 조건이 풀린 뒤에 혼자 시작하지 않는다.
TEST(DesireHelper, WebRequestThatCannotStartIsDropped) {
    const VehicleCanState no_blinker = with_blinker(0);
    const auto dropped = [&](DesireHelper *helper, const char *why) {
        EXPECT_NE(helper->lane_change_state(), LaneChangeState::Starting) << why;
        EXPECT_EQ(helper->blinker_request(), 0) << why << ": 등도 켜지 않는다";
        run(helper, 40, no_blinker, open_road(0.9));
        EXPECT_EQ(helper->lane_change_state(), LaneChangeState::Off) << why << ": 나중에도 시작하지 않는다";
    };

    DesireHelper inactive;
    inactive.update(no_blinker, kHighwaySpeedMps, false, false, open_road(0.9), 1);
    dropped(&inactive, "조향 중이 아님");

    DesireHelper slow;
    slow.update(no_blinker, 5.0f, true, false, open_road(0.9), 1);
    dropped(&slow, "최소 속도 아래");

    DesireHelper edge_side;
    DesireModelInput edge = open_road(0.9);
    edge.road_edge_stds = {1.0, 0.2};                // 오른쪽 경계가 또렷하다
    edge.lane_probabilities = {0.8, 0.9, 0.9, 0.1};  // 그 너머 차선선은 없다
    edge_side.update(no_blinker, kHighwaySpeedMps, true, false, edge, 1);
    dropped(&edge_side, "도로 경계 쪽");
    edge_side.update(no_blinker, kHighwaySpeedMps, true, false, edge, -1);
    EXPECT_EQ(edge_side.blinker_request(), -1) << "경계 반대쪽은 받는다";

    DesireHelper other_blinker;
    run(&other_blinker, 1, with_blinker(-1), open_road());
    other_blinker.update(with_blinker(-1), kHighwaySpeedMps, true, false, open_road(0.9), 1);
    EXPECT_EQ(other_blinker.lane_change_state(), LaneChangeState::PreLaneChange) << "반대쪽 깜빡이를 켠 채";
    EXPECT_EQ(other_blinker.direction(), -1);

    DesireHelper changing;
    start_web_change(&changing, -1);
    changing.update(no_blinker, kHighwaySpeedMps, true, false, open_road(0.9), 1);
    EXPECT_EQ(changing.desire(), Desire::LaneChangeLeft) << "변경 중에는 방향을 바꾸지 않는다";

    DesireHelper turning;
    VehicleCanState wheel = with_blinker(-1);
    wheel.steering_angle_deg = 60.0f;
    run(&turning, 2, wheel, open_road(0.9));
    turning.update(wheel, kHighwaySpeedMps, true, false, open_road(0.9), -1);
    EXPECT_EQ(turning.lane_change_state(), LaneChangeState::Off) << "깜빡이를 켜고 회전하는 중";
}

// 깜빡이 없이 웹 명령으로 시작한 변경(등이 켜지지 않아 2초 뒤 시작) 중에 다른 차에 알리려고 켠 깜빡이는 이 변경의
// 신호다: 마친 뒤 그쪽으로 밀어도 한 번 더 바꾸지 않는다.
TEST(DesireHelper, BlinkerTurnedOnDuringAWebChangeBelongsToIt) {
    DesireHelper helper;
    run(&helper, 5, with_blinker(0), open_road());
    start_web_change(&helper, -1);
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting);
    run(&helper, 3, with_blinker(-1), open_road(0.9));  // 변경 중 원터치 깜빡이
    run(&helper, 7, with_blinker(-1), open_road(0.9));
    run(&helper, 11, with_blinker(-1), open_road(0.0));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "같은 신호라 기다리지 않는다";
    run(&helper, 3, with_blinker(-1, 300), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "밀어도 한 번 더 바꾸지 않는다";
}

// 같은 쪽 깜빡이를 켜고 기다리던 중이면 명령이 넛지를 대신하고, 그 깜빡이로는 한 번만 바꾼다.
TEST(DesireHelper, WebRequestStandsInForTheNudge) {
    DesireHelper helper;
    run(&helper, 1, with_blinker(-1), open_road());
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::PreLaneChange);
    helper.update(with_blinker(-1), kHighwaySpeedMps, true, false, open_road(0.9), -1);
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting);
    run(&helper, 10, with_blinker(-1), open_road(0.9));
    run(&helper, 11, with_blinker(-1), open_road(0.0));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "켜 둔 깜빡이로 다시 기다리지 않는다";
    helper.update(with_blinker(-1), kHighwaySpeedMps, true, false, open_road(0.9), -1);
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "이미 쓴 깜빡이를 켠 채로는 받지 않는다";
}

TEST(DesireHelper, ChangeTurnsOffAfterTenSeconds) {
    DesireHelper helper;
    run(&helper, 1, with_blinker(-1), open_road());
    run(&helper, 1, with_blinker(-1, 300), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting);
    run(&helper, 190, with_blinker(-1), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting) << "9.5초에는 아직 기다린다";
    run(&helper, 20, with_blinker(-1), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "10초가 넘으면 끈다";
    ASSERT_EQ(helper.desire(), Desire::None);
}

TEST(DesireHelper, RoadEdgeBlocksUntilItClears) {
    DesireHelper helper;
    DesireModelInput edge = open_road();
    edge.road_edge_stds = {1.0, 0.2};                // 오른쪽 경계가 또렷하다
    edge.lane_probabilities = {0.8, 0.9, 0.9, 0.1};  // 그 너머 차선선은 없다
    run(&helper, 10, with_blinker(1), edge);
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "도로 경계 쪽으로는 시작하지 않는다";
    run(&helper, 1, with_blinker(-1), edge);
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::PreLaneChange) << "반대쪽은 막지 않는다";

    DesireHelper cleared;
    run(&cleared, 10, with_blinker(1), edge);
    run(&cleared, 1, with_blinker(1), open_road());
    ASSERT_EQ(cleared.lane_change_state(), LaneChangeState::PreLaneChange)
        << "경계가 사라지면 깜빡이를 다시 켜지 않아도 시작한다";

    // 경계가 한 프레임만 끊긴 것이었다: 기다리는 동안 경계가 돌아오면 다시 막고, 밀어도 시작하지 않는다
    run(&cleared, 1, with_blinker(1), edge);
    EXPECT_EQ(cleared.lane_change_state(), LaneChangeState::Off);
    run(&cleared, 3, with_blinker(1, -300), edge);  // 오른쪽(경계 쪽)으로 민다
    EXPECT_EQ(cleared.lane_change_state(), LaneChangeState::Off) << "경계 쪽으로 시작하지 않는다";
    EXPECT_EQ(cleared.desire(), Desire::None);
}

// 깜빡이 한 번에 차선 변경은 한 번이다: 끝난 뒤 깜빡이를 켜 둔 채 다시 밀어도 시작하지 않고(램프·회전 출구에서
// 4.5초마다 다시 시작했다), 깜빡이를 껐다 켜면 다시 할 수 있다.
TEST(DesireHelper, OneLaneChangePerBlinker) {
    DesireHelper helper;
    run(&helper, 1, with_blinker(-1), open_road());
    change_left(&helper);
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "깜빡이가 켜져 있어도 기다리지 않는다";
    run(&helper, 10, with_blinker(-1, 300), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "같은 깜빡이로는 다시 바꾸지 않는다";
    ASSERT_EQ(helper.desire(), Desire::None);
    run(&helper, 1, with_blinker(0), open_road());
    run(&helper, 1, with_blinker(-1), open_road());
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::PreLaneChange) << "깜빡이를 다시 켜면 기다린다";
    run(&helper, 1, with_blinker(-1, 300), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting);

    // 변경 중 깜빡이를 껐다 같은 쪽으로 다시 켜면 한 번 더 바꾸라는 신호라 마친 뒤 기다린다
    DesireHelper again;
    run(&again, 1, with_blinker(-1), open_road());
    run(&again, 1, with_blinker(-1, 300), open_road(0.9));
    run(&again, 5, with_blinker(-1), open_road(0.9));
    run(&again, 2, with_blinker(0), open_road(0.9));
    run(&again, 5, with_blinker(-1), open_road(0.9));
    run(&again, 1, with_blinker(-1), open_road(0.0));
    run(&again, 10, with_blinker(-1), open_road(0.0));
    ASSERT_EQ(again.lane_change_state(), LaneChangeState::PreLaneChange);
    run(&again, 1, with_blinker(-1, 300), open_road(0.9));
    ASSERT_EQ(again.lane_change_state(), LaneChangeState::Starting);

    // 끝나 가는 동안 반대쪽 깜빡이로 바꾸면(꺼진 틈 없이) 그쪽 변경은 새 신호라 기다린다
    DesireHelper switching;
    run(&switching, 1, with_blinker(-1), open_road());
    run(&switching, 1, with_blinker(-1, 300), open_road(0.9));
    run(&switching, 10, with_blinker(-1), open_road(0.9));
    run(&switching, 1, with_blinker(1), open_road(0.0));
    run(&switching, 10, with_blinker(1), open_road(0.0));
    ASSERT_EQ(switching.lane_change_state(), LaneChangeState::PreLaneChange);
    ASSERT_EQ(switching.direction(), 1);
    run(&switching, 1, with_blinker(1, -300), open_road(0.9));
    ASSERT_EQ(switching.lane_change_state(), LaneChangeState::Starting);
    ASSERT_EQ(switching.desire(), Desire::LaneChangeRight);
}

// 아직 쓰지 않은 깜빡이(fresh_blinker): 켜면 그쪽이고, 차선 변경을 마친 뒤 켜 둔 것과 회전에 쓴 것은 0이다. 껐다
// 켜거나 반대쪽으로 바꾸면 다시 새 깜빡이다. 차로가 갈라질 때 깜빡이 쪽 차로를 따를지 정한다
// (fresh_blinker).
TEST(DesireHelper, FreshBlinkerIsOneNotUsedYet) {
    DesireHelper helper;
    run(&helper, 1, with_blinker(0), open_road());
    EXPECT_EQ(helper.fresh_blinker(), 0);
    run(&helper, 1, with_blinker(-1), open_road());
    EXPECT_EQ(helper.fresh_blinker(), -1) << "켜면 그쪽";
    change_left(&helper);
    EXPECT_EQ(helper.fresh_blinker(), 0) << "변경을 마친 뒤 켜 둔 깜빡이는 쓴 것이다";
    run(&helper, 1, with_blinker(0), open_road());
    run(&helper, 1, with_blinker(-1), open_road());
    EXPECT_EQ(helper.fresh_blinker(), -1) << "껐다 켜면 새 깜빡이";
    run(&helper, 1, with_blinker(1), open_road());
    EXPECT_EQ(helper.fresh_blinker(), 1) << "반대쪽으로 바꾸면 그쪽";

    constexpr float kCitySpeedMps = 45.0f / 3.6f;
    DesireHelper turning;
    VehicleCanState wheel = with_blinker(-1);
    wheel.steering_angle_deg = 60.0f;
    run(&turning, 1, with_blinker(-1), open_road(), kCitySpeedMps);
    run(&turning, 1, wheel, open_road(), kCitySpeedMps);
    EXPECT_EQ(turning.fresh_blinker(), 0) << "회전 중";
    run(&turning, 20, with_blinker(-1), open_road(), kCitySpeedMps);
    EXPECT_EQ(turning.fresh_blinker(), 0) << "회전에 쓴 깜빡이를 켜 둔 것";
}

// 깜빡이를 켜고 교차로를 돌면(핸들 45도 이상) 차선 변경이 아니라 회전이다: 대기 중이면 끄고, 변경 중이면
// 그만두며, 모델에는 회전 desire를 주고, 그 깜빡이로는 차선 변경을 다시 시작하지 않는다. 회전하려고 감속하는
// 동안은 회전 쪽으로 밀어도 차선 변경을 시작하지 않는다.
TEST(DesireHelper, TurnWithTheBlinkerIsNotALaneChange) {
    constexpr float kCitySpeedMps = 45.0f / 3.6f;
    DesireHelper turning;
    run(&turning, 1, with_blinker(-1), open_road(), kCitySpeedMps);
    VehicleCanState wheel = with_blinker(-1, 300);
    wheel.steering_angle_deg = 60.0f;
    run(&turning, 1, wheel, open_road(0.9), kCitySpeedMps);
    ASSERT_EQ(turning.lane_change_state(), LaneChangeState::Off) << "핸들을 크게 돌리면 회전이다";
    ASSERT_EQ(turning.desire(), Desire::TurnLeft);
    run(&turning, 20, with_blinker(-1, 300), open_road(0.9), kCitySpeedMps);
    ASSERT_EQ(turning.lane_change_state(), LaneChangeState::Off) << "회전 뒤 켜 둔 깜빡이로는 시작하지 않는다";
    ASSERT_EQ(turning.desire(), Desire::None) << "핸들이 돌아오면 회전 desire를 거둔다";

    DesireHelper changing;
    run(&changing, 1, with_blinker(-1), open_road(), kCitySpeedMps);
    run(&changing, 1, with_blinker(-1, 300), open_road(0.9), kCitySpeedMps);
    ASSERT_EQ(changing.lane_change_state(), LaneChangeState::Starting);
    run(&changing, 1, wheel, open_road(0.9), kCitySpeedMps);
    ASSERT_EQ(changing.lane_change_state(), LaneChangeState::Off) << "변경 중 크게 돌리면 그만둔다";

    // 1 m/s²로 줄이는 중(1초 넘게)에 회전 쪽으로 밀면 기다리고, 감속을 멈추면 시작한다
    DesireHelper slowing;
    float v = kCitySpeedMps;
    run(&slowing, 25, with_blinker(-1), open_road(), v);
    for (int i = 0; i < 20; ++i) {
        v -= 0.05f;
        run(&slowing, 1, with_blinker(-1), open_road(), v);
    }
    for (int i = 0; i < 20; ++i) {
        v -= 0.05f;
        run(&slowing, 1, with_blinker(-1, 300), open_road(0.9), v);
        ASSERT_EQ(slowing.lane_change_state(), LaneChangeState::PreLaneChange) << i;
    }
    run(&slowing, 25, with_blinker(-1), open_road(0.9), v);
    run(&slowing, 1, with_blinker(-1, 300), open_road(0.9), v);
    ASSERT_EQ(slowing.lane_change_state(), LaneChangeState::Starting) << "일정한 속도면 시작한다";
}

// 변경 중 운전자가 반대쪽으로 0.2초 밀면 취소하고, 그 깜빡이로는 다시 시작하지 않는다. 잠깐 민 것은 무시한다.
TEST(DesireHelper, PushingBackCancelsTheChange) {
    DesireHelper helper;
    run(&helper, 1, with_blinker(-1), open_road());
    run(&helper, 1, with_blinker(-1, 300), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting);
    run(&helper, 3, with_blinker(-1, -300), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Starting) << "0.15초는 무시한다";
    run(&helper, 1, with_blinker(-1), open_road(0.9));
    run(&helper, 4, with_blinker(-1, -300), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "반대로 0.2초 밀면 취소";
    ASSERT_EQ(helper.desire(), Desire::None);
    run(&helper, 10, with_blinker(-1, 300), open_road(0.9));
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "같은 깜빡이로는 다시 시작하지 않는다";
}

// 상류처럼 조향하지 않으면(latActive 거짓: 정차, 큰 조향각 정지) 끄고, 조향이 돌아오면 켜 둔 깜빡이를 새로 켠
// 것으로 본다. 기다리는 동안 깜빡이를 반대로 바꾸면 방향도 바뀐다.
TEST(DesireHelper, FollowsLateralActiveAndTheBlinkerSide) {
    DesireHelper helper;
    run(&helper, 1, with_blinker(-1), open_road());
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::PreLaneChange);
    run(&helper, 1, with_blinker(1), open_road());
    ASSERT_EQ(helper.direction(), 1) << "기다리는 동안 방향을 다시 읽는다";
    run(&helper, 5, with_blinker(1), open_road(), kHighwaySpeedMps, false);
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::Off) << "조향하지 않으면 끈다";
    run(&helper, 1, with_blinker(1), open_road());
    ASSERT_EQ(helper.lane_change_state(), LaneChangeState::PreLaneChange) << "조향이 돌아오면 켜 둔 깜빡이로 기다린다";
}

// 회전 desire는 깜빡이 쪽으로 45도 넘게 돌릴 때 주고, 핸들이 15도 아래로 돌아올 때까지 이어진다(도중에 깜빡이를
// 꺼도). 모델 입력은 바뀐 틱의 펄스라 펄스가 6.6초 이력을 나가기 직전(6.5초)에만 한 틱 내렸다 다시 준다. 깜빡이
// 반대쪽으로 돈 것은 회전 desire가 아니다(차선 변경만 막는다).
TEST(DesireHelper, TurnDesireFollowsTheWheel) {
    DesireHelper helper;
    VehicleCanState vehicle = with_blinker(1);
    run(&helper, 1, vehicle, open_road(), 5.0f);
    vehicle.steering_angle_deg = -30.0f;
    run(&helper, 5, vehicle, open_road(), 5.0f);
    ASSERT_FALSE(helper.turning()) << "45도 아래는 아직 회전이 아니다";
    vehicle.steering_angle_deg = -120.0f;
    run(&helper, 1, vehicle, open_road(), 5.0f);
    ASSERT_TRUE(helper.turning());
    ASSERT_EQ(helper.turn_direction(), 1);
    ASSERT_EQ(helper.desire(), Desire::TurnRight);
    std::vector<int> dropped;
    for (int i = 1; i <= 140; ++i) {
        run(&helper, 1, vehicle, open_road(), 5.0f);
        if (helper.desire() == Desire::None)
            dropped.push_back(i);
        else
            ASSERT_EQ(helper.desire(), Desire::TurnRight) << i;
    }
    ASSERT_EQ(dropped, std::vector<int>{129}) << "7초 동안 6.5초에 한 틱만 내렸다 다시 준다";
    vehicle.right_blinker = false;
    vehicle.steering_angle_deg = -40.0f;
    run(&helper, 5, vehicle, open_road(), 5.0f);
    ASSERT_TRUE(helper.turning()) << "깜빡이가 꺼져도 회전을 마칠 때까지";
    vehicle.steering_angle_deg = -10.0f;
    run(&helper, 1, vehicle, open_road(), 5.0f);
    ASSERT_FALSE(helper.turning());
    ASSERT_EQ(helper.desire(), Desire::None);

    DesireHelper opposite;
    VehicleCanState wrong = with_blinker(1);
    wrong.steering_angle_deg = 90.0f;  // 오른쪽 깜빡이, 왼쪽으로 돈다
    run(&opposite, 3, wrong, open_road(), 5.0f);
    ASSERT_FALSE(opposite.turning());
    ASSERT_EQ(opposite.desire(), Desire::None);
}

// 깜빡이를 켠 채 15초 넘게 돌면(둥근 길) 회전 desire를 거두고, 핸들이 돌아오거나 깜빡이를 끌 때까지 다시 주지 않는다
TEST(DesireHelper, TurnDesireEndsAfterFifteenSeconds) {
    DesireHelper helper;
    VehicleCanState vehicle = with_blinker(-1);
    vehicle.steering_angle_deg = 90.0f;
    run(&helper, 1, vehicle, open_road(), 5.0f);
    ASSERT_TRUE(helper.turning());
    int frames = 1;
    while (helper.turning() && frames < 1000) {
        run(&helper, 1, vehicle, open_road(), 5.0f);
        ++frames;
    }
    EXPECT_NEAR(frames * 0.05, 15.05, 0.06);
    run(&helper, 100, vehicle, open_road(), 5.0f);
    EXPECT_FALSE(helper.turning()) << "그대로 돌고 있어도 다시 주지 않는다";
    EXPECT_EQ(helper.desire(), Desire::None);
    vehicle.steering_angle_deg = 5.0f;  // 핸들이 돌아왔다
    run(&helper, 1, vehicle, open_road(), 5.0f);
    vehicle.steering_angle_deg = 90.0f;
    run(&helper, 1, vehicle, open_road(), 5.0f);
    EXPECT_TRUE(helper.turning()) << "새로 돌기 시작하면 다시 회전이다";
}

}  // namespace
