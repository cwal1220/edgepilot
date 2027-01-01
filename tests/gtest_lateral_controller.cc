// 횡제어기(LateralController): 결합 게이트와 홀드, 토크 한계와 MDPS 고장 회피, 곡률 제한, Panda
// 게이트와 넘겨받기, LKAS HUD, 그리고 학습값(paramsd·torqued)과 lagd 지연 소비. CAN 신호는 gtest_car, 토크
// 제어기는 gtest_lateral_torque, 홀드는 gtest_control_holds, 플래너는 gtest_lateral_planner가 본다.
#include "car/hyundai_can.h"
#include "car/vehicle_can.h"
#include "common/model_output.h"
#include "controls/control_params.h"
#include "controls/lateral_controller.h"
#include "controls/lateral_torque.h"

#include <gtest/gtest.h>
#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace {

// Panda는 준비됐지만 조향을 허락하지 않은 상태(controls_allowed 꺼짐)
PandaGateOutput panda_without_controls() {
    PandaGateOutput out = panda_allows_control();
    out.controls_allowed = false;
    return out;
}

// 컨트롤러가 보는 수신 메시지 시각을 한 번에 t로 맞춘다.
void stamp_can_times(VehicleCanState *vehicle, double t) { stamp_received_messages(vehicle, t); }

VehicleCanState ready_vehicle(double timestamp_s = 1.0) {
    VehicleCanState vehicle;
    vehicle.has_lkas11_seed = true;
    vehicle.has_clu11_seed = true;
    vehicle.has_mdps12_seed = true;
    stamp_can_times(&vehicle, timestamp_s);
    // 저속 조향 게이트를 넘는 주행 상태가 헬퍼의 기본값이다.
    vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = 60.0f;
    vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = 60.0f;
    vehicle.cluster_speed_raw = 63.0f;
    vehicle.gear = 5;
    return vehicle;
}

PathAvailability replay_path() {
    PathAvailability path;
    path.usable_for_steering = true;
    path.point_count = 30;
    path.reach_m = 60.0f;
    return path;
}

LateralTarget replay_target() {
    LateralTarget target;
    target.valid = true;
    target.mpc_solution_valid = true;
    for (int i = 0; i < kLateralControlN; ++i) {
        target.psis[i] = 0.0008f * 20.0f * (10.0f * i * i / (32.0f * 32.0f));
        target.curvatures[i] = 0.0008f;
    }
    return target;
}

TEST(LateralController, BrakingDoesNotDisengage) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle();
    vehicle.cluster_speed_raw = 0.0f;  // 클러스터 속도 없음
    vehicle.brake_light = true;

    const auto brake_light_result = controller.update(replay_path(), replay_target(), vehicle, 1.0, 0);
    ASSERT_TRUE(brake_light_result.active) << "DriverBraking 없는 브레이크등만으로는 활성을 유지한다";

    vehicle.brake_pressed = true;
    const auto brake_pressed_result = controller.update(replay_path(), replay_target(), vehicle, 1.01, 1);
    ASSERT_TRUE(brake_pressed_result.active) << "DriverBraking도 횡제어를 해제하지 않는다";
}

// K7 MDPS는 steer 요청이 켜진 채 85도 위에 0.98초 넘게 머물면 토크와 무관하게 fault를 낸다
// (2026-09-18 실측). 85도 위에서도 컨트롤러 토크를 끊기 직전까지 줄이지 않고 내다가, 89번째 프레임에 120 ms
// (kFaultRestFrames) steer 요청을 ToiFlt 없이 끄며 토크를 그 프레임에 바로 0으로 떨어뜨리고(Panda 허용),
// 85도 위에서도 다시 켠다(2026-12-05: 100 ms 넘게 끄면 MDPS가 다시 받았다). 끈 동안도 조향은 이어가고 토크만
// 0이다(HUD에 정지로 보이지 않는다). 다시 켜면 토크를 0부터 올리고 다시 센다. 그동안 MDPS가 고장을 내면 고장이
// 풀린 뒤에도 요청이 120 ms 꺼진 뒤에 켠다.
TEST(LateralController, LargeAngleFaultAvoidance) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle();
    vehicle.cluster_speed_raw = 72.0f;
    int frame = 0;
    auto step = [&]() {
        const int f = frame++;
        stamp_can_times(&vehicle, 1.0 + f * 0.01);  // 4초 넘게 돌리므로 CAN 신선도를 유지한다
        return controller.update(replay_path(), replay_target(), vehicle, 1.0 + f * 0.01, f);
    };
    auto lkas = [](const LateralControlOutput &r) {
        EXPECT_FALSE(r.frames.empty()) << "LKAS11을 보낸다";
        return r.frames.empty() ? HyundaiLkas11Values{} : decode_lkas11(r.frames.front().data);
    };

    vehicle.steering_angle_deg = 20.0f;
    LateralControlOutput result;
    for (int i = 0; i < 100; ++i) result = step();
    // MDPS 고장 각도 아래에서는 토크가 나간다
    ASSERT_TRUE(result.active);
    ASSERT_NE(result.apply_torque, 0);

    // 요청을 끄는 프레임 전까지는 steer 요청을 유지하고, 토크를 미리 내리지 않는다(마지막 프레임이 가장 크다)
    auto expect_on = [&](const std::string &where, bool from_zero) {
        int largest = 0;
        int before_cut = 0;
        for (int since = 1; since < kFaultAngleFrames; ++since) {
            result = step();
            // 끊은 뒤 다시 켜면 토크를 0부터 올린다
            if (from_zero && since == 1) ASSERT_LE(std::abs(result.apply_torque), kHyundaiSteerDeltaUp) << where;
            ASSERT_TRUE(result.active) << where << since;
            ASSERT_FALSE(result.large_angle_hold) << where << since;
            ASSERT_FALSE(result.large_angle_rest) << where << since;
            ASSERT_TRUE(lkas(result).steer_req) << where << since;
            largest = std::max(largest, std::abs(result.apply_torque));
            before_cut = std::abs(result.apply_torque);
        }
        ASSERT_GT(before_cut, 100) << where << "끊는 사이에도 토크를 낸다";
        ASSERT_EQ(before_cut, largest) << where << "끊기 전에 토크를 내리지 않는다";
    };
    vehicle.steering_angle_deg = 100.0f;
    expect_on("첫 체류 ", false);

    // 89번째 프레임부터 kFaultRestFrames 동안: 요청을 끄고 토크를 그 프레임에 바로 0으로 떨어뜨린다.
    // 해제도 정지도 아니고 ToiFlt도 세우지 않는다. 조향(lat_active)은 이어간다
    auto expect_cut = [&](const std::string &where) {
        for (int off = 0; off < kFaultRestFrames; ++off) {
            const LateralControlOutput r = step();
            const HyundaiLkas11Values values = lkas(r);
            ASSERT_TRUE(r.active) << where << off;
            ASSERT_TRUE(r.lat_active) << where << off;
            ASSERT_TRUE(r.large_angle_rest) << where << off;
            ASSERT_FALSE(r.large_angle_hold) << where << off;
            ASSERT_FALSE(values.steer_req) << where << off;
            ASSERT_FALSE(values.toi_fault) << where << off;
            ASSERT_EQ(r.apply_torque, 0) << where << off;
            ASSERT_EQ(values.steer_torque, 0) << where << off;
        }
    };
    expect_cut("첫 컷 ");
    for (int cycle = 0; cycle < 3; ++cycle) {
        // 85도 위에서도 요청을 다시 켜고 토크를 0부터 올린다
        expect_on("주기 " + std::to_string(cycle) + " ", true);
        expect_cut("주기 " + std::to_string(cycle) + " ");
    }

    // 다시 켠 뒤 MDPS가 고장을 내면 그동안 요청을 끄고, 풀린 뒤에도 요청이 꺼진 지 120 ms가 될 때까지 기다린다
    for (int since = 1; since < 20; ++since) ASSERT_TRUE(lkas(step()).steer_req);
    vehicle.steer_fault_temporary = true;
    for (int i = 0; i < 5; ++i) ASSERT_FALSE(lkas(step()).steer_req) << i;
    vehicle.steer_fault_temporary = false;
    for (int i = 5; i < kFaultRestFrames; ++i) {
        result = step();
        ASSERT_TRUE(result.large_angle_rest) << i;
        ASSERT_FALSE(lkas(result).steer_req) << i;
    }
    result = step();
    ASSERT_FALSE(result.large_angle_rest);
    ASSERT_TRUE(lkas(result).steer_req);

    vehicle.steering_angle_deg = 20.0f;
    for (int i = 0; i < 30; ++i) result = step();
    // 85도 아래에서는 세지 않는다
    ASSERT_TRUE(result.active);
    ASSERT_FALSE(result.large_angle_rest);
    ASSERT_TRUE(lkas(result).steer_req);
    ASSERT_NE(result.apply_torque, 0);
}

// avoid_lkas_fault를 끄면 상류 hyundai carcontroller의 common_fault_avoidance다: 85도 위에서 요청을 89프레임
// 낸 뒤 2프레임은 요청을 끄고 ToiFlt를 켜며(토크는 그대로) 다시 센다.
TEST(LateralController, UpstreamAngleCutWhenAvoidanceOff) {
    LateralControllerConfig config;
    config.force_engaged = true;
    config.steering_params.avoid_lkas_fault_enabled = false;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle();
    int frame = 0;
    auto step = [&]() {
        const int f = frame++;
        stamp_can_times(&vehicle, 1.0 + f * 0.01);
        return controller.update(replay_path(), replay_target(), vehicle, 1.0 + f * 0.01, f);
    };
    vehicle.steering_angle_deg = 20.0f;
    for (int i = 0; i < 100; ++i) step();
    vehicle.steering_angle_deg = 100.0f;
    for (int cycle = 0; cycle < 2; ++cycle) {
        for (int since = 1; since <= kFaultAngleFrames; ++since) {
            const LateralControlOutput r = step();
            const HyundaiLkas11Values lkas = decode_lkas11(r.frames.front().data);
            ASSERT_TRUE(lkas.steer_req && !lkas.toi_fault) << cycle << " " << since;
            ASSERT_FALSE(r.large_angle_hold);
        }
        for (int cut = 0; cut < kUpstreamCutFrames; ++cut) {
            const LateralControlOutput r = step();
            const HyundaiLkas11Values lkas = decode_lkas11(r.frames.front().data);
            ASSERT_TRUE(!lkas.steer_req && lkas.toi_fault) << "2프레임 요청을 끄고 ToiFlt를 켠다 " << cut;
            ASSERT_TRUE(r.active);
            ASSERT_EQ(lkas.steer_torque, r.apply_torque) << "토크는 그대로 보낸다";
            ASSERT_NE(r.apply_torque, 0);
        }
    }
}

// MDPS 일시 고장(MDPS12 ToiFlt·ToiUnavail, 상류 steerFaultTemporary): 결합 중이면 그 프레임부터 조향을 쉬고
// (토크 0, 요청 비트 끔) steerTempUnavailable로 해제 예고를 띄운다. 풀리면 토크를 0부터 다시 올리고, 3초
// 이어지면 해제한다. 결합도 거부한다.
TEST(LateralController, MdpsFaultPausesSteeringAndSoftDisables) {
    LateralControllerConfig config;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle(1.0);
    int frame = 0;
    auto step = [&](double t) {
        stamp_can_times(&vehicle, t);
        vehicle.steering_angle_deg = 5.0f;
        return controller.update(replay_path(), replay_target(), vehicle, t, frame++, panda_allows_control());
    };
    auto press_set = [&](double t) {
        vehicle.clu_button = 2;
        step(t);
        vehicle.clu_button = 0;
        return step(t + 0.01);
    };
    ASSERT_TRUE(press_set(1.0).engaged);
    double t = 1.02;
    LateralControlOutput r;
    for (; t < 3.0; t += 0.01) r = step(t);
    ASSERT_TRUE(r.active);
    ASSERT_NE(r.apply_torque, 0);

    vehicle.steer_fault_temporary = true;
    r = step(t += 0.01);
    EXPECT_TRUE(r.steer_fault && r.engaged && r.active && r.soft_disabling);
    EXPECT_EQ(r.active_block, BlockReason::SteerTempUnavailable);
    EXPECT_EQ(r.apply_torque, 0) << "고장 프레임부터 토크를 내지 않는다(상류 latActive=false)";
    EXPECT_FALSE(decode_lkas11(r.frames.front().data).steer_req) << "요청 비트도 내린다";
    for (int i = 0; i < 20; ++i) r = step(t += 0.01);
    vehicle.steer_fault_temporary = false;
    r = step(t += 0.01);
    EXPECT_TRUE(r.active && !r.soft_disabling && r.active_block == BlockReason::None) << "풀리면 해제 예고도 거둔다";
    EXPECT_TRUE(decode_lkas11(r.frames.front().data).steer_req);
    EXPECT_LE(std::abs(r.apply_torque), kHyundaiSteerDeltaUp) << "토크는 0부터 다시 올린다";

    vehicle.steer_fault_temporary = true;
    for (const double start = t; t < start + 2.9; t += 0.01) {
        r = step(t);
        ASSERT_TRUE(r.engaged && r.soft_disabling) << t;
    }
    for (const double start = t; t < start + 0.2; t += 0.01) r = step(t);
    EXPECT_FALSE(r.engaged) << "3초 이어지면 해제한다";
    const LateralControlOutput again = press_set(t += 0.01);
    EXPECT_TRUE(again.engage_rejected) << "고장 중에는 결합을 거부한다";
    EXPECT_EQ(again.active_block, BlockReason::SteerTempUnavailable);
}

// 상류 car_events: 운전자가 핸들을 잡은 채 고장이 시작했거나, 놓은 지 1.5초가 안 됐거나, 정차면 해제 예고
// 없이 조향만 쉰다(그 고장 동안 유지).
TEST(LateralController, MdpsFaultIsQuietAfterDriverOverride) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle();
    int frame = 0;
    double t = 1.0;
    auto step = [&]() {
        stamp_can_times(&vehicle, t);
        const LateralControlOutput r = controller.update(replay_path(), replay_target(), vehicle, t, frame++);
        t += 0.01;
        return r;
    };
    for (int i = 0; i < 100; ++i) step();
    vehicle.driver_torque = 300;
    for (int i = 0; i < 20; ++i) step();
    vehicle.steer_fault_temporary = true;
    LateralControlOutput r = step();
    ASSERT_TRUE(r.steering_pressed && r.steer_fault);
    EXPECT_EQ(r.active_block, BlockReason::None) << "운전자가 잡은 채 시작한 고장은 경고하지 않는다";
    EXPECT_FALSE(r.soft_disabling);
    EXPECT_EQ(r.apply_torque, 0) << "그래도 조향은 쉰다";
    vehicle.driver_torque = 0;
    for (int i = 0; i < 400; ++i) {
        r = step();
        ASSERT_FALSE(r.soft_disabling) << "놓은 직후에 이어진 고장은 그 고장 동안 조용하다 " << i;
        ASSERT_EQ(r.apply_torque, 0);
    }
    vehicle.steer_fault_temporary = false;
    for (int i = 0; i < 200; ++i) step();
    vehicle.steer_fault_temporary = true;
    r = step();
    EXPECT_TRUE(r.soft_disabling) << "놓은 지 1.5초가 지난 뒤의 새 고장은 해제 예고다";
    vehicle.steer_fault_temporary = false;
    step();
    vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = 0.0f;
    vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = 0.0f;
    vehicle.steer_fault_temporary = true;
    r = step();
    EXPECT_FALSE(r.soft_disabling) << "정차 중 고장은 조용하다";
}

// 상류 latActive: 최소 조향 속도(0.3 m/s보다 크면 그 속도) 이하나 바퀴가 멈춘 정차에서는 조향하지 않는다.
// 목표 곡률은 실제 곡률을 따라가고 토크는 0이다. 요청 비트는 K7 클러스터 경보 때문에 유지한다.
TEST(LateralController, StandstillTracksActualCurvature) {
    LateralControllerConfig config;
    config.force_engaged = true;
    config.steering_params.angle_offset_deg = 0.0f;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle();
    vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = 1.5f;  // 0.42 m/s: 최소 조향 속도 0.5 m/s 아래
    vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = 1.5f;
    vehicle.steering_angle_deg = 30.0f;
    LateralControlOutput r;
    for (int i = 0; i < 300; ++i) {
        stamp_can_times(&vehicle, 1.0 + 0.01 * i);
        r = controller.update(replay_path(), replay_target(), vehicle, 1.0 + 0.01 * i, i);
    }
    ASSERT_TRUE(r.active);
    EXPECT_EQ(r.apply_torque, 0);
    EXPECT_NEAR(r.desired_curvature, r.actual_curvature, 1e-6f) << "정차에서는 목표가 실제 곡률을 따라간다";
    EXPECT_GT(std::fabs(r.actual_curvature), 0.005f) << "실제 곡률은 정차에서도 조향각으로 낸다(상류 self.curvature)";
    EXPECT_TRUE(decode_lkas11(r.frames.front().data).steer_req);
}

// 저속에서 LKAS를 따르지 않는 차(min_steer_speed_mps): 그 속도 이하에서는 결합과 요청은 두고 조향만 쉰다. active가
// 거짓이라 lagd는 배우지 않고 HUD와 웹은 조향하지 않는 것으로 보인다.
TEST(LateralController, NoTorqueBelowTheMinimumSteerSpeed) {
    LateralControllerConfig config;
    config.force_engaged = true;
    config.steering_params.min_steer_speed_mps = 15.0f;  // 54 km/h
    LateralController controller(config);
    LateralTarget target = replay_target();
    for (float &curvature : target.curvatures) curvature = 0.004f;
    LateralControlOutput r;
    for (int i = 0; i < 200; ++i) {
        const double t = 1.0 + 0.01 * i;
        VehicleCanState vehicle = ready_vehicle(t);
        const float kph = i < 100 ? 53.0f : 55.0f;
        vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = vehicle.wheel_speed_rl_kph =
            vehicle.wheel_speed_rr_kph = vehicle.cluster_speed_raw = kph;
        r = controller.update(replay_path(), target, vehicle, t, i);
        ASSERT_TRUE(r.engaged && decode_lkas11(r.frames.front().data).steer_req) << i;
        if (i >= 100 && i < 150) continue;  // 속도 필터가 따라가는 동안
        ASSERT_EQ(r.active, i >= 150) << i;
        if (i < 100) ASSERT_TRUE(r.active_block == BlockReason::SpeedTooLow && r.apply_torque == 0) << i;
    }
    EXPECT_TRUE(r.lat_active);
    EXPECT_NE(r.apply_torque, 0);
}

// torque_compare_delay 0: 비교 지연은 경로 지연(확정된 lagd 추정)이다. 조향을 시작한 뒤 그동안은 피드포워드만 낸다.
TEST(LateralController, CompareDelayOfZeroIsThePathDelay) {
    LateralControllerConfig config;
    config.force_engaged = true;
    config.steering_params.torque_compare_delay = 0.0f;
    config.steering_params.torque_friction = 0.0f;
    LateralController controller(config);
    controller.set_live_delay(0.6f, true);
    LateralTarget target = replay_target();
    for (float &curvature : target.curvatures) curvature = 0.004f;
    int feedforward_only = 0;
    for (int i = 0; i < 100; ++i) {
        const double t = 1.0 + 0.01 * i;
        const LateralControlOutput r = controller.update(replay_path(), target, ready_vehicle(t), t, i);
        ASSERT_TRUE(r.lat_active);
        const float sum = kTorqueOutputSign * r.normalized_output * config.steering_params.torque_lat_accel_factor;
        if (std::fabs(sum - r.feedforward) < 1e-5f && feedforward_only == i) ++feedforward_only;
    }
    EXPECT_EQ(feedforward_only, 60);
}

// 정차 대기(Stopped)도 steer 요청을 잡고 있으므로 같은 회피를 건다. 예전에는 active일 때만 세어,
// 정차에서 핸들을 85도 넘게 감고 출발하면 1초 뒤 고장이 났다(2026-10-03 2:54). 88프레임 켜고 120 ms 끄기를
// 되풀이한다(2026-12-05 주차장 시험이 바로 이 정차 상태였다). 85도 위에서 결합하면 요청이 오래 꺼져 있었으므로
// 바로 켜고 같은 주기로 끊는다.
TEST(LateralController, LargeAngleHoldCoversStopAndEngage) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle();
    vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = 0.0f;
    vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = 0.0f;
    vehicle.cluster_speed_raw = 0.0f;
    PathAvailability stopped_path = replay_path();
    stopped_path.usable_for_steering = false;
    int frame = 0;
    auto step = [&]() {
        const int f = frame++;
        stamp_can_times(&vehicle, 1.0 + f * 0.01);
        return controller.update(stopped_path, replay_target(), vehicle, 1.0 + f * 0.01, f);
    };
    auto steer_req = [](const LateralControlOutput &r) {
        EXPECT_FALSE(r.frames.empty()) << "LKAS11을 보낸다";
        return !r.frames.empty() && decode_lkas11(r.frames.front().data).steer_req;
    };

    vehicle.steering_angle_deg = 10.0f;
    LateralControlOutput result;
    for (int i = 0; i < 50; ++i) result = step();
    // 정차 대기는 토크 0으로 steer 요청을 유지한다
    ASSERT_EQ(result.active_block, BlockReason::Stopped);
    ASSERT_FALSE(result.active);
    ASSERT_TRUE(steer_req(result));

    // 88프레임 켜고, kFaultRestFrames 끄고, 다시 88프레임 켠 뒤 끈다
    const int on = kFaultAngleFrames - 1;
    const int off = kFaultRestFrames;
    auto expected = [&](int i) { return i % (on + off) < on; };
    vehicle.steering_angle_deg = 300.0f;
    for (int i = 0; i < 2 * (on + off); ++i) {
        result = step();
        ASSERT_EQ(steer_req(result), expected(i)) << "정차 대기에서도 85도 위 " << i << "프레임";
        ASSERT_EQ(result.apply_torque, 0) << i;
        ASSERT_FALSE(result.large_angle_hold) << "HUD에 정지로 보이지 않는다 " << i;
    }
    vehicle.steering_angle_deg = 30.0f;
    ASSERT_TRUE(steer_req(step())) << "85도 아래에서는 켠 채다";

    LateralController late(config);
    VehicleCanState turning = ready_vehicle();
    turning.steering_angle_deg = 120.0f;
    std::vector<bool> sent;
    for (int f = 0; f < 250; ++f) {
        stamp_can_times(&turning, 1.0 + f * 0.01);
        result = late.update(replay_path(), replay_target(), turning, 1.0 + f * 0.01, f);
        if (!result.frames.empty()) sent.push_back(decode_lkas11(result.frames.front().data).steer_req);
    }
    ASSERT_GT(sent.size(), static_cast<size_t>(on + off + 10));
    // 85도 위에서 결합해도 요청은 오래 꺼져 있었으므로 바로 켜고, 같은 주기로 끊는다
    for (size_t i = 0; i < sent.size(); ++i) ASSERT_EQ(sent[i], expected(static_cast<int>(i))) << i;
}

// 정지 부근 path 깜빡임: active 재진입은 0.5s 연속 유효 후에만.
TEST(LateralController, PathFlickerDebounce) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    PathAvailability bad = replay_path();
    bad.usable_for_steering = false;
    double t = 1.0;
    auto step = [&](const PathAvailability &path) {
        VehicleCanState vehicle = ready_vehicle(t);
        const auto r = controller.update(path, replay_target(), vehicle, t, 0);
        t += 0.01;
        return r;
    };
    ASSERT_TRUE(step(replay_path()).active) << "처음 유효한 경로로 활성이 된다";
    ASSERT_FALSE(step(bad).active) << "경로가 무효가 되면 바로 비활성이 된다";
    int reactivated = 0;
    for (int i = 0; i < 20; ++i) reactivated += step(replay_path()).active ? 1 : 0;
    ASSERT_EQ(reactivated, 0) << "경로가 깜박여도 홀드 전에는 다시 활성이 되지 않는다";
    ASSERT_FALSE(step(bad).active) << "다음 끊김에서도 비활성";
    int active_after = 0;
    for (int i = 0; i < 60; ++i) active_after = step(replay_path()).active ? 1 : 0;
    ASSERT_EQ(active_after, 1) << "경로가 계속 유효하면 홀드 뒤 다시 활성이 된다";
}

// 아주 느릴 때 플래너가 계획 없이 조향할 수 있다고 하면(기억한 길, 또렷한 차선) 짧은 경로에도 쉬지 않고, 경로가
// 돌아와도 0.5초를 기다리지 않는다. 모델이 끊기면 그래도 막고, 서면 전처럼 정차로 쉰다.
TEST(LateralController, ATargetWithoutThePlanSteersThroughAShortPath) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    PathAvailability bad = replay_path();
    bad.usable_for_steering = false;
    bad.reach_m = 3.0f;
    double t = 1.0;
    float kph = 7.0f;
    const auto step = [&](const PathAvailability &path, bool without_plan) {
        VehicleCanState vehicle = ready_vehicle(t);
        vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = kph;
        vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = kph;
        LateralTarget target = replay_target();
        target.steers_without_plan = without_plan;
        const auto r = controller.update(path, target, vehicle, t, 0);
        t += 0.01;
        return r;
    };
    for (int i = 0; i < 50; ++i) ASSERT_TRUE(step(replay_path(), false).lat_active) << i;
    for (int i = 0; i < 50; ++i) {
        const LateralControlOutput r = step(bad, true);
        ASSERT_TRUE(r.lat_active && r.path_usable) << i;
        ASSERT_EQ(r.active_block, BlockReason::None) << i;
    }
    for (int i = 0; i < 5; ++i) ASSERT_TRUE(step(replay_path(), false).lat_active) << i;
    EXPECT_EQ(step(bad, false).active_block, BlockReason::PathInvalid);
    for (int i = 0; i < 60; ++i) step(bad, true);
    ASSERT_TRUE(step(bad, true).lat_active);
    PathAvailability lost = bad;
    lost.model_lost = true;
    EXPECT_EQ(step(lost, true).active_block, BlockReason::ModelLost);
    kph = 0.0f;
    LateralControlOutput r;
    for (int i = 0; i < 100; ++i) r = step(bad, false);
    EXPECT_EQ(r.active_block, BlockReason::Stopped);
    EXPECT_EQ(r.apply_torque, 0);
}

// 정차(path 무효)에서도 결합은 받아야 한다 — 조향만 쉰다.
TEST(LateralController, EngageAllowedWithUnavailablePath) {
    LateralControllerConfig config;
    LateralController controller(config);
    PathAvailability bad = replay_path();
    bad.usable_for_steering = false;
    VehicleCanState vehicle = ready_vehicle(1.0);
    vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = 0.0f;
    vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = 0.0f;
    vehicle.clu_button = 2;
    controller.update(bad, replay_target(), vehicle, 1.0, 0, panda_allows_control());
    vehicle.clu_button = 0;
    const auto engaged = controller.update(bad, replay_target(), vehicle, 1.01, 1, panda_allows_control());
    // 정차 중에는 경로가 없어도 결합을 받는다
    ASSERT_TRUE(engaged.engaged);
    ASSERT_FALSE(engaged.engage_rejected);
    // 정지 + path 무효는 오류가 아니라 대기 상태로 보고한다
    {
        // 경로 없는 정차는 오류가 아니라 정차로 알린다
        ASSERT_FALSE(engaged.active);
        ASSERT_EQ(engaged.active_block, BlockReason::Stopped);
    }
    // 대기 중에도 steer_req/스푸프는 유지(토크 0) — 정차 천이 부저 방지
    {
        // 사용 가능해질 때까지 steer_req를 토크 0으로 유지한다
        ASSERT_FALSE(engaged.frames.empty());
        ASSERT_TRUE(decode_lkas11(engaged.frames.front().data).steer_req);
        ASSERT_EQ(decode_lkas11(engaged.frames.front().data).steer_torque, 0);
    }
    // 주행 중 path 무효는 진짜 문제로 보고한다
    vehicle = ready_vehicle(1.02);
    vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = 60.0f;
    vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = 60.0f;
    const auto rolling = controller.update(bad, replay_target(), vehicle, 1.02, 2, panda_allows_control());
    // 주행 중 쓸 수 없는 경로는 path_invalid로 알린다
    ASSERT_FALSE(rolling.active);
    ASSERT_EQ(rolling.active_block, BlockReason::PathInvalid);
    // 결함은 가용성 대기보다 우선한다 (정차 중 문 열림 -> 즉시 해제)
    vehicle = ready_vehicle(1.03);
    vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = 0.0f;
    vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = 0.0f;
    vehicle.door_open = true;
    const auto door = controller.update(bad, replay_target(), vehicle, 1.03, 3, panda_allows_control());
    // 고장은 사용 가능 여부보다 우선하고 정차 중에도 바로 해제한다
    ASSERT_EQ(door.active_block, BlockReason::DoorOpen);
    ASSERT_FALSE(door.engaged);
}

// 신호 대기(정차, 경로 무효)에서도 SoftDisable 사유는 결합을 막는다. 앞선 사유가 Stopped(가용성 대기)라 예전에는
// 결합을 받아들인 뒤 3초 해제 예고로 풀었다(상류는 NO_ENTRY로 거부한다).
TEST(LateralController, SoftReasonRejectsEngageWhileStopped) {
    LateralControllerConfig config;
    LateralController controller(config);
    controller.set_calibration_status(CalibrationStatus::Uncalibrated);
    PathAvailability stopped_path = replay_path();
    stopped_path.usable_for_steering = false;
    VehicleCanState vehicle = ready_vehicle(1.0);
    vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph =
        0.0f;
    vehicle.clu_button = 2;
    controller.update(stopped_path, replay_target(), vehicle, 1.0, 0, panda_allows_control());
    vehicle.clu_button = 0;
    const auto stopped = controller.update(stopped_path, replay_target(), vehicle, 1.01, 1, panda_allows_control());
    EXPECT_EQ(stopped.active_block, BlockReason::CalibrationIncomplete) << "거부 알림은 정차가 아니라 보정";
    EXPECT_TRUE(stopped.engage_rejected) << "정차 중에도 보정 미완료면 결합하지 않는다";
    EXPECT_FALSE(stopped.engaged);
    const auto after = controller.update(stopped_path, replay_target(), vehicle, 1.02, 2, panda_allows_control());
    EXPECT_FALSE(after.engage_rejected) << "한 번만 거부한다";

    // 결합한 채 정차 중에 생기면 해제 예고이고, 이유는 정차가 아니라 보정이다
    LateralController engaged(config);
    engaged.set_calibration_status(CalibrationStatus::Calibrated);
    vehicle.clu_button = 2;
    engaged.update(stopped_path, replay_target(), vehicle, 1.0, 0, panda_allows_control());
    vehicle.clu_button = 0;
    ASSERT_TRUE(engaged.update(stopped_path, replay_target(), vehicle, 1.01, 1, panda_allows_control()).engaged);
    engaged.set_calibration_status(CalibrationStatus::Invalid);
    const auto warned = engaged.update(stopped_path, replay_target(), vehicle, 1.02, 2, panda_allows_control());
    EXPECT_TRUE(warned.engaged && warned.soft_disabling);
    EXPECT_EQ(warned.active_block, BlockReason::CalibrationInvalid);

    // Panda 허가를 기다리는 동안(SET 직후)에도 기다리지 않고 보정으로 거부한다. 거부는 한 번이다.
    LateralController waiting(config);
    waiting.set_calibration_status(CalibrationStatus::Uncalibrated);
    VehicleCanState moving = ready_vehicle(1.0);
    moving.clu_button = 2;
    waiting.update(replay_path(), replay_target(), moving, 1.0, 0, panda_without_controls());
    moving.clu_button = 0;
    int rejections = 0;
    for (int i = 1; i <= 150; ++i) {
        const double t = 1.0 + 0.01 * i;
        stamp_can_times(&moving, t);
        const auto r = waiting.update(replay_path(), replay_target(), moving, t, i, panda_without_controls());
        if (i == 1) {
            EXPECT_TRUE(r.engage_rejected);
            EXPECT_EQ(r.active_block, BlockReason::CalibrationIncomplete);
        }
        EXPECT_FALSE(r.engaged);
        rejections += r.engage_rejected ? 1 : 0;
    }
    EXPECT_EQ(rejections, 1);
}

// openpilot의 calibrationIncomplete/Recalibrating/Invalid 이벤트(SOFT_DISABLE + NO_ENTRY).
TEST(LateralController, CalibrationGatesEngageAndSoftDisables) {
    LateralControllerConfig config;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle(1.0);
    auto press_set = [&](double t) {
        vehicle = ready_vehicle(t);
        vehicle.clu_button = 2;
        controller.update(replay_path(), replay_target(), vehicle, t, 0, panda_allows_control());
        vehicle = ready_vehicle(t + 0.01);
        return controller.update(replay_path(), replay_target(), vehicle, t + 0.01, 1, panda_allows_control());
    };

    controller.set_calibration_status(CalibrationStatus::Uncalibrated);
    const auto rejected = press_set(1.0);
    EXPECT_TRUE(rejected.engage_rejected) << "보정 미완료면 결합을 거부한다";
    EXPECT_FALSE(rejected.engaged);
    EXPECT_EQ(rejected.active_block, BlockReason::CalibrationIncomplete);

    controller.set_calibration_status(CalibrationStatus::Calibrated);
    const auto engaged = press_set(2.0);
    ASSERT_TRUE(engaged.engaged && engaged.active);

    // 결합 중에는 경고를 띄운 채 조향을 이어 가고(3초 뒤 해제는 gtest_engagement), 보정이 돌아오면 그친다
    double t = 2.02;
    const auto tick = [&](CalibrationStatus status) {
        controller.set_calibration_status(status);
        vehicle = ready_vehicle(t += 0.01);
        return controller.update(replay_path(), replay_target(), vehicle, t, 2, panda_allows_control());
    };
    for (const auto &[status, reason] :
         {std::pair{CalibrationStatus::Recalibrating, BlockReason::CalibrationRecalibrating},
          std::pair{CalibrationStatus::Invalid, BlockReason::CalibrationInvalid}}) {
        const auto r = tick(status);
        EXPECT_TRUE(r.engaged && r.active && r.soft_disabling);
        EXPECT_EQ(r.active_block, reason);
    }
    const auto r = tick(CalibrationStatus::Calibrated);
    EXPECT_TRUE(r.engaged && r.active && !r.soft_disabling);
}

TEST(LateralController, ClipCurvatureReportsAccelLimit) {
    bool limited = true;
    clip_curvature(20.0f, 0.0f, 0.001f, 0.0f, &limited);
    EXPECT_FALSE(limited);
    // 저크 한계만 물면 limited가 아니다(상류 clip_curvature와 같음).
    clip_curvature(20.0f, 0.0f, 0.005f, 0.0f, &limited);
    EXPECT_FALSE(limited);
    // 횡가속 3.0 m/s² 한계(상류 MAX_LATERAL_ACCEL_NO_ROLL): 20 m/s에서 0.0075 1/m
    EXPECT_NEAR(clip_curvature(20.0f, 0.0074f, 0.0085f, 0.0f, &limited), 0.0075f, 1e-7f);
    EXPECT_TRUE(limited);
}

// 상류 get_curvature_from_plan: 0.3 s(MIN_STABLE_DELAY)보다 짧은 지연은 0.3 s 지점의 yaw를 지연 비율만큼
// 줄여 쓰므로, 결과가 0.3 s로 읽은 것과 같다(짧은 지연에서 2·ψ/(v·t)가 잡음을 키우지 않는다).
TEST(LateralController, ShortDelayReadsPlanAtMinStableDelay) {
    LateralTarget target = replay_target();
    for (int i = 0; i < kLateralControlN; ++i) {  // 곡률이 커지는 plan: ψ = 0.002·t²
        target.psis[i] = 0.002f * model_t_idx(i) * model_t_idx(i);
        target.curvatures[i] = 0.0f;
    }
    const float at_min = lag_adjusted_curvature(target, 20.0f, 0.0f, kMinStableDelayS);
    EXPECT_NEAR(lag_adjusted_curvature(target, 20.0f, 0.0f, 0.15f), at_min, 1e-7f);
    EXPECT_NEAR(lag_adjusted_curvature(target, 20.0f, 0.05f, 0.15f), at_min, 1e-7f)
        << "plan 나이를 더해도 0.3 s 미만이면 같다";
    EXPECT_GT(std::fabs(lag_adjusted_curvature(target, 20.0f, 0.0f, 0.5f) - at_min), 1e-6f)
        << "0.3 s 넘으면 그 지연에서 읽는다";
}

// openpilot steerSaturated: 목표 횡가속이 한계에 잘려 0.4초 넘게 포화이고, 실제가 목표의
// 1/1.2에 못 미치는 커브에서만 경고한다.
TEST(LateralController, SteerSaturatedWarnsWhenTurnExceedsLimit) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralTarget target = replay_target();
    for (int i = 0; i < kLateralControlN; ++i) {  // 20 m/s에서 횡가속 8 m/s² 요구
        target.curvatures[i] = 0.02f;
        target.psis[i] = 0.02f * 17.0f * model_t_idx(i);
    }
    // 실제 곡률은 상류처럼 조향각(차량 모델)에서 나온다.
    auto run = [&](float steering_angle_deg) {
        LateralController controller(config);
        LateralControlOutput r;
        bool warned = false;
        for (int tick = 0; tick < 400; ++tick) {
            const double t = 1.0 + 0.01 * tick;
            VehicleCanState vehicle = ready_vehicle(t);
            vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = 72.0f;
            vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = 72.0f;
            vehicle.cluster_speed_raw = 75.0f;
            vehicle.yaw_rate_valid = true;
            vehicle.steering_angle_deg = steering_angle_deg;
            r = controller.update(replay_path(), target, vehicle, t, tick);
            warned = warned || r.steer_saturated;
        }
        return warned;
    };
    EXPECT_TRUE(run(0.0f)) << "한계에 잘린 커브를 못 따라가면 경고한다";
    // 상류는 잘리기 전 모델 목표(action.desiredCurvature)와 비교한다. 조향각 30도면 20 m/s에서 횡가속이
    // 한계(3.0 m/s²)를 넘어도 plan 목표(8 m/s²)의 절반이라 경고한다.
    EXPECT_TRUE(run(30.0f)) << "잘린 목표가 아니라 plan 목표와 비교한다";
    // 조향각 60도면 plan 목표 가까이 돈다: 목표/실제 < 1.2 → 경고 없음
    EXPECT_FALSE(run(60.0f)) << "plan 목표를 따라가고 있으면 경고하지 않는다";
    EXPECT_FALSE(run(-60.0f)) << "크기로 비교한다(상류와 같음)";
}

// 컨트롤러 토크는 steer_torque_max(280, K7 MDPS가 LKAS 힘을 더 내지 않는 명령)에서 멈추고 포화도 거기서 본다.
// 384면 예전처럼 384까지 올라 포화가 그만큼(토크 레이트 3/틱) 늦다.
TEST(LateralController, TorqueAndSaturationStopAtSteerTorqueMax) {
    LateralTarget target = replay_target();
    for (int i = 0; i < kLateralControlN; ++i) {  // 20 m/s에서 횡가속 2.5 m/s²(3.0 한계 안)
        target.curvatures[i] = 0.00625f;
        target.psis[i] = 0.00625f * 17.0f * model_t_idx(i);
    }
    struct Run {
        int peak_desired = 0, peak_apply = 0, first_saturated_tick = -1;
    };
    const auto run = [&](int steer_torque_max) {
        LateralControllerConfig config;
        config.force_engaged = true;
        config.steering_params.steer_torque_max = steer_torque_max;
        LateralController controller(config);
        Run out;
        for (int tick = 0; tick < 300; ++tick) {
            const double t = 1.0 + 0.01 * tick;
            VehicleCanState vehicle = ready_vehicle(t);
            vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = 72.0f;
            vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = 72.0f;
            vehicle.cluster_speed_raw = 75.0f;
            vehicle.yaw_rate_valid = true;
            const LateralControlOutput r = controller.update(replay_path(), target, vehicle, t, tick);
            out.peak_desired = std::max(out.peak_desired, std::abs(r.desired_torque));
            out.peak_apply = std::max(out.peak_apply, std::abs(r.apply_torque));
            if (r.lat_saturated && out.first_saturated_tick < 0) out.first_saturated_tick = tick;
        }
        return out;
    };
    const Run capped = run(290);
    const Run old = run(384);
    EXPECT_EQ(capped.peak_desired, 290);
    EXPECT_EQ(capped.peak_apply, 290);
    EXPECT_EQ(old.peak_desired, 384);
    EXPECT_EQ(old.peak_apply, 384);
    ASSERT_GE(capped.first_saturated_tick, 0) << "290에 붙으면 포화다";
    ASSERT_GE(old.first_saturated_tick, 0);
    // 토크 레이트 3/틱이라 384까지 약 31틱 더 걸린다
    EXPECT_LE(capped.first_saturated_tick + 25, old.first_saturated_tick);
    EXPECT_EQ(LateralControllerConfig().steering_params.steer_torque_max, 280);
}

// steer_torque_max는 steering.json에서 읽고(웹 콘솔), 100~384로 자른다. 위 끝은 Panda 안전 한계다.
TEST(LateralController, SteerTorqueMaxIsReadAndClamped) {
    const std::string path = testing::TempDir() + "steer_torque_max.json";
    const std::pair<int, int> cases[] = {{384, 384}, {300, 300}, {500, 384}, {20, 100}};  // 쓴 값, 읽은 값
    for (const auto &[written, expected] : cases) {
        std::FILE *file = std::fopen(path.c_str(), "w");
        ASSERT_NE(file, nullptr);
        std::fprintf(file, "{\"steer_torque_max\": %d}\n", written);
        std::fclose(file);
        SteeringParams params;
        std::string error;
        ASSERT_TRUE(load_steering_params(path, &params, &error)) << error;
        EXPECT_EQ(params.steer_torque_max, expected) << written;
    }
    std::remove(path.c_str());
    ASSERT_EQ(kHyundaiSteerMax, 384) << "steering.json 범위의 위 끝(control_params.cc)을 Panda 한계와 같이 바꾼다";
}

// openpilot처럼 운전자가 핸들을 잡아도 요청 토크를 줄이지 않는다. 2026-09-27 고속도로 램프:
// 같은 방향으로 거들자 예전 1초 페이드가 토크를 0으로 만들었다. 운전자와 반대 방향 토크만
// panda와 같은 운전자 클램프가 줄인다.
TEST(LateralController, DriverTorqueDoesNotFadeRequest) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    LateralTarget target = replay_target();
    for (int i = 0; i < kLateralControlN; ++i) {
        target.curvatures[i] = -0.004f;
        target.psis[i] = -0.004f * 17.0f * model_t_idx(i);
    }
    LateralControlOutput r;
    for (int tick = 0; tick < 300; ++tick) {
        const double t = 1.0 + 0.01 * tick;
        VehicleCanState vehicle = ready_vehicle(t);
        vehicle.driver_torque = 300;  // 2초 넘게 170 위
        r = controller.update(replay_path(), target, vehicle, t, tick);
    }
    ASSERT_TRUE(r.active && r.steering_pressed);
    EXPECT_EQ(r.desired_torque, static_cast<int>(std::lround(r.normalized_output * 384.0f)))
        << "요청 토크는 컨트롤러 출력 그대로다";
    EXPECT_GT(std::abs(r.desired_torque), 20) << "커브 요청이 남아 있다";
}

TEST(LateralController, FixedMaxCurvature) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle();
    vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = 3.6f;
    vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = 3.6f;
    vehicle.cluster_speed_raw = 3.6f;

    LateralTarget target = replay_target();
    for (int i = 0; i < kLateralControlN; ++i) {
        target.curvatures[i] = 0.5f;
        target.psis[i] = 0.23f;
    }
    // 틱당 변화율 제한이 걸리므로 한 번에 상한까지 뛰지 않는다. 1 m/s에서
    // 창은 5/(1*1)*0.01 = 0.05 1/m 다.
    const auto first = controller.update(replay_path(), target, vehicle, 1.0, 0);
    // 첫 틱은 한계로 뛰지 않고 횡저크 한 스텝만 움직인다
    ASSERT_TRUE(first.active);
    ASSERT_NEAR(first.desired_curvature, 0.05f, 1e-6f);
    LateralControlOutput result = first;
    for (int tick = 1; tick < 40; ++tick)
        result = controller.update(replay_path(), target, vehicle, 1.0 + 0.01 * tick, tick);
    ASSERT_NEAR(result.desired_curvature, 0.2f, 1e-6f) << "최대 곡률은 openpilot의 0.2 1/m 고정";
}

TEST(LateralController, RuntimeParamsApplyImmediately) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle();
    vehicle.cluster_speed_raw = 72.0f;

    const auto active = controller.update(replay_path(), replay_target(), vehicle, 1.0, 0);
    ASSERT_TRUE(active.active) << "런타임 파라미터 검사는 활성 상태에서 시작한다";

    SteeringParams steering = config.steering_params;
    steering.enabled = false;
    controller.update_params(steering);
    const auto disabled = controller.update(replay_path(), replay_target(), vehicle, 1.01, 1);
    // 런타임 조향 파라미터는 다음 제어 틱에 적용된다
    ASSERT_FALSE(disabled.active);
    ASSERT_EQ(disabled.active_block, BlockReason::ControllerDisabled);

    steering.enabled = true;
    controller.update_params(steering);
    const auto resumed = controller.update(replay_path(), replay_target(), vehicle, 1.02, 2);
    ASSERT_TRUE(resumed.active) << "런타임 파라미터를 바꿔도 컨트롤러 동작이 이어진다";
}

TEST(LateralController, LkasHudStateStability) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle();
    vehicle.cluster_speed_raw = 0.0f;  // 클러스터 속도 없음

    const auto active = controller.update(replay_path(), replay_target(), vehicle, 1.0, 0);
    // 활성 상태의 HUD 프레임
    ASSERT_TRUE(active.active);
    ASSERT_FALSE(active.frames.empty());
    ASSERT_EQ(decode_lkas11(active.frames.front().data).ldws_sys_state, 3);

    // 클러스터는 sys_state 천이마다 부저를 울리므로, sys_state는 active가
    // 아니라 결합(engaged)만 따른다. enable/disable에서만 천이가 생긴다.
    LateralTarget invalid_target = replay_target();
    invalid_target.mpc_solution_valid = false;
    const auto inactive = controller.update(replay_path(), invalid_target, vehicle, 2.5, 2);
    // 비활성 상태의 HUD 프레임
    ASSERT_FALSE(inactive.active);
    ASSERT_FALSE(inactive.frames.empty());
    ASSERT_EQ(decode_lkas11(inactive.frames.front().data).ldws_sys_state, 3)
        << "결합 중 비활성이어도 부저가 울리지 않게 sys_state를 유지한다";
}

TEST(LateralController, PandaGateAndHandoff) {
    LateralControllerConfig config;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle();
    vehicle.cluster_speed_raw = 0.0f;  // 클러스터 속도 없음

    vehicle.clu_button = 2;
    const auto set_press = controller.update(replay_path(), replay_target(), vehicle, 1.0, 0, panda_allows_control());
    ASSERT_FALSE(set_press.engaged) << "SET은 떼기 전에 결합하지 않는다";

    vehicle.clu_button = 0;
    const auto panda_blocked =
        controller.update(replay_path(), replay_target(), vehicle, 1.01, 1, panda_without_controls());
    // Panda controls 게이트
    ASSERT_TRUE(panda_blocked.engaged);
    ASSERT_FALSE(panda_blocked.active);
    ASSERT_EQ(panda_blocked.active_block, BlockReason::PandaControlsOff);
    ASSERT_FALSE(panda_blocked.engage_rejected) << "Panda controls 핸드셰이크 대기 중에도 유효한 SET을 거부하지 않는다";
    // Panda 불일치 중에도 토크 0 대체 스트림을 계속 보낸다
    ASSERT_TRUE(panda_blocked.should_send);
    ASSERT_FALSE(panda_blocked.frames.empty());
    const HyundaiLkas11Values zero_lkas = decode_lkas11(panda_blocked.frames.front().data);
    // Panda controls가 꺼져 있으면 LKAS 토크 0
    ASSERT_EQ(zero_lkas.steer_torque, 0);
    ASSERT_FALSE(zero_lkas.steer_req);

    LateralController deferred_static_controller(config);
    // t=12 시점 검사이므로 차량 데이터도 신선해야 한다(낡으면 stale이 우선).
    VehicleCanState deferred_vehicle = ready_vehicle(12.0);
    deferred_vehicle.wheel_speed_fl_kph = deferred_vehicle.wheel_speed_fr_kph = 60.0f;
    deferred_vehicle.wheel_speed_rl_kph = deferred_vehicle.wheel_speed_rr_kph = 60.0f;
    deferred_vehicle.clu_button = 2;
    deferred_static_controller.update(replay_path(), replay_target(), deferred_vehicle, 12.0, 0,
                                      panda_allows_control());
    deferred_vehicle.clu_button = 0;
    deferred_static_controller.update(replay_path(), replay_target(), deferred_vehicle, 12.01, 1,
                                      panda_without_controls());
    LateralTarget deferred_invalid_target = replay_target();
    deferred_invalid_target.mpc_solution_valid = false;
    const auto deferred_static = deferred_static_controller.update(replay_path(), deferred_invalid_target,
                                                                   deferred_vehicle, 12.02, 2, panda_allows_control());
    // Panda가 회복되면 정적 결합 게이트를 다시 본다
    ASSERT_FALSE(deferred_static.engaged);
    ASSERT_TRUE(deferred_static.engage_rejected);
    ASSERT_EQ(deferred_static.active_block, BlockReason::LateralPlanInvalid);

    const auto active = controller.update(replay_path(), replay_target(), vehicle, 1.02, 2, panda_allows_control());
    // Panda controls가 켜지면 활성이 된다
    ASSERT_TRUE(active.engaged);
    ASSERT_TRUE(active.active);

    vehicle.clu_button = 4;
    const auto cancel = controller.update(replay_path(), replay_target(), vehicle, 1.03, 3, panda_without_controls());
    // CANCEL을 누르면 토크 0 프레임 인계를 시작한다
    ASSERT_FALSE(cancel.engaged);
    ASSERT_TRUE(cancel.should_send);
    const auto release_tail =
        controller.update(replay_path(), replay_target(), vehicle, 4.02, 302, panda_without_controls());
    ASSERT_TRUE(release_tail.should_send) << "인계는 3000 ms 이어진다";
    const auto stock_handoff =
        controller.update(replay_path(), replay_target(), vehicle, 4.04, 304, panda_without_controls());
    ASSERT_FALSE(stock_handoff.should_send) << "인계는 3000 ms 뒤 멈춘다";

    vehicle.lkas11_seed[4] = 9U << 4;
    stamp_can_times(&vehicle, 4.05);
    vehicle.clu_button = 2;
    controller.update(replay_path(), replay_target(), vehicle, 4.05, 305, panda_allows_control());
    vehicle.clu_button = 0;
    const auto reengaged =
        controller.update(replay_path(), replay_target(), vehicle, 4.06, 306, panda_allows_control());
    // 인계 뒤 다시 결합
    ASSERT_TRUE(reengaged.active);
    ASSERT_FALSE(reengaged.frames.empty());
    ASSERT_EQ(decode_lkas11(reengaged.frames.front().data).msg_count, 10)
        << "다시 결합하면 순정 카메라의 LKAS 카운터에서 이어간다";
    const auto next = controller.update(replay_path(), replay_target(), vehicle, 4.07, 307, panda_allows_control());
    ASSERT_EQ(decode_lkas11(next.frames.front().data).msg_count, 11) << "프레임마다 하나씩 는다";

    LateralController rejected_controller(config);
    VehicleCanState rejected_vehicle = ready_vehicle();
    rejected_vehicle.clu_button = 2;
    rejected_controller.update(replay_path(), replay_target(), rejected_vehicle, 1.0, 0, panda_allows_control());
    rejected_vehicle.clu_button = 0;
    LateralTarget invalid_target = replay_target();
    invalid_target.mpc_solution_valid = false;
    const auto rejected =
        rejected_controller.update(replay_path(), invalid_target, rejected_vehicle, 1.01, 1, panda_allows_control());
    // 정적 결합 게이트는 결합 상태를 남기지 않고 거부한다
    ASSERT_FALSE(rejected.engaged);
    ASSERT_TRUE(rejected.engage_rejected);
    ASSERT_EQ(rejected.active_block, BlockReason::LateralPlanInvalid);
}

// 시동 직후 첫 결합: Panda health 가 아직 없고 안전벨트/기어가 막고 있을 때.
// 실차(2026-09-12)에서 결합 톤이 울린 뒤 해제되고, 두 번째 시도부터만
// 거절음이 났다. 하드 결함이 panda_not_ready 뒤로 밀려 가려졌기 때문이다.
TEST(LateralController, ColdStartEngageReportsHardBlock) {
    const auto cold_start_attempt = [](bool panda_ready, bool seatbelt_unlatched, int gear) {
        LateralControllerConfig config;
        LateralController controller(config);
        VehicleCanState vehicle = ready_vehicle();
        vehicle.seatbelt_unlatched = seatbelt_unlatched;
        vehicle.gear = gear;
        PandaGateOutput panda;
        panda.ready = panda.controls_allowed = panda_ready;
        vehicle.clu_button = 2;
        controller.update(replay_path(), replay_target(), vehicle, 1.0, 0, panda);
        vehicle.clu_button = 0;
        return controller.update(replay_path(), replay_target(), vehicle, 1.01, 1, panda);
    };

    const auto belt = cold_start_attempt(false, true, 5);
    // 시동 직후 안전벨트 미착용 SET은 panda를 기다리지 않고 안전벨트를 알린다
    ASSERT_FALSE(belt.engaged);
    ASSERT_TRUE(belt.engage_rejected);
    ASSERT_EQ(belt.active_block, BlockReason::SeatbeltUnlatched);

    const auto gear = cold_start_attempt(false, false, 0);
    // 시동 직후 D가 아닌 SET은 panda를 기다리지 않고 기어를 알린다
    ASSERT_FALSE(gear.engaged);
    ASSERT_TRUE(gear.engage_rejected);
    ASSERT_EQ(gear.active_block, BlockReason::GearNotDrive);

    // 차량이 정상이면 Panda 핸드셰이크 유예는 그대로 살아 있어야 한다.
    const auto handshake = cold_start_attempt(false, false, 5);
    // 시동 직후 차가 정상이면 SET은 panda 핸드셰이크를 기다린다
    ASSERT_TRUE(handshake.engaged);
    ASSERT_FALSE(handshake.engage_rejected);
    ASSERT_EQ(handshake.active_block, BlockReason::PandaNotReady);
}

// 2026-09-24 실차: 663 ms 멈춤 뒤 NaN 속도가 좌측 최대 곡률을 심어 재활성 때 32° 조향했다.
TEST(LateralController, StaleSpeedKeepsCurvature) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    const LateralTarget target = replay_target();
    float before = 0.0f;
    for (int i = 0; i < 20; ++i) {
        const double t = 1.0 + 0.01 * i;
        before = controller.update(replay_path(), target, ready_vehicle(t), t, i).desired_curvature;
    }
    const LateralControlOutput stale = controller.update(replay_path(), target, ready_vehicle(1.19), 1.9, 20);
    ASSERT_EQ(stale.active_block, BlockReason::VehicleStateStale) << "휠 속도가 시한보다 오래됐다";
    ASSERT_EQ(stale.desired_curvature, before) << "속도가 낡으면 마지막 목표 곡률을 유지한다";
    const LateralControlOutput back = controller.update(replay_path(), target, ready_vehicle(1.91), 1.91, 21);
    const float step = kMaxLateralJerk / (60.0f / 3.6f * 60.0f / 3.6f) * kCurvatureRateWindowS;
    ASSERT_NEAR(back.desired_curvature, before, step * 1.001f) << "회복하면 멈추기 전 곡률에서 이어간다";
}

// 보드는 JSON을 읽고 재생·테스트는 기본값을 쓴다. 둘이 갈리면 재생 대조가 보드를 대변하지 못한다.
TEST(LateralController, SteeringJsonMatchesDefaults) {
    SteeringParams json, defaults;
    std::string error;
    ASSERT_TRUE(load_steering_params("params/steering.json", &json, &error)) << "steering.json 읽기";
    // 파일에서 읽는 모든 키가 코드 기본값과 같다
    EXPECT_EQ(first_steering_param_difference(json, defaults), "") << "steering.json과 기본값이 다른 키";
}

// 새 계획(촬영 시각이 바뀐 것)이 오면 목표 곡률은 다섯 틱(50 ms) 동안 직전 계획이 내는 값에서 틱마다 1/5씩 새 계획의
// 값으로 간다. 그 뒤와 같은 계획이 이어지는 동안은 섞지 않는다. 기대값은 같은 입력에 한 계획만 받은 컨트롤러 둘(촬영
// 시각이 바뀌지 않아 섞지 않는다)의 같은 틱 값이다. 계획 사이 차이는 곡률 변화율 한계보다 작다.
TEST(LateralController, NewPlanIsBlendedInOverFiveTicks) {
    const auto plan = [](float scale, uint64_t capture_ns) {
        LateralTarget target = replay_target();
        for (int i = 0; i < kLateralControlN; ++i) {
            target.psis[i] *= scale;
            target.curvatures[i] *= scale;
        }
        target.capture_timestamp_ns = capture_ns;
        return target;
    };
    const LateralTarget a = plan(1.0f, 1'000'000'000ULL);
    const LateralTarget b = plan(1.25f, 1'050'000'000ULL);
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController blended(config), only_a(config), only_b(config);
    double t = 1.0;
    for (int frame = 0; frame < 110; ++frame, t += 0.01) {
        const VehicleCanState vehicle = ready_vehicle(t);
        const bool switched = frame >= 100;
        const LateralControlOutput result = blended.update(replay_path(), switched ? b : a, vehicle, t, frame);
        const float from = only_a.update(replay_path(), a, vehicle, t, frame).desired_curvature;
        const float to = only_b.update(replay_path(), b, vehicle, t, frame).desired_curvature;
        if (switched) {
            ASSERT_TRUE(result.lat_active);
            ASSERT_GT(std::fabs(to - from), 1e-4f) << "두 계획의 목표 곡률이 다르다";
        }
        const float weight = switched ? std::min(1.0f, static_cast<float>(frame - 99) / 5.0f) : 0.0f;
        EXPECT_NEAR(result.desired_curvature, from + weight * (to - from), 1e-6f) << "frame " << frame;
    }
}

// 읽기 앞섬: 모델 경로에는 어느 속도에서나 다 더하고, 차선 경로에는 50 km/h에서 더하기 시작해 80 km/h에서 다 더한다.
// 컨트롤러는 계획마다 제 경로의 앞섬으로 읽는다: 차선 경로가 모델 경로로 바뀌면 목표 곡률은 두 값 사이를 5틱에 옮긴다.
// 두 경로를 섞은 계획(그 사이를 오가는 동안, Laneless 모드의 왼쪽 포켓)에는 앞섬도 그 몫대로 섞는다.
TEST(LateralController, PathReadLeadGrowsWithSpeedOnTheLanePath) {
    LateralTarget model_path, lane_path, mixed;
    model_path.model_path_share = 1.0f;
    EXPECT_NEAR(path_read_lead(model_path, 30.0f / 3.6f, 0.2f), 0.2f, 1e-6f);
    EXPECT_NEAR(path_read_lead(lane_path, 50.0f / 3.6f, 0.2f), 0.0f, 1e-6f);
    EXPECT_NEAR(path_read_lead(lane_path, 65.0f / 3.6f, 0.2f), 0.1f, 1e-6f);
    EXPECT_NEAR(path_read_lead(lane_path, 80.0f / 3.6f, 0.2f), 0.2f, 1e-6f);
    mixed.model_path_share = 0.75f;
    EXPECT_NEAR(path_read_lead(mixed, 50.0f / 3.6f, 0.2f), 0.15f, 1e-6f);
    EXPECT_NEAR(path_read_lead(mixed, 65.0f / 3.6f, 0.2f), 0.175f, 1e-6f);

    LateralTarget lane = replay_target();
    for (int i = 0; i < kLateralControlN; ++i) {  // 곡률이 커지는 plan: ψ = 0.002·t²
        lane.psis[i] = 0.002f * model_t_idx(i) * model_t_idx(i);
        lane.curvatures[i] = 0.0f;
    }
    LateralTarget model = lane;
    model.uses_model_path = true;
    model.model_path_share = 1.0f;
    model.capture_timestamp_ns += 1;  // 새 계획
    LateralControllerConfig config;
    config.force_engaged = true;
    config.steering_params.path_read_lead_s = 0.3f;
    LateralController controller(config);
    const float v = 60.0f / 3.6f, delay = controller.plan_delay_s();
    const float from = lag_adjusted_curvature(lane, v, 0.0f, delay + 0.1f);  // 60 km/h에서는 앞섬의 1/3
    const float to = lag_adjusted_curvature(model, v, 0.0f, delay + 0.3f);
    double t = 1.0;
    for (int frame = 0; frame < 110; ++frame, t += 0.01) {
        const LateralTarget &plan = frame < 100 ? lane : model;
        const float desired = controller.update(replay_path(), plan, ready_vehicle(t), t, frame).desired_curvature;
        if (frame < 99) continue;
        const float weight = std::min(1.0f, static_cast<float>(frame - 99) / 5.0f);
        EXPECT_NEAR(desired, from + weight * (to - from), 1e-6f) << "frame " << frame;
    }
}

// 저속 평활 시험: kph에서 계획 a로 3초 조향한 뒤(평활이 가라앉는다) b(새 계획)로 바꾼 0.6초의 목표 곡률(틱마다)과,
// 같은 틱에 한 계획만 받은 컨트롤러 둘의 값으로 낸 평활 전 명령(5틱에 섞는 값, NewPlanIsBlendedInOverFiveTicks).
struct PlanSwitchRun {
    std::vector<float> desired, plain;
    float before = 0.0f;  // 바꾸기 직전 틱의 목표 곡률
};
PlanSwitchRun run_plan_switch(float kph, const LateralTarget &a, const LateralTarget &b) {
    constexpr int kSwitchFrame = 300;
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController switched(config), only_a(config), only_b(config);
    PlanSwitchRun run;
    double now = 1.0;
    for (int frame = 0; frame < kSwitchFrame + 60; ++frame, now += 0.01) {
        VehicleCanState vehicle = ready_vehicle(now);
        vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = kph;
        vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = kph;
        const float desired =
            switched.update(replay_path(), frame < kSwitchFrame ? a : b, vehicle, now, frame).desired_curvature;
        const float from = only_a.update(replay_path(), a, vehicle, now, frame).desired_curvature;
        const float to = only_b.update(replay_path(), b, vehicle, now, frame).desired_curvature;
        if (frame < kSwitchFrame) {
            run.before = desired;
            continue;
        }
        const float weight = std::min(1.0f, static_cast<float>(frame - kSwitchFrame + 1) / 5.0f);
        run.desired.push_back(desired);
        run.plain.push_back(from + weight * (to - from));
    }
    return run;
}

// 모델 경로 계획(방향각이 시간에 비례: 곡률 curvature를 speed_kph에서 내는 직진 보정 또는 회전)
LateralTarget model_path_target(float curvature, float speed_kph, uint64_t capture_ns) {
    LateralTarget target = replay_target();
    target.uses_model_path = true;
    target.model_path_share = 1.0f;
    target.capture_timestamp_ns = capture_ns;
    for (int i = 0; i < kLateralControlN; ++i) {
        target.psis[i] = curvature * (speed_kph / 3.6f) * model_t_idx(i);
        target.curvatures[i] = curvature;
    }
    return target;
}

// 모델 경로의 저속 명령은 1차 저역통과를 지난다: 시정수는 20 km/h까지 0.25초에서 30 km/h의 0으로, 또 명령과 직전 출력
// 중 큰 쪽의 곡률이 0.006에서 0.015 /m로 갈 때 0으로 줄어든다. 직진 보정, 좌우 회전 진입, 회전 탈출이 이 규칙과 같다.
TEST(LateralController, SlowModelPathCommandIsLowPassed) {
    const std::pair<float, float> switches[] = {
        {0.001f, 0.003f}, {0.007f, 0.011f}, {-0.007f, -0.011f}, {0.011f, 0.007f}};
    for (const float kph : {15.0f, 27.0f}) {
        for (const auto &[a, b] : switches) {
            const PlanSwitchRun run = run_plan_switch(kph, model_path_target(a, kph, 1'000'000'000ULL),
                                                      model_path_target(b, kph, 1'050'000'000ULL));
            ASSERT_NEAR(run.plain.back(), b, 1e-3f) << kph << " km/h";
            float expected = run.before;
            for (size_t i = 0; i < run.desired.size(); ++i) {
                const float curvature = std::max(std::fabs(run.plain[i]), std::fabs(expected));
                const float time_constant =
                    0.25f * (kph < 20.0f ? 1.0f : 0.3f) * std::clamp((0.015f - curvature) / 0.009f, 0.0f, 1.0f);
                expected += 0.01f / (time_constant + 0.01f) * (run.plain[i] - expected);
                EXPECT_NEAR(run.desired[i], expected, 2e-6f) << kph << " km/h " << a << " -> " << b << " tick " << i;
            }
        }
    }
}

// 평활은 그 밖의 명령을 바꾸지 않는다: 30 km/h 위, 회전(곡률 0.015 /m 위), 차선 경로.
TEST(LateralController, SlowModelPathSmoothingLeavesOtherCommandsAlone) {
    const auto same_as_plain = [](float kph, const LateralTarget &a, const LateralTarget &b) {
        const PlanSwitchRun run = run_plan_switch(kph, a, b);
        float worst = 0.0f;
        for (size_t i = 0; i < run.desired.size(); ++i)
            worst = std::max(worst, std::fabs(run.desired[i] - run.plain[i]));
        return worst;
    };
    const uint64_t t0 = 1'000'000'000ULL, t1 = 1'050'000'000ULL;
    EXPECT_GT(same_as_plain(15.0f, model_path_target(0.001f, 15.0f, t0), model_path_target(0.003f, 15.0f, t1)), 1e-3f)
        << "15 km/h 모델 경로의 작은 명령은 평활한다";
    EXPECT_LT(same_as_plain(40.0f, model_path_target(0.001f, 40.0f, t0), model_path_target(0.003f, 40.0f, t1)), 1e-6f)
        << "30 km/h 위";
    EXPECT_LT(same_as_plain(15.0f, model_path_target(0.02f, 15.0f, t0), model_path_target(0.022f, 15.0f, t1)), 1e-6f)
        << "회전";
    LateralTarget lane_a = model_path_target(0.001f, 15.0f, t0), lane_b = model_path_target(0.003f, 15.0f, t1);
    lane_a.uses_model_path = lane_b.uses_model_path = false;
    EXPECT_LT(same_as_plain(15.0f, lane_a, lane_b), 1e-6f) << "차선 경로";
}

// 평활하지 않는 틱에는 직전 출력이 명령을 따라간다: 차선 경로로 0.5초 간 뒤 모델 경로로 돌아오면 그때의 명령에서 이어
// 가고, 0.5초 전 모델 경로의 값으로 끌려가지 않는다.
TEST(LateralController, SlowModelPathSmoothingContinuesFromTheLastCommand) {
    const float kph = 15.0f;
    const LateralTarget before = model_path_target(0.001f, kph, 1'000'000'000ULL);
    LateralTarget lane = model_path_target(0.004f, kph, 2'000'000'000ULL);
    lane.uses_model_path = false;
    const LateralTarget after = model_path_target(0.004f, kph, 2'500'000'000ULL);
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    double now = 1.0;
    for (int frame = 0; frame < 160; ++frame, now += 0.01) {
        VehicleCanState vehicle = ready_vehicle(now);
        vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = kph;
        vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = kph;
        const LateralTarget &plan = frame < 100 ? before : frame < 150 ? lane : after;
        const float desired = controller.update(replay_path(), plan, vehicle, now, frame).desired_curvature;
        if (frame >= 149) {
            EXPECT_NEAR(desired, 0.004f, 1e-4f) << "frame " << frame;
        }
    }
}

// 조향을 쉬는 동안의 출력은 핸들의 실제 곡률이다. 다시 시작하면(프레임 100) 토크 제어기가 오차를 쓰지 않는 0.3초 동안은
// 거르지 않아, 곧 비교 대상이 되는 요청이 그 곡률에 머물지 않는다. 그 뒤에는 다시 거른다.
TEST(LateralController, SlowModelPathSmoothingWaitsAfterAPause) {
    const float kph = 15.0f;
    const LateralTarget resumed = model_path_target(0.001f, kph, 1'000'000'000ULL);
    const LateralTarget waiting = model_path_target(0.003f, kph, 1'050'000'000ULL);
    const LateralTarget after = model_path_target(0.001f, kph, 1'100'000'000ULL);
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    std::vector<float> desired;
    double now = 1.0;
    for (int frame = 0; frame < 150; ++frame, now += 0.01) {
        VehicleCanState vehicle = ready_vehicle(now);
        vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = kph;
        vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = kph;
        vehicle.steering_angle_deg = 30.0f;
        vehicle.steer_fault_temporary = frame >= 50 && frame < 100;
        const LateralTarget &plan = frame < 122 ? resumed : frame < 140 ? waiting : after;
        desired.push_back(controller.update(replay_path(), plan, vehicle, now, frame).desired_curvature);
    }
    EXPECT_GT(std::fabs(desired[99]), 0.008f) << "쉬는 동안은 실제 곡률";
    EXPECT_NEAR(desired[110], 0.001f, 2e-4f) << "핸들의 곡률에 머물지 않는다";
    EXPECT_NEAR(desired[127], 0.003f, 2e-4f) << "0.3초 안에 바뀐 계획은 거르지 않는다";
    EXPECT_GT(desired[145], 0.0025f) << "0.3초 뒤에 바뀐 계획은 거른다";
}

// MPC가 무효인 계획은 조향을 막는다(LateralPlanInvalid). 다음 계획으로 조향을 다시 시작할 때 그 계획에서 섞어 오지
// 않는다: 무효 계획의 곡률만 다른 두 컨트롤러의 출력이 같다. 한쪽 무효 계획은 반대쪽으로 굽어, 섞으면 곡률 변화율
// 한계 안에서도 다시 시작하는 방향이 갈린다.
TEST(LateralController, InvalidMpcPlanIsNotBlendedFrom) {
    const auto plan = [](float scale, uint64_t capture_ns, bool mpc_valid) {
        LateralTarget target = replay_target();
        for (int i = 0; i < kLateralControlN; ++i) {
            target.psis[i] *= scale;
            target.curvatures[i] *= scale;
        }
        target.capture_timestamp_ns = capture_ns;
        target.mpc_solution_valid = mpc_valid;
        return target;
    };
    const LateralTarget before = plan(1.0f, 1'000'000'000ULL, true);
    const LateralTarget invalid_a = plan(1.0f, 1'050'000'000ULL, false);
    const LateralTarget invalid_b = plan(-12.5f, 1'050'000'000ULL, false);
    const LateralTarget after = plan(1.25f, 1'100'000'000ULL, true);
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController a(config), b(config);
    double t = 1.0;
    int active_after = 0;
    for (int frame = 0; frame < 120; ++frame, t += 0.01) {
        const VehicleCanState vehicle = ready_vehicle(t);
        const bool invalid = frame >= 100 && frame < 105;
        const LateralTarget &first = frame < 100 ? before : invalid ? invalid_a : after;
        const LateralTarget &second = frame < 100 ? before : invalid ? invalid_b : after;
        const LateralControlOutput ra = a.update(replay_path(), first, vehicle, t, frame);
        const LateralControlOutput rb = b.update(replay_path(), second, vehicle, t, frame);
        if (invalid) ASSERT_FALSE(ra.lat_active);
        if (frame >= 105 && ra.lat_active) ++active_after;
        ASSERT_NEAR(ra.desired_curvature, rb.desired_curvature, 1e-7f) << "frame " << frame;
    }
    EXPECT_GE(active_after, 10) << "조향을 다시 시작한다";
}

TEST(LateralController, InactiveDesiredTracksActual) {
    LateralControllerConfig config;
    config.force_engaged = true;
    config.steering_params.angle_offset_deg = 0.0f;
    LateralController controller(config);
    const float v = 60.0f / 3.6f;
    const float step = kMaxLateralJerk / (v * v) * kCurvatureRateWindowS;
    PathAvailability blocked = replay_path();
    blocked.usable_for_steering = false;
    LateralControlOutput r;
    int tick = 0;
    const auto step_once = [&](const PathAvailability &path) {
        const double t = 1.0 + 0.01 * tick;
        VehicleCanState vehicle = ready_vehicle(t);
        vehicle.steering_angle_deg = 10.0f;
        r = controller.update(path, replay_target(), vehicle, t, tick++);
    };
    for (int i = 0; i < 100; ++i) step_once(blocked);
    // 비활성 동안 목표 곡률은 실제 곡률에 자리 잡는다
    ASSERT_FALSE(r.active);
    ASSERT_NEAR(r.desired_curvature, r.actual_curvature, 1e-6f);
    float previous = r.desired_curvature;
    while (!r.active && tick < 300) {
        previous = r.desired_curvature;
        step_once(replay_path());
    }
    ASSERT_TRUE(r.active) << "경로 디바운스가 풀린다";
    // 다시 활성이 되면 plan이 아니라 실제 곡률에서 출발한다
    ASSERT_NEAR(r.desired_curvature, previous, step * 1.001f);
    ASSERT_GT(std::fabs(r.desired_curvature - replay_target().curvatures[0]), 10.0f * step);
}

// 운전자가 85도 넘게 돌려 넘겨받은 회전(steering pressed)에서는 요청을 끈 뒤 핸들이 15도 아래로
// 오고 손을 뗄 때까지 끈 채로 둔다(carrotpilot 해제 조건). 빠져나오며 펴는 핸들을 밀지 않는다.
// 운전자가 손대지 않은 체류는 85도 아래로 오면 바로 다시 켠다(LargeAngleFaultAvoidance).
TEST(LateralController, DriverTakeoverHoldsUntilCentered) {
    LateralControllerConfig config;
    config.force_engaged = true;
    LateralController controller(config);
    VehicleCanState vehicle = ready_vehicle();
    int frame = 0;
    auto step = [&](float angle, int driver_torque) {
        vehicle.steering_angle_deg = angle;
        vehicle.driver_torque = driver_torque;
        const int f = frame++;
        stamp_can_times(&vehicle, 1.0 + f * 0.01);
        return controller.update(replay_path(), replay_target(), vehicle, 1.0 + f * 0.01, f);
    };
    auto steer_req = [](const LateralControlOutput &r) {
        EXPECT_FALSE(r.frames.empty()) << "LKAS11을 보낸다";
        return !r.frames.empty() && decode_lkas11(r.frames.front().data).steer_req;
    };

    LateralControlOutput result;
    for (int i = 0; i < 100; ++i) result = step(20.0f, 0);
    ASSERT_TRUE(steer_req(result));
    for (int i = 0; i < kFaultAngleFrames + 20; ++i) result = step(150.0f, 300);
    // 운전자가 150도까지 감아 85도 위에 머물면 89번째 프레임에 요청을 끈다
    ASSERT_TRUE(result.large_angle_hold) << "HUD: 15도 아래에서 손을 떼야 다시 조향";
    ASSERT_FALSE(steer_req(result));
    for (int i = 0; i < 50; ++i) ASSERT_FALSE(steer_req(step(60.0f, 300))) << "잡고 펴는 중 " << i;
    for (int i = 0; i < 50; ++i) ASSERT_FALSE(steer_req(step(16.0f, 0))) << "손을 뗐지만 15도 위 " << i;
    for (int i = 0; i < 20; ++i) ASSERT_FALSE(steer_req(step(30.0f, 300))) << "다시 잡음 " << i;
    for (int i = 0; i < 50; ++i) ASSERT_FALSE(steer_req(step(14.0f, 300))) << "15도 아래지만 잡고 있음 " << i;
    int released = -1;
    for (int i = 0; i < 20 && released < 0; ++i) {
        result = step(14.0f, 0);
        if (steer_req(result)) released = i;
    }
    // 15도 아래에서 손을 떼면(조향 감지 디바운스 뒤) 다시 켜고 토크는 0부터 올린다
    ASSERT_GE(released, 0);
    ASSERT_TRUE(result.active);
    ASSERT_FALSE(result.large_angle_hold);
    ASSERT_LE(std::abs(result.apply_torque), kHyundaiSteerDeltaUp);
    // 넘겨받은 기억도 함께 지운다: 다음 큰 회전에서는 처음부터 세어 120 ms만 끊는다
    for (int i = 1; i < 200; ++i) {
        result = step(100.0f, 0);
        ASSERT_FALSE(result.large_angle_hold) << i;
        ASSERT_FALSE(result.large_angle_rest && i < kFaultAngleFrames) << i;
    }
}

// 운전자가 넘겨받은 회전의 기억은 해제하면(차량 상태든 CANCEL이든) 지운다: 다시 결합하면 15도 위에서도 바로 조향한다.
TEST(LateralController, DisengagingForgetsTheTakeover) {
    LateralController controller{LateralControllerConfig{}};
    VehicleCanState vehicle = ready_vehicle();
    int frame = 0;
    const auto step = [&](float angle, int driver_torque = 0) {
        vehicle.steering_angle_deg = angle;
        vehicle.driver_torque = driver_torque;
        const int f = frame++;
        stamp_can_times(&vehicle, 1.0 + f * 0.01);
        return controller.update(replay_path(), replay_target(), vehicle, 1.0 + f * 0.01, f, panda_allows_control());
    };
    const auto engage = [&](float angle) {
        vehicle.clu_button = 2;
        step(angle);
        vehicle.clu_button = 0;
        return step(angle);
    };
    for (const bool cancel : {false, true}) {
        ASSERT_TRUE(engage(20.0f).active);
        LateralControlOutput result;
        for (int i = 0; i < 200; ++i) result = step(100.0f, -300);
        ASSERT_TRUE(result.engaged && result.large_angle_hold);
        vehicle.door_open = !cancel;
        if (cancel) vehicle.clu_button = kCruiseButtonCancel;
        ASSERT_FALSE(step(40.0f).engaged);
        vehicle.door_open = false;
        result = engage(40.0f);
        EXPECT_TRUE(result.active) << cancel;
        EXPECT_FALSE(result.large_angle_hold) << cancel;
    }
}

// 운전자가 넘겨받은 회전을 커브를 붙잡고 이어 가면(램프): 핸들이 120도 아래이고 계획이 지금 핸들과 같은 커브(곡률
// ±25%)를 1초 가리키면 85도 위에서도 다시 조향하고, 토크는 0부터 커브 쪽으로 올린다. 그 뒤 운전자가 계획 쪽으로 붙잡고 있는 것은 거드는
// 것이라 120 ms 끊기만 하며 이어간다. 계획이 핸들보다 훨씬 완만하거나 반대쪽이거나 핸들이 계획보다 많이
// 풀렸으면(교차로 탈출), 120도 위(교차로·유턴)면 15도 규칙대로 쉰다.
namespace {

constexpr float kHeldTurnSpeedKph = 20.0f;

LateralTarget constant_curve_target(float curvature, float speed_kph) {
    LateralTarget target;
    target.valid = true;
    target.mpc_solution_valid = true;
    for (int i = 0; i < kLateralControlN; ++i) {
        target.curvatures[i] = curvature;
        target.psis[i] = curvature * (speed_kph / 3.6f) * model_t_idx(i);
    }
    return target;
}

// 일정한 커브 계획으로 조향 중인 컨트롤러에 핸들 각도와 운전자 토크를 틱마다 넣는다
struct HeldTurnDrive {
    explicit HeldTurnDrive(const LateralControllerConfig &config, float plan_curvature)
        : controller(config), target(constant_curve_target(plan_curvature, kHeldTurnSpeedKph)) {
        vehicle = ready_vehicle();
        vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = kHeldTurnSpeedKph;
        vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = kHeldTurnSpeedKph;
        vehicle.cluster_speed_raw = kHeldTurnSpeedKph + 2.0f;
    }
    LateralControlOutput step(float angle, int driver_torque) {
        vehicle.steering_angle_deg = angle;
        vehicle.driver_torque = driver_torque;
        const int f = frame++;
        stamp_can_times(&vehicle, 1.0 + f * 0.01);
        return controller.update(replay_path(), target, vehicle, 1.0 + f * 0.01, f);
    }
    LateralController controller;
    LateralTarget target;
    VehicleCanState vehicle;
    int frame = 0;
};

float right_curvature_at(const SteeringParams &params, float angle_deg) {
    return VehicleModel::make(params).curvature_at_angle(kHeldTurnSpeedKph / 3.6f, -angle_deg);
}

}  // namespace

TEST(LateralController, DriverHoldingThePlannedCurveResumes) {
    LateralControllerConfig config;
    config.force_engaged = true;
    const SteeringParams &sp = config.steering_params;
    // 오른쪽 100도가 내는 곡률을 이어 가는 계획
    const float plan_curvature = right_curvature_at(sp, 100.0f);
    ASSERT_GT(plan_curvature, 0.0f) << "오른쪽 = 양의 곡률(제어 부호)";
    struct Run {
        int resumed = -1;
        LateralControlOutput first, later;
        int holds_after = 0, rests_after = 0;
    };
    auto run = [&](float plan, float held_angle) {
        HeldTurnDrive drive(config, plan);
        Run r;
        LateralControlOutput result;
        for (int i = 0; i < 200; ++i) result = drive.step(-20.0f, 0);
        EXPECT_TRUE(result.lat_active);
        // 운전자가 140도에서 핸들을 푸는 쪽으로 잡아 85도 위에 머물면 요청을 끄고 운전자가 넘겨받은 정지가 된다
        for (int i = 0; i < kFaultAngleFrames + 20; ++i) result = drive.step(-140.0f, 300);
        EXPECT_TRUE(result.large_angle_hold);
        for (int i = 0; i < 300 && r.resumed < 0; ++i) {
            r.first = drive.step(held_angle, -300);
            if (!r.first.large_angle_hold) r.resumed = i;
        }
        for (int i = 0; i < 50; ++i) r.later = drive.step(held_angle, -300);
        // 다시 조향한 뒤 계획 쪽으로 붙잡고 있는 운전자는 거드는 것이다
        for (int i = 0; i < 200; ++i) {
            const LateralControlOutput o = drive.step(held_angle, -300);
            r.holds_after += o.large_angle_hold;
            r.rests_after += o.large_angle_rest;
        }
        return r;
    };

    const Run held = run(plan_curvature, -100.0f);
    EXPECT_EQ(held.resumed, 99) << "85도 위에서도 계획이 맞은 지 1초(100프레임)째";
    EXPECT_TRUE(held.first.lat_active);
    EXPECT_FALSE(held.first.large_angle_hold);
    EXPECT_LE(std::abs(held.first.apply_torque), kHyundaiSteerDeltaUp) << "토크는 0부터 올린다";
    EXPECT_LT(held.later.apply_torque, -50) << "0.5초 뒤 커브(오른쪽, 각도와 같은 음의 토크)를 돕는다";
    EXPECT_EQ(held.holds_after, 0) << "계획 쪽으로 붙잡은 운전자에게 다시 쉬지 않는다";
    EXPECT_GE(held.rests_after, kFaultRestFrames) << "85도 위라 120 ms 끊기는 한다";
    EXPECT_EQ(run(right_curvature_at(sp, 70.0f), -70.0f).resumed, 99) << "85도 아래에서도 같다";
    EXPECT_EQ(run(plan_curvature * 0.6f, -100.0f).resumed, -1) << "계획이 커브보다 훨씬 완만하면 쉰다";
    EXPECT_EQ(run(-plan_curvature, -100.0f).resumed, -1) << "계획이 반대쪽이면 쉰다";
    EXPECT_EQ(run(right_curvature_at(sp, 70.0f), -50.0f).resumed, -1)
        << "핸들이 계획보다 많이 풀렸으면(계획이 1.4배) 쉰다";
    EXPECT_EQ(run(right_curvature_at(sp, 140.0f), -140.0f).resumed, -1)
        << "120도 위(교차로·유턴)에서는 계획이 맞아도 15도 규칙대로 쉰다";
}

// 시스템이 85도 넘게 도는 커브에서 운전자가 계획이 원하는 쪽으로 더 감으면(운전자 토크가 조향각과 같은 쪽, 계획이
// 핸들 곡률의 75% 이상) 넘겨받은 것으로 보지 않는다: 쉬지 않고 120 ms 끊기만 하며 조향을 이어간다. 반대쪽으로 잡거나
// 계획보다 훨씬 더 감으면 지금처럼 쉰다.
TEST(LateralController, DriverHelpingThePlannedTurnKeepsSteering) {
    LateralControllerConfig config;
    config.force_engaged = true;
    const SteeringParams &sp = config.steering_params;
    struct Run {
        int active = 0, holds = 0, rests = 0;
    };
    auto run = [&](float plan_angle, float wheel_angle, int driver_torque) {
        HeldTurnDrive drive(config, right_curvature_at(sp, plan_angle));
        for (int i = 0; i < 200; ++i) drive.step(-60.0f, 0);
        Run r;
        for (int i = 0; i < 300; ++i) {
            const LateralControlOutput o = drive.step(wheel_angle, driver_torque);
            r.active += o.lat_active;
            r.holds += o.large_angle_hold;
            r.rests += o.large_angle_rest;
        }
        return r;
    };
    const Run helping = run(130.0f, -100.0f, -300);
    EXPECT_EQ(helping.holds, 0);
    EXPECT_GE(helping.rests, 2 * kFaultRestFrames) << "3초에 120 ms 끊기가 세 번";
    EXPECT_EQ(helping.active, 300) << "끊는 동안에도 조향은 이어간다";
    EXPECT_EQ(run(100.0f, -100.0f, -300).holds, 0) << "계획과 같은 각도로 붙잡은 것도 거드는 것이다";
    EXPECT_GT(run(130.0f, -100.0f, 300).holds, 0) << "핸들을 푸는 쪽으로 잡으면 쉰다";
    EXPECT_GT(run(60.0f, -100.0f, -300).holds, 0) << "계획보다 훨씬 더 감으면 운전자의 회전이다";
    EXPECT_GT(run(-100.0f, -100.0f, -300).holds, 0) << "계획과 반대쪽으로 감아도 쉰다";
}

// 85도 위에서 요청을 켜고 끄는 시간은 MDPS에서 잰 값을 지킨다(docs/lateral-control.md의 Large steering angles): 0.98초
// 켜 두면 고장이고, 100 ms 넘게 꺼야 그 타이머가 처음으로 돌아간다. 그래서 0.88초 켜고 0.12초 끈다. 그 위에서는
// 적분기도 얼린다: 끄는 동안 못 낸 토크가 쌓인다. 다른 검사는 상수를 그대로 쓰므로 값은 여기서 본다.
TEST(LateralController, RequestAboveTheFaultAngleKeepsTheMeasuredTimes) {
    LateralControllerConfig config;
    config.force_engaged = true;
    const SteeringParams &sp = config.steering_params;
    struct Hold {
        std::vector<int> frames;  // 켠 프레임 수와 끈 프레임 수가 번갈아 온다
        float integrated = 0.0f;  // 마지막 1.5초에 적분기가 움직인 만큼(m/s²)
    };
    const auto hold = [&](float angle, int driver_torque = 0) {
        HeldTurnDrive drive(config, right_curvature_at(sp, angle + 2.0f));  // 계획은 2도 더 돌리기를 원한다
        Hold out;
        bool last = false;
        float before = 0.0f, correction = 0.0f;
        for (int i = 0; i < 300; ++i) {
            const LateralControlOutput r = drive.step(-angle, driver_torque);
            const bool on = decode_lkas11(r.frames.front().data).steer_req;
            if (out.frames.empty() || on != last) out.frames.push_back(0);
            ++out.frames.back();
            last = on;
            // P와 적분항. 핸들과 계획이 그대로라 P는 같다
            correction = kTorqueOutputSign * r.normalized_output * sp.torque_lat_accel_factor - r.feedforward;
            if (i == 150) before = correction;
        }
        out.integrated = correction - before;
        return out;
    };
    const Hold above = hold(86.0f), below = hold(84.0f);
    EXPECT_EQ(above.frames, (std::vector<int>{88, 12, 88, 12, 88, 12}));
    EXPECT_NEAR(above.integrated, 0.0f, 1e-5f);
    // 핸들을 푸는 쪽으로 잡고 버티는 운전자: 계획이 핸들과 1초 맞을 때마다 다시 켜고, 다음에도 1초를 처음부터 센다
    EXPECT_EQ(hold(86.0f, 300).frames, (std::vector<int>{88, 100, 88, 24}));
    EXPECT_EQ(below.frames, std::vector<int>{300}) << "85도 아래에서는 끊지 않는다";
    EXPECT_GT(below.integrated, 0.005f);
    EXPECT_NEAR(hold(84.0f, -250).integrated, 0.0f, 1e-5f) << "운전자가 핸들을 쥔 동안에도 얼린다";
}

// 커브에 들어서면 토크는 틱당 3씩만 오른다. 그렇게 못 낸 동안에는 적분기를 얼린다: 쌓이면 커브 가운데에서 넘친다.
TEST(LateralController, IntegratorRestsWhileTheTorqueRampsUp) {
    LateralControllerConfig config;
    config.force_engaged = true;
    const SteeringParams &sp = config.steering_params;
    HeldTurnDrive drive(config, right_curvature_at(sp, 62.0f));  // 계획은 핸들보다 2도 더 돌리기를 원한다
    int ramping = 0, settled = 0;
    float previous = 0.0f, while_ramping = 0.0f, while_settled = 0.0f;
    for (int i = 0; i < 200; ++i) {
        const LateralControlOutput r = drive.step(-60.0f, 0);
        // P와 적분항. 요청이 자리 잡고 비교 지연(0.3초)이 지나면(0.5초) 핸들과 계획이 그대로라 P는 같다
        const float correction = kTorqueOutputSign * r.normalized_output * sp.torque_lat_accel_factor - r.feedforward;
        const bool behind = std::fabs(r.normalized_output) * kHyundaiSteerMax - std::abs(r.apply_torque) > 6.0f;
        if (i > 50) {
            (behind ? while_ramping : while_settled) += std::fabs(correction - previous);
            ++(behind ? ramping : settled);
        }
        previous = correction;
    }
    EXPECT_GT(ramping, 10);
    EXPECT_GT(settled, 50);
    EXPECT_LT(while_ramping, 1e-4f);
    EXPECT_GT(while_settled, 0.005f);
}

// 85도 위에서도 조향을 이어가므로(120 ms 끊기) 운전자가 핸들을 잡지 않아도 목표 곡률을 고장 각도 아래로 묶지
// 않는다(2026-12-04까지는 83도가 내는 곡률에서 멈췄다). 횡가속 한계(3 m/s²)만 남는다.
TEST(LateralController, OwnSteeringGoesPastTheFaultAngle) {
    LateralControllerConfig config;
    config.force_engaged = true;
    const float v = 20.0f / 3.6f;
    auto run = [&](float plan_curvature) {
        LateralTarget tight = replay_target();  // 20 km/h 교차로 회전: plan은 반경 10 m를 원한다
        for (int i = 0; i < kLateralControlN; ++i) {
            tight.curvatures[i] = plan_curvature;
            tight.psis[i] = plan_curvature * v * model_t_idx(i);
        }
        LateralController controller(config);
        VehicleCanState vehicle = ready_vehicle();
        vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = 20.0f;
        vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = 20.0f;
        vehicle.cluster_speed_raw = 21.0f;
        vehicle.steering_angle_deg = 30.0f;
        LateralControlOutput r;
        for (int f = 0; f < 300; ++f) {
            stamp_can_times(&vehicle, 1.0 + f * 0.01);
            r = controller.update(replay_path(), tight, vehicle, 1.0 + f * 0.01, f);
        }
        EXPECT_TRUE(r.active);
        return r.desired_curvature;
    };
    const VehicleModel model = VehicleModel::make(config.steering_params);
    const float fault_curvature = model.curvature_at_angle(v, -kFaultAngleDeg);
    // 85도가 내는 곡률은 반경 30 m 남짓이다(오른쪽 +)
    ASSERT_GT(fault_curvature, 0.02f);
    ASSERT_LT(fault_curvature, 0.05f);
    const float accel_limit = 3.0f / (v * v);
    EXPECT_NEAR(run(0.1f), accel_limit, 2e-3f) << "혼자서도 85도 너머로, 횡가속 한계까지 요청한다(오른쪽)";
    EXPECT_NEAR(run(-0.1f), -accel_limit, 2e-3f) << "왼쪽도 같다";
    EXPECT_GT(accel_limit, 2.0f * fault_curvature);
    EXPECT_NEAR(run(0.01f), 0.01f, 1e-3f) << "작은 요청은 그대로다";
}

// ---------------------------------------------------------------- paramsd·torqued·lagd 소비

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

// 스위치를 끄면 학습값을 넣어도 모든 틱이 비트 단위로 같아야 한다. 무효·캘리브 완료도
// 끈 쪽에서는 차단하지 않는다.
TEST(LateralController, LiveParamsSwitchOffIsIdentical) {
    LateralControllerConfig config;
    config.force_engaged = true;
    config.steering_params.use_live_vehicle_params = false;
    config.steering_params.use_live_torque_params = false;
    LateralController plain(config), fed(config);
    double t = 1.0;
    for (int tick = 0; tick < 600; ++tick, t += 0.01) {
        VehicleCanState vehicle = ready_vehicle(t);
        vehicle.steering_angle_deg = 12.0f * std::sin(0.02f * tick);
        vehicle.yaw_rate_valid = true;
        vehicle.yaw_rate_rad_s = 0.05f * std::sin(0.02f * tick);
        vehicle.driver_torque = tick % 97 == 0 ? 200 : 10;
        LateralTarget target = replay_target();
        for (int i = 0; i < kLateralControlN; ++i) target.curvatures[i] = 0.002f * std::cos(0.01f * tick);
        fed.set_live_params(odd_live_params(), false);
        const LateralControlOutput a = plain.update(replay_path(), target, vehicle, t, tick);
        const LateralControlOutput b = fed.update(replay_path(), target, vehicle, t, tick);
        // 학습기를 끄면 막는 일이 없다
        ASSERT_EQ(a.active_block, b.active_block);
        ASSERT_EQ(a.active, b.active);
        // 학습기를 끄면 모든 틱이 비트까지 같다
        ASSERT_EQ(std::memcmp(&a.desired_curvature, &b.desired_curvature, sizeof(float)), 0);
        ASSERT_EQ(std::memcmp(&a.actual_curvature, &b.actual_curvature, sizeof(float)), 0);
        ASSERT_EQ(std::memcmp(&a.normalized_output, &b.normalized_output, sizeof(float)), 0);
        ASSERT_EQ(std::memcmp(&a.feedforward, &b.feedforward, sizeof(float)), 0);
        ASSERT_EQ(a.desired_torque, b.desired_torque);
        ASSERT_EQ(a.apply_torque, b.apply_torque);
    }
}

TEST(LateralController, ParamsdInvalidBlocksOnlyWhenUsed) {
    LateralControllerConfig config;
    config.force_engaged = true;
    config.steering_params.use_live_vehicle_params = true;
    LateralController controller(config);
    const VehicleCanState vehicle = ready_vehicle(1.0);
    controller.set_live_params(odd_live_params(), true);
    ASSERT_TRUE(controller.update(replay_path(), replay_target(), vehicle, 1.0, 0).active)
        << "유효한 학습값은 제어를 활성으로 둔다";
    controller.set_live_params(odd_live_params(), false);
    controller.set_calibration_status(CalibrationStatus::Uncalibrated);
    ASSERT_EQ(controller.update(replay_path(), replay_target(), vehicle, 1.01, 1).active_block,
              BlockReason::CalibrationIncomplete)
        << "보정 전에는 보정 사유가 먼저다(상류 cal_status 검사): 무효 학습값으로 막지 않는다";
    controller.set_calibration_status(CalibrationStatus::Calibrated);
    const LateralControlOutput invalid = controller.update(replay_path(), replay_target(), vehicle, 1.02, 2);
    ASSERT_EQ(invalid.active_block, BlockReason::ParamsdInvalid) << "보정 뒤 무효 학습값은 막는다";
    // 상류 paramsdTemporaryError처럼 SOFT_DISABLE: 결합 중이면 경고하며 3초 더 조향한 뒤 해제한다
    EXPECT_EQ(block_kind(BlockReason::ParamsdInvalid), BlockKind::SoftDisable);
    EXPECT_TRUE(invalid.soft_disabling);
    EXPECT_TRUE(invalid.active);
    LiveLateralParams unseen = odd_live_params();
    unseen.vehicle_learned = false;
    controller.set_live_params(unseen, false);
    ASSERT_NE(controller.update(replay_path(), replay_target(), vehicle, 1.03, 3).active_block,
              BlockReason::ParamsdInvalid)
        << "paramsd가 발행하기 전에는 막지 않는다(상류 sm.seen)";
}

TEST(LateralController, CurvatureLimitFollowsRoll) {
    const float v = 20.0f, roll = 0.03f;
    const float up = clip_curvature(v, 0.05f, 0.05f, roll);
    ASSERT_NEAR(up, (kMaxLateralAccel + roll * 9.81f) / (v * v), 1e-7f) << "롤만큼 횡가속도 상한이 roll*g 움직인다";
    const float down = clip_curvature(v, -0.05f, -0.05f, roll);
    ASSERT_NEAR(down, (-kMaxLateralAccel + roll * 9.81f) / (v * v), 1e-7f) << "하한도 같은 roll*g만큼 움직인다";
}

// lagd 지연: 스위치를 켜고 확정된 값이 있을 때만 경로 지연을 바꾼다(범위 0.15~0.65 s).
TEST(LateralController, LiveDelaySwitch) {
    LateralControllerConfig config;
    config.steering_params.steer_actuator_delay = 0.34f;
    config.steering_params.use_live_delay = false;
    LateralController controller(config);
    controller.set_live_delay(0.44f, true);
    EXPECT_FALSE(controller.live_delay_in_use()) << "스위치가 꺼져 있으면 쓰지 않는다";
    EXPECT_FLOAT_EQ(controller.plan_delay_s(), 0.34f);

    config.steering_params.use_live_delay = true;
    LateralController on(config);
    EXPECT_FLOAT_EQ(on.plan_delay_s(), 0.34f) << "추정이 오기 전에는 수동값";
    on.set_live_delay(0.44f, true);
    EXPECT_TRUE(on.live_delay_in_use());
    EXPECT_FLOAT_EQ(on.plan_delay_s(), 0.44f);
    on.set_live_delay(0.44f, false);
    EXPECT_FLOAT_EQ(on.plan_delay_s(), 0.34f) << "확정 전이거나 무효인 값은 쓰지 않는다";
}

// 결합한 컨트롤러와 그 차를 함께 들고 틱을 진행하는 작은 도구(입력 끊김·해제 예고 시험용)
struct EngagedDrive {
    LateralControllerConfig config;
    LateralController controller;
    VehicleCanState vehicle = ready_vehicle(1.0);
    double t = 1.0;
    int frame = 0;

    explicit EngagedDrive(LateralControllerConfig c = {}) : config(c), controller(config) {}
    LateralControlOutput tick(const PathAvailability &path, const LateralTarget &target, bool panda_allowed = true,
                              bool fresh_can = true, uint64_t now_ns = 0) {
        t += 0.01;
        if (fresh_can) {
            const int button = vehicle.clu_button;
            const float wheel = vehicle.wheel_speed_fl_kph;
            vehicle = ready_vehicle(t);
            vehicle.clu_button = button;
            vehicle.wheel_speed_fl_kph = vehicle.wheel_speed_fr_kph = wheel;
            vehicle.wheel_speed_rl_kph = vehicle.wheel_speed_rr_kph = wheel;
        }
        PandaGateOutput panda = panda_allows_control();
        panda.controls_allowed = panda_allowed;
        return controller.update(path, target, vehicle, t, frame++, panda, now_ns);
    }
    LateralControlOutput engage() {
        vehicle.clu_button = 2;
        tick(replay_path(), replay_target());
        vehicle.clu_button = 0;
        return tick(replay_path(), replay_target());
    }
};

PathAvailability lost_model_path() {
    PathAvailability path;
    path.model_lost = true;
    return path;
}

// 차로 유지 법칙이 보는 요레이트 곡률: ESP12의 부호는 제어 관례(오른쪽 +)와 반대다. ESP12가 끊기면 조향각 곡률이다.
TEST(LateralController, YawCurvatureComesFromAFreshEsp12) {
    LateralController controller{LateralControllerConfig{}};
    VehicleCanState vehicle = ready_vehicle(1.0);
    vehicle.yaw_rate_valid = true;
    vehicle.yaw_rate_rad_s = -0.05f;
    LateralControlOutput r = controller.update(replay_path(), replay_target(), vehicle, 1.0, 0);
    EXPECT_NEAR(r.actual_curvature_yaw, 0.05f / (60.0f / 3.6f), 1e-4f);
    vehicle.esp12_time_s = 1.0 - kVehicleStateTimeoutS - 0.01;
    r = controller.update(replay_path(), replay_target(), vehicle, 1.01, 1);
    EXPECT_EQ(r.actual_curvature_yaw, r.actual_curvature);
}

// 결합 중 차량 상태 하나라도 어긋나면 그 틱에 해제한다.
TEST(LateralController, EveryVehicleFaultDisengages) {
    const std::pair<BlockReason, void (*)(VehicleCanState *)> faults[] = {
        {BlockReason::DoorOpen, [](VehicleCanState *v) { v->door_open = true; }},
        {BlockReason::SeatbeltUnlatched, [](VehicleCanState *v) { v->seatbelt_unlatched = true; }},
        {BlockReason::EspDisabled, [](VehicleCanState *v) { v->esp_disabled = true; }},
        {BlockReason::ParkBrake, [](VehicleCanState *v) { v->park_brake = true; }},
        {BlockReason::BrakeError, [](VehicleCanState *v) { v->brake_error = true; }},
        {BlockReason::GearNotDrive, [](VehicleCanState *v) { v->gear = 7; }},
    };
    for (const auto &[reason, set] : faults) {
        EngagedDrive drive;
        ASSERT_TRUE(drive.engage().active);
        set(&drive.vehicle);
        const LateralControlOutput r = drive.tick(replay_path(), replay_target(), true, false);
        EXPECT_EQ(r.active_block, reason);
        EXPECT_FALSE(r.engaged || r.active) << block_reason_name(reason);
    }
}

// 계획은 촬영 뒤 지난 시간만큼 더 앞에서 읽는다.
TEST(LateralController, PlanIsReadByItsAge) {
    LateralTarget target = replay_target();
    target.capture_timestamp_ns = 1'000'000'000ULL;
    for (int i = 0; i < kLateralControlN; ++i) {  // 곡률이 커지는 plan: ψ = 0.002·t²
        target.psis[i] = 0.002f * model_t_idx(i) * model_t_idx(i);
        target.curvatures[i] = 0.0f;
    }
    const auto run = [&](uint64_t age_ms) {
        LateralControllerConfig config;
        config.force_engaged = true;
        LateralController controller(config);
        LateralControlOutput r;
        for (int i = 0; i < 50; ++i) {
            const double t = 1.0 + 0.01 * i;
            r = controller.update(replay_path(), target, ready_vehicle(t), t, i, panda_allows_control(),
                                  target.capture_timestamp_ns + age_ms * 1'000'000ULL);
        }
        return r;
    };
    const float v = 60.0f / 3.6f;
    const float delay =
        SteeringParams{}.steer_actuator_delay + path_read_lead(target, v, SteeringParams{}.path_read_lead_s);
    EXPECT_NEAR(run(0).desired_curvature, lag_adjusted_curvature(target, v, 0.0f, delay), 1e-6f);
    EXPECT_NEAR(run(200).desired_curvature, lag_adjusted_curvature(target, v, 0.2f, delay), 1e-6f);
}

// 결합 중 모델, 차량 CAN, Panda 허가, 계획이 끊기면 바로 조향을 쉬고(토크 0) 돌아오면 이어서 조향한다. 촬영한 지
// 0.25초가 넘은 계획도 끊긴 것이다: 모델 gate는 발행 시각만 본다. 예고와 해제까지의 시간은 gtest_engagement가 본다.
TEST(LateralController, LostInputsPauseSteering) {
    const auto lost = [](EngagedDrive &drive, int kind) {
        LateralTarget target = replay_target();
        target.capture_timestamp_ns = 1'000'000'000ULL;
        target.mpc_solution_valid = kind != 3;
        return drive.tick(kind == 0 ? lost_model_path() : replay_path(), target, kind != 2, kind != 1,
                          target.capture_timestamp_ns + (kind == 4 ? 260'000'000ULL : 0ULL));
    };
    const BlockReason reasons[] = {BlockReason::ModelLost, BlockReason::VehicleStateStale,
                                   BlockReason::PandaControlsOff, BlockReason::LateralPlanInvalid,
                                   BlockReason::LateralPlanStale};
    for (int kind = 0; kind < 5; ++kind) {
        SCOPED_TRACE(block_reason_name(reasons[kind]));
        EngagedDrive drive;
        ASSERT_TRUE(drive.engage().engaged);
        for (int i = 0; i < 100; ++i) drive.tick(replay_path(), replay_target());
        if (kind == 1) stamp_can_times(&drive.vehicle, drive.t - kVehicleStateTimeoutS);  // 다음 틱에 낡는다
        LateralControlOutput r = lost(drive, kind);
        EXPECT_EQ(r.active_block, reasons[kind]);
        EXPECT_TRUE(r.engaged && !r.active && !r.soft_disabling);
        EXPECT_EQ(r.apply_torque, 0);
        if (kind != 2) EXPECT_TRUE(decode_lkas11(r.frames.front().data).steer_req) << "요청은 켜 둔다";
        for (int i = 0; i < 100; ++i) r = lost(drive, kind);
        EXPECT_TRUE(r.engaged && r.soft_disabling) << "1초";
        for (int i = 0; i < 60; ++i) r = drive.tick(replay_path(), replay_target());
        EXPECT_TRUE(r.engaged && r.active && !r.soft_disabling) << "돌아오면(경로는 0.5초 뒤) 다시 조향한다";
    }
    EngagedDrive stopped;
    ASSERT_TRUE(stopped.engage().engaged);
    stopped.vehicle.wheel_speed_fl_kph = 0.0f;
    EXPECT_EQ(stopped.tick(lost_model_path(), replay_target()).active_block, BlockReason::ModelLost)
        << "정차 대기가 아니다";
}

// 차로 유지 법칙의 요청은 5틱에 옮겨 가고, 몫만큼만 MPC의 요청을 대신한다. 처음에는 MPC의 요청에서 출발하고, 그 뒤에는
// 섞어서 낸 요청이 아니라 법칙 쪽의 직전 요청에서 출발한다: 100틱에 온 요청은 3틱 만에 다음 요청으로 바뀌므로, 둘째는
// 첫째가 60 %만 옮겨 간 곳에서 출발한다. 조향하지 않으면 쓰지 않는다.
TEST(LateralController, LaneKeepingRequestReplacesItsShare) {
    LateralControllerConfig config;
    config.force_engaged = true;
    for (const float share : {1.0f, 0.25f}) {
        LateralController controller(config), mpc_only(config);
        double t = 1.0;
        float law = 0.0f, start = 0.0f;
        for (int frame = 0; frame < 115; ++frame, t += 0.01) {
            const VehicleCanState vehicle = ready_vehicle(t);
            LateralTarget target = replay_target();
            const int plan_frame = frame < 100 ? 0 : frame < 103 ? 100 : 103;
            target.capture_timestamp_ns = 1'000'000'000ULL + 10'000'000ULL * static_cast<uint64_t>(plan_frame);
            if (frame == plan_frame) start = law;
            if (frame >= 100) {
                target.lane_keeping_share = target.inverse_torque_share = share;
                target.lane_keeping_curvature = plan_frame == 100 ? 0.0011f : 0.0009f;
            }
            const LateralControlOutput result = controller.update(replay_path(), target, vehicle, t, frame);
            const float request = target.lane_keeping_curvature;
            target.lane_keeping_share = target.inverse_torque_share = 0.0f;
            const float mpc = mpc_only.update(replay_path(), target, vehicle, t, frame).desired_curvature;
            const float arrived = std::min(1.0f, static_cast<float>(frame - plan_frame + 1) / 5.0f);
            law = frame < 100 ? mpc : start + arrived * (request - start);
            EXPECT_NEAR(result.desired_curvature, (1.0f - share) * mpc + share * law, 1e-6f) << share << " " << frame;
        }
    }
    LateralController idle(config);
    VehicleCanState stopped = ready_vehicle();
    stopped.wheel_speed_fl_kph = stopped.wheel_speed_fr_kph = 0.0f;
    stopped.wheel_speed_rl_kph = stopped.wheel_speed_rr_kph = 0.0f;
    LateralTarget target = replay_target();
    target.lane_keeping_share = target.inverse_torque_share = 1.0f;
    target.lane_keeping_curvature = 0.01f;
    const LateralControlOutput result = idle.update(replay_path(), target, stopped, 1.0, 0);
    EXPECT_FALSE(result.lat_active);
    EXPECT_NEAR(result.desired_curvature, result.actual_curvature, 1e-6f);
}

// 법칙의 몫은 토크 제어기까지 간다: 같은 요청과 몫을 준 TorqueController와 같은 토크를 내고, 몫이 1이면 PID와 다르다
TEST(LateralController, LaneKeepingShareReachesTheTorque) {
    LateralControllerConfig config;
    config.force_engaged = true;
    float torque[3] = {};
    for (const int law : {0, 1, 2}) {
        LateralController controller(config);
        TorqueController same;
        TorqueController::Input in;
        in.active = true;
        in.yaw_rate_valid = true;
        in.inverse_share = 0.5f * static_cast<float>(law);
        LateralTarget target = replay_target();
        target.lane_keeping_share = target.inverse_torque_share = 0.5f * static_cast<float>(law);
        target.lane_keeping_curvature = 0.001f;
        double t = 1.0;
        for (int frame = 0; frame < 50; ++frame, t += 0.01) {
            const LateralControlOutput result = controller.update(replay_path(), target, ready_vehicle(t), t, frame);
            in.speed_mps = result.control_speed_kph / 3.6f;
            in.desired_curvature = result.desired_curvature;
            same.update(in, config.steering_params);
            torque[law] = result.normalized_output;
            ASSERT_NEAR(torque[law], same.normalized_output(), 0.01f) << law << " " << frame;
        }
    }
    EXPECT_GT(std::fabs(torque[2] - torque[0]), 0.03f);
}

// 법칙 없이 Action 모드가 주는 몫(inverse_torque_share)만으로도 플랜트의 역이 토크를 낸다
TEST(LateralController, InverseTorqueShareAloneReachesTheTorque) {
    LateralControllerConfig config;
    config.force_engaged = true;
    config.steering_params.action_mode = true;
    LateralController pid(config), inverse(config);
    TorqueController same;
    TorqueController::Input in;
    in.active = in.yaw_rate_valid = true;
    in.inverse_share = 1.0f;
    LateralTarget target = replay_target();
    target.uses_model_path = true;
    target.model_path_share = 1.0f;
    double t = 1.0;
    float torque = 0.0f, pid_torque = 0.0f;
    for (int frame = 0; frame < 50; ++frame, t += 0.01) {
        target.inverse_torque_share = 0.0f;
        pid_torque = pid.update(replay_path(), target, ready_vehicle(t), t, frame).normalized_output;
        target.inverse_torque_share = 1.0f;
        const LateralControlOutput result = inverse.update(replay_path(), target, ready_vehicle(t), t, frame);
        torque = result.normalized_output;
        in.speed_mps = result.control_speed_kph / 3.6f;
        in.desired_curvature = result.desired_curvature;
        same.update(in, config.steering_params);
        ASSERT_NEAR(torque, same.normalized_output(), 0.01f) << frame;
    }
    EXPECT_GT(std::fabs(torque - pid_torque), 0.03f);
}

// 계획이 read_earlier_s를 주면 그만큼 덜 앞에서 읽는다. 토크의 몫(inverse_torque_share)만으로는 읽는 시각이 바뀌지
// 않는다.
TEST(LateralController, ReadEarlierShortensTheLookAhead) {
    const float v = 60.0f / 3.6f;
    for (const float earlier : {0.0f, 0.065f, 0.13f}) {
        for (const float share : {0.0f, 0.5f, 1.0f}) {
            LateralTarget target = replay_target();
            target.uses_model_path = true;
            target.model_path_share = 1.0f;
            for (int i = 0; i < kLateralControlN; ++i) {
                target.psis[i] = 0.02f * (1.0f - std::exp(-model_t_idx(i)));
                target.curvatures[i] = 0.0f;
            }
            target.inverse_torque_share = share;
            target.read_earlier_s = earlier;
            LateralControllerConfig config;
            config.force_engaged = true;
            config.steering_params.path_read_lead_s = 0.2f;
            LateralController controller(config);
            const float read = controller.plan_delay_s() + path_read_lead(target, v, 0.2f) - earlier;
            double t = 1.0;
            float desired = 0.0f;
            for (int frame = 0; frame < 100; ++frame, t += 0.01)
                desired = controller.update(replay_path(), target, ready_vehicle(t), t, frame).desired_curvature;
            EXPECT_NEAR(desired, lag_adjusted_curvature(target, v, 0.0f, read), 1e-6f) << earlier << " " << share;
        }
    }
}

}  // namespace
