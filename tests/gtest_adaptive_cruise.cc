// AdaptiveCruiseController: 비전 앞차에 맞춰 SET/RES 버튼을 흉내 내는 크루즈(이 차에는 SCC가
// 없다). 차량 모형이 버튼 펄스를 실제 설정 속도 변화로 바꿔 돌려준다.
#include "controls/adaptive_cruise.h"

#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <random>
#include <vector>

namespace {

// 기본값은 끔이라 켠 설정으로 시험한다
AdaptiveCruiseParams cruise_on() {
    AdaptiveCruiseParams params;
    params.enabled = true;
    return params;
}

// 차량 모형: 버튼 펄스가 실제 설정 속도를 움직이고 클러스터 속도가 그 뒤를 따른다.
// 설정 속도를 고정해 두면 설정 속도 동기화 결함을 잡지 못한다.
struct Vehicle {
    float set_speed_kph = 80.0f;
    float cluster_speed_kph = 80.0f;
    float step_kph = 2.0f;
    float resume_step_kph = 0.0f;  // RES+ 한 번이 SET-와 다른 차. 0이면 step_kph와 같다
    // 클러스터가 휠보다 높게 읽는 비(K7 실측 1.066).
    float over_read = 1.066f;
    int previous_button = 0;
    int previous_driver_button = 0;
    bool cruise_on = false;
    // 이 값마다 버튼 하나를 흘린다. 0이면 흘리지 않는다.
    int drop_every = 0;
    // 누른 것 가운데 이만큼을 아무렇게나 흘린다(이 차는 0.25)
    float drop_share = 0.0f;
    std::mt19937 dice{1};
    int presses = 0;
    bool from_set = false;
    float driver_set_kph = -1.0f;  // vehicle_can이 운전자의 버튼만으로 세는 설정 속도. 음수면 아직 누르지 않았다
    float downhill_mps2 = 0.0f;    // 차를 미는 중력(내리막이 +)
    float accel_kph_s = 0.0f, built_kph_s = 0.0f, filled_mps2 = 0.0f, change_kph_s = 0.0f;  // pull()의 상태

    // 버튼은 펄스의 상승 엣지당 한 번만 먹는다. 스톡 스토크와 같다.
    void apply(int button) {
        if (button == 0 || previous_button != 0) {
            previous_button = button;
            return;
        }
        previous_button = button;
        ++presses;
        if (drop_every != 0 && presses % drop_every == 0) return;
        if (drop_share > 0.0f && std::uniform_real_distribution<float>()(dice) < drop_share) return;
        press(button);
    }
    // 차가 설정보다 한 칸 넘게 빠르면 RES+는, 느리면 SET-는 설정이 아니라 지금 속도에서 센다(docs/lead-flow.md의 How the
    // stock cruise answers). from_set이면 늘 설정에서 센다.
    void press(int button) {
        if (button == 2) {
            if (!from_set && set_speed_kph > cluster_speed_kph + step_kph) set_speed_kph = cluster_speed_kph;
            set_speed_kph = std::fmax(30.0f, set_speed_kph - step_kph);
        } else if (button == 1) {
            if (!from_set && set_speed_kph < cluster_speed_kph - step_kph) set_speed_kph = cluster_speed_kph;
            set_speed_kph += resume_step_kph > 0.0f ? resume_step_kph : step_kph;
        }
    }
    // 운전자 버튼도 같은 차량에 작용한다.
    void driver_press(int button) {
        if (button != 0 && previous_driver_button == 0) {
            // 고정형 크루즈와 같다: 꺼져 있을 때의 SET은 현재 속도를 잡고,
            // 켜져 있을 때의 SET은 한 스텝 낮춘다 (vehicle_can.cc의 추정기와 동일).
            // 30 아래에서는 걸리지 않고 설정도 그대로인데, vehicle_can은 30으로 센다.
            const bool off_set = !cruise_on && button == 2;
            if (off_set) driver_set_kph = std::fmax(30.0f, cluster_speed_kph);
            if (cruise_on) {
                press(button);
                driver_set_kph = set_speed_kph;
            } else if (button == 2 && cluster_speed_kph >= 30.0f) {
                set_speed_kph = cluster_speed_kph;
            }
            if ((button == 1 || button == 2) && !(off_set && cluster_speed_kph < 30.0f)) cruise_on = true;
        }
        previous_driver_button = button;
    }
    // K7 HEV의 순정 크루즈(docs/lead-flow.md의 How the stock cruise answers): 설정과의 차이에 비례해 가감속을 바라고, 그 45 %는
    // 바로, 나머지는 5~6초에 걸쳐 쌓아 낸다. 설정을 되돌려도 쌓인 것은 그만큼 천천히 풀린다. strength가 1보다 작으면 약한 차다.
    void pull(float dt_s, float strength = 1.0f) {
        const float distance_kph = set_speed_kph - cluster_speed_kph;
        const float asked_kph_s =
            strength * (distance_kph >= 0.0f ? 4.0f * std::tanh(0.25f * distance_kph / 4.0f)
                                             : 5.8f * std::tanh(0.4f * std::fmin(0.0f, distance_kph + 0.7f) / 5.8f));
        built_kph_s += 0.18f * (asked_kph_s - accel_kph_s) * dt_s;
        accel_kph_s += (0.45f * asked_kph_s + built_kph_s - accel_kph_s) * dt_s / 0.33f;
        filled_mps2 += (downhill_mps2 - filled_mps2) * dt_s / 0.4f;
        change_kph_s = accel_kph_s + (downhill_mps2 - filled_mps2) * 3.6f;
        cluster_speed_kph += change_kph_s * dt_s;
    }
    // 차가 한계에 걸렸다: 힘이 속도로 나오지 않고 쌓이지도 않는다
    void stall() { accel_kph_s = built_kph_s = change_kph_s = 0.0f; }
    float body_accel_mps2() const { return change_kph_s / 3.6f - downhill_mps2; }  // ESP12
    float wheel_kph() const { return cluster_speed_kph / over_read; }
};

AdaptiveCruiseInput base_input(double now_s) {
    AdaptiveCruiseInput input;
    input.now_s = now_s;
    input.controls_ready = true;
    input.cruise_active = true;
    input.ego_speed_kph = 80.0f;
    input.cluster_speed_kph = 80.0f;
    input.driver_set_speed_kph = 80.0f;
    return input;
}

// 한 틱: 차량이 보고하는 설정 속도를 넣고, 나온 버튼을 차량에 반영한다.
AdaptiveCruiseOutput tick(AdaptiveCruiseController *controller, AdaptiveCruiseInput input, Vehicle *vehicle) {
    // driver_set_speed_kph 는 차량 보고가 아니라 운전자 조작만 반영하는 추정치다
    // (이 차에는 SCC가 없다). 우리 명령은 여기에 절대 나타나지 않는다.
    vehicle->driver_press(input.driver_button);
    input.driver_set_speed_kph = vehicle->driver_set_kph > 0.0f ? vehicle->driver_set_kph : vehicle->set_speed_kph;
    input.ego_speed_kph = vehicle->wheel_kph();
    input.cluster_speed_kph = vehicle->cluster_speed_kph;
    const AdaptiveCruiseOutput output = controller->update(input);
    vehicle->apply(output.command_button);
    return output;
}

AdaptiveCruiseOutput activate(AdaptiveCruiseController *controller, Vehicle *vehicle) {
    AdaptiveCruiseInput input = base_input(0.0);
    input.driver_button = 2;
    return tick(controller, input, vehicle);
}

TEST(AdaptiveCruise, CloseLeadSetsAndRepeatsEveryInterval) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    AdaptiveCruiseOutput output = activate(&controller, &vehicle);
    // 첫 SET은 최대·명령 속도를 현재 속도로 잡는다
    ASSERT_TRUE(output.session_valid);
    ASSERT_TRUE(output.active);
    ASSERT_NEAR(output.maximum_speed_kph, 80.0f, 0.001f);
    ASSERT_NEAR(output.commanded_speed_kph, 80.0f, 0.001f);

    AdaptiveCruiseInput input = base_input(0.01);
    tick(&controller, input, &vehicle);
    input.now_s = 0.5;
    input.vision_lead_updated = true;
    input.vision_lead_valid = true;
    input.vision_lead_distance_m = 12.0f;
    input.vision_lead_relative_speed_mps = -4.0f;
    output = tick(&controller, input, &vehicle);
    // SET 뒤 1초 동안은 명령을 내지 않는다
    ASSERT_EQ(output.command_button, 0);
    ASSERT_NEAR(output.commanded_speed_kph, 80.0f, 0.001f);

    input.now_s = 1.0;
    output = tick(&controller, input, &vehicle);
    // 가까운 느린 앞차에는 SET 명령을 한 번 낸다
    ASSERT_EQ(output.command_button, 2);
    ASSERT_NEAR(output.commanded_speed_kph, 78.0f, 0.001f);
    ASSERT_LT(output.target_speed_kph, output.commanded_speed_kph);

    input.vision_lead_updated = false;
    for (int frame = 1; frame < 4; ++frame) {
        input.now_s = 1.0 + frame * 0.01;
        output = tick(&controller, input, &vehicle);
        ASSERT_EQ(output.command_button, 2) << "SET 명령은 40 ms 펄스로 나간다";
    }
    input.now_s = 1.04;
    output = tick(&controller, input, &vehicle);
    ASSERT_EQ(output.command_button, 0);
    ASSERT_NEAR(output.commanded_speed_kph, 78.0f, 0.001f);

    input.now_s = 1.19;
    input.vision_lead_updated = true;
    output = tick(&controller, input, &vehicle);
    ASSERT_EQ(output.command_button, 0) << "0.2초 안에는 다시 누르지 않는다";
    input.now_s = 1.21;
    output = tick(&controller, input, &vehicle);
    ASSERT_EQ(output.command_button, 2);
    ASSERT_NEAR(output.commanded_speed_kph, 76.0f, 0.001f);
}

TEST(AdaptiveCruise, ClosingLeadPredictionAndResumeDelay) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);

    AdaptiveCruiseInput input = base_input(1.0);
    input.vision_lead_updated = true;
    input.vision_lead_valid = true;
    input.vision_lead_distance_m = 50.0f;
    input.vision_lead_relative_speed_mps = -5.0f;
    AdaptiveCruiseOutput output = tick(&controller, input, &vehicle);
    ASSERT_LT(output.target_speed_kph, 64.0f) << "다가오는 앞차 거리는 명령 응답 시점으로 예측한다";
    // 예측상 가까워지는 앞차에는 SET을 요청한다
    ASSERT_EQ(output.command_button, 2);
    ASSERT_NEAR(output.commanded_speed_kph, 78.0f, 0.001f);
    for (int i = 1; i < 150; ++i) {
        input.now_s = 1.0 + i * 0.01;
        input.vision_lead_updated = (i % 5 == 0);
        tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
    }
    ASSERT_LT(vehicle.set_speed_kph, 70.0f);

    // 앞차가 멀어지면 곧 줄이기를 그만두고, 천장 가까이까지 돌아온다
    input.vision_lead_distance_m = 150.0f;
    input.vision_lead_relative_speed_mps = 40.0f;
    double resume_s = -1.0;
    for (int i = 0; i <= 2000; ++i) {
        input.now_s = 2.5 + i * 0.01;
        input.vision_lead_updated = (i % 5 == 0);
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        if (output.command_button == 1 && resume_s < 0.0) resume_s = input.now_s;
    }
    ASSERT_GT(resume_s, 2.5);
    ASSERT_LT(resume_s, 4.5) << "목표가 오르면 RES로 속도를 되돌린다";
    ASSERT_NEAR(vehicle.cluster_speed_kph, 80.0f, 1.6f);
}

TEST(AdaptiveCruise, LeadLossHoldsThenRestoresMaximum) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    AdaptiveCruiseInput input = base_input(1.0);
    input.vision_lead_updated = true;
    input.vision_lead_valid = true;
    input.vision_lead_distance_m = 10.0f;
    input.vision_lead_relative_speed_mps = -5.0f;
    AdaptiveCruiseOutput output = tick(&controller, input, &vehicle);
    // 복원 검사 전에 앞차로 명령 속도를 낮춰 둔다
    ASSERT_EQ(output.command_button, 2);
    ASSERT_NEAR(output.commanded_speed_kph, 78.0f, 0.001f);
    for (int i = 1; i <= 300; ++i) {  // 차가 줄기 시작할 때까지 설정을 더 낮춘다
        input.now_s = 1.0 + i * 0.01;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
    }
    ASSERT_LT(vehicle.cluster_speed_kph, 77.0f);
    ASSERT_LT(vehicle.set_speed_kph, vehicle.cluster_speed_kph - 4.0f);

    // 세게 줄이다 앞차를 놓치면 1초 동안 설정을 그대로 둔다(끊긴 앞차를 0.6초 잡아 두는 동안은 SET-가 세 번까지 더 나간다).
    input.vision_lead_valid = false;
    const double lost_s = input.now_s;
    const float slowed_set = vehicle.set_speed_kph;
    for (int i = 1; i <= 95; ++i) {
        input.now_s = lost_s + i * 0.01;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        ASSERT_GE(vehicle.set_speed_kph, slowed_set - 6.1f) << i;
        ASSERT_LE(vehicle.set_speed_kph, slowed_set + 0.01f) << i;
    }

    // 앞차가 계속 없으면 복원 지연(1초) 뒤 천장으로 돌아온다
    for (int i = 96; i <= 3000; ++i) {
        input.now_s = lost_s + i * 0.01;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
    }
    ASSERT_NEAR(output.commanded_speed_kph, 80.0f, 1.01f);
    ASSERT_NEAR(vehicle.cluster_speed_kph, 80.0f, 1.3f);
}

TEST(AdaptiveCruise, DriverAndPedalGates) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    AdaptiveCruiseInput input = base_input(1.0);
    input.vision_lead_updated = true;
    input.vision_lead_valid = true;
    input.vision_lead_distance_m = 8.0f;
    input.vision_lead_relative_speed_mps = -6.0f;
    input.brake_pressed = true;
    AdaptiveCruiseOutput output = tick(&controller, input, &vehicle);
    ASSERT_EQ(output.command_button, 0) << "브레이크를 밟으면 버튼 출력을 막는다";

    input.brake_pressed = false;
    input.gas_pressed = true;
    input.now_s = 2.0;
    output = tick(&controller, input, &vehicle);
    ASSERT_EQ(output.command_button, 0) << "가속 페달을 밟으면 버튼 출력을 막는다";

    input.gas_pressed = false;
    input.now_s = 2.49;
    output = tick(&controller, input, &vehicle);
    ASSERT_EQ(output.command_button, 0) << "가속 페달을 뗀 직후에는 출력을 기다린다";

    input.now_s = 2.5;
    output = tick(&controller, input, &vehicle);
    ASSERT_EQ(output.command_button, 2) << "가속 페달 해제 지연이 지나면 출력을 재개한다";

    input.now_s = 2.6;
    input.driver_accelerator_override = true;
    output = tick(&controller, input, &vehicle);
    ASSERT_EQ(output.command_button, 0) << "TCS 운전자 개입은 진행 중인 버튼 펄스를 취소한다";

    // 운전자가 RES로 설정 속도를 올린다. 누른 순간 한 칸을 세고, 차가 정착하면 그 속도로 바꾼다.
    input.driver_accelerator_override = false;
    input.vision_lead_valid = false;  // 앞차를 치워 천장 동작만 본다
    input.driver_button = 1;
    input.now_s = 3.1;
    output = tick(&controller, input, &vehicle);
    ASSERT_EQ(output.command_button, 0) << "운전자가 버튼을 누르는 동안 자동 출력을 멈춘다";

    input.driver_button = 0;
    for (int frame = 1; frame <= 600; ++frame) {
        input.now_s = 3.1 + frame * 0.01;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
    }
    // 앞 단계에서 자동 SET-이 한 번 나가 80 -> 78이 됐으므로 운전자 RES 후는 80이다.
    {
        // 차 속도가 자리 잡으면 그 속도로 추정을 다시 잡는다
        ASSERT_NEAR(output.maximum_speed_kph, 80.0f, 0.5f);
        ASSERT_NEAR(output.commanded_speed_kph, 80.0f, 0.5f);
    }
}

TEST(AdaptiveCruise, SessionResetAndMinimumSpeed) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = 20.0f;
    vehicle.cluster_speed_kph = 20.0f;
    AdaptiveCruiseInput input = base_input(0.0);
    input.driver_button = 2;
    AdaptiveCruiseOutput output = tick(&controller, input, &vehicle);
    // km/h 설정 속도는 순정 크루즈 최저 속도 밑으로 내려가지 않는다
    ASSERT_TRUE(output.session_valid);
    ASSERT_NEAR(output.maximum_speed_kph, 30.0f, 0.001f);

    input.driver_button = 0;
    input.driver_main_button = 1;
    input.now_s = 0.1;
    output = tick(&controller, input, &vehicle);
    // 메인 버튼은 세션을 지운다
    ASSERT_FALSE(output.session_valid);
    ASSERT_FALSE(output.active);
    ASSERT_EQ(output.command_button, 0);

    AdaptiveCruiseController imperial_controller(cruise_on());
    Vehicle imperial_vehicle;
    imperial_vehicle.set_speed_kph = 25.0f;
    imperial_vehicle.cluster_speed_kph = 25.0f;
    input = base_input(0.0);
    input.speed_unit_mph = true;
    input.driver_button = 2;
    output = tick(&imperial_controller, input, &imperial_vehicle);
    // mph 설정 속도는 순정 크루즈 최저 20 mph를 쓴다
    ASSERT_TRUE(output.session_valid);
    ASSERT_NEAR(output.maximum_speed_kph, 20.0f * 1.609344f, 0.001f);

    AdaptiveCruiseParams off = cruise_on();
    off.enabled = false;
    imperial_controller.update_params(off);
    input.driver_button = 0;
    input.now_s = 0.1;
    output = tick(&imperial_controller, input, &imperial_vehicle);
    // 기능을 끄면 세션과 출력을 지운다
    ASSERT_FALSE(output.session_valid);
    ASSERT_EQ(output.command_button, 0);
}

TEST(AdaptiveCruise, RuntimeConfigUpdate) {
    AdaptiveCruiseParams config = cruise_on();
    config.following_time_s = 0.8f;
    AdaptiveCruiseController controller(config);
    Vehicle vehicle;
    activate(&controller, &vehicle);

    AdaptiveCruiseInput input = base_input(1.0);
    input.vision_lead_updated = true;
    input.vision_lead_valid = true;
    input.vision_lead_distance_m = 30.0f;
    input.vision_lead_relative_speed_mps = 0.0f;
    AdaptiveCruiseOutput output = tick(&controller, input, &vehicle);
    // 0.8초 차간(약 22 m)보다 멀다
    ASSERT_TRUE(output.lead_valid);
    ASSERT_EQ(output.command_button, 0);

    config.following_time_s = 1.8f;
    controller.update_params(config);
    input.now_s = 1.01;
    output = tick(&controller, input, &vehicle);
    // 1.8초 차간(약 42 m)보다 가깝다: 런타임 설정 변경은 컨트롤러를 다시 만들지 않아도 적용된다
    ASSERT_EQ(output.command_button, 2);
}

// 이 차에는 SCC가 없어 설정 속도를 CAN으로 읽을 수 없다(2026-09-13 주행 실측:
// SCC11/SCC12 수신 0건). driver_set_speed_kph 는 운전자 조작만 반영하는
// 추정치이고 우리 명령은 절대 나타나지 않는다. 아래 회귀는 그 전제 위에서
// 실제로 보고된 증상과 리뷰에서 나온 결함을 각각 고정한다.

// 정속 추종: 차간이 맞으면 설정 속도를 건드리지 않아야 한다. 예전에는 차간·
// 상대속도(휠 기준)를 설정 속도(클러스터 기준)와 그대로 비교해, 실측 6.6%
// 차이만으로 SET-이 끝없이 나가 30 km/h 바닥까지 내려갔다.
TEST(AdaptiveCruise, SteadyFollowingIssuesNoCommands) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    int commands = 0;
    AdaptiveCruiseOutput output;
    for (int i = 1; i <= 12000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.vision_lead_updated = true;
        input.vision_lead_valid = true;
        const float wheel_mps = vehicle.wheel_kph() / 3.6f;
        input.vision_lead_distance_m = 5.0f + 1.8f * wheel_mps;
        input.vision_lead_relative_speed_mps = 0.0f;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        if (output.command_button != 0) ++commands;
    }
    ASSERT_NEAR(vehicle.set_speed_kph, 80.0f, 0.001f) << "안정적으로 따라갈 때는 차의 설정 속도를 건드리지 않는다";
    ASSERT_EQ(commands, 0) << "안정적으로 따라갈 때는 버튼 명령을 내지 않는다";
}

// 해제 뒤 재설정: 이전 주행의 천장이 남으면 앞차가 없는데도 RES+로 속도를
// 끌어올린다. 고속도로 100 -> 브레이크 -> 시내 60 재설정이 그 경로였다.
TEST(AdaptiveCruise, ReengageDoesNotInheritTheOldCeiling) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = 100.0f;
    vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    double t = 0.0;
    for (int i = 0; i < 300; ++i) {
        AdaptiveCruiseInput input = base_input(t += 0.01);
        input.vision_lead_updated = true;
        tick(&controller, input, &vehicle);
    }
    for (int i = 0; i < 400; ++i) {  // 브레이크: 크루즈 해제
        AdaptiveCruiseInput input = base_input(t += 0.01);
        input.cruise_active = false;
        input.brake_pressed = true;
        tick(&controller, input, &vehicle);
        vehicle.cluster_speed_kph -= 0.1f;
    }
    vehicle.cruise_on = false;
    vehicle.set_speed_kph = 60.0f;
    vehicle.cluster_speed_kph = 60.0f;
    AdaptiveCruiseInput set_input = base_input(t += 0.01);
    set_input.driver_button = 2;
    tick(&controller, set_input, &vehicle);
    AdaptiveCruiseOutput output;
    for (int i = 0; i < 9000; ++i) {  // 90초, 앞차 없음
        AdaptiveCruiseInput input = base_input(t += 0.01);
        input.vision_lead_updated = true;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
    }
    ASSERT_NEAR(output.maximum_speed_kph, 60.0f, 1.0f) << "다시 켜면 예전 상한을 물려받지 않고 새로 잡는다";
    ASSERT_NEAR(vehicle.set_speed_kph, 60.0f, 1.0f) << "더 낮은 속도에서 다시 켜면 도로 올리지 않는다";
}

// 운전자가 SET-을 길게 눌러 속도를 내리는 것은 일상적인 조작이다. 이전 구현은
// 버튼 누른 순간에 천장 재설정을 무장해 0.5초 뒤 중간값에 굳히고, 그 뒤 운전자가
// 더 내린 분을 RES+로 되돌렸다.
TEST(AdaptiveCruise, HeldDriverSetIsNotUndone) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = 100.0f;
    vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    double t = 0.0;
    for (int i = 0; i < 300; ++i) {
        AdaptiveCruiseInput input = base_input(t += 0.01);
        input.vision_lead_updated = true;
        tick(&controller, input, &vehicle);
    }
    for (int i = 0; i < 400; ++i) {  // 4초 길게 누름: 차량이 연속 감속
        AdaptiveCruiseInput input = base_input(t += 0.01);
        input.driver_button = 2;
        input.vision_lead_updated = true;
        tick(&controller, input, &vehicle);
        vehicle.set_speed_kph = std::fmax(60.0f, vehicle.set_speed_kph - 0.1f);
        vehicle.cluster_speed_kph = vehicle.set_speed_kph;
    }
    AdaptiveCruiseOutput output;
    for (int i = 0; i < 9000; ++i) {
        AdaptiveCruiseInput input = base_input(t += 0.01);
        input.vision_lead_updated = true;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
    }
    ASSERT_NEAR(vehicle.set_speed_kph, 60.0f, 1.0f) << "운전자가 눌러 둔 SET-를 나중에 도로 올리지 않는다";
    ASSERT_NEAR(output.maximum_speed_kph, 60.0f, 1.0f) << "상한은 운전자가 실제로 맞춰 둔 속도를 따른다";
}

// 버튼이 차에 닿지 않는 동안에는 멎어 있는 속도로 추정을 되돌려 가며 계속 누르고, 닿기 시작하면 바로 줄인다. 2026-12-30
// 주행에서는 추정만 64에서 40까지 내려가고 차는 64로 앞차에 다가갔다.
TEST(AdaptiveCruise, LostPressesAreFoundAndRepeated) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    vehicle.drop_every = 1;  // 모든 버튼을 흘린다
    AdaptiveCruiseOutput output;
    float gap_m = 60.0f;
    for (int i = 1; i <= 3000; ++i) {
        if (i == 1000) vehicle.drop_every = 0;
        AdaptiveCruiseInput input = base_input(i * 0.01);
        const float ego_mps = vehicle.wheel_kph() / 3.6f, lead_mps = 65.0f / 3.6f;
        if (i >= 1000) gap_m += (lead_mps - ego_mps) * 0.01f;
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = true;
        input.vision_lead_distance_m = i < 1000 ? 30.0f : gap_m - 30.0f;
        input.vision_lead_relative_speed_mps = lead_mps - ego_mps;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        if (i == 999) {
            EXPECT_GT(output.commanded_speed_kph, 50.0f) << "추정이 차에서 한없이 멀어지지 않는다";
        }
        if (i == 1500) {
            EXPECT_LT(vehicle.cluster_speed_kph, 75.0f) << "닿기 시작하면 5초 안에 줄어 있다";
        }
    }
    EXPECT_NEAR(vehicle.set_speed_kph, output.commanded_speed_kph, 4.1f) << "두 칸까지는 가감속으로 드러나지 않는다";
}

// 앞차와의 거리까지 흉내 내는 한 판: lead_kph는 휠 기준 앞차 속도, 0이면 앞차가 없다.
struct Road {
    AdaptiveCruiseController controller{cruise_on()};
    Vehicle vehicle;
    double now_s = 0.0;
    float gap_m = 100.0f, lead_kph = 0.0f, smallest_gap_m = 1000.0f, highest_kph = 0.0f;
    float lead_accel_mps2 = 0.0f;  // 모델이 말하는 앞차 가속
    int driver_button = 0;
    bool brake_touched = false;
    float strength = 1.0f;        // 순정이 모델보다 약하거나 센 정도
    int camera_delay = 0;         // 카메라가 차간과 우리 속도를 이만큼(틱) 늦게 본다
    float noise_mps = 0.0f;       // 앞차의 상대속도가 0.7초마다 이만큼, 거리는 1 m 위아래로 흔들린다
    int speed_missing_ticks = 0;  // 이만큼 휠 속도가 없다(NaN)
    std::array<std::array<float, 2>, 100> seen{};
    int ticks = 0;
    // 길이 늦추는 곳. 모델은 여기까지 1.2 m/s²로 줄이고 지나면 usual_kph까지 0.4 m/s²로 올리는 계획을 낸다.
    struct Slow {
        float from_m, to_m, kph, curvature;
    };
    std::vector<Slow> slows;
    float way_m = 0.0f, usual_kph = 0.0f, lowest_kph = 1000.0f;
    float carry_on = 1.0f;  // 까닭이 없어도 지금 줄고 있는 대로 더 줄이려는 정도(1 = 잰 것)
    bool model_silent = false, gas = false, braking = false;
    bool cruise = true;                      // 순정 크루즈가 걸려 있다
    std::function<float(float)> plan_error;  // 시각(s) -> 계획 속도의 오차(m/s)
    RoadPlan plan;
    AdaptiveCruiseOutput output;

    explicit Road(float speed_kph, AdaptiveCruiseParams params = cruise_on()) : controller(params) {
        vehicle.set_speed_kph = vehicle.cluster_speed_kph = speed_kph;
        activate(&controller, &vehicle);
        run(8.0);
    }
    RoadPlan make_plan() const {
        RoadPlan road;
        road.valid = !model_silent;
        const float ego_mps = vehicle.wheel_kph() / 3.6f;
        float slowing_mps2 = std::fmin(0.0f, vehicle.accel_kph_s / vehicle.over_read / 3.6f);
        if (slowing_mps2 > -0.02f) slowing_mps2 = 0.0f;  // 정속이다
        constexpr std::array<int, 5> kAt = {52, 61, 71, 82, 100};
        float mps = ego_mps, x = 0.0f;
        size_t point = 0;
        for (int i = 1; i <= 100; ++i) {
            const float t = i * 0.1f, here_m = way_m + x;
            if (mps < usual_kph / 3.6f) mps += 0.04f;
            for (const Slow &slow : slows) {
                if (here_m >= slow.to_m) continue;
                const float slow_mps = slow.kph / 3.6f, ahead_m = std::fmax(0.0f, slow.from_m - here_m);
                mps = std::fmin(mps, std::sqrt(slow_mps * slow_mps + 2.4f * ahead_m));
                if (ahead_m == 0.0f) road.curvature = std::fmax(road.curvature, slow.curvature);
            }
            const float carried_mps = ego_mps + carry_on * slowing_mps2 * 5.5f * (1.0f - std::exp(-t / 5.5f));
            const float want_mps = slowing_mps2 < 0.0f ? std::fmin(mps, carried_mps) : mps;
            const float plan_mps = std::fmax(0.0f, want_mps + (plan_error ? plan_error(t) : 0.0f));
            x += plan_mps * 0.1f;
            if (i == 35) road.soon_mps = plan_mps;
            if (i == kAt[point]) {
                road.speed_mps[point] = plan_mps;
                road.distance_m[point] = x;
                point = std::min(point + 1, kAt.size() - 1);
            }
        }
        return road;
    }
    void press(int button, double seconds = 0.15) {
        driver_button = button;
        run(seconds);
        driver_button = 0;
        run(0.01);
    }
    // 길게 누르면 그동안 차가 계속 줄거나 빨라지고, 뗀 순간의 속도가 설정 속도가 된다.
    void hold(int button, float end_kph) {
        driver_button = button;
        for (int i = 0; i < 3000 && (button == 1) == (vehicle.cluster_speed_kph < end_kph); ++i) {
            run(0.01);
            vehicle.set_speed_kph = vehicle.cluster_speed_kph + (button == 1 ? 20.0f : -20.0f);
        }
        driver_button = 0;
        vehicle.set_speed_kph = vehicle.cluster_speed_kph;
        run(0.01);
    }
    // 브레이크를 밟아 줄인 뒤 RES로 다시 건다. 순정은 누르고 0.15초 뒤에 걸리므로 그때도 버튼은 눌려 있다.
    void brake_and_resume(float end_kph, double press_s) {
        braking = true;
        cruise = vehicle.cruise_on = false;
        for (int i = 0; i < 3000 && vehicle.cluster_speed_kph > end_kph; ++i) run(0.01);
        braking = false;
        run(0.5);
        driver_button = 1;
        run(0.15);
        cruise = true;
        run(press_s - 0.15);
        driver_button = 0;
        run(0.01);
    }
    void run_to(float place_m) {
        for (int i = 0; i < 12000 && way_m < place_m; ++i) run(0.01);
    }
    void run(double seconds) {
        for (int i = 0; i < static_cast<int>(seconds * 100.0 + 0.5); ++i) {
            now_s += 0.01;
            AdaptiveCruiseInput input = base_input(now_s);
            seen[ticks % 100] = {gap_m, vehicle.wheel_kph()};
            const auto &[seen_gap_m, seen_kph] = seen[(std::max(ticks, camera_delay) - camera_delay) % 100];
            input.driver_button = driver_button;
            input.brake_touched = brake_touched;
            input.body_accel_mps2 = vehicle.body_accel_mps2();
            input.vision_lead_updated = ticks++ % 5 == 0;
            input.vision_lead_valid = lead_kph > 0.0f;
            const float noise = noise_mps == 0.0f ? 0.0f : static_cast<int>(now_s / 0.7) % 2 == 0 ? 1.0f : -1.0f;
            input.vision_lead_distance_m = seen_gap_m + noise;
            input.vision_lead_relative_speed_mps = (lead_kph - seen_kph) / 3.6f + noise * noise_mps;
            input.vision_lead_accel_mps2 = lead_accel_mps2;
            if (input.vision_lead_updated) plan = make_plan();
            input.road = plan;
            input.gas_pressed = gas;
            input.cruise_active = cruise;
            input.brake_pressed = braking;
            const float over_read = vehicle.over_read;
            if (speed_missing_ticks > 0) vehicle.over_read = std::nanf(""), --speed_missing_ticks;
            output = tick(&controller, input, &vehicle);
            vehicle.over_read = over_read;
            if (cruise) vehicle.pull(0.01f, strength);
            if (!cruise) vehicle.stall();
            if (braking) vehicle.cluster_speed_kph -= 0.08f;
            gap_m += (lead_kph - vehicle.wheel_kph()) / 3.6f * 0.01f;
            way_m += vehicle.wheel_kph() / 3.6f * 0.01f;
            lowest_kph = std::fmin(lowest_kph, vehicle.cluster_speed_kph);
            if (lead_kph > 0.0f) smallest_gap_m = std::fmin(smallest_gap_m, gap_m);
            highest_kph = std::fmax(highest_kph, vehicle.cluster_speed_kph);
        }
    }
};

// 5·6 % 내리막에서 앞차가 나타났는데 처음 4초의 SET-가 하나도 안 닿아도 알아채고 다시 눌러 앞차를 따른다. 평지에서만
// 알아채면 추정만 20 낮아진 채 버튼을 멈추고 앞차에 닿는다.
TEST(AdaptiveCruise, LostPressesAreFoundDownhillBehindALead) {
    for (const float downhill_mps2 : {0.49f, 0.59f}) {
        Road road(80.0f);
        road.vehicle.downhill_mps2 = downhill_mps2;
        road.run(8.0);
        road.gap_m = 50.0f;
        road.lead_kph = 60.0f;
        road.vehicle.drop_every = 1;
        road.run(4.0);
        road.vehicle.drop_every = 0;
        road.run(60.0);
        EXPECT_GT(road.smallest_gap_m, 8.0f) << downhill_mps2;
        EXPECT_NEAR(road.vehicle.wheel_kph(), 60.0f, 4.0f) << downhill_mps2;
    }
}

// 살짝 줄이던 중이면 앞차를 놓친 그때 속도를 지키고, 2초 뒤에 천장으로 돌아온다.
TEST(AdaptiveCruise, AfterAGentleSlowdownALostLeadHoldsTheSpeed) {
    Road road(80.0f);
    road.gap_m = 52.0f;
    road.lead_kph = 69.0f;
    road.run(3.5);
    const float lost_kph = road.vehicle.cluster_speed_kph;
    ASSERT_LT(road.vehicle.set_speed_kph, lost_kph - 2.0f);
    road.lead_kph = 0.0f;
    road.run(1.9);
    EXPECT_GT(road.vehicle.set_speed_kph, lost_kph - 4.0f);
    EXPECT_LT(road.vehicle.set_speed_kph, lost_kph + 2.6f);
    road.run(25.0);
    EXPECT_NEAR(road.vehicle.cluster_speed_kph, 80.0f, 2.1f);
}

// 느린 앞차의 인식이 2~4초마다 1초씩 끊겨도 쌓아 둔 감속을 놓지 않는다. 끊긴 사이의 RES+ 하나가 설정을 지금 속도 위로 올리면, 다시
// 보일 때마다 처음부터 줄여야 해서 앞차에 닿는다.
TEST(AdaptiveCruise, ALeadThatDropsOutIsStillSlowedFor) {
    for (unsigned seed = 1; seed <= 40; ++seed) {
        std::mt19937 dice(seed);
        std::uniform_real_distribution<double> wait(2.0, 4.0);
        Road road(85.0f);
        road.vehicle.drop_share = 0.25f;
        road.vehicle.dice.seed(seed);
        road.gap_m = 95.0f;
        constexpr float kLeadKph = 55.0f;
        for (double until = road.now_s + 40.0; road.now_s < until;) {
            road.lead_kph = kLeadKph;
            road.run(wait(dice));
            const float gap_m = road.gap_m, way_m = road.way_m;
            road.lead_kph = 0.0f;
            road.run(1.0);
            road.gap_m = gap_m + kLeadKph / 3.6f - (road.way_m - way_m);
        }
        EXPECT_GT(road.smallest_gap_m, 6.0f) << seed;
    }
}

// 그 앞차가 4초 만에 떠나면 RES+가 실제 설정을 천장 위로 올린다. 비탈이 끝나기를 기다리지 않고 SET-로 되돌린다.
TEST(AdaptiveCruise, AfterLostPressesOnASlopeTheCarDoesNotRunPastTheMaximum) {
    for (const float downhill_mps2 : {0.59f, 0.49f, -0.39f}) {
        Road road(80.0f);
        road.vehicle.downhill_mps2 = downhill_mps2;
        road.run(8.0);
        road.gap_m = 50.0f;
        road.lead_kph = 60.0f;
        road.vehicle.drop_every = 1;
        road.run(4.0);
        road.vehicle.drop_every = 0;
        road.lead_kph = 0.0f;
        road.highest_kph = 0.0f;
        road.run(90.0);
        EXPECT_LE(road.highest_kph, 90.0f) << downhill_mps2;
        EXPECT_NEAR(road.vehicle.cluster_speed_kph, 80.0f, 3.0f) << downhill_mps2;
    }
}

// 앞차가 떠나 빨라지는 도중 느린 차가 40 m 앞에 끼어들고, 그 뒤 3초의 SET-가 안 닿는다. 멎기를 기다리면 그사이 앞차에
// 닿는다. 계속 빨라지는 것만으로 알아챈다.
TEST(AdaptiveCruise, LostPressesAreFoundWhileStillSpeedingUp) {
    Road road(100.0f);
    road.gap_m = 120.0f;
    road.lead_kph = 55.0f;
    road.run(40.0);
    road.lead_kph = 0.0f;
    while (road.vehicle.cluster_speed_kph < 75.0f && road.now_s < 100.0) road.run(0.01);
    ASSERT_GT(road.vehicle.change_kph_s, 0.5f);
    road.gap_m = road.smallest_gap_m = 40.0f;
    road.lead_kph = road.vehicle.wheel_kph() - 10.0f;
    road.vehicle.drop_every = 1;
    road.run(3.0);
    road.vehicle.drop_every = 0;
    road.run(40.0);
    EXPECT_GT(road.smallest_gap_m, 3.0f);
}

// 운전자가 RES+를 길게 눌러 60에서 77까지 올린 것을 되돌리지 않는다: 누른 순간 하나만 셌어도 차가 멎은 77이 천장이다.
// SET을 길게 눌러 100에서 85로 줄이며 건 크루즈도 100으로 되돌리지 않는다.
TEST(AdaptiveCruise, HeldButtonsAreNotUndone) {
    Road road(60.0f);
    road.driver_button = 1;
    while (road.vehicle.cluster_speed_kph < 77.0f && road.now_s < 60.0) {
        road.vehicle.set_speed_kph = road.vehicle.cluster_speed_kph + 20.0f;
        road.run(0.01);
    }
    road.driver_button = 0;
    road.vehicle.set_speed_kph = 77.0f;
    const int presses = road.vehicle.presses;
    road.run(60.0);
    EXPECT_EQ(road.vehicle.presses, presses);
    EXPECT_NEAR(road.output.maximum_speed_kph, 77.0f, 1.5f);

    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    AdaptiveCruiseOutput output;
    for (int i = 0; i < 6000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        const bool held = vehicle.cluster_speed_kph > 85.0f && i < 3000 && vehicle.set_speed_kph != 85.0f;
        if (held) vehicle.set_speed_kph = vehicle.cluster_speed_kph - 20.0f;
        if (!held) vehicle.set_speed_kph = 85.0f;
        input.driver_button = held ? 2 : 0;
        input.driver_set_speed_kph = 100.0f;
        input.ego_speed_kph = vehicle.wheel_kph();
        input.cluster_speed_kph = vehicle.cluster_speed_kph;
        output = controller.update(input);
        ASSERT_EQ(output.command_button, 0) << i;
        vehicle.pull(0.01f);
    }
    EXPECT_NEAR(output.maximum_speed_kph, 85.0f, 2.0f);
}

// 앞차 때문에 설정을 한참 낮춰 줄이는 도중 운전자가 SET-를 한 번 누르면 천장은 그때 속도에서 한 칸 아래다. 우리가 낮춰 둔
// 설정을 기준으로 삼으면 한 번에 24 km/h가 깎인다.
TEST(AdaptiveCruise, ADriverSetWhileSlowingLowersTheMaximumFromTheCurrentSpeed) {
    Road road(100.0f);
    road.gap_m = 45.0f;
    road.lead_kph = 55.0f;
    while (road.vehicle.set_speed_kph > road.vehicle.cluster_speed_kph - 15.0f && road.now_s < 30.0) road.run(0.01);
    const float speed_kph = road.vehicle.cluster_speed_kph;
    road.driver_button = 2;
    road.run(0.12);
    road.driver_button = 0;
    EXPECT_NEAR(road.output.maximum_speed_kph, std::fmin(98.0f, speed_kph - 2.0f), 1.1f);  // 버튼 칸 단위
    road.run(3.0);
    road.lead_kph = 0.0f;
    road.run(60.0);
    EXPECT_NEAR(road.vehicle.cluster_speed_kph, std::fmin(98.0f, speed_kph - 2.0f), 3.0f);
}

// 버튼 사이의 간격: SET-는 0.2초, 지금 속도보다 위로 올리는 RES+는 0.4초, SET- 뒤의 첫 RES+는 1초. 급하지 않으면 원하는
// 차간보다 아무리 가까워도 정한 세기까지만 줄인다.
TEST(AdaptiveCruise, PressesAreSpacedAndStopAtTheWantedStrength) {
    AdaptiveCruiseParams params = cruise_on();
    params.max_deceleration_kph_per_s = 2.0f;
    AdaptiveCruiseController controller(params);
    Vehicle vehicle;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    double last_press_s = 0.0, shortest_set_s = 100.0, shortest_resume_s = 100.0, first_resume_s = 100.0;
    int last_button = 0, previous = 0;
    float strongest_kph_s = 0.0f;
    for (int i = 1; i <= 6000; ++i) {
        const double now = i * 0.01;
        AdaptiveCruiseInput input = base_input(now);
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = now > 5.0 && now < 15.0;
        input.vision_lead_distance_m = 20.0f;
        input.vision_lead_relative_speed_mps = -1.0f;
        const int button = tick(&controller, input, &vehicle).command_button;
        vehicle.pull(0.01f);
        strongest_kph_s = std::fmin(strongest_kph_s, vehicle.accel_kph_s);
        if (button != 0 && previous == 0) {
            const double since_s = now - last_press_s;
            if (button == 2 && last_button == 2) shortest_set_s = std::min(shortest_set_s, since_s);
            if (button == 1 && last_button == 2) first_resume_s = std::min(first_resume_s, since_s);
            if (button == 1 && last_button == 1 && vehicle.set_speed_kph > vehicle.cluster_speed_kph + 2.0f)
                shortest_resume_s = std::min(shortest_resume_s, since_s);
            last_button = button;
            last_press_s = now;
        }
        previous = button;
    }
    EXPECT_NEAR(shortest_set_s, 0.2, 0.011);
    EXPECT_NEAR(shortest_resume_s, 0.2, 0.011);
    EXPECT_GE(first_resume_s, 0.2 - 1e-6);
    EXPECT_NEAR(strongest_kph_s, -2.0f, 0.7f);
}

// 정한 감속으로는 앞차와 1초 차간을 못 지키면 그 한계를 넘겨 순정이 낼 수 있는 만큼 줄인다.
TEST(AdaptiveCruise, AnUrgentApproachUsesAllTheStockCruiseHas) {
    for (const bool urgent : {false, true}) {
        AdaptiveCruiseParams params = cruise_on();
        params.max_deceleration_kph_per_s = 2.0f;
        Road road(100.0f);
        road.controller.update_params(params);
        road.gap_m = urgent ? 60.0f : 35.0f;
        road.lead_kph = urgent ? 65.0f : 90.0f;  // 휠 93.8에서
        float strongest_kph_s = 0.0f;
        for (int i = 0; i < 1500; ++i) {
            road.run(0.01);
            strongest_kph_s = std::fmin(strongest_kph_s, road.vehicle.accel_kph_s);
        }
        EXPECT_NEAR(strongest_kph_s, urgent ? -4.3f : -2.0f, 0.5f) << urgent;
        EXPECT_GT(road.smallest_gap_m, 8.0f) << urgent;
    }
}

// 앞차가 한 번 줄인 뒤 고르게 가면 뒤에서 출렁이지 않고 가라앉는다. 카메라는 우리 차의 움직임을 0.35초 늦게 본다. 2026-12-31
// 주행에서는 44~67 km/h로 가는 앞차 뒤에서 18초마다 43~70 km/h를 오르내렸다.
TEST(AdaptiveCruise, SettlesBehindALeadThatDrivesSteadily) {
    for (const float lead_kph : {40.0f, 60.0f, 80.0f}) {
        Road road((lead_kph + 15.0f) * 1.066f);
        road.camera_delay = 35;
        road.gap_m = 60.0f;
        road.lead_kph = lead_kph + 15.0f;
        road.run(30.0);
        while (road.lead_kph > lead_kph) road.lead_kph -= 0.03f, road.run(0.01);  // 초당 3 km/h
        road.lead_kph = lead_kph;
        road.run(60.0);
        float lowest = 1000.0f, highest = 0.0f;
        const int presses = road.vehicle.presses;
        for (int i = 0; i < 6000; ++i) {
            road.run(0.01);
            lowest = std::fmin(lowest, road.vehicle.cluster_speed_kph);
            highest = std::fmax(highest, road.vehicle.cluster_speed_kph);
        }
        EXPECT_LT(highest - lowest, 3.0f) << lead_kph;
        EXPECT_LT(road.vehicle.presses - presses, 20) << lead_kph;
        EXPECT_NEAR(road.gap_m, 5.0f + 1.8f * lead_kph / 3.6f, 6.0f) << lead_kph;
    }
}

// 브레이크 페달에 발만 닿으면 순정 크루즈는 걸려 있다. 앞차를 따라 줄이는 것은 이어 가고, 올리지만 않는다. 2026-12-31
// 주행에서는 이때 비전 크루즈만 꺼져, 15초 동안 속도를 지킨 채 앞차와 46 m에서 17 m가 됐다.
TEST(AdaptiveCruise, ATouchedBrakeStillSlowsButDoesNotSpeedUp) {
    Road road(80.0f);
    road.brake_touched = true;
    road.gap_m = 50.0f;
    road.lead_kph = 55.0f;
    road.run(20.0);
    EXPECT_LT(road.vehicle.cluster_speed_kph, 65.0f) << "발이 닿아 있어도 줄인다";
    EXPECT_GT(road.smallest_gap_m, 15.0f);
    road.lead_kph = 0.0f;
    const float set_kph = road.vehicle.set_speed_kph;
    road.run(20.0);
    EXPECT_LE(road.vehicle.set_speed_kph, set_kph) << "발이 닿아 있으면 올리지 않는다";
    road.brake_touched = false;
    road.run(40.0);
    EXPECT_NEAR(road.vehicle.cluster_speed_kph, 80.0f, 2.1f) << "발을 떼면 원래 속도로 돌아간다";
}

// 세게 줄이는 도중 변속으로 모터 제동이 1.3초 끊기면 SET- 몇 개가 안 세인 것으로 보고 더 누르므로, 변속이 없을 때보다 더
// 느려진다. 그 폭은 8 km/h까지고, 곧 앞차 속도로 돌아온다.
TEST(AdaptiveCruise, AGearChangeWhileBrakingCostsAFewKph) {
    float lowest_kph[2] = {100.0f, 100.0f};
    for (const bool shift : {false, true}) {
        Road road(100.0f);
        road.gap_m = 80.0f;
        road.lead_kph = 65.0f;
        road.run(5.0);
        ASSERT_LT(road.vehicle.accel_kph_s, -2.5f);
        for (int i = 0; i < 3000; ++i) {
            if (shift && i < 130) road.vehicle.accel_kph_s = std::fmax(road.vehicle.accel_kph_s, -1.8f);
            road.run(0.01);
            lowest_kph[shift] = std::fmin(lowest_kph[shift], road.vehicle.wheel_kph());
        }
        EXPECT_GT(road.smallest_gap_m, 8.0f) << shift;
        EXPECT_NEAR(road.vehicle.wheel_kph(), 65.0f, 3.0f) << shift;
    }
    EXPECT_GT(lowest_kph[1], lowest_kph[0] - 8.0f);
}

// 줄이는 도중 SET- 열 개가 한꺼번에 안 세여도 다시 눌러 계속 줄인다.
TEST(AdaptiveCruise, ManyLostPressesWhileBrakingDoNotStopTheBraking) {
    Road road(100.0f);
    road.gap_m = 75.0f;
    road.lead_kph = 65.0f;
    road.run(5.0);
    ASSERT_LT(road.vehicle.accel_kph_s, -2.5f);
    road.vehicle.set_speed_kph += 20.0f;
    road.run(3.0);
    for (int i = 0; i < 400; ++i) {
        const float set_kph = road.vehicle.set_speed_kph;
        road.run(0.01);
        if (road.vehicle.wheel_kph() > 72.0f) {
            ASSERT_LE(road.vehicle.set_speed_kph, set_kph) << "아직 다가가는데 올린다";
        }
    }
    road.run(20.0);
    EXPECT_GT(road.smallest_gap_m, 8.0f);
}

// 줄이는 도중 SET- 일곱 개가 안 세여 추정이 실제보다 낮으면, 목표가 추정 위로 올라와도 차가 아직 덜 줄고 있는 동안에는 RES+를
// 누르지 않는다.
TEST(AdaptiveCruise, TheSetSpeedIsNotRaisedWhileTheCarSlowsTooLittle) {
    Road road(80.0f);
    road.gap_m = 55.0f;
    road.lead_kph = 50.0f;
    road.run(5.0);
    road.vehicle.set_speed_kph += 14.0f;
    for (int i = 0; i < 1000; ++i) {
        const float set_kph = road.vehicle.set_speed_kph;
        road.run(0.01);
        const bool near = road.gap_m < 5.0f + 1.8f * road.vehicle.wheel_kph() / 3.6f;
        if (near && road.vehicle.wheel_kph() > 56.0f) {
            ASSERT_LE(road.vehicle.set_speed_kph, set_kph) << i;
        }
    }
    EXPECT_GT(road.smallest_gap_m, 15.0f);
}

// 버튼 두 개가 안 세여도(4 km/h) 가감속만으로는 드러나지 않는다. 그 차이가 이어지면 세기에서 빼 원하는 차간을 지킨다.
TEST(AdaptiveCruise, AHiddenOffsetDoesNotWidenTheGap) {
    for (const float hidden_kph : {-4.0f, 4.0f}) {
        Road road(100.0f);
        road.gap_m = 60.0f;
        road.lead_kph = 70.0f;
        road.run(60.0);
        road.vehicle.set_speed_kph += hidden_kph;
        road.run(40.0);
        EXPECT_NEAR(road.gap_m, 5.0f + 1.8f * 70.0f / 3.6f, 8.0f) << hidden_kph;
        EXPECT_NEAR(road.vehicle.wheel_kph(), 70.0f, 2.5f) << hidden_kph;
    }
}

// 모델이 앞차가 줄인다고 하면 속도 차이가 벌어지기 전에 먼저 줄인다.
TEST(AdaptiveCruise, ALeadThatStartsToBrakeIsAnsweredEarlier) {
    float nearest_m[2] = {};
    for (const bool told : {false, true}) {
        Road road(80.0f);
        road.gap_m = 5.0f + 1.8f * 80.0f / 1.066f / 3.6f;
        road.lead_kph = 80.0f / 1.066f;
        road.run(20.0);
        road.lead_accel_mps2 = told ? -0.6f : 0.0f;
        for (int i = 0; i < 1000; ++i) {
            road.lead_kph -= 0.6f * 3.6f * 0.01f;
            road.run(0.01);
        }
        road.lead_accel_mps2 = 0.0f;
        road.run(20.0);
        nearest_m[told] = road.smallest_gap_m;
    }
    EXPECT_GT(nearest_m[1], nearest_m[0] + 1.0f);
    EXPECT_GT(nearest_m[1], 15.0f);
}

// 휠 속도가 잠깐 끊겨도 앞차가 멈춘 것으로 보지 않는다: 앞차 속도는 우리 속도에 상대속도를 더한 값이다.
TEST(AdaptiveCruise, AMissingWheelSpeedIsNotAStandingLead) {
    for (const int missing_ticks : {5, 30, 100}) {
        Road road(80.0f);
        road.gap_m = 5.0f + 1.8f * 75.0f / 3.6f;
        road.lead_kph = 75.0f;
        road.run(30.0);
        const int presses = road.vehicle.presses;
        const float set_kph = road.vehicle.set_speed_kph;
        road.speed_missing_ticks = missing_ticks;
        road.run(10.0);
        EXPECT_LE(road.vehicle.presses, presses + 1) << missing_ticks;
        EXPECT_NEAR(road.vehicle.set_speed_kph, set_kph, 2.1f) << missing_ticks;
    }
}

// 순정이 우리 버튼을 셋 중 하나꼴로 안 세면 길게 줄이는 동안 추정이 실제 설정보다 한참 낮아진다. 추정으로는 이미 한계만큼
// 벌렸어도 차가 요구보다 약하게 줄면 더 누른다.
TEST(AdaptiveCruise, PressesGoOnWhenTheEstimateIsAtTheStrengthLimit) {
    Road road(110.0f);
    road.gap_m = 5.0f + 1.8f * 110.0f / 1.066f / 3.6f;
    road.lead_kph = 110.0f / 1.066f;
    road.run(20.0);
    road.vehicle.drop_every = 3;
    for (int i = 0; i < 2500; ++i) {
        road.lead_kph -= 2.0f / 1.066f * 0.01f;
        road.run(0.01);
    }
    road.run(15.0);
    EXPECT_GT(road.smallest_gap_m, 16.0f);
}

// 버튼은 다 세였는데 차가 모델보다 약한 것이면, 누를수록 실제 설정만 낮아져 앞차보다 한참 느려진다. 끼어든 앞차와 벌어지기
// 시작하면 더 누르지 않는다.
TEST(AdaptiveCruise, AWeakStockCruiseIsNotPushedFarUnderTheLead) {
    Road road(100.0f);
    road.strength = 0.8f;
    road.gap_m = 20.0f;
    road.lead_kph = 95.0f / 1.066f;
    float lowest_kph = 100.0f, farthest_below_kph = 0.0f;
    for (int i = 0; i < 4000; ++i) {
        road.run(0.01);
        lowest_kph = std::fmin(lowest_kph, road.vehicle.cluster_speed_kph);
        farthest_below_kph =
            std::fmax(farthest_below_kph, road.output.commanded_speed_kph - road.vehicle.set_speed_kph);
    }
    EXPECT_GT(lowest_kph, 78.0f);
    EXPECT_LE(farthest_below_kph, 8.1f) << "추정에 없는 SET-";
}

// SET-가 5초 동안 하나도 안 세여도 누르기를 멈추지 않고, 다시 세이면 곧 앞차를 따른다.
TEST(AdaptiveCruise, PressesGoOnWhileNoneOfThemCount) {
    Road road(60.0f);
    road.gap_m = 50.0f;
    road.lead_kph = 38.7f / 1.066f;
    road.run(1.5);
    road.vehicle.drop_every = 1;
    const int presses = road.vehicle.presses;
    road.run(5.0);
    EXPECT_GT(road.vehicle.presses - presses, 6);
    road.vehicle.drop_every = 0;
    ASSERT_GT(road.vehicle.set_speed_kph, 40.0f);
    road.run(4.0);
    EXPECT_LT(road.vehicle.set_speed_kph, 39.0f);
    road.run(30.0);
    EXPECT_GT(road.smallest_gap_m, 7.0f);
}

// 설정의 가장 약한 세기에서도 앞차를 따라간다: 한 칸(2 km/h)보다 가까이는 벌릴 수 없으므로 한 칸은 벌린다.
TEST(AdaptiveCruise, TheWeakestSettingsStillFollow) {
    for (const float strength : {0.5f, 1.0f}) {
        AdaptiveCruiseParams params = cruise_on();
        params.max_acceleration_kph_per_s = strength;
        Road faster(100.0f);
        faster.gap_m = 5.0f + 1.8f * 56.0f / 3.6f;
        faster.lead_kph = 56.0f;
        while (faster.vehicle.wheel_kph() > 57.0f && faster.now_s < 60.0) faster.run(0.01);
        faster.controller.update_params(params);
        faster.run(20.0);
        faster.lead_kph = 66.0f;
        faster.run(60.0);
        EXPECT_GT(faster.vehicle.wheel_kph(), 65.0f) << strength;
        EXPECT_LT(faster.gap_m, strength < 0.75f ? 110.0f : 60.0f) << strength;

        params = cruise_on();
        params.max_deceleration_kph_per_s = strength;
        Road slower(80.0f);
        slower.controller.update_params(params);
        slower.gap_m = 90.0f;
        slower.lead_kph = 64.0f;
        slower.run(6.0);
        EXPECT_LT(slower.vehicle.set_speed_kph, 79.0f) << strength << ": 멀리서부터 약하게 줄인다";
        slower.run(60.0);
        EXPECT_GT(slower.smallest_gap_m, 12.0f) << strength;
    }
}

// 순정 크루즈가 실측의 3분의 1 세기로만 답하는 차에서도 설정이 한없이 달아나지 않는다: 줄였다가 천장으로 돌아오고, 천장을
// 크게 넘지 않는다.
TEST(AdaptiveCruise, AWeakCarStaysUnderControl) {
    for (const float limit_kph_per_s : {2.0f, 3.0f, 5.0f}) {
        AdaptiveCruiseParams params = cruise_on();
        params.max_acceleration_kph_per_s = limit_kph_per_s;
        AdaptiveCruiseController controller(params);
        Vehicle vehicle;
        vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
        activate(&controller, &vehicle);
        float highest_kph = 0.0f, highest_set = 0.0f;
        for (int i = 1; i <= 30000; ++i) {
            AdaptiveCruiseInput input = base_input(i * 0.01);
            input.vision_lead_updated = (i % 5 == 0);
            input.vision_lead_valid = i <= 4000;
            input.vision_lead_distance_m = 33.0f;
            input.vision_lead_relative_speed_mps = (60.0f - vehicle.cluster_speed_kph) / 3.84f;
            tick(&controller, input, &vehicle);
            vehicle.pull(0.01f, 0.33f);
            if (i == 4000) {
                ASSERT_LT(vehicle.cluster_speed_kph, 75.0f) << limit_kph_per_s;
            }
            highest_kph = std::fmax(highest_kph, vehicle.cluster_speed_kph);
            highest_set = std::fmax(highest_set, vehicle.set_speed_kph);
        }
        EXPECT_LE(highest_kph, 104.0f) << limit_kph_per_s;
        EXPECT_LE(highest_set, 160.0f) << limit_kph_per_s << ": 안 세인 버튼으로 읽고 끝없이 벌리지 않는다";
        EXPECT_NEAR(vehicle.cluster_speed_kph, 100.0f, 4.0f) << limit_kph_per_s;
    }
}

// 앞차 뒤에서 줄였다가 앞차가 떠나면 운전자가 정한 속도로 돌아온다. 줄이던 중의 RES+는 그때 속도에서 세어 설정에 끝수가
// 남으므로, 반 칸(1 km/h) 안이면 된다.
TEST(AdaptiveCruise, TheReturnEndsAtTheDriversSpeed) {
    for (const auto &[maximum_kph, slow_kph] :
         {std::array<float, 2>{60.0f, 40.0f}, {80.0f, 40.0f}, {80.7f, 57.0f}, {96.3f, 40.0f}, {100.0f, 63.0f}}) {
        Road road(maximum_kph);
        road.gap_m = 50.0f;
        road.lead_kph = maximum_kph / 1.066f;
        while (road.lead_kph > slow_kph / 1.066f) {  // 앞차가 초당 1.5 km/h씩 줄인다
            road.lead_kph -= 0.15f;
            road.run(0.1);
        }
        road.run(25.0);
        ASSERT_LT(road.vehicle.cluster_speed_kph, slow_kph + 5.0f) << maximum_kph << " " << slow_kph;
        road.lead_kph = 0.0f;
        road.run(75.0);
        EXPECT_NEAR(road.vehicle.set_speed_kph, maximum_kph, 1.01f) << maximum_kph << " " << slow_kph;
        EXPECT_NEAR(road.vehicle.cluster_speed_kph, maximum_kph, 1.3f) << maximum_kph << " " << slow_kph;
    }
}

// 앞차가 떠난 뒤 RES+가 15초 동안 하나도 안 닿아도, 닿기 시작하면 천장으로 돌아간다.
TEST(AdaptiveCruise, LostResumesAreTriedAgainLater) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    for (int i = 1; i <= 8000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = i < 2500;
        input.vision_lead_distance_m = 33.0f;
        input.vision_lead_relative_speed_mps = (60.0f - vehicle.cluster_speed_kph) / 3.84f;
        vehicle.drop_every = i >= 2500 && i < 4200 ? 1 : 0;
        tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        if (i == 4200) {
            ASSERT_LT(vehicle.cluster_speed_kph, 75.0f) << "버튼이 하나도 안 닿았다";
        }
    }
    EXPECT_NEAR(vehicle.cluster_speed_kph, 100.0f, 3.0f);
}

// 그래도 한없이 되풀이하지는 않는다: 차가 못 따라오는 것이면 실제 설정만 올라간다. 그러다 풀려도 천장을 크게 넘기 전에
// SET-로 되돌린다.
TEST(AdaptiveCruise, ResumeIsNotRepeatedForeverAtOneSpeed) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    float highest_set_kph = 0.0f, highest_kph = 0.0f;
    for (int i = 1; i <= 18000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = i < 2500;
        input.vision_lead_distance_m = 25.0f;
        input.vision_lead_relative_speed_mps = (70.0f - vehicle.cluster_speed_kph) / 3.84f;
        tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        if (i > 3500 && i <= 12000 && vehicle.cluster_speed_kph > 90.0f)
            vehicle.cluster_speed_kph = 90.0f, vehicle.stall();
        highest_set_kph = std::fmax(highest_set_kph, vehicle.set_speed_kph);
        if (i > 12000) highest_kph = std::fmax(highest_kph, vehicle.cluster_speed_kph);
    }
    EXPECT_LE(highest_set_kph, 150.0f);
    EXPECT_LE(highest_kph, 126.0f);
    EXPECT_NEAR(vehicle.cluster_speed_kph, 100.0f, 3.0f);
}

// 클러스터/휠 비가 학습 범위를 벗어나면 두 척도를 비교할 근거가 없다.
// 그 상태에서 판단하면 원래 버그가 그대로 재현된다.
TEST(AdaptiveCruise, NoCommandsWithoutALearnedScale) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.over_read = 1.60f;  // 범위 밖
    activate(&controller, &vehicle);
    int commands = 0;
    for (int i = 1; i <= 6000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.vision_lead_updated = true;
        input.vision_lead_valid = true;
        const float wheel_mps = vehicle.wheel_kph() / 3.6f;
        input.vision_lead_distance_m = 5.0f + 1.8f * wheel_mps;
        input.vision_lead_relative_speed_mps = 0.0f;
        if (tick(&controller, input, &vehicle).command_button != 0) ++commands;
        vehicle.pull(0.01f);
    }
    ASSERT_EQ(commands, 0) << "클러스터/휠 비가 비정상이면 명령을 모두 막는다";
    ASSERT_NEAR(vehicle.set_speed_kph, 80.0f, 0.001f) << "클러스터/휠 비가 비정상이면 설정 속도를 건드리지 않는다";
}

// 차량 스텝이 2 km/h가 아니면(롱프레스형 10 km/h) 예전에는 SET-/RES+가 번갈아
// 나오며 설정 속도가 무한 왕복했다.
TEST(AdaptiveCruise, NoLimitCycleWithACoarseVehicleStep) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.step_kph = 10.0f;
    activate(&controller, &vehicle);
    int presses = 0, previous = 0;
    for (int i = 1; i <= 6000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.vision_lead_updated = true;
        input.vision_lead_valid = true;
        const float wheel_mps = vehicle.wheel_kph() / 3.6f;
        input.vision_lead_distance_m = 5.0f + 1.8f * wheel_mps;
        input.vision_lead_relative_speed_mps = 0.0f;
        const AdaptiveCruiseOutput output = tick(&controller, input, &vehicle);
        if (output.command_button != 0 && previous == 0) ++presses;
        previous = output.command_button;
        vehicle.pull(0.01f);
    }
    ASSERT_LE(presses, 2) << "차의 설정 스텝이 커도 오르내림을 반복하지 않는다";
}

// 느린 앞차는 실제로 따라가야 한다 — 위 안전장치들이 기능 자체를 죽이지
// 않았는지 확인한다.
TEST(AdaptiveCruise, SlowerLeadIsActuallyFollowed) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    float gap = 60.0f;
    const float lead_mps = 50.0f / 3.6f;
    for (int i = 1; i <= 18000; ++i) {  // 180초
        AdaptiveCruiseInput input = base_input(i * 0.01);
        const float ego_mps = vehicle.wheel_kph() / 3.6f;
        gap = std::fmax(1.0f, gap + (lead_mps - ego_mps) * 0.01f);
        input.vision_lead_updated = true;
        input.vision_lead_valid = true;
        input.vision_lead_distance_m = gap;
        input.vision_lead_relative_speed_mps = lead_mps - ego_mps;
        tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
    }
    const float ego_kph = vehicle.wheel_kph();
    ASSERT_NEAR(ego_kph, 50.0f, 3.0f) << "느린 앞차를 실제로 그 속도로 따라간다";
    const float desired_gap = 5.0f + 1.8f * ego_kph / 3.6f;
    ASSERT_NEAR(gap, desired_gap, 7.0f) << "느린 앞차를 원하는 간격 근처에서 따라간다";
}

// 운전자가 가속 페달로 설정 속도보다 빨리 달리는 것은 버튼 유실이 아니다. 예전에는 클러스터가 추정보다
// 5초 넘게 빠르면 "SET-이 안 먹었다"로 보고 30초 물러났고, 페달을 계속 밟는 동안 5초마다 다시 걸었다.
// 그래서 페달을 뗀 뒤 앞차에 붙는 동안에도 SET-이 나가지 않았다(2026-10-10 주행).
TEST(AdaptiveCruise, PedalOverrideIsNotAMissedCommand) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    double t = 0.0;
    for (int i = 0; i < 3000; ++i) {  // 30초 동안 페달로 95까지
        AdaptiveCruiseInput input = base_input(t += 0.01);
        input.gas_pressed = true;
        vehicle.cluster_speed_kph = std::fmin(95.0f, vehicle.cluster_speed_kph + 0.02f);
        ASSERT_EQ(tick(&controller, input, &vehicle).command_button, 0);
    }
    const double release_s = t;
    double first_set_s = -1.0;
    AdaptiveCruiseOutput output;
    for (int i = 0; i < 2000; ++i) {  // 페달을 떼자 느린 앞차가 가깝다
        AdaptiveCruiseInput input = base_input(t += 0.01);
        input.vision_lead_updated = true;
        input.vision_lead_valid = true;
        input.vision_lead_distance_m = 25.0f;
        input.vision_lead_relative_speed_mps = -3.0f;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        if (output.command_button == 2 && first_set_s < 0.0) first_set_s = t;
    }
    ASSERT_GT(first_set_s, 0.0) << "페달을 뗀 뒤 앞차에 SET-을 낸다";
    ASSERT_LT(first_set_s - release_s, 10.0) << "페달 사용을 이유로 30초 물러나 있지 않는다";
    ASSERT_NEAR(output.maximum_speed_kph, 80.0f, 0.01f) << "페달로 달린 속도를 상한으로 굳히지 않는다";
}

// 되돌리는 중에 페달로 앞서 나가도 그 속도를 설정 속도로 읽지 않는다: 읽으면 페달을 뗀 뒤 RES+가 나가지 않는다.
TEST(AdaptiveCruise, PedalSpeedIsNotTheSetSpeed) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    AdaptiveCruiseOutput output;
    double t = 0.0;
    while (t < 60.0 && output.command_button != 1) {  // 20초 동안 앞차로 줄이고, 떠난 뒤 첫 RES+까지
        AdaptiveCruiseInput input = base_input(t += 0.01);
        input.vision_lead_updated = true;
        input.vision_lead_valid = t < 20.0;
        input.vision_lead_distance_m = 25.0f;
        input.vision_lead_relative_speed_mps = -3.0f;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
    }
    ASSERT_EQ(output.command_button, 1);
    ASSERT_LT(output.commanded_speed_kph, 70.0f);
    const float commanded_kph = output.commanded_speed_kph;
    for (int i = 0; i < 1000; ++i) {
        AdaptiveCruiseInput input = base_input(t += 0.01);
        input.gas_pressed = true;
        vehicle.cluster_speed_kph += 0.02f;
        output = tick(&controller, input, &vehicle);
    }
    EXPECT_NEAR(output.commanded_speed_kph, commanded_kph, 0.001f);
    for (int i = 0; i < 100; ++i) {  // 페달을 뗀 직후에는 아직 빨라지고 있다
        output = tick(&controller, base_input(t += 0.01), &vehicle);
        vehicle.cluster_speed_kph += 0.01f;
    }
    EXPECT_NEAR(output.commanded_speed_kph, vehicle.set_speed_kph, 0.6f) << "그사이 우리가 누른 만큼만 오른다";
}

// 정속 중 오르막에서 잠깐 처진 속도는 설정이 아니다: 순정이 스스로 메우므로 RES+를 보태지 않는다.
TEST(AdaptiveCruise, ASagInSteadyCruiseIsLeftToTheStockCruise) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    for (int i = 1; i <= 6000; ++i) {
        const float sag_kph = i > 2000 && i <= 4000 ? std::fmin(3.0f, 0.01f * static_cast<float>(i - 2000)) : 0.0f;
        vehicle.cluster_speed_kph = 80.0f - sag_kph;
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.body_accel_mps2 = i > 1800 && i <= 4200 ? 0.6f : 0.0f;  // 6 % 오르막
        ASSERT_EQ(tick(&controller, input, &vehicle).command_button, 0) << i;
    }
}

// 운전자가 버튼을 놓은 뒤 2초는 앞차가 가까워도 누르지 않는다.
TEST(AdaptiveCruise, WaitsTwoSecondsAfterTheDriver) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    double first_set_s = -1.0;
    for (int i = 1; i <= 2000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.driver_button = i > 1000 && i <= 1012 ? 1 : 0;
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = i > 1000;
        input.vision_lead_distance_m = 15.0f;
        input.vision_lead_relative_speed_mps = -5.0f;
        if (tick(&controller, input, &vehicle).command_button == 2 && first_set_s < 0.0) first_set_s = i * 0.01;
    }
    EXPECT_NEAR(first_set_s, 12.12, 0.02);
}

// 앞차 뒤에서 100을 60~70으로 줄여 둔 차. now_s 40초에 앞차가 떠난 상태로 끝난다.
void slow_behind_a_lead(AdaptiveCruiseController *controller, Vehicle *vehicle) {
    vehicle->set_speed_kph = vehicle->cluster_speed_kph = 100.0f;
    activate(controller, vehicle);
    for (int i = 1; i <= 4000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = true;
        input.vision_lead_distance_m = 33.0f;
        input.vision_lead_relative_speed_mps = (60.0f - vehicle->cluster_speed_kph) / 3.84f;
        tick(controller, input, vehicle);
        vehicle->pull(0.01f);
    }
    ASSERT_LT(vehicle->cluster_speed_kph, 71.0f);
}

// SET- 한 번이 1.2 km/h인 차는 추정이 먼저 앞차 속도에 닿는다. 덜 줄어든 속도에 정착하면 추정을 올려 마저 줄인다.
TEST(AdaptiveCruise, SlowsTheRestWhenThePressesFellShort) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.step_kph = 1.2f;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    for (int i = 1; i <= 9000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = true;
        input.vision_lead_distance_m = 45.0f;
        input.vision_lead_relative_speed_mps = (80.0f - vehicle.cluster_speed_kph) / 3.84f;
        tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
    }
    EXPECT_NEAR(vehicle.cluster_speed_kph, 80.0f, 4.0f);
}

// 앞차가 떠난 뒤 운전자가 RES+를 누르면 원래 천장으로 돌아가고, SET-를 누르면 그때 속도에 머문다. SET- 두 번 뒤의 RES+
// 한 번은 여전히 내리는 조작이다.
TEST(AdaptiveCruise, DriverResumeKeepsTheMaximumAndSetLowersIt) {
    for (const auto &buttons : {std::array<int, 3>{1, 0, 0}, {2, 0, 0}, {2, 2, 1}}) {
        AdaptiveCruiseController controller(cruise_on());
        Vehicle vehicle;
        slow_behind_a_lead(&controller, &vehicle);
        const float slowed_kph = vehicle.cluster_speed_kph;
        AdaptiveCruiseOutput output;
        for (int i = 1; i <= 15000; ++i) {
            AdaptiveCruiseInput input = base_input(40.0 + i * 0.01);
            if (i > 100 && i <= 250 && (i - 101) % 50 < 12) input.driver_button = buttons[(i - 101) / 50];
            output = tick(&controller, input, &vehicle);
            vehicle.pull(0.01f);
        }
        const float expected_kph = buttons[0] == 1 ? 100.0f : slowed_kph;
        EXPECT_NEAR(output.maximum_speed_kph, expected_kph, 4.5f) << buttons[0] << buttons[1] << buttons[2];
        EXPECT_NEAR(vehicle.cluster_speed_kph, expected_kph, 4.5f) << buttons[0] << buttons[1] << buttons[2];
    }
}

// 줄여 둔 채 브레이크로 꺼진 크루즈를 RES로 다시 걸면, 차의 설정은 줄여 둔 속도이고 천장은 100이다. 지난 세션을
// 이어 곧바로 천장으로 올라가고, 실제 설정은 천장을 한 스텝 넘게 넘지 않는다.
TEST(AdaptiveCruise, ResumeAfterBrakingReturnsToTheMaximum) {
    for (const float step_kph : {1.6f, 2.0f}) {
        AdaptiveCruiseController controller(cruise_on());
        Vehicle vehicle;
        vehicle.step_kph = step_kph;
        slow_behind_a_lead(&controller, &vehicle);
        float highest_set = 0.0f;
        for (int i = 1; i <= 20000; ++i) {
            AdaptiveCruiseInput input = base_input(40.0 + i * 0.01);
            input.brake_pressed = i <= 200;
            input.cruise_active = i > 420;
            input.driver_button = i > 400 && i <= 412 ? 1 : 0;
            if (input.cruise_active) {
                vehicle.pull(0.01f);
            } else {
                vehicle.cluster_speed_kph -= input.brake_pressed ? 0.05f : 0.01f;
            }
            const float before_kph = vehicle.set_speed_kph;
            input.ego_speed_kph = vehicle.wheel_kph();
            input.cluster_speed_kph = vehicle.cluster_speed_kph;
            input.driver_set_speed_kph = 100.0f;
            const int button = controller.update(input).command_button;
            vehicle.apply(button);
            if (!input.cruise_active) {
                ASSERT_EQ(vehicle.set_speed_kph, before_kph) << "꺼진 동안에는 누르지 않는다";
            }
            highest_set = std::fmax(highest_set, vehicle.set_speed_kph);
        }
        EXPECT_NEAR(vehicle.cluster_speed_kph, 100.0f, 3.5f) << step_kph;
        EXPECT_LE(highest_set, 100.0f + step_kph) << step_kph;
    }
}

// 브레이크로 끈 크루즈를 앞차 뒤에서 RES로 다시 걸면 순정은 마지막 설정으로 돌아간다. 우리가 60으로 줄여 둔 뒤면 SET-를
// 더 쌓지 않고, 100 그대로였으면 앞차 속도까지 SET-를 낸다.
TEST(AdaptiveCruise, ResumeBehindALeadContinuesFromTheLastSetSpeed) {
    for (const bool slowed : {true, false}) {
        AdaptiveCruiseController controller(cruise_on());
        Vehicle vehicle;
        if (slowed) {
            slow_behind_a_lead(&controller, &vehicle);
        } else {
            vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
            activate(&controller, &vehicle);
            for (int i = 1; i <= 4000; ++i) tick(&controller, base_input(i * 0.01), &vehicle);
        }
        const float before_kph = vehicle.set_speed_kph;
        float lowest_set = 1000.0f;
        for (int i = 1; i <= 4000; ++i) {
            AdaptiveCruiseInput input = base_input(40.0 + i * 0.01);
            input.brake_pressed = i <= 200;
            input.cruise_active = i > 420;
            input.driver_button = i > 400 && i <= 412 ? 1 : 0;
            input.vision_lead_updated = (i % 5 == 0);
            input.vision_lead_valid = i > 420;
            input.vision_lead_distance_m = 33.0f;
            input.vision_lead_relative_speed_mps = (60.0f - vehicle.cluster_speed_kph) / 3.84f;
            if (input.brake_pressed) vehicle.cluster_speed_kph = std::fmax(55.0f, vehicle.cluster_speed_kph - 0.2f);
            if (input.cruise_active) vehicle.pull(0.01f);
            input.ego_speed_kph = vehicle.wheel_kph();
            input.cluster_speed_kph = vehicle.cluster_speed_kph;
            input.driver_set_speed_kph = 100.0f;
            vehicle.apply(controller.update(input).command_button);
            lowest_set = std::fmin(lowest_set, vehicle.set_speed_kph);
        }
        EXPECT_GE(lowest_set, 44.0f) << before_kph;
        EXPECT_LE(vehicle.set_speed_kph, 66.0f) << before_kph;
    }
}

// 브레이크로 끈 뒤 SET으로 새로 걸면 그때 속도가 천장이다: 지난 세션의 100으로 올라가지 않는다.
TEST(AdaptiveCruise, SetAfterBrakingStartsAfresh) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    slow_behind_a_lead(&controller, &vehicle);
    AdaptiveCruiseOutput output;
    for (int i = 1; i <= 3000; ++i) {
        AdaptiveCruiseInput input = base_input(40.0 + i * 0.01);
        input.brake_pressed = i <= 200;
        input.cruise_active = i > 420;
        input.driver_button = i > 400 && i <= 412 ? 2 : 0;
        if (input.brake_pressed) vehicle.cluster_speed_kph = 50.0f;
        input.ego_speed_kph = vehicle.wheel_kph();
        input.cluster_speed_kph = vehicle.cluster_speed_kph;
        input.driver_set_speed_kph = 50.0f;
        output = controller.update(input);
        ASSERT_EQ(output.command_button, 0) << i;
    }
    EXPECT_NEAR(output.maximum_speed_kph, 50.0f, 0.01f);
}

// SET- 펄스 도중에 브레이크를 밟아 크루즈가 꺼지고 RES로 다시 걸면, 끊긴 펄스의 남은 프레임이 다시 걸리는 틱에 나가지
// 않는다. 나가면 순정 설정이 한 칸 틀어지고 추정은 그것을 모른다. 첫 자동 명령은 다시 건 뒤 kFirstPressS 뒤다.
TEST(AdaptiveCruise, ABrakeInsideAPulseDoesNotResendItOnResume) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    auto lead_input = [&](double now_s) {
        AdaptiveCruiseInput input = base_input(now_s);
        input.vision_lead_updated = static_cast<int>(now_s * 100.0 + 0.5) % 5 == 0;
        input.vision_lead_valid = true;
        input.vision_lead_distance_m = 33.0f;
        input.vision_lead_relative_speed_mps = (60.0f - vehicle.cluster_speed_kph) / 3.84f;
        return input;
    };
    // 첫 SET- 펄스가 시작되는 틱을 찾는다
    int pulse_tick = 0;
    for (int i = 1; i <= 4000 && pulse_tick == 0; ++i) {
        if (tick(&controller, lead_input(i * 0.01), &vehicle).command_button == 2) pulse_tick = i;
        vehicle.pull(0.01f);
    }
    ASSERT_GT(pulse_tick, 0);
    // 펄스 두 번째 프레임에 브레이크: 크루즈가 꺼진다. 3초 뒤 RES를 0.1초 누르고, 0.2초 뒤 순정이 다시 걸린다.
    const int brake_tick = pulse_tick + 1;
    const int engage_tick = brake_tick + 331;
    for (int i = brake_tick; i <= engage_tick + 150; ++i) {
        AdaptiveCruiseInput input = lead_input(i * 0.01);
        input.brake_pressed = i < brake_tick + 100;
        input.cruise_active = i >= engage_tick;
        input.driver_button = i >= brake_tick + 300 && i < brake_tick + 310 ? 1 : 0;
        const int button = tick(&controller, input, &vehicle).command_button;
        if (input.cruise_active) vehicle.pull(0.01f);
        if (i < engage_tick + 100) {
            ASSERT_EQ(button, 0) << "tick " << i - brake_tick << " after the brake";
        }
    }
}

// 정속 중 운전자가 RES+로 올린 속도를 SET-로 되돌리지 않는다. 운전자가 누른 한 번은 2.5 km/h까지 먹어(2026-12-23 녹화)
// 우리가 센 것보다 빨라진다.
TEST(AdaptiveCruise, DriverResumeRaisesTheMaximum) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.step_kph = 2.5f;
    activate(&controller, &vehicle);
    AdaptiveCruiseOutput output;
    for (int i = 1; i <= 6000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        if (i > 1000 && i <= 1250 && (i - 1001) % 50 < 12) input.driver_button = 1;  // 다섯 번
        output = tick(&controller, input, &vehicle);
        ASSERT_EQ(output.command_button, 0) << i;
        vehicle.pull(0.01f);
    }
    EXPECT_NEAR(vehicle.cluster_speed_kph, 92.5f, 0.8f);
    EXPECT_NEAR(output.maximum_speed_kph, 92.5f, 1.0f);
}

// 페달로 올린 뒤 누른 SET은 그 속도를 잡는다(2026-12-06 녹화: 줄여 둔 39에서 59까지 밟고 SET, 페달을 떼도 59).
TEST(AdaptiveCruise, SetWhileOnThePedalTakesThatSpeed) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    slow_behind_a_lead(&controller, &vehicle);
    AdaptiveCruiseOutput output;
    for (int i = 1; i <= 4000; ++i) {
        AdaptiveCruiseInput input = base_input(40.0 + i * 0.01);
        input.gas_pressed = i <= 700;
        if (input.gas_pressed) vehicle.cluster_speed_kph = std::fmin(85.0f, vehicle.cluster_speed_kph + 0.04f);
        input.driver_button = i > 680 && i <= 692 ? 2 : 0;
        vehicle.previous_driver_button = input.driver_button;
        if (input.driver_button != 0) vehicle.set_speed_kph = vehicle.cluster_speed_kph;
        output = tick(&controller, input, &vehicle);
        if (i > 680) {
            ASSERT_EQ(output.command_button, 0) << i;
        }
        if (i == 700) {
            EXPECT_NEAR(output.maximum_speed_kph, 85.0f, 0.1f) << "정착하기 전에도 안다";
        }
    }
    EXPECT_NEAR(output.maximum_speed_kph, 85.0f, 0.1f);
}

// 운전자가 SET-로 96까지 내린 직후 앞차를 따라 줄여도 천장은 96이다: 앞차가 떠나면 거기까지 돌아온다.
TEST(AdaptiveCruise, ALeadRightAfterTheDriversSetDoesNotLowerTheMaximum) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.step_kph = 3.0f;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    AdaptiveCruiseOutput output;
    for (int i = 1; i <= 18000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        if (i > 1000 && i <= 1100 && (i - 1001) % 50 < 12) input.driver_button = 2;  // 두 번
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = i > 1200 && i <= 9000;
        input.vision_lead_distance_m = 45.0f;
        input.vision_lead_relative_speed_mps = (70.0f - vehicle.cluster_speed_kph) / 3.84f;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        if (i == 9000) {
            ASSERT_LT(vehicle.cluster_speed_kph, 82.0f);
        }
    }
    EXPECT_NEAR(output.maximum_speed_kph, 96.0f, 0.01f);
    EXPECT_NEAR(vehicle.cluster_speed_kph, 96.0f, 3.1f);
}

// 8 % 내리막에서 앞차 때문에 SET-를 눌러도 차가 줄지 않다가 앞차가 떠난다. 그 속도를 설정으로 읽으면 RES+를 내지 않아,
// 평지에서 우리가 낮춰 둔 설정까지 줄어든 채 머문다.
TEST(AdaptiveCruise, ADescentBehindALeadIsNotTheSetSpeed) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    for (int i = 1; i <= 12000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = i > 1000 && i <= 1430;
        input.vision_lead_distance_m = 25.0f;
        input.vision_lead_relative_speed_mps = -4.0f;
        input.body_accel_mps2 = i > 800 && i <= 2000 ? -0.8f : 0.0f;
        tick(&controller, input, &vehicle);
        if (i > 2000) vehicle.pull(0.01f);  // 20초까지 내리막이라 100 그대로
    }
    EXPECT_NEAR(vehicle.cluster_speed_kph, 100.0f, 2.1f);
}

// 정속 중 브레이크를 밟고 RES로 다시 걸면 순정이 스스로 원래 속도로 돌아간다. 막 빨라지기 시작하는 바닥의 속도를
// 설정으로 읽어 RES+를 보태지 않는다.
TEST(AdaptiveCruise, TheTurnAfterResumeIsNotTheSetSpeed) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    for (int i = 1; i <= 400; ++i) tick(&controller, base_input(i * 0.01), &vehicle);
    for (int i = 1; i <= 9000; ++i) {
        AdaptiveCruiseInput input = base_input(4.0 + i * 0.01);
        input.brake_pressed = i <= 400;  // 4초 동안 70까지
        input.cruise_active = i > 900;
        input.driver_button = (i > 880 && i <= 892) || (i > 930 && i <= 942) ? 1 : 0;  // 다시 걸고 한 칸 위
        if (input.brake_pressed) vehicle.cluster_speed_kph -= 0.075f;
        if (i == 881) vehicle.set_speed_kph = 100.0f;
        if (i == 931) vehicle.set_speed_kph = 102.0f;
        if (i == 900) vehicle.accel_kph_s = -1.5f;  // 1초쯤 더 줄다가 빨라진다
        if (input.cruise_active) vehicle.pull(0.01f);
        input.ego_speed_kph = vehicle.wheel_kph();
        input.cluster_speed_kph = vehicle.cluster_speed_kph;
        input.driver_set_speed_kph = 100.0f;
        ASSERT_EQ(controller.update(input).command_button, 0) << i;
    }
}

// 순정 크루즈는 SET 직후 2초쯤 1~2 km/h 처졌다가 누른 속도로 돌아온다. 처진 속도를 천장으로 잡지 않는다.
TEST(AdaptiveCruise, TheDipAfterSetIsNotTheMaximum) {
    for (const int engaged_tick : {0, 20}) {  // 걸렸다는 신호가 누름과 함께 오거나, 놓은 뒤에 온다
        AdaptiveCruiseController controller(cruise_on());
        Vehicle vehicle;
        AdaptiveCruiseOutput output;
        for (int i = 0; i <= 2000; ++i) {
            const double now = i * 0.01;
            AdaptiveCruiseInput input = base_input(now);
            input.driver_button = i <= 12 ? 2 : 0;
            input.cruise_active = i >= engaged_tick;
            vehicle.cluster_speed_kph = 80.0f - (now < 4.0 ? 2.0f * std::fmin(1.0f, static_cast<float>(now)) : 0.0f);
            output = tick(&controller, input, &vehicle);
            ASSERT_EQ(output.command_button, 0) << now;
        }
        EXPECT_NEAR(output.maximum_speed_kph, 80.0f, 0.01f) << engaged_tick;
    }
}

// 천장으로 돌아온 뒤 만난 긴 내리막에서 순정이 한껏 줄여도 속도를 못 잡으면 SET-를 몇 번 누르고 그만둔다. 평지에서 천장보다
// 느려지기 전에 RES+로 되돌린다.
TEST(AdaptiveCruise, ADescentDoesNotPileUpSetPresses) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    slow_behind_a_lead(&controller, &vehicle);
    for (int i = 1; i <= 11000; ++i) {
        tick(&controller, base_input(40.0 + i * 0.01), &vehicle);
        vehicle.pull(0.01f);
    }
    ASSERT_NEAR(vehicle.cluster_speed_kph, 100.0f, 2.1f);
    const float flat_kph = vehicle.cluster_speed_kph;
    int presses = vehicle.presses;
    for (int i = 1; i <= 12000; ++i) {  // 2분 동안 15까지 천천히 빨라진다
        vehicle.cluster_speed_kph = flat_kph + 15.0f * static_cast<float>(i) / 12000.0f;
        AdaptiveCruiseInput input = base_input(150.0 + i * 0.01);
        input.body_accel_mps2 = -0.8f;  // 8 % 내리막
        tick(&controller, input, &vehicle);
    }
    presses = vehicle.presses - presses;
    EXPECT_LE(presses, 16);
    float lowest_kph = 200.0f;
    for (int i = 1; i <= 6000; ++i) {
        tick(&controller, base_input(270.0 + i * 0.01), &vehicle);
        vehicle.pull(0.01f);
        lowest_kph = std::fmin(lowest_kph, vehicle.cluster_speed_kph);
    }
    EXPECT_GE(lowest_kph, 93.0f);
    EXPECT_NEAR(vehicle.cluster_speed_kph, 100.0f, 3.0f);
}

// 버튼을 늘 두 번으로 세는 차에서도 천장 근처에 머문다: 추정보다 빨라지면 추정을 올려 SET-로 되돌리고, 그 SET-에 차가
// 답하기 전에는 다시 고치지 않는다(고치면 설정이 한없이 내려간다).
TEST(AdaptiveCruise, DoublePressesDoNotRunFarPastTheMaximum) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    float highest_kph = 0.0f, lowest_kph = 1000.0f;
    for (int i = 1; i <= 15000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        if (i == 3000) vehicle.step_kph = 4.0f;
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = i <= 3000;
        input.vision_lead_distance_m = 33.0f;
        input.vision_lead_relative_speed_mps = (60.0f - vehicle.cluster_speed_kph) / 3.84f;
        tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        if (i > 3000) highest_kph = std::fmax(highest_kph, vehicle.cluster_speed_kph);
        if (i > 5000) lowest_kph = std::fmin(lowest_kph, vehicle.cluster_speed_kph);
    }
    EXPECT_LE(highest_kph, 107.0f);
    EXPECT_GE(lowest_kph, 92.0f);
}

// 가까운 앞차에는 처음 본 순간부터 SET-를 내고, 먼 앞차는 1.5초 보인 뒤부터 앞차로 친다.
TEST(AdaptiveCruise, OnlyAFarLeadWaitsForConfirmation) {
    for (const float distance_m : {55.0f, 65.0f}) {
        AdaptiveCruiseController controller(cruise_on());
        Vehicle vehicle;
        activate(&controller, &vehicle);
        double seen_s = -1.0;
        for (int i = 0; i < 200; ++i) {
            AdaptiveCruiseInput input = base_input(5.0 + i * 0.01);
            input.vision_lead_updated = (i % 5 == 0);
            input.vision_lead_valid = true;
            input.vision_lead_distance_m = distance_m;
            input.vision_lead_relative_speed_mps = -8.0f;
            if (tick(&controller, input, &vehicle).lead_valid && seen_s < 0.0) seen_s = i * 0.01;
        }
        EXPECT_NEAR(seen_s, distance_m < 60.0f ? 0.0 : 1.5, 0.051) << distance_m;
    }
}

// 8 % 내리막에서 순정이 속도를 못 줄여도 앞차가 있으면 SET-를 더 낸다(안 닿은 것과 구별할 수 없다). 그렇게 한참 내려간
// 설정은 앞차가 떠나고 평지가 되면 다시 천장까지 올린다.
TEST(AdaptiveCruise, ADescentBehindALeadKeepsPressingAndRecovers) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    double back_s = -1.0;
    for (int i = 1; i <= 7000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = i <= 1500;
        input.vision_lead_distance_m = 25.0f;
        input.vision_lead_relative_speed_mps = -3.0f;
        input.body_accel_mps2 = i <= 2000 ? -0.8f : vehicle.accel_kph_s / 3.6f;
        tick(&controller, input, &vehicle);
        if (i > 2000)
            vehicle.pull(0.01f);
        else
            vehicle.cluster_speed_kph += 0.002f;
        if (i == 1500) {
            EXPECT_LE(vehicle.set_speed_kph, 50.0f) << "계속 누른다";
        }
        if (i > 2000 && back_s < 0.0 && vehicle.cluster_speed_kph > 77.0f && vehicle.set_speed_kph > 77.0f)
            back_s = (i - 2000) * 0.01;
    }
    EXPECT_GT(back_s, 0.0);
    EXPECT_LT(back_s, 35.0);
    EXPECT_NEAR(vehicle.cluster_speed_kph, 80.0f, 3.0f);
}

// 되돌리는 중에 페달로 앞질렀다 떼면 차는 설정 속도로 미끄러져 내려온다. 페달로 낸 속도를 설정으로 읽으면 RES+가 멈추고,
// 줄여 둔 속도에 머문다.
TEST(AdaptiveCruise, OvertakingWithThePedalDoesNotStopTheReturn) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    slow_behind_a_lead(&controller, &vehicle);
    for (int i = 1; i <= 15000; ++i) {
        AdaptiveCruiseInput input = base_input(40.0 + i * 0.01);
        input.gas_pressed = i > 300 && i <= 900;
        tick(&controller, input, &vehicle);
        if (input.gas_pressed) {
            vehicle.cluster_speed_kph = std::fmin(110.0f, vehicle.cluster_speed_kph + 0.08f);
            vehicle.accel_kph_s = 0.0f;
        } else {
            vehicle.pull(0.01f);
        }
    }
    EXPECT_NEAR(vehicle.cluster_speed_kph, 100.0f, 2.1f);
}

// 막 줄기 시작한 속도는 정착이 아니다: SET- 두 번 뒤 차가 1.4초 늦게 줄기 시작해도 천장은 센 값 96이다.
TEST(AdaptiveCruise, ASlowStartAfterSetIsNotTheSetSpeed) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    for (int i = 1; i <= 3000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        if (i > 1000 && i <= 1100 && (i - 1001) % 50 < 12) {
            input.driver_button = 2;
        }
        const AdaptiveCruiseOutput output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        ASSERT_EQ(output.command_button, 0) << i;
        if (i > 1100) {
            ASSERT_NEAR(output.maximum_speed_kph, 96.0f, 0.3f) << i;
        }
    }
}

// 완만한 내리막에서 누른 SET-: 차가 줄지 못해 원래 속도에 정착해도 천장은 내린 채다.
TEST(AdaptiveCruise, SetOnADescentStillLowersTheMaximum) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    AdaptiveCruiseOutput output;
    for (int i = 1; i <= 4000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        if (i > 1000 && i <= 1150 && (i - 1001) % 50 < 12) {
            input.driver_button = 2;
        }
        output = tick(&controller, input, &vehicle);
        if (i > 2500) vehicle.pull(0.01f);
    }
    EXPECT_NEAR(output.maximum_speed_kph, 94.0f, 0.1f);
}

// 주행 중 껐다 켜도 그사이 운전자가 올린 속도를 안다.
TEST(AdaptiveCruise, DriverPressesCountWhileSwitchedOff) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    AdaptiveCruiseParams off = cruise_on();
    off.enabled = false;
    AdaptiveCruiseOutput output;
    for (int i = 1; i <= 6000; ++i) {
        if (i == 500) controller.update_params(off);
        if (i == 4000) controller.update_params(cruise_on());
        AdaptiveCruiseInput input = base_input(i * 0.01);
        if (i > 1000 && i <= 1250 && (i - 1001) % 50 < 12) {
            input.driver_button = 1;  // 다섯 번
        }
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        ASSERT_EQ(output.active, i < 500 || i >= 4000) << i;
        ASSERT_EQ(output.command_button, 0) << i;
    }
    EXPECT_NEAR(output.maximum_speed_kph, 90.0f, 0.1f);
}

// 설정 속도를 지금 속도에서 얼마나 멀리 두느냐가 곧 세기다: 앞차가 가까우면 max_deceleration_kph_per_s에 맞는 거리까지,
// 되돌릴 때는 max_acceleration_kph_per_s에 맞는 거리까지만 벌린다(실측한 순정 크루즈의 답을 거꾸로 푼 값). 순정의 힘은 몇 초에 걸쳐
// 쌓이므로 처음에는 그만큼 더 벌린다.
TEST(AdaptiveCruise, TheSetSpeedStaysAsFarAsTheStrengthAllows) {
    for (const float strength : {1.0f, 2.0f, 3.5f}) {
        AdaptiveCruiseParams params = cruise_on();
        params.max_acceleration_kph_per_s = params.max_deceleration_kph_per_s = strength;
        AdaptiveCruiseController controller(params);
        Vehicle vehicle;
        vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
        activate(&controller, &vehicle);
        float farthest_below = 0.0f, farthest_above = 0.0f, slowest_kph_s = 0.0f, fastest_kph_s = 0.0f;
        for (int i = 1; i <= 9000; ++i) {
            AdaptiveCruiseInput input = base_input(i * 0.01);
            input.vision_lead_updated = (i % 5 == 0);
            input.vision_lead_valid = i <= 3000;
            input.vision_lead_distance_m = 20.0f;
            input.vision_lead_relative_speed_mps = -1.0f;
            tick(&controller, input, &vehicle);
            vehicle.pull(0.01f);
            (i <= 3000 ? farthest_below : farthest_above) =
                std::fmax(i <= 3000 ? farthest_below : farthest_above,
                          (i <= 3000 ? -1.0f : 1.0f) * (vehicle.set_speed_kph - vehicle.cluster_speed_kph));
            slowest_kph_s = std::fmin(slowest_kph_s, vehicle.accel_kph_s);
            fastest_kph_s = std::fmax(fastest_kph_s, vehicle.accel_kph_s);
        }
        const float asked = StockPull{}.asked_for(strength, 1.8f);
        EXPECT_LE(farthest_below, -stock_distance_kph(-asked) + 7.0f) << strength;  // 급하면 한계를 넘긴다
        // 하나도 안 흘리는 차에서는 안 세인 줄 알고 더 누른 것이 보태진다
        EXPECT_LE(farthest_above, stock_distance_kph(asked) + 13.0f) << strength;
        EXPECT_NEAR(-slowest_kph_s, strength, 0.35f * strength) << strength;
        EXPECT_NEAR(fastest_kph_s, strength, 0.35f * strength) << strength;
        EXPECT_NEAR(vehicle.cluster_speed_kph, 100.0f, 2.1f) << strength;
    }
}

// 느린 앞차로 100에서 줄인 뒤 앞차가 떠나고 0.2초짜리 먼 헛인식이 1초마다 튀어나와도 천장으로 돌아온다. 되돌리기를
// 그때마다 처음부터 다시 세면 낮은 속도에 머문다(2026-12-06 주행: 59에서 줄인 뒤 20초 넘게 40 안팎).
TEST(AdaptiveCruise, FlickerDoesNotHoldBackTheReturn) {
    for (const float step_kph : {1.6f, 2.0f}) {
        AdaptiveCruiseController controller(cruise_on());
        Vehicle vehicle;
        vehicle.step_kph = step_kph;
        vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
        activate(&controller, &vehicle);
        float gap = 45.0f, from_kph = 0.0f, highest_set = 0.0f;
        double back_s = -1.0;
        for (int i = 1; i <= 12000; ++i) {
            const double now = i * 0.01;
            AdaptiveCruiseInput input = base_input(now);
            const float ego_mps = vehicle.wheel_kph() / 3.6f, lead_mps = 65.0f / 3.6f;
            const bool lead = now < 50.0, flicker = !lead && i % 100 < 20;
            gap = std::fmax(5.0f, gap + (lead_mps - ego_mps) * 0.01f);
            input.vision_lead_updated = (i % 5 == 0);
            input.vision_lead_valid = lead || flicker;
            input.vision_lead_distance_m = lead ? gap : 95.0f;
            input.vision_lead_relative_speed_mps = lead ? lead_mps - ego_mps : -8.0f;
            tick(&controller, input, &vehicle);
            vehicle.pull(0.01f);
            if (lead) from_kph = vehicle.cluster_speed_kph;
            if (!lead) highest_set = std::fmax(highest_set, vehicle.set_speed_kph);
            if (!lead && back_s < 0.0 && vehicle.cluster_speed_kph > 97.0f) back_s = now - 50.0;
        }
        ASSERT_LT(from_kph, 83.0f) << step_kph;
        ASSERT_GT(back_s, 0.0) << step_kph;
        EXPECT_GT((97.0f - from_kph) / (back_s - 2.0), 0.35) << "복원 지연 2초 뒤부터 이어서 빨라진다 " << step_kph;
        EXPECT_LE(highest_set, 100.0f + step_kph) << step_kph;
        EXPECT_NEAR(vehicle.cluster_speed_kph, 100.0f, 2.5f) << step_kph;
    }
}

// 되돌리다 오르막에서 천장보다 느린 채 버티면 RES+를 한없이 쌓지 않는다. 고개를 넘어 풀려도 천장을 크게 넘기 전에
// SET-로 되돌린다.
TEST(AdaptiveCruise, AHillDoesNotPileUpResumePresses) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    slow_behind_a_lead(&controller, &vehicle);
    float highest_kph = 0.0f;
    for (int i = 1; i <= 21000; ++i) {
        const bool hill = i <= 15000;
        AdaptiveCruiseInput input = base_input(40.0 + i * 0.01);
        input.body_accel_mps2 = vehicle.change_kph_s / 3.6f + (hill ? 0.8f : 0.0f);
        tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        if (hill && vehicle.cluster_speed_kph > 90.0f) {
            vehicle.cluster_speed_kph = 90.0f;
            vehicle.stall();
        }
        if (i == 15000) {
            EXPECT_LE(vehicle.set_speed_kph, 135.0f);
        }
        highest_kph = std::fmax(highest_kph, vehicle.cluster_speed_kph);
    }
    EXPECT_LE(highest_kph, 118.0f);
    EXPECT_NEAR(vehicle.cluster_speed_kph, 100.0f, 3.0f);
}

// 평지에서 설정 속도를 붙잡고 있던 차가 비탈에서 못 버텨도 버튼을 누르지 않는다. 안 세인 버튼으로 읽고 누르면 실제 설정이 한없이
// 멀어지고, 비탈이 끝나면 차가 그 설정으로 달려 나가거나 처진다.
TEST(AdaptiveCruise, ASlopeTheCarCannotHoldMovesNothing) {
    for (const float held_kph : {80.0f, 92.0f, 103.0f}) {
        Road road(100.0f);
        road.run(10.0);
        const int presses = road.vehicle.presses;
        road.vehicle.downhill_mps2 = held_kph < 100.0f ? -0.75f : 0.75f;
        for (int i = 0; i < 30000; ++i) {
            road.run(0.01);
            float &kph = road.vehicle.cluster_speed_kph;
            if (held_kph < 100.0f ? kph > held_kph : kph < held_kph) {
                kph += held_kph < 100.0f ? std::fmax(held_kph - kph, -0.03f) : std::fmin(held_kph - kph, 0.03f);
                road.vehicle.stall();
            }
        }
        ASSERT_NEAR(road.vehicle.cluster_speed_kph, held_kph, 0.5f);
        EXPECT_LE(road.vehicle.presses - presses, 1) << held_kph;
        road.vehicle.downhill_mps2 = 0.0f;
        road.lowest_kph = 1000.0f;
        road.highest_kph = 0.0f;
        road.run(60.0);
        EXPECT_LT(road.highest_kph, std::fmax(102.5f, held_kph + 1.0f)) << held_kph;
        EXPECT_GT(road.lowest_kph, std::fmin(97.5f, held_kph - 1.0f)) << held_kph;
        EXPECT_NEAR(road.vehicle.cluster_speed_kph, 100.0f, 1.5f) << held_kph;
    }
}

// 앞차에 맞춰 낮아진 속도를 평지에서 오래 지킨 뒤 비탈에서 앞차가 떠나도, 차가 버틸 수 있는 비탈이면 돌아온다. 브레이크에 발을
// 얹고 있다가 비탈에서 뗀 것도 같다.
TEST(AdaptiveCruise, OnASlopeTheCarComesBackFromALoweredSpeed) {
    for (const float downhill_mps2 : {-0.54f, 0.54f, -0.4f}) {
        for (const bool foot : {false, true}) {
            for (const double wait_s : {0.0, 3.0, 10.0}) {
                Road road(100.0f);
                road.gap_m = 75.0f;
                road.lead_kph = 70.0f / 1.066f;
                road.run(60.0);
                if (foot) {
                    road.brake_touched = true;
                    road.lead_kph = 0.0f;
                    road.run(15.0);
                }
                ASSERT_LT(road.vehicle.cluster_speed_kph, 75.0f);
                road.vehicle.downhill_mps2 = downhill_mps2;
                road.run(wait_s);
                road.brake_touched = false;
                road.lead_kph = 0.0f;
                road.run(60.0);
                EXPECT_NEAR(road.vehicle.cluster_speed_kph, 100.0f, 3.1f) << downhill_mps2 << foot << wait_s;
                EXPECT_LT(road.highest_kph, 104.0f) << downhill_mps2 << foot << wait_s;
            }
        }
    }
}

// 앞차가 떠나 돌아가던 길에 못 버티는 오르막을 만나면 몇 번은 누르지만, 아무리 길어도 끝이 있다. 힘이 다해 가며 조금씩 빨라지는
// 차에서도 그렇다.
TEST(AdaptiveCruise, PressesOnALongClimbComeToAnEnd) {
    for (const float held_kph : {80.0f, 92.0f}) {
        Road road(100.0f);
        road.gap_m = 90.0f;
        road.lead_kph = 60.0f;
        road.run(25.0);
        road.lead_kph = 0.0f;
        road.vehicle.downhill_mps2 = -0.75f;
        for (int i = 0; i < 90000; ++i) {
            road.run(0.01);
            float &accel = road.vehicle.accel_kph_s;
            accel = std::fmin(accel, std::fmax(0.0f, 0.08f * (held_kph - road.vehicle.cluster_speed_kph)));
        }
        EXPECT_LT(road.vehicle.set_speed_kph, 122.0f) << held_kph;
        road.vehicle.downhill_mps2 = 0.0f;
        road.highest_kph = 0.0f;
        road.run(60.0);
        EXPECT_LT(road.highest_kph, 108.0f) << held_kph;
        EXPECT_NEAR(road.vehicle.cluster_speed_kph, 100.0f, 2.1f) << held_kph;
    }
}

// 앞차가 오르막에서 사라지고 RES+가 18초나 안 세여도 다시 올라온다. 오르막에서는 약한 차와 가릴 수 없어 몇 번까지만 더 누르므로
// 조금 모자랄 수 있고, 오르막이 끝나면 원래 속도로 돌아온다.
TEST(AdaptiveCruise, LostPressesOnAClimbDoNotKeepTheCarSlow) {
    Road road(100.0f);
    road.gap_m = 50.0f;
    road.lead_kph = 70.0f;
    road.vehicle.downhill_mps2 = -0.5f;
    road.run(40.0);
    road.lead_kph = 0.0f;
    road.run(2.0);
    road.vehicle.drop_every = 1;
    road.run(18.0);
    road.vehicle.drop_every = 0;
    road.run(120.0);
    EXPECT_GT(road.vehicle.cluster_speed_kph, 87.0f);
    road.vehicle.downhill_mps2 = 0.0f;
    road.run(20.0);
    EXPECT_NEAR(road.vehicle.cluster_speed_kph, 100.0f, 3.0f);
}

// RES+ 한 번이 1.2 km/h인 차는 추정이 앞서가 천장 아래에 멈춘다. 멈춘 속도로 추정을 고쳐 한 스텝 안쪽까지 올라가고,
// 같은 속도에서 다시 어긋나도 또 고친다.
TEST(AdaptiveCruise, AShortReturnIsFinishedEveryTime) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    vehicle.resume_step_kph = 1.2f;
    vehicle.set_speed_kph = vehicle.cluster_speed_kph = 100.0f;
    activate(&controller, &vehicle);
    for (int i = 1; i <= 27000; ++i) {
        const double now = i * 0.01, round_s = std::fmod(now, 90.0);  // 90초마다 느린 앞차가 25초
        AdaptiveCruiseInput input = base_input(now);
        input.vision_lead_updated = (i % 5 == 0);
        input.vision_lead_valid = round_s < 25.0;
        input.vision_lead_distance_m = 35.0f;
        input.vision_lead_relative_speed_mps = (70.0f - vehicle.cluster_speed_kph) / 3.84f;
        tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
        if (std::fabs(round_s - 24.0) < 0.001) {
            ASSERT_LT(vehicle.cluster_speed_kph, 80.0f) << now;
        }
        if (std::fabs(round_s - 89.0) < 0.001) {
            EXPECT_GE(vehicle.cluster_speed_kph, 97.5f) << now;
        }
    }
}

// 앞차가 속도를 올려 멀어지거나 옆으로 빠지고 그 앞에 더 빠른 차가 있으면 곧 따라 올린다. 2027-01-02 주행에서는 앞차가 60에서
// 80 km/h로 가는 동안 처음 5초에 2 km/h도 못 올리고 17초 뒤에야 따라붙었다: 앞차 뒤에서는 RES+를 1초 넘게 쉬어 가며 눌렀다.
TEST(AdaptiveCruise, ALeadThatPullsAwayIsFollowedAtOnce) {
    for (const bool leaves : {false, true}) {
        int late = 0;
        for (unsigned seed = 1; seed <= 40; ++seed) {
            Road road(95.0f);
            road.vehicle.drop_share = 0.25f;
            road.vehicle.dice.seed(seed);
            road.camera_delay = 40;
            road.noise_mps = 0.35f;
            road.gap_m = 120.0f;
            road.lead_kph = 60.0f / 1.066f;
            road.run(90.0);
            const float before_kph = road.vehicle.cluster_speed_kph;
            ASSERT_NEAR(before_kph, 60.0f, 4.0f) << seed;
            if (leaves) road.gap_m += 40.0f, road.lead_kph = 80.0f / 1.066f;
            float after_5s_kph = 0.0f;
            double caught_s = -1.0;
            for (int i = 0; i < 2500; ++i) {
                if (!leaves) road.lead_kph = std::fmin(80.0f, 60.0f + 5.0f * 0.01f * i) / 1.066f;
                road.run(0.01);
                if (i == 499) after_5s_kph = road.vehicle.cluster_speed_kph;
                if (caught_s < 0.0 && road.vehicle.cluster_speed_kph > 77.0f) caught_s = 0.01 * i;
            }
            late += after_5s_kph < before_kph + 2.0f || caught_s < 0.0 || caught_s > 17.0;
        }
        EXPECT_LE(late, 7) << leaves;
    }
}

// 앞차가 떠난 뒤 돌아가는 길을 스스로 끊지 않는다: 천장에 다 오기 전에는 SET-를 누르지 않고(달리던 차에서는 설정이 지금 속도
// 아래로 떨어진다), 이 차처럼 버튼이 10초에 한 번쯤 2초씩 통째로 안 세여도 천장을 크게 지나치지 않는다.
TEST(AdaptiveCruise, TheWayBackIsNeitherInterruptedNorOverrun) {
    for (const float limit_kph_per_s : {2.0f, 3.0f}) {
        int interrupted = 0, overrun = 0;
        for (unsigned seed = 1; seed <= 100; ++seed) {
            AdaptiveCruiseParams params = cruise_on();
            params.max_acceleration_kph_per_s = limit_kph_per_s;
            Road road(90.0f, params);
            road.vehicle.drop_share = 0.1f;
            road.vehicle.dice.seed(seed);
            road.gap_m = 90.0f;
            road.lead_kph = 48.0f;
            road.run(30.0);
            road.lead_kph = 0.0f;
            road.highest_kph = 0.0f;
            std::uniform_real_distribution<float> wait_s(2.0f, 18.0f);
            double deaf_from_s = road.now_s + wait_s(road.vehicle.dice);
            bool set_pressed = false;
            for (int i = 0; i < 6000; ++i) {
                if (road.now_s > deaf_from_s + 2.0) deaf_from_s = road.now_s + wait_s(road.vehicle.dice);
                road.vehicle.drop_every = road.now_s > deaf_from_s ? 1 : 0;
                road.run(0.01);
                set_pressed |= road.output.command_button == 2 && !road.output.lead_valid &&
                               road.vehicle.cluster_speed_kph < 86.0f;
            }
            interrupted += set_pressed;
            overrun += road.highest_kph > 94.0f;
        }
        EXPECT_LE(interrupted, 5) << limit_kph_per_s;
        EXPECT_LE(overrun, 2) << limit_kph_per_s;
    }
}

// 앞차가 30 km/h 가까이 줄이면 설정은 바닥인 30까지 내린다. 바라는 자리가 바닥 아래인데 바닥까지 2 km/h 남았다고 안 누르면
// 그대로 다가간다.
TEST(AdaptiveCruise, BehindALeadNearTheFloorTheSetSpeedGoesAllTheWayDown) {
    for (unsigned seed = 1; seed <= 20; ++seed) {
        AdaptiveCruiseParams params = cruise_on();
        params.standstill_gap_m = 3.0f;
        Road road(70.0f, params);
        road.vehicle.drop_share = 0.25f;
        road.vehicle.dice.seed(seed);
        road.gap_m = 40.0f;
        road.lead_kph = 60.0f;
        road.run(20.0);
        while (road.lead_kph > 29.0f) {
            road.lead_kph -= 0.01f;
            road.run(0.01);
        }
        road.run(30.0);
        EXPECT_LT(road.vehicle.set_speed_kph, 31.5f) << seed;
        EXPECT_GT(road.smallest_gap_m, 5.0f) << seed;
    }
}

// 20 m 앞에 끼어든 차가 우리보다 빠르면 거의 줄이지 않는다: 차간은 그 차가 벌린다.
TEST(AdaptiveCruise, AFasterCarThatCutsInHardlySlowsTheCar) {
    for (const float speed_kph : {60.0f, 80.0f, 100.0f}) {
        Road road(speed_kph);
        road.run(5.0);
        road.gap_m = 20.0f;
        road.lead_kph = road.vehicle.wheel_kph() + 10.0f;
        road.lowest_kph = 1000.0f;
        road.run(15.0);
        EXPECT_GT(road.lowest_kph, speed_kph - 2.5f) << speed_kph;
    }
}

// 돌아가는 길에 운전자가 RES+를 한 번 누른 뒤 차가 그보다 훨씬 빨라지면, 실제 설정이 우리 짐작보다 높았던 것이다. 그 속도를
// 운전자가 정한 것으로 읽지 않고 되돌린다.
TEST(AdaptiveCruise, OurOwnErrorIsNotTheDriversSpeed) {
    for (const float hidden_kph : {0.0f, 6.0f, 12.0f}) {
        Road road(90.0f);
        road.gap_m = 90.0f;
        road.lead_kph = 48.0f;
        road.run(30.0);
        road.lead_kph = 0.0f;
        while (road.output.commanded_speed_kph < 88.9f && road.now_s < 100.0) road.run(0.01);  // 우리는 다 눌렀다
        road.vehicle.set_speed_kph += hidden_kph;
        road.press(1);
        road.run(60.0);
        EXPECT_LT(road.output.maximum_speed_kph, 93.0f) << hidden_kph;
        EXPECT_NEAR(road.vehicle.cluster_speed_kph, 92.0f, 3.0f) << hidden_kph;
    }
}

// 클러스터 속도를 모르면 누르지 않는다.
TEST(AdaptiveCruise, NothingIsPressedWithoutTheClusterSpeed) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    int buttons = 0;
    for (int i = 1; i <= 1000; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.vision_lead_updated = true;
        input.vision_lead_valid = true;
        input.vision_lead_distance_m = 25.0f;
        input.vision_lead_relative_speed_mps = -3.0f;
        input.ego_speed_kph = vehicle.wheel_kph();
        input.cluster_speed_kph = std::numeric_limits<float>::quiet_NaN();
        buttons += controller.update(input).command_button != 0;
    }
    EXPECT_EQ(buttons, 0);
}

// 앞차가 초당 4 km/h씩 줄여 75에서 40까지 가도, 넷 중 하나를 흘리는 차가 대개 닿지 않고 선다. 늦게 답하면 줄이는 내내 그만큼
// 더 다가간다.
TEST(AdaptiveCruise, ABrakingLeadIsAnsweredSoon) {
    int near = 0;
    for (unsigned seed = 1; seed <= 100; ++seed) {
        AdaptiveCruiseParams params = cruise_on();
        params.standstill_gap_m = 3.0f;
        Road road(80.0f, params);
        road.camera_delay = 40;
        road.noise_mps = 0.35f;
        road.vehicle.drop_share = 0.25f;
        road.vehicle.dice.seed(seed);
        road.gap_m = 45.0f;
        road.lead_kph = 70.0f;
        road.run(40.0);
        while (road.lead_kph > 37.5f) {
            road.lead_kph -= 0.0375f;
            road.run(0.01);
        }
        road.run(8.0);
        near += road.smallest_gap_m < 4.0f;
    }
    EXPECT_LE(near, 14);
}

// 느린 앞차에 다가가는 동안 인식이 1.2초씩 끊겨도 줄이기를 그만두지 않는다: 끊긴 지 1초 만에 RES+를 누르면 그대로 다가간다.
TEST(AdaptiveCruise, ASlowLeadLostForAMomentIsStillSlowedFor) {
    int near = 0;
    for (unsigned seed = 1; seed <= 100; ++seed) {
        AdaptiveCruiseParams params = cruise_on();
        params.standstill_gap_m = 3.0f;
        Road road(80.0f, params);
        road.vehicle.drop_share = 0.25f;
        road.vehicle.dice.seed(seed);
        road.gap_m = 75.0f;
        float smallest_m = 1000.0f;
        for (int i = 0; i < 2500; ++i) {
            const bool lost = i % 400 >= 280;
            road.lead_kph = lost ? 0.0f : 48.0f;
            const float before_m = road.gap_m;
            road.run(0.01);
            if (lost) road.gap_m = before_m + (48.0f - road.vehicle.wheel_kph()) / 3.6f * 0.01f;
            smallest_m = std::fmin(smallest_m, road.gap_m);
        }
        near += smallest_m < 4.0f;
    }
    EXPECT_LE(near, 5);
}

// 앞차의 속도가 15초마다 4 km/h씩 오르내리면 그보다 작게 따라간다: 그 사이 차간은 3 m쯤 달라질 뿐이다.
TEST(AdaptiveCruise, WavesOfTheLeadAreSmoothedOut) {
    for (const int camera_delay : {0, 40}) {
        Road road(95.0f);
        road.camera_delay = camera_delay;
        road.gap_m = 110.0f;
        road.lead_kph = 65.0f;
        road.run(90.0);
        road.lowest_kph = road.smallest_gap_m = 1000.0f;
        road.highest_kph = 0.0f;
        for (int i = 0; i < 9000; ++i) {
            road.lead_kph = 65.0f + 4.0f * std::sin(2.0 * M_PI * i * 0.01 / 15.0);
            road.run(0.01);
        }
        EXPECT_LT(road.highest_kph - road.lowest_kph, 0.9f * 8.0f * 1.066f) << camera_delay;
        EXPECT_GT(road.smallest_gap_m, 22.0f) << camera_delay;
    }
}

// 앞차 측정이 흔들려도(거리 ±1 m, 15~60 m 앞차에서 잰 상대속도 ±0.35 m/s와 그 두 배) 일정하게 가는 앞차를 일정하게 따른다:
// SET-와 RES+를 번갈아 내지 않고, 흔들린 만큼 조금 더 멀리 따른다. 차간은 몇 m 오르내리게 두고 속도를 고르게 지킨다.
TEST(AdaptiveCruise, ANoisyLeadIsFollowedSteadily) {
    for (const float lead_kph : {45.0f, 65.0f, 85.0f}) {
        for (const float noise_mps : {0.35f, 0.7f}) {
            Road road(lead_kph * 1.066f + 12.0f);
            const float wanted_m = 5.0f + 1.8f * lead_kph / 3.6f;
            road.gap_m = wanted_m + 15.0f;
            road.lead_kph = lead_kph;
            road.noise_mps = noise_mps;
            road.run(60.0);
            const int presses = road.vehicle.presses;
            road.lowest_kph = 1000.0f;
            road.highest_kph = 0.0f;
            float nearest_m = 1000.0f, farthest_m = 0.0f;
            int turns_back = 0, last_button = 0;
            double last_press_s = -10.0;
            for (int i = 0; i < 12000; ++i) {
                road.run(0.01);
                nearest_m = std::fmin(nearest_m, road.gap_m);
                farthest_m = std::fmax(farthest_m, road.gap_m);
                const int button = road.output.command_button;
                if (button == 0) continue;
                turns_back += last_button != 0 && button != last_button && road.now_s - last_press_s < 2.9;
                last_button = button;
                last_press_s = road.now_s;
            }
            EXPECT_LT(road.highest_kph - road.lowest_kph, 3.0f) << lead_kph << " " << noise_mps;
            EXPECT_GT(nearest_m, wanted_m) << lead_kph << " " << noise_mps;
            EXPECT_LT(farthest_m, wanted_m + 9.0f) << lead_kph << " " << noise_mps;
            EXPECT_LT(farthest_m - nearest_m, 4.0f) << lead_kph << " " << noise_mps;
            EXPECT_LT(road.vehicle.presses - presses, 70) << lead_kph << " " << noise_mps;  // 2분
            EXPECT_LT(turns_back, noise_mps < 0.5f ? 4 : 20) << lead_kph << " " << noise_mps;
        }
    }
}

// 이 차처럼 넷 중 하나를 흘려도, 앞차가 여러 번 나타났다 떠나는 동안 운전자의 속도를 넘어 달리지 않고(2027-01-01 주행에서는
// 7 km/h 넘었다), 앞차에 닿지 않고, 앞차가 떠날 때마다 돌아온다. 앞차를 따르며 누른 것까지 세어 누르기를 멈추면 돌아오지 못한다.
TEST(AdaptiveCruise, RandomLossesDoNotCarryTheCarPastTheMaximumOrKeepItSlow) {
    for (unsigned seed = 1; seed <= 100; ++seed) {
        Road road(80.0f);
        road.vehicle.drop_share = 0.25f;
        road.vehicle.dice.seed(seed);
        for (const float lead_kph : {55.0f, 66.0f, 48.0f}) {
            road.gap_m = 75.0f;
            road.lead_kph = lead_kph;
            road.run(25.0);
            road.lead_kph = 0.0f;
            road.run(38.0);
            EXPECT_GT(road.vehicle.cluster_speed_kph, 76.5f) << seed << " " << lead_kph;
        }
        EXPECT_LT(road.highest_kph, 82.5f) << seed;
        EXPECT_GT(road.smallest_gap_m, 7.0f) << seed;
    }
}

// 100 m 앞에서 우리와 같은 속도로 가는 차의 속도가 3초 동안 11 km/h 느리게 읽혀도 거의 줄이지 않는다: 그 차간에서는 천천히
// 줄여도 늦지 않다(2027-01-01 주행에서는 79에서 66까지 줄였다).
TEST(AdaptiveCruise, AMisreadFarLeadHardlySlowsTheCar) {
    Road road(80.0f);
    road.gap_m = 100.0f;
    for (int i = 0; i < 6; ++i) {
        road.lead_kph = 75.0f;
        road.run(5.0);
        road.gap_m = 100.0f;
        road.lead_kph = 64.0f;
        road.run(3.0);
        road.gap_m = 100.0f;
    }
    EXPECT_GT(road.lowest_kph, 76.0f);
}

TEST(AdaptiveCruise, RepositoryConfigLoads) {
    AdaptiveCruiseParams config;
    std::string error;
    ASSERT_TRUE(load_adaptive_cruise_params("params/adaptive_cruise.json", &config, &error)) << error.c_str();
    // 저장소 params/adaptive_cruise.json 기본값이 런타임 스키마와 같다
    ASSERT_FALSE(config.enabled);
    ASSERT_NEAR(config.following_time_s, 1.8f, 0.001f);
    ASSERT_NEAR(config.standstill_gap_m, 5.0f, 0.001f);
}

AdaptiveCruiseParams follow_model() {
    AdaptiveCruiseParams params = cruise_on();
    params.follow_model_slowdown = true;
    return params;
}

// 앞차를 따르는 동안 모델이 조금 더 느리게 가려는 것은 앞차 때문이므로 앞차만 따른다. 앞차보다 훨씬 느리게 가려 하거나(신호등) 길이
// 굽었으면 모델을 따른다.
TEST(AdaptiveCruise, BehindALeadThePlanCountsOnlyWhenTheLeadDoesNotExplainIt) {
    const auto lowest = [](float wish_kph, float curvature) {
        Road road(80.0f, follow_model());
        road.gap_m = 50.0f;
        road.lead_kph = 66.0f;
        road.run(40.0);
        road.slows = {{road.way_m + 100.0f, road.way_m + 400.0f, wish_kph, curvature}};
        road.lowest_kph = 1000.0f;
        road.run(15.0);
        return road.lowest_kph;
    };
    EXPECT_GT(lowest(54.0f, 0.0f), 66.0f * 1.066f - 5.0f) << "앞차가 가는 대로";
    EXPECT_LT(lowest(20.0f, 0.0f), 52.0f) << "빨간불";
    EXPECT_LT(lowest(40.0f, 1.0f / 50.0f), 55.0f) << "커브";
}

// 모델이 줄이려는 곳을 따르는 것은 옵션이다. 끄면 커브 앞에서도 운전자의 속도를 지킨다.
TEST(AdaptiveCruise, TheModelsSlowdownIsFollowedOnlyWhenTurnedOn) {
    for (const bool on : {false, true}) {
        Road road(80.0f, on ? follow_model() : cruise_on());
        const float from_m = road.way_m + 300.0f;
        road.slows = {{from_m, from_m + 100.0f, 45.0f, 1.0f / 60.0f}};
        road.run_to(from_m);
        EXPECT_EQ(road.output.road_slowing, on);
        if (on) {
            EXPECT_LT(road.vehicle.wheel_kph(), 52.0f);
        } else {
            EXPECT_NEAR(road.vehicle.cluster_speed_kph, 80.0f, 1.0f);
        }
    }
}

// 커브 안에서는 줄인 속도를 지키고, 모델이 다시 올리려 하거나 길이 펴지면 운전자의 속도로 돌아간다.
TEST(AdaptiveCruise, InACurveTheSpeedIsKeptAndComesBackBehindIt) {
    for (const float usual_kph : {0.0f, 75.0f}) {  // 커브 뒤에도 모델이 올리려 하지 않는 길과 올리려 하는 길
        Road road(80.0f, follow_model());
        road.usual_kph = usual_kph;
        const float from_m = road.way_m + 300.0f, to_m = from_m + 250.0f;
        road.slows = {{from_m, to_m, 45.0f, 1.0f / 60.0f}};
        road.run_to(from_m + 40.0f);
        float lowest_kph = 1000.0f, highest_kph = 0.0f;
        while (road.way_m < to_m - 50.0f) {
            road.run(0.05);
            lowest_kph = std::fmin(lowest_kph, road.vehicle.wheel_kph());
            highest_kph = std::fmax(highest_kph, road.vehicle.wheel_kph());
        }
        EXPECT_GT(lowest_kph, 37.0f) << usual_kph;
        EXPECT_LT(highest_kph, 52.0f) << usual_kph;
        road.run(45.0);
        EXPECT_NEAR(road.vehicle.cluster_speed_kph, 80.0f, 2.1f) << usual_kph;
        EXPECT_LT(road.highest_kph, 82.5f) << usual_kph;
    }
}

// 빨간불에서는 30 km/h까지만 줄고 서지 않는다. 초록불이 되면 운전자의 속도로 돌아간다.
TEST(AdaptiveCruise, ARedLightSlowsToTheFloorAndAGreenOneBringsTheSpeedBack) {
    Road road(64.0f, follow_model());
    const float line_m = road.way_m + 300.0f;
    road.slows = {{line_m, line_m + 1.0f, 0.0f, 0.0f}};
    road.run_to(line_m - 20.0f);
    EXPECT_LT(road.vehicle.cluster_speed_kph, 36.0f);
    EXPECT_GE(road.vehicle.set_speed_kph, 29.9f);
    EXPECT_GT(road.lowest_kph, 29.0f);
    road.slows.clear();
    road.run(30.0);
    EXPECT_NEAR(road.vehicle.cluster_speed_kph, 64.0f, 2.1f);
}

// 차가 줄고 있으면 모델은 까닭이 없어도 계속 줄이려 한다. 앞차 때문에 줄이기 시작했다가 앞차가 떠난 뒤 그 버릇만 따라 한없이
// 줄면 안 된다. 버릇이 잰 만큼이면 이 기능이 없을 때와 똑같이 가고, 2.5배여도 몇 km/h 더 줄었다가 돌아온다.
TEST(AdaptiveCruise, ItsOwnSlowingIsNotAReasonToSlow) {
    for (const float start_kph : {60.0f, 80.0f, 100.0f}) {
        const auto lowest_after_the_lead = [&](const AdaptiveCruiseParams &params, float carry_on) {
            Road road(start_kph, params);
            road.carry_on = carry_on;
            road.gap_m = 0.75f * start_kph;
            road.lead_kph = 0.5f * start_kph;
            road.run(6.0);
            EXPECT_LT(road.vehicle.accel_kph_s, -2.5f);
            road.lead_kph = 0.0f;
            road.run(50.0);
            EXPECT_NEAR(road.vehicle.cluster_speed_kph, start_kph, 2.1f) << carry_on;
            return road.lowest_kph;
        };
        const float without_kph = lowest_after_the_lead(cruise_on(), 1.0f);
        EXPECT_NEAR(lowest_after_the_lead(follow_model(), 1.0f), without_kph, 0.1f) << start_kph;
        for (const float carry_on : {1.6f, 2.5f})
            EXPECT_GT(lowest_after_the_lead(follow_model(), carry_on), without_kph - 5.0f) << start_kph << carry_on;
    }
}

// 앞차가 떠나 속도를 올리는 동안 모델은 대개 지금 속도를 지키거나 조금 느리게(2.5 km/h) 가려 한다. 그것을 줄이려는 것으로
// 읽어 늦추지 않는다.
TEST(AdaptiveCruise, APlanThatKeepsTheSpeedDoesNotHoldTheCarBack) {
    for (const float start_kph : {70.0f, 100.0f}) {
        float after_kph[2];
        for (const bool on : {false, true}) {
            Road road(start_kph, on ? follow_model() : cruise_on());
            road.plan_error = [](float) { return -0.7f; };
            road.gap_m = 50.0f;
            road.lead_kph = start_kph - 25.0f;
            road.run(30.0);
            road.lead_kph = 0.0f;
            road.run(12.0);
            after_kph[on] = road.vehicle.cluster_speed_kph;
        }
        EXPECT_NEAR(after_kph[1], after_kph[0], 0.5f) << start_kph;
    }
}

// 순정 크루즈는 스스로 속도를 잃기도 한다(2026-12-31에 85에서 68 km/h). 모델이 그대로, 또는 그 1.3배로 더 줄이려 해도
// 덩달아 줄이지 않는다.
TEST(AdaptiveCruise, SpeedLostByTheStockCruiseIsNotAReasonToSlow) {
    for (const float carry_on : {1.0f, 1.3f}) {
        Road road(90.0f, follow_model());
        road.carry_on = carry_on;
        const float set_kph = road.vehicle.set_speed_kph;
        for (int i = 0; i < 500; ++i) {
            road.vehicle.accel_kph_s = -3.5f;
            road.run(0.01);
            ASSERT_FALSE(road.output.road_slowing) << carry_on << " " << i;
        }
        EXPECT_LT(road.vehicle.cluster_speed_kph, 78.0f);
        EXPECT_GE(road.vehicle.set_speed_kph, set_kph - 4.1f);
    }
}

// 길이 굽지도 않고 모델이 10초 안에 15 km/h 넘게 줄이려는 것도 아니면 10 km/h쯤까지만 줄인다. 그 바람이 오락가락해도 그렇다.
// 크게 줄이려 하면 거기까지 따른다.
TEST(AdaptiveCruise, AWishWithoutACauseIsFollowedByTenAtMost) {
    for (const bool steady : {true, false}) {
        Road road(100.0f, follow_model());
        float strongest_kph_per_s = 0.0f;
        for (int i = 0; i < 960; ++i) {
            if (i % 120 == 0) road.slows = {{road.way_m + 60.0f, road.way_m + 9000.0f, 80.0f, 0.0f}};
            if (i % 120 == 60 && !steady) road.slows.clear();
            road.run(0.1);
            strongest_kph_per_s = std::fmin(strongest_kph_per_s, road.vehicle.accel_kph_s);
        }
        EXPECT_LT(road.lowest_kph, 94.0f) << steady;
        EXPECT_GT(road.lowest_kph, 85.5f) << steady;
        EXPECT_GT(strongest_kph_per_s, -2.5f) << steady;
    }
    {  // 그때마다 지금보다 11 km/h 더 줄이려 해도 쌓이지 않는다
        Road road(100.0f, follow_model());
        for (int i = 0; i < 8; ++i) {
            road.slows = {{road.way_m + 60.0f, road.way_m + 9000.0f, road.vehicle.wheel_kph() - 10.0f, 0.0f}};
            road.run(6.0);
            road.slows.clear();
            road.run(4.0);
        }
        EXPECT_GT(road.lowest_kph, 84.0f);
    }
    Road road(100.0f, follow_model());
    road.slows = {{road.way_m + 250.0f, road.way_m + 9000.0f, 50.0f, 0.0f}};
    road.run(30.0);
    EXPECT_LT(road.vehicle.wheel_kph(), 57.0f);
}

// 신호에서 크게 줄었다가 돌아가는 도중 까닭 없이 다시 줄이게 되면, 그 10 km/h는 돌아온 속도에서 다시 센다.
TEST(AdaptiveCruise, AfterALightTheTenCountFromTheNewSlowdown) {
    Road road(80.0f, follow_model());
    const float line_m = road.way_m + 300.0f;
    road.slows = {{line_m, line_m + 1.0f, 0.0f, 0.0f}};
    while (road.vehicle.cluster_speed_kph > 45.0f) road.run(0.01);
    road.slows.clear();
    while (road.vehicle.cluster_speed_kph < 66.0f && road.now_s < 100.0) road.run(0.1);
    road.lowest_kph = 1000.0f;
    for (int i = 0; i < 6; ++i) {
        road.slows = {{road.way_m + 60.0f, road.way_m + 9000.0f, road.vehicle.wheel_kph() - 12.0f, 0.0f}};
        road.run(6.0);
        road.slows.clear();
        road.run(4.0);
    }
    EXPECT_GT(road.lowest_kph, 52.0f);
}

// 모델이 운전자보다 조금 느리게 가려는 길에서는 그 가까이에 머문다. 줄였다가 천장까지 도로 올리기를 되풀이하지 않는다. 앞차 뒤에서
// 느리게 가다가 그 길을 만나도 그렇다.
TEST(AdaptiveCruise, ALowerWishOfTheModelDoesNotMakeASawTooth) {
    for (const bool behind_a_lead : {false, true}) {
        for (const float maximum_kph : {80.0f, 100.0f}) {
            for (const float wish_kph : {52.0f, 62.0f, 68.0f}) {
                Road road(maximum_kph, follow_model());
                if (behind_a_lead) road.gap_m = 60.0f, road.lead_kph = 42.0f;
                road.run(behind_a_lead ? 30.0 : 0.0);
                road.lead_kph = 0.0f;
                road.slows = {{road.way_m + 250.0f, road.way_m + 9000.0f, wish_kph, 0.0f}};
                road.run(60.0);
                road.lowest_kph = 1000.0f;
                road.highest_kph = 0.0f;
                const int presses = road.vehicle.presses;
                road.run(60.0);
                EXPECT_LT(road.highest_kph - road.lowest_kph, 5.0f) << maximum_kph << " " << wish_kph << behind_a_lead;
                EXPECT_LT(road.highest_kph, wish_kph * 1.066f + 14.0f)
                    << maximum_kph << " " << wish_kph << behind_a_lead;
                EXPECT_LT(road.vehicle.presses - presses, 20) << maximum_kph << " " << wish_kph << behind_a_lead;
            }
        }
    }
    // 앞차 뒤에서 돌아오던 길이면 한 번 줄였다가 그 속도에 멎는다
    Road road(80.0f, follow_model());
    road.gap_m = 60.0f;
    road.lead_kph = 50.0f;
    road.run(30.0);
    road.lead_kph = 0.0f;
    road.slows = {{road.way_m + 250.0f, road.way_m + 9000.0f, 60.0f, 0.0f}};
    road.run(40.0);
    road.lowest_kph = 1000.0f;
    road.highest_kph = 0.0f;
    road.run(60.0);
    EXPECT_LT(road.highest_kph - road.lowest_kph, 3.0f);
}

// 줄여서 편해진 커브에서도 그 속도를 지킨다: 굽었는지는 줄이기 전 속도로 본다.
TEST(AdaptiveCruise, AGentleCurveKeepsTheSpeedToo) {
    Road road(80.0f, follow_model());
    const float from_m = road.way_m + 300.0f;
    road.slows = {{from_m, from_m + 600.0f, 39.4f, 0.01f}};  // 반경 100 m를 1.2 m/s²로 돈다
    road.run_to(from_m + 60.0f);
    road.lowest_kph = 1000.0f;
    road.highest_kph = 0.0f;
    road.run_to(from_m + 560.0f);
    EXPECT_LT(road.highest_kph, 44.0f);  // 계기판으로 42 km/h
}

// 급한 굽이 뒤에 완만한 굽이가 길게 이어지면, 아직 굽었어도 모델이 올리려 할 때 올린다.
TEST(AdaptiveCruise, InACurveTheSpeedRisesWhenTheModelWantsIt) {
    Road road(80.0f, follow_model());
    road.usual_kph = 70.0f;
    const float from_m = road.way_m + 300.0f;
    road.slows = {{from_m, from_m + 80.0f, 42.0f, 1.0f / 60.0f},
                  {from_m + 80.0f, from_m + 900.0f, 70.0f, 1.0f / 250.0f}};
    road.run_to(from_m + 80.0f);
    EXPECT_LT(road.vehicle.wheel_kph(), 52.0f);
    road.run_to(from_m + 500.0f);
    EXPECT_GT(road.vehicle.wheel_kph(), 62.0f);
}

// 빠른 길의 신호는 10초 안에 다 서지 못할 때부터 줄여야 한다. 설정한 감속이 약해도 모자라면 순정이 낼 수 있는 만큼 줄인다.
TEST(AdaptiveCruise, ALightOnAFastRoadIsSeenEarlyEnough) {
    for (const float strength : {3.5f, 1.0f}) {
        AdaptiveCruiseParams params = follow_model();
        params.max_deceleration_kph_per_s = strength;
        Road road(90.0f, params);
        const float line_m = road.way_m + 500.0f;
        road.slows = {{line_m, line_m + 1.0f, 0.0f, 0.0f}};
        road.run_to(line_m - 20.0f);
        EXPECT_LT(road.vehicle.cluster_speed_kph, 47.0f) << strength;
    }
}

// 줄이는 도중 모델이 3초쯤 마음을 바꿔도 바로 도로 올리지 않는다.
TEST(AdaptiveCruise, AShortChangeOfMindDoesNotRaiseTheSetSpeed) {
    Road road(64.0f, follow_model());
    const float line_m = road.way_m + 260.0f;
    const std::vector<Road::Slow> light = {{line_m, line_m + 1.0f, 0.0f, 0.0f}};
    road.slows = light;
    while (!road.output.road_slowing) road.run(0.1);
    road.run(3.0);
    road.slows.clear();
    road.run(3.5);
    EXPECT_TRUE(road.output.road_slowing);
    EXPECT_LT(road.vehicle.set_speed_kph, road.vehicle.cluster_speed_kph + 2.1f);
}

// 계획은 정속에서도 몇 km/h씩 흔들린다. 그때마다 줄이지 않는다.
TEST(AdaptiveCruise, AShakyPlanDoesNotSlowTheCar) {
    Road road(90.0f, follow_model());
    std::mt19937 random(3);
    std::normal_distribution<float> normal;
    float wander = 0.0f;
    road.plan_error = [&](float t) {
        if (t < 0.15f) wander = 0.9f * wander + 0.44f * normal(random);  // 0.5초쯤 이어지는 흔들림
        return 0.07f * t * wander;                                       // 10초 뒤 속도가 2.5 km/h(표준편차)
    };
    const float set_kph = road.vehicle.set_speed_kph;
    const int presses = road.vehicle.presses;
    road.run(120.0);
    EXPECT_LE(road.vehicle.presses - presses, 12);
    EXPECT_GT(road.lowest_kph, 86.0f);
    EXPECT_NEAR(road.vehicle.set_speed_kph, set_kph, 2.1f);
}

// 앞차와 커브가 같이 있으면 더 줄이는 쪽을 따른다.
TEST(AdaptiveCruise, TheSlowerOfTheLeadAndTheRoadIsFollowed) {
    Road behind(80.0f, follow_model());
    behind.gap_m = 70.0f;
    behind.lead_kph = 70.0f;
    const float from_m = behind.way_m + 300.0f;
    behind.slows = {{from_m, from_m + 100.0f, 45.0f, 1.0f / 60.0f}};
    behind.run_to(from_m);
    EXPECT_LT(behind.vehicle.wheel_kph(), 52.0f) << "앞차가 커브를 빨리 지나가도 커브에 맞춘다";

    Road close(80.0f, follow_model());
    close.gap_m = 60.0f;
    close.lead_kph = 50.0f;
    close.slows = {{close.way_m + 400.0f, close.way_m + 500.0f, 65.0f, 1.0f / 200.0f}};
    close.run(25.0);
    EXPECT_NEAR(close.vehicle.wheel_kph(), 50.0f, 4.0f) << "앞차가 더 느리면 앞차에 맞춘다";
    EXPECT_GT(close.smallest_gap_m, 8.0f);
}

// 가속 페달을 밟으면 계획을 잊고, 모델이 끊기면 줄인 채로 남지 않는다.
TEST(AdaptiveCruise, TheAcceleratorAndASilentModelEndTheSlowdown) {
    Road road(80.0f, follow_model());
    road.slows = {{road.way_m + 250.0f, road.way_m + 600.0f, 45.0f, 1.0f / 60.0f}};
    road.run(5.0);
    ASSERT_TRUE(road.output.road_slowing);
    road.gas = true;
    road.run(0.1);
    EXPECT_FALSE(road.output.road_slowing);
    EXPECT_EQ(road.output.command_button, 0);
    road.gas = false;
    road.run(3.5);
    EXPECT_TRUE(road.output.road_slowing) << "떼면 다시 본다";

    road.model_silent = true;
    road.run(5.0);
    EXPECT_FALSE(road.output.road_slowing);
    road.run(30.0);
    EXPECT_NEAR(road.vehicle.cluster_speed_kph, 80.0f, 2.1f);
}

// 줄이는 중에 운전자가 RES+를 누르면 10초 동안 계획을 보지 않는다. 그 뒤에는 다시 본다.
TEST(AdaptiveCruise, TheDriversResumeRefusesTheModelsSlowdown) {
    Road road(80.0f, follow_model());
    road.slows = {{road.way_m + 250.0f, road.way_m + 2000.0f, 50.0f, 1.0f / 90.0f}};
    while (!road.output.road_slowing) road.run(0.1);
    road.run(3.5);
    const float refused_kph = road.vehicle.cluster_speed_kph;
    road.press(1);
    for (int i = 0; i < 96; ++i) {
        road.run(0.1);
        ASSERT_FALSE(road.output.road_slowing) << i;
    }
    EXPECT_GT(road.vehicle.cluster_speed_kph, refused_kph);
    road.run(3.0);
    EXPECT_TRUE(road.output.road_slowing);
}

// 아직 속도가 안 줄어 운전자가 모르는 때의 RES+는 마다하는 것이 아니다. 앞 커브에서 이미 느려져 있을 때도 그렇다. 마다한 뒤에도
// SET-를 누르거나 SET으로 새로 걸면 다시 본다.
TEST(AdaptiveCruise, OnlyAResumeAgainstAFeltSlowdownRefusesIt) {
    for (const bool second : {false, true}) {
        for (const bool felt : {false, true}) {
            Road road(80.0f, follow_model());
            float from_m = road.way_m + 330.0f;
            road.slows = {{from_m, from_m + 100.0f, 45.0f, 1.0f / 60.0f}};
            if (second) {
                road.run_to(from_m + 110.0f);
                while (road.output.road_slowing) road.run(0.01);
                from_m += 500.0f;
                road.slows = {{from_m, from_m + 100.0f, 45.0f, 1.0f / 60.0f}};
            }
            while (!road.output.road_slowing) road.run(0.01);
            const float start_kph = road.vehicle.cluster_speed_kph;
            road.run(0.5);
            while (felt && road.vehicle.cluster_speed_kph > start_kph - 3.0f) road.run(0.01);
            ASSERT_LT(road.way_m, from_m - 50.0f);
            road.press(1);
            EXPECT_EQ(road.output.road_slowing, !felt) << second;
            if (felt) road.run(0.5), road.press(2);
            road.run_to(from_m);
            EXPECT_LT(road.vehicle.wheel_kph(), 54.0f) << second << felt;
        }
    }
    Road road(80.0f, follow_model());
    road.slows = {{road.way_m + 250.0f, road.way_m + 2000.0f, 40.0f, 1.0f / 60.0f}};
    while (!road.output.road_slowing) road.run(0.01);
    road.run(3.5);
    road.press(1);
    ASSERT_FALSE(road.output.road_slowing);
    road.cruise = road.vehicle.cruise_on = false;
    road.run(1.0);
    road.cruise = true;
    road.press(2);
    road.run(1.5);
    EXPECT_TRUE(road.output.road_slowing);
}

// 커브를 지나 돌아가는 도중의 RES+는 더 빨리 가자는 것이다: 천천히 올리느라 누른 만큼을 도로 내리지 않는다. 그래도 바로 다음
// 커브 앞에서는 줄인다.
TEST(AdaptiveCruise, AResumeOnTheWayBackIsNotTakenBack) {
    Road road(80.0f, follow_model());
    const float first_m = road.way_m + 300.0f, second_m = first_m + 330.0f;
    road.slows = {{first_m, first_m + 100.0f, 45.0f, 1.0f / 60.0f}, {second_m, second_m + 100.0f, 45.0f, 1.0f / 60.0f}};
    road.run_to(first_m + 110.0f);
    while (road.output.road_slowing) road.run(0.01);
    road.run(0.5);
    for (int i = 0; i < 5; ++i) road.press(1), road.run(0.1);
    const float set_kph = road.vehicle.set_speed_kph;
    for (int i = 0; i < 400 && !road.output.road_slowing; ++i) {
        road.run(0.01);
        ASSERT_GE(road.vehicle.set_speed_kph, set_kph) << i;
    }
    road.run_to(second_m);
    EXPECT_LT(road.vehicle.wheel_kph(), 54.0f);
}

// 크루즈가 꺼지면 줄이던 것도 잊는다. RES로 다시 걸면 바로 지난 설정으로 돌아간다.
TEST(AdaptiveCruise, TheModelsSlowdownEndsWithTheCruise) {
    AdaptiveCruiseController controller(follow_model());
    Vehicle vehicle;
    activate(&controller, &vehicle);
    double t = 0.0;
    AdaptiveCruiseOutput output;
    const auto step = [&](float want_kph, bool cruise, int button) {
        AdaptiveCruiseInput input = base_input(t += 0.01);
        input.cruise_active = cruise;
        input.brake_pressed = !cruise;
        input.driver_button = button;
        const float now_mps = vehicle.wheel_kph() / 3.6f, want_mps = std::fmin(now_mps, want_kph / 3.6f);
        input.road.valid = true;
        input.road.speed_mps.fill(want_mps);
        for (size_t k = 0; k < 5; ++k) input.road.distance_m[k] = (5.2f + 1.2f * k) * 0.5f * (now_mps + want_mps);
        input.road.soon_mps = want_mps;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
    };
    for (int i = 0; i < 500; ++i) step(200.0f, true, 0);
    for (int i = 0; i < 600; ++i) step(40.0f, true, 0);
    ASSERT_TRUE(output.road_slowing);
    for (int i = 0; i < 100; ++i) step(40.0f, false, 0);
    EXPECT_FALSE(output.road_slowing);
    vehicle.set_speed_kph = 80.0f;
    for (int i = 0; i < 10; ++i) step(200.0f, true, 1);
    EXPECT_FALSE(output.road_slowing);
    for (int i = 0; i < 2000; ++i) step(200.0f, true, 0);
    EXPECT_NEAR(output.target_speed_kph, 80.0f, 2.0f);
}

// 운전자가 길게 눌러 맞춘 속도는, 평지에서 재기 전에 무슨 일이 있어도 그대로 천장이다: 앞차나 모델 때문에 먼저 줄이거나, 한 번 더
// 누르거나, 브레이크를 밟았다가 RES로 다시 걸어도.
TEST(AdaptiveCruise, AHeldButtonKeepsItsSpeedWhateverComesNext) {
    for (const int button : {1, 2}) {
        for (const char *then : {"lead", "road", "set", "resume", "set, lead", "resume, lead", "brake"}) {
            Road road(button == 1 ? 60.0f : 90.0f, follow_model());
            const float end_kph = button == 1 ? 78.0f : 70.0f;
            road.hold(button, end_kph);
            const std::string next = then;
            road.run(0.6);
            if (next.find("set") == 0) road.press(2);
            if (next.find("resume") == 0) road.press(1);
            // 그 뒤의 한 번은 차가 센 대로다: 아직 줄고 있으면 그때 속도에서 셀 수 있다
            const float maximum_kph =
                next.find("se") == 0 || next.find("re") == 0 ? road.vehicle.set_speed_kph : end_kph;
            EXPECT_NEAR(maximum_kph, end_kph, 4.2f) << button << then;
            EXPECT_NEAR(road.output.maximum_speed_kph, maximum_kph, 2.2f) << button << then;
            EXPECT_NEAR(road.output.commanded_speed_kph, road.vehicle.set_speed_kph, 0.6f) << button << then;
            const float slow_kph = end_kph / 1.066f - 20.0f;
            if (next.find("lead") != std::string::npos) road.gap_m = 35.0f, road.lead_kph = slow_kph;
            if (next == "road") road.slows = {{road.way_m + 120.0f, road.way_m + 200.0f, slow_kph, 1.0f / 60.0f}};
            if (next == "brake") road.brake_and_resume(45.0f, 0.3);
            road.run(8.0);
            road.lead_kph = 0.0f;
            road.run(60.0);
            EXPECT_NEAR(road.output.maximum_speed_kph, maximum_kph, 1.1f) << button << then;
            EXPECT_NEAR(road.vehicle.cluster_speed_kph, maximum_kph, 2.1f) << button << then;
        }
    }
}

// 앞차가 떠나 돌아가는 도중이거나 앞차 때문에 줄고 있을 때 SET-를 길게 눌러도 같다. 돌아가던 차는 누른 뒤에도 잠깐 더 빨라지므로,
// 누른 때보다 거의 안 느려졌어도 그렇다.
TEST(AdaptiveCruise, AHeldSetCountsWhileTheSpeedIsChanging) {
    for (const auto &[from_kph, end_kph] : {std::array<float, 2>{75.0f, 62.0f}, {70.0f, 62.0f}, {70.0f, 68.5f}}) {
        const bool coming_back = from_kph == 70.0f;
        Road road(90.0f);
        road.gap_m = 90.0f;
        road.lead_kph = 46.0f;
        while (road.vehicle.cluster_speed_kph > (coming_back ? 52.0f : from_kph)) road.run(0.01);
        road.lead_kph = 0.0f;
        while (coming_back && road.vehicle.cluster_speed_kph < from_kph) road.run(0.01);
        if (coming_back) {  // 잠깐 더 빨라졌다가 줄어든다
            road.highest_kph = 0.0f;
            road.driver_button = 2;
            road.vehicle.set_speed_kph = road.vehicle.cluster_speed_kph - 20.0f;
            road.run(0.4);
            EXPECT_GT(road.vehicle.cluster_speed_kph, from_kph);
        }
        road.hold(2, end_kph);
        EXPECT_NEAR(road.output.maximum_speed_kph, end_kph, 0.6f) << from_kph << " " << end_kph;
        EXPECT_NEAR(road.output.commanded_speed_kph, end_kph, 0.6f) << from_kph << " " << end_kph;
        road.run(60.0);
        EXPECT_NEAR(road.vehicle.cluster_speed_kph, end_kph, 2.1f) << from_kph << " " << end_kph;
    }
}

// 세게 줄고 있을 때 짧게 누른 것은 한 칸이다: 누르는 사이 1 km/h 남짓 줄어든 것은 길게 누른 것이 아니다.
TEST(AdaptiveCruise, ATapWhileSlowingHardIsOneStep) {
    Road road(100.0f);
    road.gap_m = 45.0f;
    road.lead_kph = 50.0f;
    while (road.vehicle.accel_kph_s > -3.8f && road.now_s < 30.0) road.run(0.01);
    const float speed_kph = road.vehicle.cluster_speed_kph, estimate_kph = road.output.commanded_speed_kph;
    road.press(2, 0.28);  // 운전자가 눌러 온 가장 긴 것
    EXPECT_LT(road.vehicle.cluster_speed_kph, speed_kph - 0.9f);
    EXPECT_NEAR(road.output.commanded_speed_kph, estimate_kph - 2.0f, 0.1f);
}

// 1초를 눌러도 순정이 한 칸으로 셀 수 있다. 돌아가는 도중 누르는 것만 보고 지금 속도를 설정으로 읽으면 추정이 실제보다 낮아져, 다음
// 앞차에 다가간다.
TEST(AdaptiveCruise, ALongPressThatDoesNotMoveTheCarIsOneStep) {
    for (const int button : {1, 2}) {
        for (const bool from_set : {false, true}) {
            if (button == 2 && from_set)
                continue;  // 이 차가 아니다. 눌린 속도보다 낮게 읽는 쪽이라 앞차에 다가가지 않는다
            Road road(90.0f);
            road.vehicle.from_set = from_set;
            road.gap_m = 90.0f;
            road.lead_kph = 50.0f;
            road.run(25.0);
            road.lead_kph = 0.0f;
            while (road.vehicle.set_speed_kph < road.vehicle.cluster_speed_kph + 7.0f && road.now_s < 100.0)
                road.run(0.01);
            ASSERT_LT(road.vehicle.cluster_speed_kph, road.vehicle.set_speed_kph - 5.0f);
            road.press(button, 1.0);
            road.run(1.8);
            EXPECT_NEAR(road.output.commanded_speed_kph, road.vehicle.set_speed_kph, 2.1f) << button << from_set;
        }
    }
}

// 돌아가는 도중 SET-로 그때 속도를 잡고 곧 RES+로 한 칸 올리면 그 속도에 머문다. 앞의 SET-가 어디서 세였는지 아직 모르는 채
// 다음 버튼을 세면 천장이 돌아가던 속도에 남는다.
TEST(AdaptiveCruise, TwoQuickPressesOnTheWayBackBothCount) {
    AdaptiveCruiseParams params = cruise_on();
    params.max_acceleration_kph_per_s = 4.0f;  // 설정이 속도보다 멀리 앞서 간다
    Road road(90.0f, params);
    road.gap_m = 90.0f;
    road.lead_kph = 50.0f;
    road.run(25.0);
    road.lead_kph = 0.0f;
    while (road.vehicle.set_speed_kph < road.vehicle.cluster_speed_kph + 18.0f && road.now_s < 100.0) road.run(0.01);
    const float speed_kph = road.vehicle.cluster_speed_kph;
    ASSERT_LT(speed_kph, 75.0f);
    road.press(2);
    road.run(0.5);
    road.press(1);
    const float set_kph = road.vehicle.set_speed_kph;
    ASSERT_NEAR(set_kph, speed_kph, 4.0f);
    road.run(40.0);
    EXPECT_NEAR(road.output.maximum_speed_kph, set_kph, 2.1f);
    EXPECT_NEAR(road.vehicle.cluster_speed_kph, set_kph, 2.1f);
}

// SET으로 걸고 앞차를 따라 줄이던 중 크루즈 신호가 잠깐 끊겼다 돌아와도 세션을 이어간다: 낮춰 둔 설정과 운전자의 속도를 모두 안다.
TEST(AdaptiveCruise, AGlitchOfTheCruiseSignalKeepsTheSession) {
    Road road(90.0f);
    road.gap_m = 60.0f;
    road.lead_kph = 60.0f;
    road.run(6.0);
    ASSERT_LT(road.vehicle.set_speed_kph, 75.0f);
    road.cruise = false;
    road.run(0.05);
    road.cruise = true;
    road.run(0.05);
    EXPECT_NEAR(road.output.maximum_speed_kph, 90.0f, 0.1f);
    EXPECT_NEAR(road.output.commanded_speed_kph, road.vehicle.set_speed_kph, 8.1f);
    road.run(60.0);
    EXPECT_GT(road.smallest_gap_m, 10.0f);
}

// 브레이크로 30 km/h 아래까지 줄여 누른 SET은 순정이 무시하고 설정을 그대로 둔다(녹화의 27 km/h 두 번). 그 뒤 RES로 걸면 차는
// 예전 설정으로 돌아가므로, 그렇게 알고 있어야 앞차에 맞춰 줄인다.
TEST(AdaptiveCruise, ASetBelowTheMinimumForgetsNothing) {
    Road road(80.0f);
    road.braking = true;
    road.cruise = road.vehicle.cruise_on = false;
    while (road.vehicle.cluster_speed_kph > 26.0f) road.run(0.01);
    road.braking = false;
    road.press(2);
    ASSERT_FALSE(road.vehicle.cruise_on);
    ASSERT_NEAR(road.vehicle.set_speed_kph, 80.0f, 0.1f);
    while (road.vehicle.cluster_speed_kph < 50.0f) road.vehicle.cluster_speed_kph += 0.07f, road.run(0.01);
    road.driver_button = 1;
    road.run(0.15);
    road.cruise = true;
    road.driver_button = 0;
    road.run(0.1);
    EXPECT_NEAR(road.output.maximum_speed_kph, 80.0f, 0.1f);
    EXPECT_NEAR(road.output.commanded_speed_kph, 80.0f, 0.1f);
    road.gap_m = road.smallest_gap_m = 35.0f;
    road.lead_kph = 50.0f / 1.066f - 8.0f;
    road.run(40.0);
    EXPECT_GT(road.smallest_gap_m, 15.0f);
    road.lead_kph = 0.0f;
    road.run(40.0);
    EXPECT_NEAR(road.vehicle.cluster_speed_kph, 80.0f, 2.1f);
}

// 앞차가 떠난 뒤 RES+를 길게 눌러도 천장은 그대로다. 그 뒤 우리가 더 올리고 다음 앞차가 나타나도, 뗀 순간의 속도가 천장이 되지
// 않는다.
TEST(AdaptiveCruise, AHeldResumeUnderTheMaximumDoesNotLowerIt) {
    Road road(80.0f);
    road.gap_m = 90.0f;
    road.lead_kph = 46.0f;
    road.run(35.0);
    road.lead_kph = 0.0f;
    road.run(0.8);
    road.hold(1, 55.0f);
    road.run(25.0);
    EXPECT_GT(road.vehicle.cluster_speed_kph, 74.0f);
    road.gap_m = road.smallest_gap_m = 60.0f;
    road.lead_kph = 50.0f;
    road.run(20.0);
    EXPECT_NEAR(road.output.maximum_speed_kph, 80.0f, 0.1f);
    EXPECT_GT(road.smallest_gap_m, 14.0f);
    road.lead_kph = 0.0f;
    road.run(60.0);
    EXPECT_NEAR(road.vehicle.cluster_speed_kph, 80.0f, 2.1f);
}

// RES로 다시 걸 때는 버튼이 눌린 채 크루즈가 걸린다. 그것은 길게 누른 것이 아니고, 설정은 지난 속도로 돌아간다. 지금 속도로 읽으면
// 50 km/h 낮은 추정으로 앞차에 부딪힌다.
TEST(AdaptiveCruise, ASlowPressOfResumeAfterBrakingIsNotAHeldButton) {
    for (const double press_s : {0.2, 0.5, 1.5}) {
        Road road(80.0f);
        road.press(1);
        road.run(20.0);
        road.brake_and_resume(35.0f, press_s);
        EXPECT_NEAR(road.output.commanded_speed_kph, 82.0f, 0.1f) << press_s;
        road.run(12.0);
        road.gap_m = road.smallest_gap_m = 60.0f;
        road.lead_kph = 48.0f;
        road.run(25.0);
        EXPECT_GT(road.smallest_gap_m, 10.0f) << press_s;
        EXPECT_NEAR(road.output.maximum_speed_kph, 82.0f, 0.1f) << press_s;
    }
    // 지난 설정보다 빨리 달리며 걸 때, 내리막이라 누르는 동안 더 빨라져도 그렇다
    Road road(50.0f);
    road.press(1);
    road.run(5.0);
    road.cruise = false;
    road.run(1.0);
    road.vehicle.cluster_speed_kph = 70.0f;
    road.cruise = true;
    road.driver_button = 1;
    road.vehicle.previous_driver_button = 1;
    for (int i = 0; i < 100; ++i) road.vehicle.cluster_speed_kph = 70.0f + 0.03f * i, road.run(0.01);
    road.driver_button = 0;
    road.run(0.1);
    EXPECT_NEAR(road.output.maximum_speed_kph, 52.0f, 0.1f);
}

// 가속 페달을 밟고 추월하며 RES+를 조금 길게 누른 것은 그때 속도에서 한 칸이다. 설정에서 세는 차라도 그 속도로 가고, 천장과 차의
// 속도가 어긋나지 않는다.
TEST(AdaptiveCruise, AResumeOnThePedalIsOneStep) {
    for (const bool from_set : {true, false}) {
        Road road(80.0f);
        road.vehicle.from_set = from_set;
        road.gas = true;
        for (int i = 0; i < 300; ++i) {
            if (i == 200) road.driver_button = 1;
            road.vehicle.accel_kph_s = 5.0f;
            road.run(0.01);
        }
        road.driver_button = 0;
        road.gas = false;
        ASSERT_GT(road.vehicle.cluster_speed_kph, 92.0f);
        EXPECT_NEAR(road.output.maximum_speed_kph, 82.0f, 0.1f);
        EXPECT_NEAR(road.vehicle.set_speed_kph, from_set ? 82.0f : 92.0f, 0.5f);
        road.run(40.0);
        EXPECT_NEAR(road.output.maximum_speed_kph, 92.0f, 2.1f) << from_set;
        EXPECT_NEAR(road.vehicle.cluster_speed_kph, 92.0f, from_set ? 4.0f : 2.1f)
            << from_set;  // from_set은 이 차가 아니다
    }
}

// 크루즈를 거는 SET을 1초 누르고 있어도 길게 누른 것이 아니다: 상한은 누른 순간의 속도이지, 걸린 뒤 잠깐 처진 속도가 아니다.
TEST(AdaptiveCruise, ASlowPressOfSetToEngageIsNotAHeldButton) {
    AdaptiveCruiseController controller(cruise_on());
    Vehicle vehicle;
    AdaptiveCruiseOutput output;
    for (int i = 0; i < 600; ++i) {
        AdaptiveCruiseInput input = base_input(i * 0.01);
        input.driver_button = i < 100 ? 2 : 0;
        vehicle.cluster_speed_kph = i < 100 ? 80.0f - 0.03f * i : vehicle.cluster_speed_kph;
        input.vision_lead_updated = true;
        input.vision_lead_valid = i > 120;
        input.vision_lead_distance_m = 25.0f;
        input.vision_lead_relative_speed_mps = -3.0f;
        output = tick(&controller, input, &vehicle);
        vehicle.pull(0.01f);
    }
    EXPECT_NEAR(output.maximum_speed_kph, 80.0f, 0.1f);
}

// 버튼 넷 중 하나가 안 세여도 빨간불 앞에서 거의 그만큼 줄인다.
TEST(AdaptiveCruise, LostPressesDoNotSpoilTheSlowdownForTheRoad) {
    float at_the_line_kph[2];
    for (const bool lost : {false, true}) {
        Road road(70.0f, follow_model());
        road.vehicle.drop_every = lost ? 4 : 0;
        const float line_m = road.way_m + 350.0f;
        road.slows = {{line_m, line_m + 1.0f, 0.0f, 0.0f}};
        road.run_to(line_m - 20.0f);
        at_the_line_kph[lost] = road.vehicle.cluster_speed_kph;
    }
    EXPECT_LT(at_the_line_kph[0], 38.0f);
    EXPECT_LT(at_the_line_kph[1], at_the_line_kph[0] + 5.0f);
}

}  // namespace
