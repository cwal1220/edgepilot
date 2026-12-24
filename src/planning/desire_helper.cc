#include "planning/desire_helper.h"

#include "common/utils_time.h"  // kDtMdl

#include "car/vehicle_can.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <tuple>

namespace {

// 깜빡이를 켠 채 핸들을 이만큼 돌리면 회전이다. 차선 변경은 훨씬 덜 돌린다: 주행에서 차선 변경은 최대 29도였고,
// 차선 변경으로 시작해 버린 교차로 회전은 48도부터였다(docs/lateral-control.md의 Lane changes and turns).
constexpr float kTurnAngleDeg = 45.0f;
// 이 속도 밑에서 1초 동안 이만큼 넘게 감속 중이면 회전하려고 서행하는 것으로 보고 차선 변경 시작을 미룬다. 같은
// 주행에서 잘못 시작한 회전은 시작 직전 1초에 0.8~1.3 m/s²를 줄였고, 55 km/h 밑의 차선 변경은 0.4 m/s² 이하였다.
constexpr double kTurnApproachSpeedMps = 55.0 / 3.6;
constexpr double kTurnApproachDecelMps2 = 0.75;
// 깜빡이 쪽으로 이 토크(MDPS 원시값, 1.17 Nm)를 넘게 밀면 차선 변경을 시작한다. 상류 현대의 STEER_THRESHOLD와 같고,
// 컨트롤러의 운전자 조향 기준(steering_pressed_threshold, 차는 200)과 따로 둔다: 200에서는 원터치 깜빡이를 켜고 민
// 시도를 놓쳤고, 80부터는 손만 얹어도 시작했다(docs/lateral-control.md의 Lane changes and turns).
constexpr int kNudgeTorque = 150;
// 변경 중 운전자가 반대쪽으로 이만큼 이어서 밀면 취소한다(carrotpilot desire_helper와 같은 취소)
constexpr int kAgainstFrames = 4;  // 0.2초
// 회전 desire: 깜빡이 쪽으로 kTurnAngleDeg 넘게 돌리면 주고, 핸들이 이 각도 아래로 돌아오면(회전을 마치면) 거둔다.
// 운전자가 넘겨받은 큰 조향각 정지가 15도에서 풀리는 것과 같은 각도다.
constexpr float kTurnEndAngleDeg = 15.0f;
// 이보다 오래 돌면 거둔다(깜빡이를 켠 채 둥근 길을 계속 도는 경우). 거둔 회전은 핸들이 돌아오거나 깜빡이를 끌
// 때까지 다시 주지 않는다: 예전에는 다음 틱에 곧바로 다시 회전이 되어 상한이 한 틱 끊김에 그쳤다.
constexpr double kTurnMaxS = 15.0;
// 모델 desire는 바뀐 틱의 펄스가 6.6초(132틱) 이력에 남는다. 회전이 그보다 길면 펄스가 이력을 나가기 직전(6.5초)에 한
// 틱 내렸다가 다시 준다. 내린 틱에는 modeld가 이력의 회전 펄스를 지워 그 틱의 모델은 회전 desire를 못 보므로, 예전처럼
// 2.5초마다 내리지 않고 꼭 필요할 때만 내린다(깜빡이 회전은 대개 6초 안에 끝난다).
constexpr int kTurnRepulseFrames = 130;
// 웹 콘솔 명령: 방향지시등이 켜진(CGW1) 뒤 1초 깜빡인 다음 핸들을 돌린다. 2초 안에 켜지지 않으면(ELM327이 없거나
// 게이트웨이가 거절했다) 깜빡이 없이 시작한다(obdd가 켜기 전 동작).
constexpr int kSignalLeadFrames = 20;
constexpr int kSignalTimeoutFrames = 40;

}  // namespace

// 최근 1초 감속(m/s², 감속이 양수). 기록이 1초 안 되면 0.
double DesireHelper::record_speed(float v_ego) {
    constexpr int n = static_cast<int>(std::tuple_size<decltype(speeds_)>::value);
    speed_head_ = (speed_head_ + 1) % n;
    speeds_[speed_head_] = v_ego;
    speed_count_ = std::min(speed_count_ + 1, n);
    if (speed_count_ < n) return 0.0;
    const float second_ago = speeds_[(speed_head_ + 1) % n];
    return (second_ago - v_ego) / ((n - 1) * kDtMdl);
}

// openpilot desire_helper(0.9.4 차선선 페이드 포함)와 같다. 꺼지는 조건은 조향 비활성과 10초 초과다. 그 위에 회전 판단,
// 깜빡이 한 번에 한 번, 반대로 밀면 취소를 더한다: 깜빡이를 켜고 교차로를 돌면 회전 쪽으로 미는 핸들이 차선 변경을
// 시작했다. 회전으로 보면 차선 변경 대신 회전 desire를 줘 모델 경로가 회전을 따르게 한다(params/README.md의 Lane
// change; 예전에 있던 포크의 규칙 둘은 docs/lateral-control.md).
// 깜빡이 쪽으로 크게 돌리면 회전이다(조향각은 왼쪽이 +). 도중에 깜빡이를 꺼도 회전은 이어지므로 각도로만 끝낸다.
void DesireHelper::update_turn(float steering_angle_deg, bool one_blinker, int blinker_direction) {
    if (turn_direction_ == 0) {
        if (turn_expired_ && (!one_blinker || std::fabs(steering_angle_deg) < kTurnEndAngleDeg)) turn_expired_ = false;
        if (!turn_expired_ && one_blinker && -blinker_direction * steering_angle_deg >= kTurnAngleDeg) {
            turn_direction_ = blinker_direction;
            turn_frames_ = 0;
        }
    } else {
        ++turn_frames_;
        if (std::fabs(steering_angle_deg) < kTurnEndAngleDeg) {
            turn_direction_ = 0;
        } else if (turn_frames_ * kDtMdl > kTurnMaxS) {
            turn_direction_ = 0;
            turn_expired_ = true;
        }
    }
}

namespace {

// 운전자가 side(-1 왼쪽, 1 오른쪽) 쪽으로 핸들을 민다(운전자 토크는 왼쪽이 +). side가 0이면 거짓.
bool pushes_toward(const VehicleCanState &vehicle, int side) {
    return (vehicle.driver_torque > 0 && side < 0) || (vehicle.driver_torque < 0 && side > 0);
}

// 도로 경계가 붙은 쪽(-1 왼쪽, 1 오른쪽, 0 없음): 경계는 또렷하고 그 너머 차선선은 없다(dragonpilot의 도로 경계 판정)
int road_edge_side(const DesireModelInput &model) {
    const double left_edge_prob = std::clamp(1.0 - model.road_edge_stds[0], 0.0, 1.0);
    const double right_edge_prob = std::clamp(1.0 - model.road_edge_stds[1], 0.0, 1.0);
    const double left_nearside_prob = model.lane_probabilities[0];
    const double right_nearside_prob = model.lane_probabilities[3];
    return right_edge_prob > 0.35 && right_nearside_prob < 0.2 && left_nearside_prob >= right_nearside_prob ? 1
           : left_edge_prob > 0.35 && left_nearside_prob < 0.2 && right_nearside_prob >= left_nearside_prob ? -1
                                                                                                            : 0;
}

}  // namespace

void DesireHelper::update(const VehicleCanState &vehicle, float v_ego, bool lat_active, bool steering_pressed,
                          const DesireModelInput &model, int requested_direction) {
    const bool one_blinker = vehicle.left_blinker != vehicle.right_blinker;
    const bool below_speed = v_ego < params_.lane_change_min_speed_mps;
    const int blinker_direction = vehicle.left_blinker ? -1 : 1;
    const double decel = record_speed(v_ego);
    if (one_blinker && !one_blinker_last_) ++blinker_activation_;
    one_blinker_last_ = one_blinker;
    if (!one_blinker || used_blinker_ != blinker_direction) used_blinker_ = 0;
    if (one_blinker && std::fabs(vehicle.steering_angle_deg) >= kTurnAngleDeg) used_blinker_ = blinker_direction;
    const bool blinker_used = used_blinker_ != 0;
    update_turn(vehicle.steering_angle_deg, one_blinker, blinker_direction);

    // 깜빡이 쪽이 도로 경계면 차선 변경을 시작하지 않는다. 막힌 동안 깜빡이를 꺼진 것으로 두므로, 경계가 사라지면
    // 깜빡이를 켠 채로도 그 틱에 시작한다. 기다리는 동안(PreLaneChange)에도 본다: 경계가 한 프레임 끊겨 기다림에 들어간
    // 뒤 경계가 돌아와도 밀면 경계 쪽으로 시작했다.
    const int lane_direction = vehicle.left_blinker ? -1 : vehicle.right_blinker ? 1 : 2;
    const bool road_edge_blocked =
        (lane_change_state_ == LaneChangeState::Off || lane_change_state_ == LaneChangeState::PreLaneChange) &&
        road_edge_side(model) == lane_direction;

    if (road_edge_blocked || !lat_active || lane_change_timer_ > 10.0 || blinker_used) {
        lane_change_state_ = LaneChangeState::Off;
        direction_ = 0;
    } else {
        step_lane_change(vehicle, v_ego, steering_pressed, model, one_blinker, blinker_direction, below_speed, decel);
    }
    // 웹 콘솔의 차선 변경 명령: 깜빡이와 넛지 없이 그쪽으로 바꾼다(같은 쪽 깜빡이로 기다리던 중이면 넛지를
    // 대신한다). 조향 중이고 최소 속도 위이며 변경·회전 중이 아니고, 그쪽이 도로 경계가 아니고, 반대쪽 깜빡이나 이미
    // 쓴 깜빡이가 켜져 있지 않을 때만 받는다. 받지 못한 명령은 버려서 조건이 풀린 뒤에 혼자 시작하지 않는다. 받으면
    // 그쪽 방향지시등을 켜 달라고 내고, 켜진 지 1초 뒤에 시작한다(그쪽 등이 이미 켜져 있으면 곧바로, 기다리는 동안
    // 그쪽으로 밀어도 곧바로). 기다리는 동안 조건이 깨지거나 운전자가 반대로 밀면 그만둔다. 시작한 뒤는 넛지로 시작한
    // 변경과 같고(모델이 끝내거나 10초, 반대로 밀면 취소), 마칠 때까지 등을 켜 둔다.
    const auto can_start = [&](int side) {
        const bool waiting_same_side = lane_change_state_ == LaneChangeState::PreLaneChange && direction_ == side;
        return lat_active && !below_speed && !blinker_used && turn_direction_ == 0 &&
               (lane_change_state_ == LaneChangeState::Off || waiting_same_side) &&
               !(one_blinker && blinker_direction != side) && road_edge_side(model) != side;
    };
    const auto lamp_on = [&vehicle](int side) { return side < 0 ? vehicle.left_blinker : vehicle.right_blinker; };
    if (signal_side_ == 0 && requested_direction != 0 && can_start(requested_direction)) {
        if (lamp_on(requested_direction)) {
            start_web_change(requested_direction);
        } else {
            signal_side_ = requested_direction;
            signal_frames_ = 0;
            signal_lamp_frames_ = 0;
        }
    } else if (lane_change_state_ == LaneChangeState::Starting && direction_ == signal_side_) {
        web_change_ = true;  // 켜고 기다리는 동안 운전자가 그쪽으로 밀어 넛지로 시작했다
        signal_side_ = 0;
    } else if (signal_side_ != 0) {
        const bool against = steering_pressed && pushes_toward(vehicle, -signal_side_);
        // 등이 처음 켜진 뒤로 센다(점멸 사이에 CGW1이 잠깐 꺼져도 끊지 않는다)
        signal_lamp_frames_ = signal_lamp_frames_ > 0 || lamp_on(signal_side_) ? signal_lamp_frames_ + 1 : 0;
        ++signal_frames_;
        if (!can_start(signal_side_) || against) {
            signal_side_ = 0;
        } else if (signal_lamp_frames_ > kSignalLeadFrames ||
                   (signal_lamp_frames_ == 0 && signal_frames_ >= kSignalTimeoutFrames)) {
            start_web_change(signal_side_);
            signal_side_ = 0;
        }
    }
    if (lane_change_state_ != LaneChangeState::Starting) against_frames_ = 0;

    const bool changing =
        lane_change_state_ == LaneChangeState::Starting || lane_change_state_ == LaneChangeState::Finishing;
    if (!changing) web_change_ = false;
    lane_change_timer_ = changing ? lane_change_timer_ + kDtMdl : 0.0;
    // 상류: 조향하지 않는 동안 켜 둔 깜빡이는 조향이 다시 켜지면 새로 켠 것으로 본다
    previous_one_blinker_ = road_edge_blocked ? false : one_blinker && lat_active;
    fresh_blinker_ = one_blinker && used_blinker_ == 0 && turn_direction_ == 0 ? blinker_direction : 0;
    desire_ = changing && direction_ == -1  ? Desire::LaneChangeLeft
              : changing && direction_ == 1 ? Desire::LaneChangeRight
                                            : Desire::None;
    if (turn_direction_ != 0) {
        const bool repulse = turn_frames_ % kTurnRepulseFrames == kTurnRepulseFrames - 1;
        desire_ = repulse ? Desire::None : turn_direction_ < 0 ? Desire::TurnLeft : Desire::TurnRight;
    }
}

void DesireHelper::start_web_change(int direction) {
    lane_change_state_ = LaneChangeState::Starting;
    direction_ = direction;
    lane_change_lane_prob_ = 1.0;
    web_change_ = true;
}

void DesireHelper::step_lane_change(const VehicleCanState &vehicle, float v_ego, bool steering_pressed,
                                    const DesireModelInput &model, bool one_blinker, int blinker_direction,
                                    bool below_speed, double decel) {
    const bool toward = pushes_toward(vehicle, direction_);
    const bool against = pushes_toward(vehicle, -direction_);
    // 시작 넛지는 이 틱의 토크로 본다. 상류의 거른 steeringPressed(6틱 연속)를 쓰면 짧게 툭 친 넛지(30~40 ms)가
    // 시작하지 않았다(녹화 재생 130번 중 4번). 취소는 거른 값으로 본다. 모델 프레임 사이(50 ms)의 최대 토크로 보면
    // 놓친 툭 치기가 2번 더 시작했지만(하나는 교차로 회전 직전), 150을 잠깐 넘은 튐에 10번이 0.35~1.9초 일찍 시작했다
    // (2026-12-01, 녹화 48개). 그래서 프레임의 값만 본다.
    const bool torque_applied = std::abs(vehicle.driver_torque) > kNudgeTorque && toward;
    // 상류의 사각지대(LCA11) 막음은 없다: K7은 Panda 버스에 LCA11을 내지 않는다
    const bool slowing_for_turn = v_ego < kTurnApproachSpeedMps && decel > kTurnApproachDecelMps2;
    if (lane_change_state_ == LaneChangeState::Off && one_blinker && !previous_one_blinker_ && !below_speed) {
        lane_change_state_ = LaneChangeState::PreLaneChange;
        direction_ = blinker_direction;
        lane_change_lane_prob_ = 1.0;
    } else if (lane_change_state_ == LaneChangeState::PreLaneChange) {
        if (!one_blinker || below_speed) {
            lane_change_state_ = LaneChangeState::Off;
        } else {
            direction_ = blinker_direction;  // 상류: 기다리는 동안 깜빡이 방향을 다시 읽는다
            if (!slowing_for_turn && torque_applied) {
                lane_change_state_ = LaneChangeState::Starting;
                change_activation_ = blinker_activation_;
            }
        }
    } else if (lane_change_state_ == LaneChangeState::Starting) {
        against_frames_ = steering_pressed && against ? against_frames_ + 1 : 0;
        if (against_frames_ >= kAgainstFrames) {
            used_blinker_ = one_blinker ? blinker_direction : 0;
            lane_change_state_ = LaneChangeState::Off;
            direction_ = 0;
        } else {
            // 0.5초에 걸쳐 차선선을 뺀다(openpilot "fade out over .5s").
            lane_change_lane_prob_ = std::max(0.0, lane_change_lane_prob_ - 2.0 * kDtMdl);
            if (model.lane_change_prob < 0.02 && lane_change_lane_prob_ < 0.01)
                lane_change_state_ = LaneChangeState::Finishing;
        }
    } else if (lane_change_state_ == LaneChangeState::Finishing) {
        // 복구 0.5초 (openpilot 기본 1.0초). 변경 직후 새 차선 적응을 당긴다.
        lane_change_lane_prob_ = std::min(1.0, lane_change_lane_prob_ + 2.0 * kDtMdl);
        if (lane_change_lane_prob_ > 0.99) {
            // 상류는 깜빡이가 켜져 있으면 다음 변경을 기다린다. 여기서는 깜빡이를 껐다 켜야 다시 한다:
            // 램프나 회전 출구에서 켜 둔 깜빡이가 4.5초마다 차선 변경을 다시 시작했다.
            // 마친 쪽 깜빡이를 켜 둔 채면 막는다. 끝나 가는 동안 반대쪽으로 바꿨으면 상류처럼 그쪽으로 기다린다
            // (깜빡이가 꺼진 틈이 없어 새로 켠 것으로 잡히지 않는다).
            if (one_blinker && blinker_direction != direction_) {
                lane_change_state_ = LaneChangeState::PreLaneChange;
                direction_ = blinker_direction;
            } else {
                // 변경 중 깜빡이를 껐다 다시 켰으면 한 번 더 바꾸라는 신호라 막지 않는다(상류처럼 기다린다). 웹 명령으로
                // 시작한 변경에서는 그쪽 깜빡이가 모두 이 변경의 신호다: 우리가 켠 등은 꺼진 틈(0.55초)이 CGW1 유지
                // (0.5초)보다 길어 새로 켠 깜빡이로 읽혔고, 다른 차에 알리려고 켠 깜빡이도 한 번 더 바꾸라는 뜻이 아니다.
                const bool same_signal = one_blinker && (web_change_ || blinker_activation_ == change_activation_);
                if (same_signal) used_blinker_ = blinker_direction;
                lane_change_state_ =
                    one_blinker && !same_signal ? LaneChangeState::PreLaneChange : LaneChangeState::Off;
                direction_ = lane_change_state_ == LaneChangeState::PreLaneChange ? blinker_direction : 0;
            }
        }
    }
}
