// controlsd 한 틱(ControlsTick)을 controlsd main처럼 10 ms마다 돌린다. K7 수신 CAN(신호 배치대로 채운
// 바이트), 20 Hz 직선 도로 모델, Panda 상태를 넣고 ControlState와 보낼 CAN을 본다: SET으로 결합해
// LKAS11을 보내고 문이 열리면 해제한다, Panda가 허가하지 않으면 1초 유예 뒤 거부한다, 브레이크
// 페달(AHB1)이 고정형 크루즈 추정을 끈다, locationd를 못 읽은 틱은 마지막 lagd 지연을 쓴다, 확률 문턱 밑의
// 모델 앞차는 쓰지 않는다, 새 모델의 플랜은 그 모델을 받은 틱에 쓴다.
#include "car/can_frame.h"
#include "common/ipc_messages.h"
#include "common/model_output.h"
#include "common/utils_file.h"
#include "controls/control_holds.h"
#include "controls/controls_tick.h"
#include "controls/lane_change_request.h"
#include "planning/lateral_planner.h"

#include <gtest/gtest.h>
#include <stdlib.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>

namespace {

struct K7Inputs {
    float speed_kph = 60.0f;
    int cruise_button = 0;  // CLU11 CF_Clu_CruiseSwState(kCruiseButton*)
    bool door_open = false;
    float brake_stroke_mm = 0.0f;
    bool wheel_speed = true;          // WHL_SPD11을 보낼지
    bool pedal = true;                // AHB1을 보낼지
    int driver_torque = 0;            // MDPS12 CR_Mdps_StrColTq
    int blinker = 0;                  // CGW1 방향지시등(-1 왼쪽, 1 오른쪽)
    float steering_angle_deg = 0.0f;  // SAS11 SAS_Angle(왼쪽이 +)
    float yaw_rate_deg_s = 0.0f;      // ESP12 YAW_RATE(왼쪽이 +)
    int stock_cruise = -1;            // 0x595 6번 바이트(0x04 메인 켬, 0x0C 걸림). 음수면 보내지 않는다
};

void add_frame(CanBatch *batch, uint32_t address, uint8_t bus, const std::array<uint8_t, 8> &data,
               uint32_t length = 8) {
    IpcCanFrame &frame = batch->frames[batch->count++];
    frame.address = address;
    frame.src = bus;
    frame.data_len = length;
    std::copy(data.begin(), data.begin() + length, frame.data);
}

// 한 틱의 K7 수신 프레임: 컨트롤러가 신선해야 하는 메시지 전부와 AHB1.
CanBatch k7_batch(const K7Inputs &in, uint64_t now_ns) {
    CanBatch batch;
    batch.valid = 1;
    batch.timestamp_ns = now_ns;
    std::array<uint8_t, 8> d{};
    add_frame(&batch, kHyundaiLkas11Address, kCameraBus, d);
    d = {};
    set_signal_le(&d, 0, 3, static_cast<uint32_t>(in.cruise_button));
    set_signal_le(&d, 8, 9, static_cast<uint32_t>(std::lround(in.speed_kph * 2.0f)));
    add_frame(&batch, kHyundaiClu11Address, kPowertrainBus, d, 4);
    d = {};
    set_signal_le(&d, 0, 16, static_cast<uint16_t>(std::lround(in.steering_angle_deg * 10.0f)));
    add_frame(&batch, kHyundaiSas11Address, kMdpsBus, d);
    d = {};
    set_signal_le(&d, 0, 11, static_cast<uint32_t>(1024 + in.driver_torque));
    add_frame(&batch, kHyundaiMdps12Address, kMdpsBus, d);
    d = {};
    set_signal_le(&d, 0, 11, 1023);  // 횡가속 0
    set_signal_le(&d, 40, 13, static_cast<uint32_t>(4095 + std::lround(in.yaw_rate_deg_s * 100.0f)));
    add_frame(&batch, kHyundaiEsp12Address, kPowertrainBus, d);
    if (in.wheel_speed) {
        d = {};
        for (const int start : {0, 16, 32, 48})
            set_signal_le(&d, start, 14, static_cast<uint32_t>(std::lround(in.speed_kph / 0.03125f)));
        add_frame(&batch, kHyundaiWhlSpd11Address, kPowertrainBus, d);
    }
    d = {};
    add_frame(&batch, kHyundaiTcs13Address, kPowertrainBus, d);
    add_frame(&batch, kHyundaiTcs15Address, kPowertrainBus, d);
    add_frame(&batch, kHyundaiEEms11Address, kPowertrainBus, d);
    add_frame(&batch, kHyundaiCgw2Address, kPowertrainBus, d);
    set_signal_le(&d, 16, 4, kGearDrive);
    add_frame(&batch, kHyundaiElectGearAddress, kPowertrainBus, d);
    d = {};
    set_signal_le(&d, 10, 2, 1);  // 안전벨트 착용
    if (in.door_open) set_signal_le(&d, 8, 2, 1);
    if (in.blinker < 0) set_signal_le(&d, 19, 2, 1);
    if (in.blinker > 0) set_signal_le(&d, 62, 2, 1);
    add_frame(&batch, kHyundaiCgw1Address, kPowertrainBus, d);
    d = {};
    if (in.brake_stroke_mm > 5.0f) set_signal_le(&d, 4, 2, 2);  // 차가 제동으로 보는 깊이(K7 실측 중앙값)
    set_signal_le(&d, 8, 16, static_cast<uint32_t>(std::lround(in.brake_stroke_mm * 10.0f)));
    if (in.pedal) add_frame(&batch, kHyundaiAhb1Address, kPowertrainBus, d);
    if (in.stock_cruise >= 0) {
        d = {};
        d[6] = static_cast<uint8_t>(in.stock_cruise);
        add_frame(&batch, kK7CruiseStateAddress, kPowertrainBus, d);
    }
    return batch;
}

// 66 m 앞까지 뻗은 직선 plan, 보정 완료.
ModelState straight_model(uint64_t now_ns) {
    ModelState model;
    model.valid = 1;
    model.capture_timestamp_ns = now_ns;
    model.model_timestamp_ns = now_ns;
    model.calibration.status = 1;
    for (int i = 0; i < kTrajectorySize; ++i) model.plan[i].x = 2.0f * static_cast<float>(i + 1);
    return model;
}

void add_lane_lines(ModelState *model) {
    for (const int side : {1, 2}) {
        model->lane_probabilities[side] = 0.95f;
        model->lane_stds[side] = 0.05f;
        for (int i = 0; i < kTrajectorySize; ++i) model->lanes[side][i].y = side == 1 ? -1.7f : 1.7f;
    }
    model->desire_state[0] = 1.0f;
}

PandaState panda_state(uint64_t now_ns, bool controls_allowed) {
    PandaState state;
    state.timestamp_ns = now_ns;
    state.connected = state.comms_healthy = state.tx_enabled = 1;
    state.controls_allowed = controls_allowed ? 1U : 0U;
    state.safety_mode = kExpectedPandaSafetyModel;
    state.safety_param = kExpectedPandaSafetyParam;
    return state;
}

// controlsd main의 순서대로 틱을 돈다(Laneless: 차선 없이 plan으로 경로를 만든다).
class Drive {
public:
    explicit Drive(const ControlParams &params = laneless_params(), const std::string &vehicle_learn_json = {},
                   const std::string &torque_learn_cache = {})
        : tick_(params, false, vehicle_learn_json, torque_learn_cache) {}

    static ControlParams laneless_params() {
        ControlParams params;
        params.steering.laneless_mode = true;
        return params;
    }

    // seconds 동안 틱을 돌리고 마지막 ControlState를 돌려준다.
    ControlState run(double seconds, const K7Inputs &in, bool panda_allows = true) {
        ControlState state;
        for (int i = 0; i < static_cast<int>(std::lround(seconds * 100.0)); ++i) {
            now_ns_ += 10'000'000ULL;
            const double now_s = static_cast<double>(now_ns_) * 1e-9;
            tick_.on_can_batch(k7_batch(in, now_ns_), now_ns_, now_s);
            if (ticks_++ % 5 == 0 && feed_model_) {
                ModelState model = straight_model(now_ns_);
                model.calibration.status = static_cast<uint32_t>(calibration_);
                model.lead = lead_;
                for (IpcPoint &point : model.plan) point.x *= plan_scale_;
                if (broken_field_ >= 0) *model_field(&model, broken_field_) = broken_value_;
                tick_.on_model(model);
            }
            tick_.on_panda(panda_state(now_ns_, panda_allows));
            tick_.on_localization(LocalizationRead{}, now_s);
            state = tick_.update(now_s, now_ns_);
            torque_writes_ += tick_.update_learners(now_s).torque_persist_data ? 1 : 0;
        }
        return state;
    }

    // 버튼을 0.05 s 누르고 뗀다.
    ControlState press(int button, K7Inputs in, bool panda_allows = true) {
        in.cruise_button = button;
        run(0.05, in, panda_allows);
        in.cruise_button = 0;
        return run(0.01, in, panda_allows);
    }

    const ControlsTick &tick() const { return tick_; }
    void request_lane_change(int direction) { tick_.request_lane_change(direction); }
    // 모델 프레임을 줄지(끄면 modeld가 멈춘 것)
    void feed_model(bool on) { feed_model_ = on; }
    void calibration(CalibrationStatus status) { calibration_ = status; }
    void lead(const LeadState &lead) { lead_ = lead; }
    void plan_scale(float scale) { plan_scale_ = scale; }
    // 모델 프레임의 값 하나를 깨뜨린다(음수면 그만둔다). 앞의 kModelFieldsRead개는 플래너가 읽는 값이다.
    static constexpr int kModelFieldsRead = 11, kModelFields = 14;
    void break_model(int field, float value) {
        broken_field_ = field;
        broken_value_ = value;
    }
    // update_learners가 내준 torqued 저장 수
    int torque_writes() const { return torque_writes_; }

private:
    uint64_t now_ns_ = 1'000'000'000ULL;
    unsigned ticks_ = 0;
    bool feed_model_ = true;
    CalibrationStatus calibration_ = CalibrationStatus::Calibrated;
    static float *model_field(ModelState *model, int field) {
        float *const at[kModelFields] = {
            &model->plan[32].x,     &model->plan[3].y,       &model->plan_yaw[3],     &model->plan_yaw_rate[0],
            &model->lanes[1][2].y,  &model->lanes[2][32].y,  &model->lane_stds[2],    &model->lane_probabilities[1],
            &model->road_edge_stds[0], &model->desire_state[3], &model->lane_stds[1], &model->lanes[0][5].y,
            &model->road_edges[1][5].y, &model->lane_stds[0]};
        return at[field];
    }

    LeadState lead_;
    int broken_field_ = -1;
    float broken_value_ = 0.0f;
    float plan_scale_ = 1.0f;
    ControlsTick tick_;
    int torque_writes_ = 0;
};

bool sends(const ControlsTick &tick, uint32_t address, uint8_t bus) {
    const LateralControlOutput &result = tick.result();
    if (!result.should_send) return false;
    return std::any_of(result.frames.begin(), result.frames.end(),
                       [&](const CanFrame &frame) { return frame.address == address && frame.bus == bus; });
}

// 학습 파일은 내용이 바뀔 때만 쓴다: 배울 것이 없으면 처음 한 번 뒤로는 다시 쓰지 않는다. CAN이 없으면(차가
// 꺼짐) torqued는 쉬어 처음 한 번도 쓰지 않는다.
TEST(ControlsTick, LearnerFilesAreWrittenOnlyWhenTheyChange) {
    const ControlParams params;
    ControlsTick off(params, false, std::string(), std::string());
    int vehicle_writes = 0, torque_writes = 0;
    for (int i = 0; i < 13000; ++i) {  // 100 Hz로 130 s: paramsd 저장 주기 2번
        const LearnerOutput out = off.update_learners(1.0 + i * 0.01);
        vehicle_writes += out.vehicle_persist_data ? 1 : 0;
        torque_writes += out.torque_persist_data ? 1 : 0;
    }
    EXPECT_EQ(vehicle_writes, 1);
    EXPECT_EQ(torque_writes, 0);

    // 시동을 켜고 서 있으면 새 점이 없어 torqued는 처음 한 번만 쓴다(저장 주기 10번)
    K7Inputs parked;
    parked.speed_kph = 0.0f;
    Drive drive(params);
    drive.run(130.0, parked);
    EXPECT_EQ(drive.torque_writes(), 1);
    // 시작 때 읽은 내용과 같으면 첫 저장도 하지 않는다
    Drive restarted(params, std::string(), drive.tick().learners().torque_persist_data());
    restarted.run(30.0, parked);
    EXPECT_EQ(restarted.torque_writes(), 0);
}

TEST(ControlsTick, EngagesOnSetAndDisengagesWhenADoorOpens) {
    Drive drive;
    K7Inputs in;
    ControlState state = drive.run(1.0, in);
    ASSERT_EQ(state.engaged, 0);
    ASSERT_STREQ(state.active_block, "not_engaged");
    ASSERT_EQ(state.vehicle_fresh, 1) << "수신 프레임이 컨트롤러가 보는 메시지를 다 채운다";

    state = drive.press(kCruiseButtonSet, in);
    ASSERT_EQ(state.engaged, 1);
    ASSERT_EQ(state.engage_event_id, 1);
    state = drive.run(1.0, in);  // 경로 유효 0.5 s 디바운스를 넘긴다
    ASSERT_EQ(state.active, 1) << state.active_block;
    ASSERT_TRUE(sends(drive.tick(), kHyundaiLkas11Address, kPowertrainBus));
    ASSERT_TRUE(sends(drive.tick(), kHyundaiLkas11Address, kMdpsBus)) << "MDPS 버스에도 LKAS11을 보낸다";

    in.door_open = true;
    state = drive.run(0.05, in);
    ASSERT_EQ(state.engaged, 0) << "문 열림은 즉시 해제한다";
    ASSERT_EQ(state.active, 0);
    ASSERT_EQ(state.disengage_event_id, 1);
}

// 깨진 값이 든 모델 프레임은 오지 않은 것과 같다: 두 프레임이면 직전 계획으로 이어 가고, 길어지면 모델이 끊긴 것으로
// 쉬며, 돌아오면 깨진 값은 어디에도 남지 않는다. 플래너가 읽지 않는 값은 보지 않는다.
TEST(ControlsTick, ABrokenModelFrameIsAsIfItNeverCame) {
    constexpr float kInf = std::numeric_limits<float>::infinity();
    for (const bool laneless : {false, true})
        for (const float broken : {std::numeric_limits<float>::quiet_NaN(), kInf, -kInf, 1100.0f, -1100.0f})
            for (int field = 0; field < Drive::kModelFields; ++field) {
                ControlParams params;
                params.steering.laneless_mode = laneless;
                Drive drive(params);
                K7Inputs in;
                in.speed_kph = 15.0f;
                drive.press(kCruiseButtonSet, in);
                ASSERT_EQ(drive.run(3.0, in).active, 1);
                drive.break_model(field, broken);
                EXPECT_EQ(drive.run(0.1, in).active, 1) << field;
                EXPECT_LT(std::fabs(drive.tick().result().desired_curvature), 1e-3f) << field;
                const bool read = field < Drive::kModelFieldsRead;
                EXPECT_STREQ(drive.run(0.5, in).active_block, read ? "model_lost" : "") << field;
                drive.break_model(-1, 0.0f);
                EXPECT_EQ(drive.run(1.0, in).active, 1) << field;
                EXPECT_LT(std::fabs(drive.tick().result().desired_curvature), 1e-3f) << field;
            }
}

// 시속 130 km의 계획은 쓸 만한 값이다
TEST(ControlsTick, AFastPlanIsNotABrokenOne) {
    Drive drive;
    K7Inputs in;
    in.speed_kph = 130.0f;
    drive.plan_scale(365.0f / 66.0f);
    drive.press(kCruiseButtonSet, in);
    EXPECT_EQ(drive.run(1.0, in).active, 1);
}

// 웹 콘솔의 차선 변경 명령은 다음 모델 프레임에 한 번 플래너로 간다. 플래너는 먼저 방향지시등을 켜 달라고
// 내고(hud_flags 18, obdd가 켠다) 등이 켜진 지 1초 뒤에 시작한다. 변경이 끝나면 등을 끈다. straight_model은
// 차선선이 없어 오른쪽이 도로 경계로 읽히므로 왼쪽으로 명령한다.
TEST(ControlsTick, LaneChangeRequestStartsAtTheNextModelFrame) {
    Drive drive;
    K7Inputs in;
    drive.run(1.0, in);
    drive.press(kCruiseButtonSet, in);
    ControlState state = drive.run(1.0, in);
    ASSERT_EQ(state.active, 1) << state.active_block;
    ASSERT_EQ(state.hud_flags & kHudFlagLaneChanging, 0U);

    drive.request_lane_change(1);
    state = drive.run(0.1, in);
    ASSERT_EQ(state.hud_flags & kHudFlagLaneChanging, 0U) << "도로 경계 쪽 명령은 버린다";

    drive.request_lane_change(-1);
    state = drive.run(0.1, in);
    ASSERT_EQ(state.hud_flags & kHudFlagLaneChanging, 0U) << "깜빡이부터 켠다";
    ASSERT_NE(state.hud_flags & kHudFlagBlinkerRequestLeft, 0U);
    ASSERT_EQ(state.hud_flags & kHudFlagBlinkerRequestRight, 0U);
    in.blinker = -1;  // 게이트웨이가 켠 등이 CGW1에 보인다
    state = drive.run(0.9, in);
    ASSERT_EQ(state.hud_flags & kHudFlagLaneChanging, 0U) << "켜진 지 1초가 안 됐다";
    state = drive.run(0.2, in);
    ASSERT_NE(state.hud_flags & kHudFlagLaneChanging, 0U);
    ASSERT_NE(state.hud_flags & kHudFlagBlinkerRequestLeft, 0U) << "변경 중에도 켠다";
    ASSERT_EQ(state.hud_flags & kHudFlagLaneChangeRight, 0U);
    ASSERT_EQ(state.desire, static_cast<uint32_t>(Desire::LaneChangeLeft));
    state = drive.run(1.5, in);
    ASSERT_EQ(state.hud_flags & kHudFlagLaneChanging, 0U) << "모델이 끝났다고 하면 끝난다";
    ASSERT_EQ(state.hud_flags & (kHudFlagBlinkerRequestLeft | kHudFlagBlinkerRequestRight), 0U) << "끝나면 끈다";
    in.blinker = 0;
    state = drive.run(1.0, in);
    ASSERT_EQ(state.hud_flags & kHudFlagLaneChanging, 0U) << "명령은 한 번만 쓴다";

    // 결합을 풀면 켜 달라던 등도 끈다
    drive.request_lane_change(-1);
    state = drive.run(0.1, in);
    ASSERT_NE(state.hud_flags & kHudFlagBlinkerRequestLeft, 0U);
    in.door_open = true;
    state = drive.run(0.1, in);
    ASSERT_EQ(state.engaged, 0U);
    ASSERT_EQ(state.hud_flags & (kHudFlagBlinkerRequestLeft | kHudFlagBlinkerRequestRight), 0U);
}

// 모델이 멈춘 동안 받은 명령은 모델이 돌아와도 시작하지 않는다: 그 사이 조향이 쉬어 첫 프레임에서 버려진다.
TEST(ControlsTick, LaneChangeRequestDuringAModelStallIsDropped) {
    Drive drive;
    K7Inputs in;
    drive.run(1.0, in);
    drive.press(kCruiseButtonSet, in);
    ASSERT_EQ(drive.run(1.0, in).active, 1);
    drive.feed_model(false);
    drive.run(1.0, in);
    drive.request_lane_change(-1);
    drive.run(1.0, in);
    drive.feed_model(true);
    for (int i = 0; i < 30; ++i)
        ASSERT_EQ(drive.run(0.1, in).hud_flags & kHudFlagLaneChanging, 0U) << "모델이 돌아온 뒤 " << i;
}

// 명령 파일: 한 번 읽고 지운다. 왼쪽·오른쪽이 아닌 내용은 명령이 아니다.
TEST(LaneChangeRequest, FileIsReadOnceAndRemoved) {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / ("edgepilot_lane_change_test_" + std::to_string(getpid()));
    EXPECT_EQ(take_lane_change_request(path.c_str()), 0) << "파일이 없으면 명령도 없다";
    const std::pair<const char *, int> cases[] = {{"left\n", -1}, {"right\n", 1}, {"", 0}, {"up\n", 0}};
    for (const auto &[text, expected] : cases) {
        ASSERT_TRUE(write_file_atomic(path.string(), text));
        EXPECT_EQ(take_lane_change_request(path.c_str()), expected) << text;
        EXPECT_FALSE(std::filesystem::exists(path)) << "읽은 파일은 지운다";
        EXPECT_EQ(take_lane_change_request(path.c_str()), 0) << "두 번 읽히지 않는다";
    }
}

// lagd(locationd)는 controlsd의 핸들 조작·포화 판정을 hud_flags로 받는다(상류 lagd의 입력). 비트 15와 17은 늘 켜서 옛
// 녹화와 가린다. 핸들 조작은 컨트롤러 판정(13, 설정 문턱)과 학습기 판정(16, 150)을 따로 싣는다.
TEST(ControlsTick, ControlStateCarriesTheLagdInputs) {
    Drive drive;
    K7Inputs in;
    ControlState state = drive.run(0.5, in);
    EXPECT_TRUE(state.hud_flags & kHudFlagLagInputs);
    EXPECT_FALSE(state.hud_flags & (kHudFlagSteeringPressed | kHudFlagLatSaturated));
    in.driver_torque = 300;
    state = drive.run(0.1, in);
    EXPECT_TRUE(state.hud_flags & kHudFlagSteeringPressed) << "설정 문턱을 넘는 운전자 토크";
    EXPECT_EQ(state.driver_torque, 300);
    in.driver_torque = 0;
    state = drive.run(0.1, in);
    EXPECT_FALSE(state.hud_flags & kHudFlagSteeringPressed);
    EXPECT_TRUE(state.hud_flags & kHudFlagLearnerInputs);
    EXPECT_FALSE(state.hud_flags & kHudFlagLearnerSteeringPressed);
    in.driver_torque = 170;
    state = drive.run(0.1, in);
    EXPECT_TRUE(state.hud_flags & kHudFlagLearnerSteeringPressed) << "학습기 판정은 상류처럼 150";
    EXPECT_FALSE(state.hud_flags & kHudFlagSteeringPressed) << "컨트롤러 판정은 설정 문턱(200)";
}

// min_steer_speed_mps 밑에서는 조향만 쉰다: active가 거짓이라 lagd·HUD·웹은 조향하지 않는 것으로 보고, 비전 크루즈는
// 결합해 있는 동안 이어진다.
TEST(ControlsTick, CruiseGoesOnBelowTheMinimumSteerSpeed) {
    ControlParams params = Drive::laneless_params();
    params.steering.min_steer_speed_mps = 15.0f;  // 54 km/h
    Drive drive(params);
    K7Inputs in;
    in.speed_kph = 45.0f;
    ControlState state = drive.run(1.0, in);
    EXPECT_FALSE(drive.tick().cruise_input().controls_ready) << "결합 전";
    drive.press(kCruiseButtonSet, in);
    state = drive.run(0.5, in);
    EXPECT_TRUE(state.engaged && !state.active);
    EXPECT_STREQ(state.active_block, "speed_too_low");
    EXPECT_TRUE(drive.tick().cruise_input().controls_ready);
}

// 끝낼 때는 마지막 저장 뒤 바뀐 학습값만 내놓고, 그대로면 아무것도 내놓지 않는다
TEST(ControlsTick, FinalLearnerOutputsOnlyWhatChanged) {
    ControlsTick tick(Drive::laneless_params(), false, std::string(), std::string());
    const LearnerOutput first = tick.final_learner_outputs();
    ASSERT_TRUE(first.vehicle_persist_data.has_value()) << "시작 때 읽은 파일이 없으니 처음 것은 새 내용이다";
    const LearnerOutput again = tick.final_learner_outputs();
    EXPECT_FALSE(again.vehicle_persist_data.has_value()) << "방금 낸 것과 같다";
    EXPECT_FALSE(again.torque_persist_data.has_value());
}

// 모델이 싣고 온 카메라 보정 상태는 다음 틱의 컨트롤러로 간다: 보정이 깨지면 예고하고 3초 뒤 해제한다.
TEST(ControlsTick, BrokenCalibrationWarnsThenDisengages) {
    Drive drive;
    K7Inputs in;
    drive.run(1.0, in);
    drive.press(kCruiseButtonSet, in);
    ASSERT_EQ(drive.run(1.0, in).active, 1);
    drive.calibration(CalibrationStatus::Invalid);
    const ControlState state = drive.run(1.0, in);
    EXPECT_STREQ(state.active_block, "calibration_invalid");
    EXPECT_TRUE(state.hud_flags & kHudFlagSoftDisabling);
    EXPECT_EQ(drive.run(2.5, in).engaged, 0);
}

// 저장된 학습값은 첫 틱부터 컨트롤러로 간다: 조향비 13은 설정(16.23)보다 같은 핸들을 1.25배 굽은 것으로 읽는다.
TEST(ControlsTick, LearnedSteerRatioReachesTheController) {
    ControlParams learned = Drive::laneless_params();
    learned.steering.steer_ratio = 13.0f;
    Drive before(learned);
    before.run(0.1, K7Inputs{});
    Drive with(Drive::laneless_params(), before.tick().learners().vehicle_persist_data()), without;
    K7Inputs in;
    in.steering_angle_deg = 20.0f;
    const float prior = without.run(0.1, in).actual_curvature;
    EXPECT_NEAR(with.run(0.1, in).actual_curvature / prior, 16.23f / 13.0f, 0.05f);
}

TEST(ControlsTick, PandaRefusalRejectsEngageAfterTheGrace) {
    Drive drive;
    K7Inputs in;
    drive.run(1.0, in, false);
    ControlState state = drive.press(kCruiseButtonSet, in, false);
    ASSERT_EQ(state.engage_reject_event_id, 0) << "Panda 허가를 1초 기다린다";
    state = drive.run(1.1, in, false);
    ASSERT_EQ(state.engaged, 0);
    ASSERT_EQ(state.engage_reject_event_id, 1);
    ASSERT_STREQ(state.engage_reject_block, "panda_controls_off");
}

TEST(ControlsTick, BrakePedalCancelsTheCruiseEstimate) {
    Drive drive;
    K7Inputs in;
    drive.run(1.0, in);
    ControlState state = drive.press(kCruiseButtonSet, in);
    ASSERT_EQ(state.cruise_active, 1) << "SET은 고정형 크루즈 추정을 켠다";
    in.brake_stroke_mm = 15.0f;
    state = drive.run(0.05, in);
    ASSERT_EQ(state.cruise_active, 0) << "AHB1 페달 15 mm는 크루즈 추정을 끈다";
    ASSERT_EQ(state.engaged, 1) << "브레이크는 횡제어를 해제하지 않는다";
}

// 페달에 발이 닿은 채 AHB1이 끊기면 그 값을 0.5초까지만 믿는다. 그 뒤로도 믿으면 비전 크루즈가 영영 속도를 올리지 않는다.
TEST(ControlsTick, AStalePedalTouchIsForgotten) {
    Drive drive;
    K7Inputs in;
    in.brake_stroke_mm = 3.2f;
    drive.run(1.0, in);
    ASSERT_TRUE(drive.tick().cruise_input().brake_touched);
    ASSERT_FALSE(drive.tick().cruise_input().brake_pressed);
    in.pedal = false;
    drive.run(0.4, in);
    EXPECT_TRUE(drive.tick().cruise_input().brake_touched);
    drive.run(0.3, in);
    EXPECT_FALSE(drive.tick().cruise_input().brake_touched);
}

// 비전 크루즈의 버튼은 CLU11로 버스 0에 나간다. 순정 크루즈가 걸려 있을 때만(0x595) 누르고, 누르는 도중에 브레이크를
// 밟았다가 RES로 다시 걸어도 끊긴 버튼의 남은 프레임을 보내지 않는다.
TEST(ControlsTick, VisionCruisePressesOnlyWhileTheStockCruiseIsEngaged) {
    ControlParams params = Drive::laneless_params();
    params.cruise.enabled = true;
    Drive drive(params);
    K7Inputs in;
    in.speed_kph = 80.0f;
    LeadState lead;  // 20 m 앞의 느린 차
    lead.valid = 1;
    lead.probability = 0.95f;
    lead.x = 20.0f;
    lead.velocity = 60.0f / 3.6f;
    drive.lead(lead);
    // 한 틱을 돌려 나간 버튼을 돌려준다. 없으면 0
    const auto button = [&] {
        drive.run(0.01, in);
        const LateralControlOutput &out = drive.tick().result();
        for (const CanFrame &frame : out.frames) {
            if (frame.address != kHyundaiClu11Address || frame.bus != kPowertrainBus) continue;
            EXPECT_TRUE(out.should_send);
            return frame.data[0] & 7;
        }
        return 0;
    };
    in.stock_cruise = 0x04;
    drive.run(3.0, in);
    drive.press(kCruiseButtonSet, in);
    for (int i = 0; i < 500; ++i) ASSERT_EQ(button(), 0) << "메인만 켜져 있으면 SET-가 순정 크루즈를 건다";

    in.stock_cruise = 0x0C;
    drive.press(kCruiseButtonSet, in);
    int waited = 0;
    while (button() == 0 && waited < 500) ++waited;
    ASSERT_LT(waited, 500) << "앞차가 느리면 SET-를 누른다";
    EXPECT_EQ(button(), kCruiseButtonSet);

    in.brake_stroke_mm = 3.2f;
    int slowed = 0;
    for (int i = 0; i < 100; ++i) slowed += button() == kCruiseButtonSet;
    EXPECT_GT(slowed, 4) << "페달에 발만 닿으면 이어서 줄인다";

    in.brake_stroke_mm = 15.0f;
    in.stock_cruise = 0x04;
    for (int i = 0; i < 100; ++i) ASSERT_EQ(button(), 0) << "브레이크를 밟으면 멈춘다";
    in.brake_stroke_mm = 0.0f;
    drive.run(0.5, in);
    drive.press(kCruiseButtonResume, in);
    drive.run(0.1, in);
    in.stock_cruise = 0x0C;
    for (int i = 0; i < 80; ++i) ASSERT_EQ(button(), 0) << "다시 걸린 뒤 " << i << "틱";
    ASSERT_TRUE(drive.tick().vehicle().cruise_active);
    waited = 0;
    while (button() == 0 && waited < 500) ++waited;
    EXPECT_LT(waited, 500) << "그 뒤에는 다시 누른다";
}

// CAN 묶음의 신선도는 꺼낸 시각으로 잰다: 그 시각보다 늦은 시각의 묶음은 버리므로, controlsd는 틱 시작 시각이
// 아니라 꺼낸 직후의 시각을 넘긴다(틱 안에 들어온 묶음을 버리던 문제)
TEST(ControlsTick, CanBatchFreshnessUsesThePopTime) {
    ControlParams params;
    ControlsTick tick(params, false, std::string(), std::string());
    const uint64_t stamp = 5'000'000'000ULL;
    const CanBatch batch = k7_batch(K7Inputs{}, stamp);
    CanBatch rejected = batch;
    for (IpcCanFrame &frame : rejected.frames) frame.flags = kCanFrameRejected;
    tick.on_can_batch(rejected, stamp, 5.0);
    EXPECT_LT(tick.vehicle().clu11_time_s, 0.0) << "Panda가 거부해 돌려준 우리 프레임은 차의 것이 아니다";
    EXPECT_FALSE(tick.on_can_batch(batch, stamp - 1'000'000ULL, 5.0)) << "꺼내기 전 시각에는 미래 묶음이다";
    EXPECT_TRUE(tick.on_can_batch(batch, stamp + 2'000'000ULL, 5.0)) << "꺼낸 직후의 시각이면 받는다";
    EXPECT_FALSE(tick.on_can_batch(batch, stamp + 101'000'000ULL, 5.0)) << "100 ms가 지나면 낡았다";
}

// locationd 상태를 읽다가 쓰기와 겹친 틱(read 거짓, state는 읽다 만 값)은 상류 SubMaster처럼 마지막으로
// 온전히 읽은 값을 쓴다. 그 틱에 lagd 지연을 버리면 토크 요청 버퍼를 읽는 위치가 바뀌어 토크가 튄다.
TEST(ControlsTick, TornLocalizationReadKeepsTheLastLagEstimate) {
    ControlParams params;
    params.steering.use_live_delay = true;
    ControlsTick tick(params, false, std::string(), std::string());
    LocalizationRead good;
    good.open = good.read = true;
    good.read_ns = 10'000'000'000ULL;
    good.state.timestamp_ns = good.read_ns - 50'000'000ULL;
    good.state.lateral_delay_s = 0.3f;
    good.state.lag_status = static_cast<uint32_t>(LateralLagStatus::Estimated);
    tick.on_localization(good, 10.0);
    ASSERT_FLOAT_EQ(tick.controller().plan_delay_s(), 0.3f);

    LocalizationRead torn;
    torn.open = true;
    torn.read_ns = good.read_ns + 10'000'000ULL;
    torn.state.lateral_delay_s = 0.6f;  // 읽다 만 값
    tick.on_localization(torn, 10.01);
    ASSERT_FLOAT_EQ(tick.controller().plan_delay_s(), 0.3f) << "못 읽은 틱은 마지막 값을 쓴다";

    torn.read_ns = good.state.timestamp_ns + 10'000'000'000ULL;
    tick.on_localization(torn, 20.0);
    ASSERT_FLOAT_EQ(tick.controller().plan_delay_s(), 0.3f) << "상류처럼 locationd가 멈춰도 마지막 값을 쓴다";
}

// 모델 앞차는 openpilot radard처럼 고정한 확률(0.5) 밑이면 쓰지 않는다. 출발 알림과 비전 크루즈가 같은
// 판정(observe_vision_lead)을 받는다.
TEST(ControlsTick, VisionLeadNeedsTheFixedProbability) {
    ControlParams params;
    ControlsTick tick(params, false, std::string(), std::string());
    const uint64_t now_ns = 2'000'000'000ULL;
    ModelState model = straight_model(now_ns);
    model.lead.valid = 1;
    model.lead.x = 30.0f;
    model.lead.velocity = 15.0f;
    model.lead.probability = kLeadProbabilityThreshold - 0.05f;
    tick.on_model(model);
    tick.update(2.0, now_ns);
    ASSERT_FALSE(tick.alert_input().lead_valid);
    model.lead.probability = kLeadProbabilityThreshold + 0.05f;
    tick.on_model(model);
    tick.update(2.0, now_ns);
    ASSERT_TRUE(tick.alert_input().lead_valid);
}

// 비전 크루즈는 modeld의 앞차 추적(모델 거리와 광류를 섞은 값)이 있으면 그 거리와 상대 속도를 받고, 출발
// 알림은 모델 앞차를 그대로 받는다(늦으면 안 된다). 추적이 없으면 크루즈도 모델 앞차다.
TEST(ControlsTick, CruiseTakesTheLeadTrackAndTheAlertTheModelLead) {
    ControlParams params;
    ControlsTick tick(params, false, std::string(), std::string());
    const uint64_t now_ns = 2'000'000'000ULL;
    ModelState model = straight_model(now_ns);
    model.lead.valid = 1;
    model.lead.x = 30.0f;
    model.lead.velocity = 15.0f;
    model.lead.probability = 0.9f;
    model.lead.acceleration = -0.7f;
    model.lead_track.valid = 1;
    model.lead_track.distance_m = 32.0f;
    model.lead_track.relative_speed_mps = -2.0f;
    tick.on_model(model);
    tick.update(2.0, now_ns);
    ASSERT_TRUE(tick.cruise_input().vision_lead_valid);
    EXPECT_FLOAT_EQ(tick.cruise_input().vision_lead_accel_mps2, -0.7f) << "앞차 가속은 늘 모델 것이다";
    EXPECT_FLOAT_EQ(tick.cruise_input().vision_lead_distance_m, 32.0f - kRadarToCameraDistanceM);
    EXPECT_FLOAT_EQ(tick.cruise_input().vision_lead_relative_speed_mps, -2.0f);
    ASSERT_TRUE(tick.alert_input().lead_valid);
    EXPECT_FLOAT_EQ(tick.alert_input().lead_distance_m, 30.0f - kRadarToCameraDistanceM) << "출발 알림은 모델 앞차";

    model.lead_track.valid = 0;  // 추적이 없으면 크루즈도 모델 앞차
    tick.on_model(model);
    tick.update(2.0, now_ns);
    EXPECT_FLOAT_EQ(tick.cruise_input().vision_lead_distance_m, 30.0f - kRadarToCameraDistanceM);

    model.lead_track.valid = 1;  // 모델 앞차가 확률 문턱 밑이면 추적이 있어도 쓰지 않는다
    model.lead.probability = kLeadProbabilityThreshold - 0.05f;
    tick.on_model(model);
    tick.update(2.0, now_ns);
    EXPECT_FALSE(tick.cruise_input().vision_lead_valid);
}

// 비전 크루즈가 받는 상대 속도는 추적과 모델의 평균이다. 모델은 자차 속도도 짐작하므로 모델 앞차 속도는 휠 속도가 아니라
// 모델이 짐작한 자차 속도(plan의 처음)와 견준다: 모델이 둘 다 10 % 빠르게 보아도 상대 속도는 맞다. 거리는 추적 것이다.
TEST(ControlsTick, CruiseAveragesTheTrackedAndTheModelledSpeed) {
    ControlParams params;
    ControlsTick tick(params, false, std::string(), std::string());
    const uint64_t now_ns = 2'000'000'000ULL;
    K7Inputs in;
    in.speed_kph = 72.0f;
    tick.on_can_batch(k7_batch(in, now_ns), now_ns, 2.0);
    ModelState model = straight_model(now_ns);
    model.lead.valid = 1;
    model.lead.x = 63.0f;
    model.lead.probability = 0.9f;
    model.lead_track.valid = 1;
    model.lead_track.distance_m = 60.0f;
    const auto relative_speed = [&](float model_ego_mps, float lead_mps, float track_mps) {
        for (int i = 0; i < kTrajectorySize; ++i) model.plan[i].x = model_ego_mps * model_t_idx(i);
        model.lead.velocity = lead_mps;
        model.lead_track.relative_speed_mps = track_mps;
        tick.on_model(model);
        tick.update(2.0, now_ns);
        EXPECT_FLOAT_EQ(tick.cruise_input().vision_lead_distance_m, 60.0f - kRadarToCameraDistanceM);
        return tick.cruise_input().vision_lead_relative_speed_mps;
    };
    EXPECT_NEAR(relative_speed(20.0f, 18.0f, -2.0f), -2.0f, 0.05f);
    EXPECT_NEAR(relative_speed(22.0f, 19.8f, -2.0f), -2.0f, 0.05f) << "둘 다 10 % 빠르게 본다";
    EXPECT_NEAR(relative_speed(22.0f, 0.0f, -20.0f), -20.0f, 0.05f) << "서 있는 앞차";
    EXPECT_NEAR(relative_speed(20.0f, 18.0f, -4.0f), -2.7f, 0.05f) << "추적 쪽으로 35 %";
    EXPECT_NEAR(relative_speed(20.0f, 18.0f, -10.0f), -3.0f, 0.05f) << "추적이 많이 달라도 1 m/s까지";
    EXPECT_NEAR(relative_speed(20.0f, 18.0f, 6.0f), -1.0f, 0.05f);
    EXPECT_NEAR(relative_speed(0.0f, 18.0f, -4.0f), -2.7f, 0.05f) << "plan이 서 있으면 휠 속도를 뺀다";
    EXPECT_NEAR(relative_speed(std::nanf(""), 18.0f, -4.0f), -2.7f, 0.05f);

    model.lead_track.valid = 0;  // 추적이 없으면 모델 것만
    for (int i = 0; i < kTrajectorySize; ++i) model.plan[i].x = 22.0f * model_t_idx(i);
    model.lead.velocity = 19.8f;
    tick.on_model(model);
    tick.update(2.0, now_ns);
    EXPECT_FLOAT_EQ(tick.cruise_input().vision_lead_distance_m, 63.0f - kRadarToCameraDistanceM);
    EXPECT_NEAR(tick.cruise_input().vision_lead_relative_speed_mps, -2.0f, 0.05f);
}

// 비전 크루즈가 받는 모델의 계획(follow_model_slowdown)은 휠 속도 기준이다: 모델이 자차를 10 % 빠르게 보면 계획한 속도와
// 거리도 그만큼 크므로 줄여서 준다. 곡률은 그대로다. 모델이 낡았거나 서 있거나 점이 깨졌으면 주지 않는다.
TEST(ControlsTick, CruiseGetsTheModelsPlanAtTheWheelSpeed) {
    ControlParams params;
    ControlsTick tick(params, false, std::string(), std::string());
    const uint64_t now_ns = 2'000'000'000ULL;
    K7Inputs in;
    in.speed_kph = 72.0f;
    // 반경 100 m를 돌며 초속 22 m에서 초마다 1.1 m/s씩 줄이는 계획(휠 기준으로는 20에서 1.0씩)
    ModelState model = straight_model(now_ns);
    for (int i = 0; i < kTrajectorySize; ++i) {
        const float t = model_t_idx(i), way_m = 22.0f * t - 0.55f * t * t;
        model.plan[i].x = 100.0f * std::sin(way_m / 100.0f);
        model.plan[i].y = 100.0f * (1.0f - std::cos(way_m / 100.0f));
        model.plan_yaw_rate[i] = (22.0f - 1.1f * t) / 100.0f;
    }
    const auto road_of = [&](const ModelState &state, uint64_t at_ns) {
        tick.on_can_batch(k7_batch(in, at_ns), at_ns, static_cast<double>(at_ns) * 1e-9);
        tick.on_model(state);
        tick.update(static_cast<double>(at_ns) * 1e-9, at_ns);
        return tick.cruise_input().road;
    };
    const RoadPlan road = road_of(model, now_ns);
    ASSERT_TRUE(road.valid);
    const float times_s[] = {5.166f, 6.104f, 7.119f, 8.213f, 10.0f};
    for (size_t i = 0; i + 1 < road.speed_mps.size(); ++i) {
        EXPECT_NEAR(road.speed_mps[i], 20.0f - times_s[i], 0.3f) << i;
        EXPECT_NEAR(road.distance_m[i], 20.0f * times_s[i] - 0.5f * times_s[i] * times_s[i], 1.5f) << i;
    }
    EXPECT_NEAR(road.speed_mps.back(), 10.3f, 0.3f) << "끝점은 앞 점과의 평균이다";
    EXPECT_NEAR(road.distance_m.back(), 150.0f, 2.5f);
    EXPECT_NEAR(road.soon_mps, 16.5f, 0.3f);
    EXPECT_NEAR(road.curvature, 0.01f, 0.0005f);

    ModelState standing = model;
    for (IpcPoint &point : standing.plan) point.x = point.y = 0.0f;
    EXPECT_FALSE(road_of(standing, now_ns).valid) << "서 있는 계획";
    ModelState broken = model;
    broken.plan[20].y = std::nanf("");
    EXPECT_FALSE(road_of(broken, now_ns).valid) << "깨진 점";
    EXPECT_TRUE(road_of(model, now_ns).valid);
    EXPECT_FALSE(road_of(model, now_ns + 600'000'000ULL).valid) << "0.5초 넘게 낡은 모델";
}

// Lane 모드 모델: 차 양옆 1.75 m의 차선 둘과 직진 plan.
ModelState lane_model(uint64_t now_ns) {
    const float v = 20.0f;
    ModelState model;
    model.valid = 1;
    model.capture_timestamp_ns = model.model_timestamp_ns = now_ns;
    model.calibration.status = 1;
    for (int i = 0; i < kTrajectorySize; ++i) {
        const float t = model_t_idx(i);
        model.plan[i] = {v * t, 0.0f, 0.0f};
        model.lanes[1][i] = {-1.75f, 0.0f};
        model.lanes[2][i] = {1.75f, 0.0f};
    }
    model.lane_probabilities[1] = model.lane_probabilities[2] = 0.99f;
    model.lane_stds[1] = model.lane_stds[2] = 0.05f;
    model.desire_state[0] = 1.0f;
    return model;
}

// 웹 콘솔에서 바꿔 다시 읽은 파라미터는 다음 모델 프레임부터 플래너에 들어간다(update_params → 플래너).
TEST(ControlsTick, ReloadedParamsReachThePlanner) {
    ControlParams params;
    ControlsTick tick(params, false, std::string(), std::string());
    uint64_t now_ns = 1'000'000'000ULL;
    for (int frame = 0; frame < 40; ++frame, now_ns += 50'000'000ULL) {
        tick.on_model(lane_model(now_ns));
        tick.update(static_cast<double>(now_ns) * 1e-9, now_ns);
    }
    ASSERT_FALSE(tick.target().uses_model_path) << "차선이 자리 잡으면 Lane 모드로 계획한다";
    params.steering.laneless_mode = true;
    tick.update_params(params);
    tick.on_model(lane_model(now_ns));
    tick.update(static_cast<double>(now_ns) * 1e-9, now_ns);
    EXPECT_TRUE(tick.target().uses_model_path) << "다시 읽은 뒤 첫 프레임부터 Laneless로 계획한다";
    EXPECT_TRUE(tick.controller().config().steering_params.laneless_mode) << "컨트롤러도 새 값을 쓴다";
}

// 설정 파일의 laneless_mode가 모델의 action까지 이어진다: 계획, 목표 곡률, HUD 비트. 끄면 다음 프레임부터 Lane 모드다.
TEST(ControlsTick, LanelessModeFromTheParamsFileSteersByTheAction) {
    char dir_template[] = "/tmp/edgepilot_action_XXXXXX";
    ASSERT_NE(mkdtemp(dir_template), nullptr);
    const std::string path = std::string(dir_template) + "/steering.json";
    std::ofstream(path) << "{\"laneless_mode\": true}";
    ControlParams params;
    std::string error;
    ASSERT_TRUE(load_steering_params(path, &params.steering, &error)) << error;
    ASSERT_TRUE(params.steering.laneless_mode);
    std::system(("rm -rf '" + std::string(dir_template) + "'").c_str());
    ControlsTick tick(params, false, std::string(), std::string());
    uint64_t now_ns = 1'000'000'000ULL;
    ControlState state;
    const auto frame = [&] {
        ModelState model = lane_model(now_ns);
        model.action_lat_accel = 0.05f;
        tick.on_model(model);
        state = tick.update(static_cast<double>(now_ns) * 1e-9, now_ns);
        now_ns += 50'000'000ULL;
    };
    frame();
    EXPECT_TRUE(tick.target().uses_action);
    EXPECT_NEAR(tick.target().curvatures[0], 0.05f / (2.5f * 2.5f), 1e-6f) << "속도를 모르면 2.5 m/s로 나눈다";
    EXPECT_EQ(state.hud_flags & (kHudFlagAction | kHudFlagLaneless), kHudFlagAction | kHudFlagLaneless);
    params.steering.laneless_mode = false;
    tick.update_params(params);
    for (int i = 0; i < 40; ++i) frame();
    EXPECT_FALSE(tick.target().uses_action || tick.target().uses_model_path);
    EXPECT_EQ(state.hud_flags & (kHudFlagAction | kHudFlagLaneless), 0u);
}

// 파라미터 파일은 감시자가 1초마다 보는 것으로만 다시 읽힌다: 웹 콘솔은 임시 파일 + rename으로 쓰고 알리지 않는다.
// 1초가 되기 전에는 보지 않고, 바뀐 뒤 처음 확인에서 읽으며(빠진 키는 지금 값 그대로), 그다음 확인은 바뀐 게 없다.
TEST(ControlsTick, ParamWatcherPicksUpAnAtomicRewriteWithinASecond) {
    char dir_template[] = "/tmp/edgepilot_params_XXXXXX";
    ASSERT_NE(mkdtemp(dir_template), nullptr);
    const std::string dir = dir_template;
    const ControlParamPaths paths{dir + "/steering.json", dir + "/adaptive_cruise.json"};
    ASSERT_TRUE(write_file_atomic(paths.steering, read_text_file("params/steering.json")));
    ASSERT_TRUE(write_file_atomic(paths.cruise, read_text_file("params/adaptive_cruise.json")));
    ControlParams params;
    std::string error;
    ASSERT_TRUE(load_control_params(paths, &params, &error)) << error;
    const uint64_t start_ns = 10'000'000'000ULL;
    ControlParamsWatcher watcher(paths, start_ns);

    ASSERT_TRUE(write_file_atomic(paths.steering, "{\"torque_ki\": 1.25}\n"));
    ControlParams reloaded = params;
    EXPECT_FALSE(watcher.poll(start_ns + 500'000'000ULL, &reloaded)) << "1초가 되기 전에는 보지 않는다";
    ASSERT_TRUE(watcher.poll(start_ns + 1'000'000'000ULL, &reloaded)) << "rename으로 바뀐 파일을 1초 확인에서 읽는다";
    EXPECT_FLOAT_EQ(reloaded.steering.torque_ki, 1.25f);
    EXPECT_FLOAT_EQ(reloaded.steering.steer_ratio, params.steering.steer_ratio) << "빠진 키는 지금 값 그대로";
    EXPECT_EQ(watcher.generation(), 2U);
    EXPECT_FALSE(watcher.poll(start_ns + 2'000'000'000ULL, &reloaded)) << "그다음 확인은 바뀐 게 없다";
    std::filesystem::remove_all(dir);
}

// 새 모델의 플랜은 그 모델을 받은 틱의 step이 바로 쓴다(예전 작업 스레드는 한 틱 늦어, 이 틱에는 직전
// 프레임의 플랜이 나왔다).
TEST(ControlsTick, UsesTheNewPlanInTheSameTick) {
    const ControlParams params;
    ControlsTick tick(params, false, std::string(), std::string());
    uint64_t now_ns = 1'000'000'000ULL;
    for (int frame = 0; frame < 20; ++frame, now_ns += 50'000'000ULL) {
        tick.on_model(lane_model(now_ns));
        tick.update(static_cast<double>(now_ns) * 1e-9, now_ns);
        ASSERT_TRUE(tick.target().valid) << frame;
        ASSERT_EQ(tick.target().capture_timestamp_ns, now_ns) << "프레임 " << frame << "의 플랜을 같은 틱에 써야 한다";
    }
}

// 차로 유지 법칙(lane_keeping_law)은 Lane 모드에서 차선을 3초 따라간 뒤 조향에 들어가고 hud_flags 20이 켜진다(lagd와
// 재생 도구가 읽는다). 플래너는 직전 틱의 결과(거른 속도, 잰 곡률 둘, 낸 목표 곡률, 조향 여부)를 받는다: 같은 값을 준
// 플래너와 같은 계획을 낸다.
TEST(ControlsTick, LaneKeepingLawSteersFromTheLastTick) {
    for (const bool law : {true, false}) {
        ControlParams params;
        params.steering.lane_keeping_law = law;
        params.steering.angle_offset_deg = 0.0f;
        ControlsTick tick(params, false, {}, {});
        LateralPlanner same(params.steering);
        K7Inputs in;
        in.speed_kph = 90.0f;
        in.steering_angle_deg = 0.5f;
        in.yaw_rate_deg_s = 0.3f;
        uint64_t now_ns = 1'000'000'000ULL;
        for (int i = 0; i < 700; ++i) {
            now_ns += 10'000'000ULL;
            const double now_s = static_cast<double>(now_ns) * 1e-9;
            in.cruise_button = i >= 100 && i < 105 ? kCruiseButtonSet : 0;
            in.driver_torque = i >= 300 && i < 320 ? 300 : 0;  // 운전자가 잠깐 돌리면 3초를 다시 센다
            tick.on_can_batch(k7_batch(in, now_ns), now_ns, now_s);
            if (i % 5 == 0) {
                ModelState model = straight_model(now_ns);
                add_lane_lines(&model);
                const LateralControlOutput &last = tick.result();
                LateralPlannerInput planner_in;
                planner_in.v_ego = last.control_speed_kph / 3.6f;
                planner_in.measured_curvature = last.actual_curvature;
                planner_in.yaw_curvature = last.actual_curvature_yaw;
                planner_in.desired_curvature = last.desired_curvature;
                planner_in.lat_active = last.lat_active;
                planner_in.steering_pressed = last.steering_pressed;
                const LateralTarget expected = same.update(model, VehicleCanState{}, planner_in);
                tick.on_model(model);
                ASSERT_EQ(tick.target().lane_keeping_share, expected.lane_keeping_share) << i;
                ASSERT_EQ(tick.target().lane_keeping_curvature, expected.lane_keeping_curvature) << i;
            }
            tick.on_panda(panda_state(now_ns, true));
            tick.on_localization(LocalizationRead{}, now_s);
            const ControlState state = tick.update(now_s, now_ns);
            const bool marked = (state.hud_flags & kHudFlagLaneKeeping) != 0;
            ASSERT_EQ(marked, tick.result().lat_active && tick.target().lane_keeping_share > 0.0f) << i;
            if (i < 400) {
                ASSERT_FALSE(marked) << "3초를 기다린다";
            }
            if (i == 699) {
                EXPECT_EQ(marked, law);
            }
        }
    }
}

// 플랜트의 역이 토크를 내는 틱은 법칙이 아니어도(Laneless 모드) hud_flags 20이 켜진다: lagd는 그 토크로 조향 지연을
// 배우지 않는다. action이 없어 모델 경로로 조향할 때도 같다.
TEST(ControlsTick, InverseTorqueIsMarkedWithoutTheLaw) {
    for (const bool action : {false, true}) {
        ControlParams params;
        params.steering.laneless_mode = true;
        ControlsTick tick(params, true, {}, {});
        K7Inputs in;
        in.speed_kph = 90.0f;
        uint64_t now_ns = 1'000'000'000ULL;
        for (int i = 0; i < 600; ++i) {
            now_ns += 10'000'000ULL;
            const double now_s = static_cast<double>(now_ns) * 1e-9;
            tick.on_can_batch(k7_batch(in, now_ns), now_ns, now_s);
            if (i % 5 == 0) {
                ModelState model = straight_model(now_ns);
                if (action) model.action_lat_accel = 0.0f;
                tick.on_model(model);
                ASSERT_EQ(tick.target().lane_keeping_share, 0.0f);
                ASSERT_EQ(tick.target().uses_action, action);
            }
            tick.on_panda(panda_state(now_ns, true));
            tick.on_localization(LocalizationRead{}, now_s);
            const ControlState state = tick.update(now_s, now_ns);
            const bool marked = (state.hud_flags & kHudFlagLaneKeeping) != 0;
            ASSERT_EQ(marked, tick.result().lat_active && tick.target().inverse_torque_share > 0.0f) << i;
            if (i == 599) EXPECT_TRUE(marked) << action;
        }
    }
}

}  // namespace
