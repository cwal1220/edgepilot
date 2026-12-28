#include "controls/adaptive_cruise.h"

#include "car/can_frame.h"
#include "common/utils_json.h"
#include "common/utils_math.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {

// 차간 오차를 목표 속도 보정으로 바꾸는 비율(1/s)과 보정의 한계(m/s)
constexpr float kGapCorrectionGain = 0.25f;
constexpr float kMaxSlowdownCorrectionMps = 4.0f;
constexpr float kMaxSpeedupCorrectionMps = 2.5f;
// 이보다 먼 앞차는 이만큼 보여야 앞차로 친다(kLeadHoldS 안의 끊김은 이어진 것으로 본다). 먼 곳의 인식은 거의 다 1초
// 안에 사라지는데, 그때마다 되돌리기를 처음부터 다시 세면 줄인 속도에 머문다(docs/lead-flow.md의 Coming back to the
// driver's speed).
constexpr float kNearLeadM = 60.0f;
constexpr double kLeadConfirmS = 0.5;
constexpr float kLeadHoldS = 0.6f;          // 끊긴 앞차를 있는 것으로 보는 시간
constexpr float kLeadRestoreDelayS = 2.0f;  // 앞차가 사라진 뒤 상한 속도로 돌아가기까지
constexpr float kCommandIntervalS = 1.0f;   // 버튼 펄스 사이의 최소 간격
constexpr int kButtonPulseFrames = 5;       // 버튼 한 번을 이어 보내는 CLU11 프레임 수(상류처럼 상수다)
constexpr double kAcceleratorReleaseDelayS = 0.5;
// 운전자가 SET/RES를 만진 뒤 이만큼 자동 명령을 쉰다.
constexpr double kDriverSettleS = 2.0;
// 클러스터/휠 비의 학습 시정수와 허용 범위. 클램프 끝에 붙으면 신호가 깨진
// 것으로 보고 학습되지 않은 것으로 취급한다.
constexpr double kDisplayScaleTauS = 5.0;
constexpr float kDisplayScaleMin = 0.97f;
constexpr float kDisplayScaleMax = 1.25f;
constexpr float kDisplayScaleLearnMinKph = 30.0f;
// 클러스터 속도로 설정 추정을 고치는 것은 가속 페달을 이만큼 뗀 뒤다: 페달로 달리는 속도는 설정 속도가 아니다.
constexpr double kPedalFreeS = 3.0;
// 페달로 앞지른 속도가 설정 속도로 돌아올 때까지. 그 전에 빨라지는 것은 크루즈의 힘으로 보지 않는다.
constexpr double kPedalSpeedGoneS = 10.0;
// 가감속이 멎은 채 클러스터 속도가 이 폭 안에 이만큼 머물고 마지막 버튼 뒤로도 이만큼 지나면 크루즈가 설정 속도를
// 붙잡고 있는 것이다.
constexpr float kHoldingSteadyKph = 0.5f;
constexpr double kHoldingSteadyS = 2.0;
// 차가 이미 줄고 있으면 설정 속도를 실제 속도에서 이보다 멀리 낮추지 않는다. 고정형 크루즈의 감속은 설정 속도가 몇
// km/h만 아래여도 포화되어 더 낮춰도 빨라지지 않고, 상황이 바뀌면 되돌릴 버튼만 늘어난다. 차가 반응하지 않으면 계속
// 누른다.
constexpr float kResponseLeadKph = 6.0f;
constexpr float kResponseAccelMps2 = 0.05f;
// 차가 빨라지는 동안에는 RES+를 이만큼만 미리 누르고, 가속이 최근 최고치의 kPickingUpShare 밑으로 꺾이면(설정 속도에
// 다가갔다) 다시 누른다. 한 번에 실제로 오르는 폭을 몰라, 더 쌓아 두면 설정 속도가 천장을 크게 넘는다.
constexpr int kPressesAhead = 2;
constexpr float kPickingUpShare = 0.7f;
constexpr double kPeakAccelDecayS = 10.0;
constexpr double kSpeedTrendTauS = 1.0;
// 앞차를 따를 때 버튼 판단용 목표 속도는 초당 이만큼만 오른다(내려갈 때는 바로): 앞차 측정의 잡음으로 SET-/RES+가
// 번갈아 나가지 않게 한다.
constexpr float kTargetRiseKphPerS = 1.0f;

float minimum_speed_kph(bool speed_unit_mph) {
    return speed_unit_mph ? kMinimumCruiseSpeedMph * kMphToKph : kMinimumCruiseSpeedKph;
}

float display_step_kph(bool speed_unit_mph) { return kFixedCruiseStep * (speed_unit_mph ? kMphToKph : 1.0f); }

bool valid_set_speed(float speed_kph) { return std::isfinite(speed_kph) && speed_kph > 0.0f && speed_kph < 300.0f; }

bool valid_vision_lead(const AdaptiveCruiseInput &input) {
    return input.vision_lead_valid && std::isfinite(input.vision_lead_distance_m) &&
           std::isfinite(input.vision_lead_relative_speed_mps) && input.vision_lead_distance_m >= 1.0f &&
           input.vision_lead_distance_m <= 150.0f && std::fabs(input.vision_lead_relative_speed_mps) <= 40.0f;
}

constexpr JsonBoolField<AdaptiveCruiseParams> kAdaptiveBools[] = {
    {"enabled", &AdaptiveCruiseParams::enabled},
};
constexpr JsonFloatField<AdaptiveCruiseParams> kAdaptiveFloats[] = {
    {"standstill_gap_m", 2.0f, 20.0f, &AdaptiveCruiseParams::standstill_gap_m},
    {"following_time_s", 0.8f, 4.0f, &AdaptiveCruiseParams::following_time_s},
    {"deceleration_rate_kph_per_s", 0.2f, 5.0f, &AdaptiveCruiseParams::deceleration_rate_kph_per_s},
};

}  // namespace

bool load_adaptive_cruise_params(const std::string &path, AdaptiveCruiseParams *params, std::string *error) {
    return load_json_param_file(
        path,
        [params](const JsonValue &root) {
            parse_json_fields(root, kAdaptiveBools, params);
            parse_json_fields(root, kAdaptiveFloats, params);
        },
        error);
}

AdaptiveCruiseController::AdaptiveCruiseController(AdaptiveCruiseParams params) : params_(params) {}

void AdaptiveCruiseController::update_params(const AdaptiveCruiseParams &params) { params_ = params; }

void AdaptiveCruiseController::Session::driver_set(int button, float speed_kph) {
    commanded_speed_kph = speed_kph;
    maximum_speed_kph = button == kCruiseButtonResume ? std::max(maximum_speed_kph, speed_kph) : speed_kph;
}

void AdaptiveCruiseController::DisplayScale::update(const AdaptiveCruiseInput &input, double dt_s) {
    if (dt_s <= 0.0) return;
    if (!std::isfinite(input.cluster_speed_kph) || !std::isfinite(input.ego_speed_kph) ||
        input.cluster_speed_kph < kDisplayScaleLearnMinKph || input.ego_speed_kph < kDisplayScaleLearnMinKph) {
        return;
    }
    const float raw = input.cluster_speed_kph / input.ego_speed_kph;
    // 범위를 벗어나면 둘 중 하나가 깨진 것이다. 클램프해서 쓰면 "학습됐다"와
    // 구분이 안 되므로 학습을 무효로 돌리고 명령을 막는다.
    if (raw < kDisplayScaleMin || raw > kDisplayScaleMax) {
        valid = false;
        return;
    }
    if (!valid) {
        scale = raw;
        valid = true;
        return;
    }
    const float alpha = static_cast<float>(dt_s / (kDisplayScaleTauS + dt_s));
    scale += alpha * (raw - scale);
}

void AdaptiveCruiseController::LeadFilter::update(const AdaptiveCruiseInput &input) {
    if (!input.vision_lead_updated || !valid_vision_lead(input)) return;

    const bool reacquired = last_valid_s < 0.0 || input.now_s - last_valid_s > kLeadHoldS;
    if (reacquired) {
        first_valid_s = input.now_s;
        distance_m = input.vision_lead_distance_m;
        relative_speed_mps = input.vision_lead_relative_speed_mps;
    } else {
        const float distance_alpha = input.vision_lead_distance_m < distance_m ? 0.45f : 0.2f;
        distance_m += distance_alpha * (input.vision_lead_distance_m - distance_m);
        relative_speed_mps += 0.3f * (input.vision_lead_relative_speed_mps - relative_speed_mps);
    }
    last_valid_s = input.now_s;
    if (distance_m < kNearLeadM || input.now_s - first_valid_s >= kLeadConfirmS) confirmed_s = input.now_s;
}

void AdaptiveCruiseController::SpeedTrend::update(float speed_kph, double dt_s, bool pedal_free) {
    if (!std::isfinite(speed_kph)) {
        *this = SpeedTrend{};
        return;
    }
    if (last_kph >= 0.0f && dt_s > 0.0) {
        const float raw_mps2 = (speed_kph - last_kph) / 3.6f / static_cast<float>(dt_s);
        accel_mps2 += (raw_mps2 - accel_mps2) * static_cast<float>(std::min(1.0, dt_s / kSpeedTrendTauS));
        peak_mps2 = std::max(accel_mps2, peak_mps2 * static_cast<float>(1.0 - dt_s / kPeakAccelDecayS));
        if (!pedal_free) peak_mps2 = 0.0f;  // 운전자가 낸 가속은 크루즈의 힘이 아니다
    }
    last_kph = speed_kph;
}

double AdaptiveCruiseController::ClusterSteady::update(bool still, float speed_kph, double now_s) {
    if (!still || ref_s < 0.0 || std::fabs(speed_kph - ref_kph) > kHoldingSteadyKph) {
        ref_kph = speed_kph;
        ref_s = now_s;
    }
    return now_s - ref_s;
}

struct AdaptiveCruiseController::Tick {
    bool accelerator_released = false;
    bool driver_main_pressed = false;
    float minimum_kph = 0.0f;
    float step_kph = 0.0f;
    bool speed_valid = false;
    bool driver_adjusting = false;
    bool pedal_free = false;  // 가속 페달을 뗀 지 kPedalFreeS가 지났다
    bool holding = false;     // 크루즈가 설정 속도를 붙잡고 있다(kHoldingSteadyS)
    bool decelerating = false;
    bool accelerating = false;
    bool self_accelerating = false;  // 페달 없이 크루즈가 스스로 빨라지고 있다(kPedalSpeedGoneS)
    bool picking_up = false;         // 설정 속도로 한창 빨라지고 있다(kPickingUpShare)
    bool lead_valid = false;         // 앞차를 따른다
    bool lead_gone = false;          // 앞차가 없다(복원 지연도 지났다)
};

// 크루즈가 꺼지면 세션을 닫고, RES로 다시 걸 때 이어가도록 따로 둔다. 앞차 필터는 잊어서 다음 세션은 새로 본 거리에서
// 시작한다. 끊긴 버튼 펄스는 이어가지 않는다: 남은 프레임이 다시 걸리는 틱에 나가면 순정 설정이 한 칸 틀어진다.
void AdaptiveCruiseController::teardown_session(const AdaptiveCruiseInput &input, const Tick &tick) {
    if (input.cruise_active && !tick.driver_main_pressed) return;
    if (session_.valid) {
        previous_session_ = session_;
        previous_session_.command_button = 0;
        previous_session_.command_frames_remaining = 0;
        previous_session_.presses_ahead = 0;
    }
    session_ = Session{};
    lead_ = LeadFilter{};
}

// 세션 안에서 운전자가 버튼을 만지면 뗀 뒤 kDriverSettleS까지 자동 명령을 쉰다. 누른 만큼은 바로 센다: RES+는 한 칸 위,
// SET-는 한 칸 아래, 페달로 달리며(뗀 지 kPedalFreeS 안에) 누른 SET-는 지금 속도다.
void AdaptiveCruiseController::track_driver_adjustment(const AdaptiveCruiseInput &input, Tick *tick) {
    Session &s = session_;
    const int button = input.driver_button;
    const bool pressed =
        button != previous_driver_button_ && (button == kCruiseButtonSet || button == kCruiseButtonResume);
    previous_driver_button_ = button;
    if (pressed && s.valid) {
        const float step_kph = button == kCruiseButtonResume ? tick->step_kph : -tick->step_kph;
        const bool from_pedal = button == kCruiseButtonSet && !tick->pedal_free;
        s.reanchor_button = button;
        s.driver_set(button, std::max(tick->minimum_kph,
                                      from_pedal ? input.cluster_speed_kph : s.commanded_speed_kph + step_kph));
    } else if (pressed && button == kCruiseButtonSet) {
        previous_session_ = Session{};  // 새로 거는 SET이다
    }
    if (button != 0) s.last_press_s = s.driver_press_s = input.now_s;
    tick->driver_adjusting = s.driver_press_s >= 0.0 && input.now_s - s.driver_press_s < kDriverSettleS;
}

// 세션은 크루즈가 걸리면 연다. SET으로 걸었으면 그때 속도가 천장이자 설정이다. RES로 다시 걸었으면 순정이 마지막
// 설정으로 돌아가므로 지난 세션을 이어간다.
void AdaptiveCruiseController::begin_session_if_ready(const AdaptiveCruiseInput &input, const Tick &tick) {
    if (input.cruise_active && !tick.driver_main_pressed && !session_.valid &&
        valid_set_speed(input.driver_set_speed_kph)) {
        session_ = previous_session_;
        if (!session_.valid)
            session_.driver_set(kCruiseButtonSet, std::max(tick.minimum_kph, input.driver_set_speed_kph));
        session_.valid = true;
        session_.last_press_s = input.now_s;
    }
}

// 운전자가 만진 뒤 크루즈가 새 설정을 붙잡으면 센 값을 실측으로 바꾼다. 길게 누르기(누른 순간 하나만 센다)와 2 km/h가
// 아닌 스텝이 여기서 흡수된다. SET- 뒤에 센 값보다 빠르게 정착한 것은 내리막이라 센 값을 둔다. RES+는 천장을 낮추지
// 않는다: 앞차로 줄어든 속도에서 더 빨리 가자는 뜻이다.
void AdaptiveCruiseController::reanchor_after_driver(const AdaptiveCruiseInput &input, const Tick &tick) {
    Session &s = session_;
    if (s.reanchor_button == 0 || !tick.holding) return;
    const float speed_kph = std::max(tick.minimum_kph, input.cluster_speed_kph);
    if (s.reanchor_button == kCruiseButtonResume || speed_kph < s.commanded_speed_kph)
        s.driver_set(s.reanchor_button, speed_kph);
    s.reanchor_button = 0;
}

// 버튼 한 번이 실제로 바꾸는 속도는 2 km/h가 아니라 세션마다 1~4 km/h라, 세기만 하면 추정이 어긋난다. 차의 움직임으로
// 고친다: RES+ 뒤에 스스로 빨라지며 추정을 지나쳤으면 실제 설정은 적어도 거기까지 가 있고, 정착했으면 그 속도가
// 설정이다.
// - 설정은 버튼으로만 바뀐다. 추정이 맞은 것을 본 뒤로 누르지 않았으면 속도가 달라져도 언덕이지 설정이 아니다.
// - 앞차 없이 추정보다 빠르게 정착한 것도 내리막으로 본다. 설정으로 읽으면 그만큼 덜 되돌린다.
// - 같은 속도로는 이어서 두 번 고치지 않는다: 고쳐 누른 뒤에도 그대로면 언덕이거나 차가 버튼을 듣지 않는 것이라,
//   되풀이하면 버튼만 쌓인다.
void AdaptiveCruiseController::correct_estimate(const AdaptiveCruiseInput &input, const Tick &tick) {
    Session &s = session_;
    const float speed_kph = std::max(tick.minimum_kph, input.cluster_speed_kph);
    if (std::fabs(speed_kph - s.settled_kph) > tick.step_kph) s.settled_kph = -1.0f;
    if (s.unconfirmed_button == 0) return;
    if (tick.holding && std::fabs(speed_kph - s.commanded_speed_kph) <= 0.5f * tick.step_kph) {
        s.unconfirmed_button = 0;
    } else if (s.unconfirmed_button == kCruiseButtonResume && tick.self_accelerating) {
        s.commanded_speed_kph = std::max(s.commanded_speed_kph, speed_kph);
    } else if (tick.holding && s.settled_kph < 0.0f && (tick.lead_valid || speed_kph < s.commanded_speed_kph)) {
        s.commanded_speed_kph = s.settled_kph = speed_kph;
    }
}

// 앞차가 있으면 차간 보정을 더한 추종 속도, 없으면 (복원 지연 뒤) 천장.
float AdaptiveCruiseController::target_speed(const AdaptiveCruiseInput &input, const Tick &tick) const {
    const Session &s = session_;
    float target_speed_kph = s.commanded_speed_kph;
    if (tick.lead_valid && display_scale_.valid) {
        const float ego_speed_mps = std::max(0.0f, input.ego_speed_kph / 3.6f);
        const float lead_speed_mps = std::max(0.0f, ego_speed_mps + lead_.relative_speed_mps);
        const float desired_gap_m = params_.standstill_gap_m + params_.following_time_s * ego_speed_mps;
        const float slowdown_response_s = tick.step_kph / params_.deceleration_rate_kph_per_s;
        const float prediction_horizon_s = std::min(2.0f, kCommandIntervalS + 0.5f * slowdown_response_s);
        const float predicted_lead_distance_m =
            std::max(1.0f, lead_.distance_m + std::min(0.0f, lead_.relative_speed_mps) * prediction_horizon_s);
        float gap_correction_mps = clamp_float((predicted_lead_distance_m - desired_gap_m) * kGapCorrectionGain,
                                               -kMaxSlowdownCorrectionMps, kMaxSpeedupCorrectionMps);
        // 다가가는 속도는 고정형 크루즈의 약한 감속으로 원하는 차간에 닿기 전에 없앨 수 있는 만큼만
        // 허용한다(v² = 2·a·남은 거리). 비례 보정만 쓰면 10 m 밖에서 2.5 m/s로 다가가 감속이 따라오지
        // 못하고 차간 안쪽으로 밀려 들어갔다.
        if (gap_correction_mps > 0.0f) {
            const float coast_mps2 = params_.deceleration_rate_kph_per_s / 3.6f;
            gap_correction_mps = std::min(gap_correction_mps,
                                          std::sqrt(2.0f * coast_mps2 * (predicted_lead_distance_m - desired_gap_m)));
        }
        // 차간·상대속도는 휠 속도 기준, 설정 속도는 클러스터 표시 기준이다. K7
        // 실측으로 클러스터가 6.6% 높아, 환산 없이 비교하면 차간이 맞아도 SET-이
        // 계속 나가 설정 속도가 바닥까지 내려갔다.
        target_speed_kph = clamp_float((lead_speed_mps + gap_correction_mps) * 3.6f * display_scale_.scale,
                                       tick.minimum_kph, s.maximum_speed_kph);
    } else if (tick.lead_gone) {
        target_speed_kph = s.maximum_speed_kph;
    }
    return target_speed_kph;
}

// 버튼 판단용 목표 속도. 내려갈 때는 바로 따라가 감속을 늦추지 않고, 앞차를 따라 올라갈 때는 초당 kTargetRiseKphPerS만
// 오른다. 앞차가 없으면 거를 잡음도 없어 바로 천장이다. 오르기 시작점은 명령 속도 한 스텝 아래보다 낮지 않게 잡아, 깊이
// 내려갔던 목표가 RES+를 오래 막지 않게 한다(그 아래에서는 어차피 SET-만 나온다).
float AdaptiveCruiseController::smooth_target(const Tick &tick, float target_speed_kph, double dt_s) {
    Session &s = session_;
    if (!s.valid) return target_speed_kph;
    if (tick.lead_gone || s.smoothed_target_kph < 0.0f || target_speed_kph <= s.smoothed_target_kph) {
        s.smoothed_target_kph = target_speed_kph;
    } else {
        const float start_kph = std::max(s.smoothed_target_kph, s.commanded_speed_kph - tick.step_kph);
        s.smoothed_target_kph = std::min(target_speed_kph, start_kph + kTargetRiseKphPerS * static_cast<float>(dt_s));
    }
    return s.smoothed_target_kph;
}

// 명령 게이트와 버튼 펄스. 척도를 모르면 두 척도를 비교할 수 없으므로 아예
// 명령하지 않는다. 돌려주는 값이 이 틱에 보낼 버튼.
int AdaptiveCruiseController::pace_buttons(const AdaptiveCruiseInput &input, const Tick &tick, float target_speed_kph,
                                           bool active) {
    Session &s = session_;
    const bool command_allowed = active && tick.speed_valid && display_scale_.valid && input.controls_ready &&
                                 !input.brake_pressed && tick.accelerator_released && !tick.driver_adjusting;
    if (!command_allowed) {
        s.command_button = 0;
        s.command_frames_remaining = 0;
    }

    if (!tick.picking_up) s.presses_ahead = 0;
    int output_button = 0;
    if (command_allowed && s.command_frames_remaining > 0) {
        output_button = s.command_button;
        --s.command_frames_remaining;
    } else if (command_allowed) {
        // 데드밴드는 한 스텝. 더 좁으면 한 번 누른 결과가 다시 밴드 밖으로 나가 SET-/RES+가 번갈아 나온다.
        const float command_deadband_kph = tick.step_kph;
        // 차가 이미 그쪽으로 움직이면 더 누르지 않는다(kResponseLeadKph, kPressesAhead)
        const bool set_far_below =
            tick.decelerating && s.commanded_speed_kph <= input.cluster_speed_kph - kResponseLeadKph;
        const bool wants_set = target_speed_kph <= s.commanded_speed_kph - command_deadband_kph && !set_far_below;
        const bool wants_resume =
            target_speed_kph >= s.commanded_speed_kph + command_deadband_kph && s.presses_ahead < kPressesAhead;
        const bool interval_ready = input.now_s - s.last_press_s >= kCommandIntervalS;

        if (wants_set && interval_ready) {
            s.command_button = kCruiseButtonSet;
            s.commanded_speed_kph -= tick.step_kph;
        } else if (wants_resume && interval_ready) {
            s.command_button = kCruiseButtonResume;
            ++s.presses_ahead;
            s.commanded_speed_kph += tick.step_kph;
        } else {
            s.command_button = 0;
        }
        if (s.command_button != 0) {
            s.last_press_s = input.now_s;
            s.unconfirmed_button = s.command_button;
            s.reanchor_button = 0;  // 이제부터의 속도는 운전자가 맞춘 것이 아니다
            s.command_frames_remaining = kButtonPulseFrames - 1;
            output_button = s.command_button;
        }
    }
    return output_button;
}

AdaptiveCruiseOutput AdaptiveCruiseController::update(const AdaptiveCruiseInput &input) {
    const double dt_s =
        last_update_s_ < 0.0 || input.now_s < last_update_s_ ? 0.0 : std::min(0.1, input.now_s - last_update_s_);
    last_update_s_ = input.now_s;
    display_scale_.update(input, dt_s);

    Tick tick;
    if (input.gas_pressed || input.driver_accelerator_override) last_accelerator_override_s_ = input.now_s;
    const double pedal_free_s = last_accelerator_override_s_ < 0.0 ? std::numeric_limits<double>::infinity()
                                                                   : input.now_s - last_accelerator_override_s_;
    tick.accelerator_released = pedal_free_s >= kAcceleratorReleaseDelayS;
    tick.driver_main_pressed = input.driver_main_button != 0 && previous_driver_main_button_ == 0;
    tick.minimum_kph = minimum_speed_kph(input.speed_unit_mph);
    tick.step_kph = display_step_kph(input.speed_unit_mph);
    tick.speed_valid = std::isfinite(input.ego_speed_kph);
    tick.pedal_free = pedal_free_s >= kPedalFreeS;
    speed_trend_.update(input.ego_speed_kph, dt_s, tick.pedal_free);
    tick.decelerating = speed_trend_.accel_mps2 < -kResponseAccelMps2;
    tick.accelerating = speed_trend_.accel_mps2 > kResponseAccelMps2;
    tick.self_accelerating = tick.accelerating && pedal_free_s >= kPedalSpeedGoneS;
    tick.picking_up = tick.accelerating && speed_trend_.accel_mps2 > kPickingUpShare * speed_trend_.peak_mps2;
    const double cluster_held_s =
        cluster_steady_.update(!tick.accelerating && !tick.decelerating, input.cluster_speed_kph, input.now_s);

    teardown_session(input, tick);
    track_driver_adjustment(input, &tick);
    begin_session_if_ready(input, tick);
    tick.holding = input.cruise_active && tick.pedal_free && cluster_held_s >= kHoldingSteadyS &&
                   input.now_s - session_.last_press_s >= kHoldingSteadyS;
    lead_.update(input);
    const double lead_age_s =
        lead_.confirmed_s < 0.0 ? std::numeric_limits<double>::infinity() : input.now_s - lead_.confirmed_s;
    tick.lead_valid = session_.valid && tick.speed_valid && lead_age_s >= 0.0 && lead_age_s <= kLeadHoldS;
    tick.lead_gone = lead_age_s >= kLeadRestoreDelayS;
    reanchor_after_driver(input, tick);
    correct_estimate(input, tick);
    const float target_speed_kph = smooth_target(tick, target_speed(input, tick), dt_s);
    const bool active = params_.enabled && session_.valid && input.cruise_active;
    const int output_button = pace_buttons(input, tick, target_speed_kph, active);

    previous_driver_main_button_ = input.driver_main_button;

    AdaptiveCruiseOutput output;
    output.session_valid = session_.valid && params_.enabled;
    output.active = active;
    output.lead_valid = tick.lead_valid;
    output.maximum_speed_kph = session_.maximum_speed_kph;
    output.commanded_speed_kph = session_.commanded_speed_kph;
    output.target_speed_kph = target_speed_kph;
    output.command_button = output_button;
    return output;
}
