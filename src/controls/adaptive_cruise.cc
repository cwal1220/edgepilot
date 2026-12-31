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
// 다가가는 앞차의 거리는 이만큼 앞서 본다: 앞차 추적과 순정 크루즈가 답하는 데 걸리는 시간이다.
constexpr float kPredictionS = 2.0f;
// 이보다 먼 앞차는 이만큼 보여야 앞차로 친다(kLeadHoldS 안의 끊김은 이어진 것으로 본다). 먼 곳의 인식은 거의 다 1초
// 안에 사라지는데, 그때마다 줄이거나 되돌리기를 처음부터 다시 세면 줄인 속도에 머문다(docs/lead-flow.md의 Coming back
// to the driver's speed).
constexpr float kNearLeadM = 60.0f;
constexpr double kLeadConfirmS = 1.5;
constexpr float kLeadHoldS = 0.6f;          // 끊긴 앞차를 있는 것으로 보는 시간
constexpr float kLeadRestoreDelayS = 2.0f;  // 앞차가 사라진 뒤 상한 속도로 돌아가기까지
// 버튼 한 번을 이어 보내는 틱 수. 순정은 버튼이 40 ms(CLU11 두 프레임) 눌려 있어야 한 번으로 세고, 길면 도중에 끊겨 두
// 번으로 셀 수 있다. 틱마다 pandad가 되풀이해 보낸다(kCanFrameRepeat).
constexpr int kButtonPulseFrames = 4;
// 버튼 사이의 간격(s). 순정은 0.2초마다 누른 것도 모두 센다(2026-12-31 운전자 시험). 설정을 지금 속도보다 위로 올리는
// RES+는 천천히 누르고, 크루즈가 걸린 뒤 첫 버튼과 SET- 뒤의 RES+는 더 기다린다.
constexpr double kPressIntervalS = 0.2;
constexpr double kResumeIntervalS = 0.4;
constexpr double kFirstPressS = 1.0;
constexpr double kAcceleratorReleaseDelayS = 0.5;
// 운전자가 SET/RES를 만진 뒤 이만큼 자동 명령을 쉰다.
constexpr double kDriverSettleS = 2.0;
// 클러스터/휠 비의 학습 시정수와 허용 범위. 클램프 끝에 붙으면 신호가 깨진
// 것으로 보고 학습되지 않은 것으로 취급한다.
constexpr double kDisplayScaleTauS = 5.0;
constexpr float kDisplayScaleMin = 0.97f;
constexpr float kDisplayScaleMax = 1.25f;
constexpr float kDisplayScaleLearnMinKph = 30.0f;
// 차의 움직임으로 설정 추정을 고치는 것은 가속 페달을 이만큼 뗀 뒤다: 페달로 달리는 속도는 설정 속도가 아니다.
constexpr double kPedalFreeS = 3.0;
// 가속이 이보다 작고 클러스터 속도가 이 폭 안에 이만큼 머물면 순정 크루즈가 설정 속도를 붙잡고 있는 것이다. 운전자만
// 누른 27분에서 이렇게 멎은 속도의 98 %가 설정 속도와 1.8 km/h 안이었다(docs/lead-flow.md의 How the stock cruise
// answers).
constexpr float kStillAccelMps2 = 0.12f;
constexpr float kHoldingSteadyKph = 1.0f;
constexpr double kHoldingSteadyS = 2.5;
constexpr float kHoldingErrorKph = 1.5f;
// 추정 쪽으로 아직 이만큼(m/s²) 움직이고 있으면 멎은 것이 아니다: 설정보다 조금 빠른 차는 타력으로 천천히 내려온다.
constexpr float kMovingMps2 = 0.04f;
// 완전히 멎은 속도가 추정과 이만큼 안이면 추정은 맞다. 그 뒤 아무 버튼도 누르지 않은 추정은 이만큼 달라야 고친다: 정속에서
// 차는 설정 위아래로 2 km/h까지 오르내린다(설정을 아는 26분).
constexpr float kConfirmErrorKph = 1.0f;
constexpr float kConfirmedErrorKph = 2.5f;
// 크루즈가 막 걸리면 차가 잠깐 처졌다가 설정으로 돌아온다. 그동안의 움직임으로는 설정 속도를 읽지 않는다.
constexpr double kEngageDipS = 2.5;
// 추정이 속도에서 이보다 떨어져 있는데도 차가 멎어 있으면 버튼이 닿지 않은 것이라, 새로 눌러도 처음부터 다시 세지 않는다.
constexpr float kAwayKph = 3.0f;
// 버튼이 안 닿은 것으로 보고 다시 누르기까지 기다리는 시간: 두 번째는 5초, 세 번째는 10초, 그 뒤는 30초마다. 몇십 초씩
// 이어서 안 세이기도 하지만, 차가 못 따라오는 것이면 실제 설정만 한없이 멀어진다. 중력이 막는 비탈에서는 세 번까지만
// 한다. 차가 추정한 속도나 지난번보다 빠른 속도에 멎거나, 반대쪽으로 고치거나, 1분이 지나면 처음부터 다시 센다. SET-는
// 앞차 없이 가는 내리막에서만 기다린다.
constexpr int kQuickRetries = 2;
constexpr double kQuickRetryS = 5.0;
constexpr double kSlowRetryS = 30.0;
constexpr double kForgetRetriesS = 60.0;
// 노면 기울기(중력 성분, m/s²)가 이보다 크면 멎은 속도를 이만큼 더 오래 본 뒤에 믿는다: 순정이 못 버티는 것이면 그사이
// 속도가 흘러간다.
constexpr float kFlatRoadMps2 = 0.35f;
constexpr double kSlopeSteadyS = 10.0;
// 순정 크루즈의 답(K7 실측, 같은 문서): 설정 속도와 지금 속도의 차이 1 km/h마다 초당 0.288 km/h씩 줄거나 늘고, 차이가
// 커지면 초당 3.85 km/h에서 멈춘다. 차이 5·10·20 km/h에서 1.4·2.4·3.5다. 내리막이 아니면 설정보다 조금 빠를 때는 거의
// 타력으로만 줄어 이만큼 약하다. 가속은 천천히만 세지고(초당 1.13 km/h/s), 힘은 1.38초 늦게 따라가며, 노면 기울기는
// 1.4초 뒤에 메운다.
constexpr float kPullPerKph = 0.288f;
constexpr float kFullPullKphPerS = 3.85f;
constexpr float kCoastKph = 1.0f;
constexpr float kPullRiseKphPerS2 = 1.13f;
constexpr float kPullFallKphPerS2 = 7.2f;
constexpr float kPullTauS = 1.38f;
constexpr float kGradeTauS = 1.4f;
// 실제 가감속이 추정한 설정 속도에서 나올 값과 이만큼(km/h/s) 넘게 다르고, 그 넘는 만큼이 속도로 이만큼(km/h) 쌓이면
// 추정이 틀린 것이다. 많이 다르면 빨리, 조금 다르면 천천히 걸린다. 설정을 아는 26분에서 헛보기는 운전자가 0.2초마다 누르며
// 시험한 때뿐이었다(같은 문서). 그쪽으로 미는 중력은 이 비율만큼 봐준다.
constexpr float kDiffersKphPerS = 1.1f;
constexpr float kUnexplainedKph = 0.5f;
constexpr float kDownhillShare = 0.25f;
constexpr float kUphillShare = 0.5f;
constexpr double kSpeedTrendTauS = 1.0;
// 앞차를 따를 때 버튼 판단용 목표 속도는 초당 이만큼만 오른다(내려갈 때는 바로): 앞차 측정의 잡음으로 SET-/RES+가
// 번갈아 나가지 않게 한다.
constexpr float kTargetRiseKphPerS = 3.0f;
// 한 스텝짜리 차이는 이만큼 이어질 때만 누른다(두 스텝부터는 바로).
constexpr double kSmallErrorS = 1.5;

float minimum_speed_kph(bool speed_unit_mph) {
    return speed_unit_mph ? kMinimumCruiseSpeedMph * kMphToKph : kMinimumCruiseSpeedKph;
}

float display_step_kph(bool speed_unit_mph) { return kFixedCruiseStep * (speed_unit_mph ? kMphToKph : 1.0f); }

// 순정 크루즈가 설정 속도와 지금 속도의 차이(km/h)에 답하는 세기(km/h/s)와, 그 세기를 내려면 벌려야 하는 차이. 한계에
// 닿는 세기의 차이는 30 km/h쯤이다.
float stock_pull(float distance_kph) {
    return kFullPullKphPerS * std::tanh(kPullPerKph * distance_kph / kFullPullKphPerS);
}
float set_distance_kph(float strength_kph_per_s) {
    return std::atanh(clamp_float(strength_kph_per_s / kFullPullKphPerS, -0.98f, 0.98f)) * kFullPullKphPerS /
           kPullPerKph;
}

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
    {"max_acceleration_kph_per_s", 0.5f, 5.0f, &AdaptiveCruiseParams::max_acceleration_kph_per_s},
    {"max_deceleration_kph_per_s", 0.5f, 5.0f, &AdaptiveCruiseParams::max_deceleration_kph_per_s},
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

void AdaptiveCruiseController::SpeedTrend::update(float speed_kph, float body_accel_mps2, double dt_s) {
    if (!std::isfinite(speed_kph)) {
        *this = SpeedTrend{};
        return;
    }
    if (last_kph >= 0.0f && dt_s > 0.0) {
        const float alpha = static_cast<float>(std::min(1.0, dt_s / kSpeedTrendTauS));
        accel_mps2 += ((speed_kph - last_kph) / 3.6f / static_cast<float>(dt_s) - accel_mps2) * alpha;
        const float body_mps2 = std::isfinite(body_accel_mps2) ? body_accel_mps2 : accel_mps2;
        grade_mps2 += (body_mps2 - accel_mps2 - grade_mps2) * alpha;
    }
    last_kph = speed_kph;
}

void AdaptiveCruiseController::StockModel::restart(const SpeedTrend &trend) {
    ask_kph_per_s = pull_kph_per_s = seen_kph_per_s = trend.accel_mps2 * 3.6f;
    grade_mps2 = trend.grade_mps2;
    differs_kph_per_s = unexplained_kph = 0.0f;
}

void AdaptiveCruiseController::StockModel::update(float distance_kph, const SpeedTrend &trend, double dt_s) {
    const float dt = static_cast<float>(dt_s);
    if (distance_kph < 0.0f) {
        const float coast_kph = kCoastKph * clamp_float(1.0f + trend.grade_mps2 / kFlatRoadMps2, 0.0f, 1.0f);
        distance_kph = std::min(0.0f, distance_kph + coast_kph);
    }
    ask_kph_per_s +=
        clamp_float(stock_pull(distance_kph) - ask_kph_per_s, -kPullFallKphPerS2 * dt, kPullRiseKphPerS2 * dt);
    pull_kph_per_s += (ask_kph_per_s - pull_kph_per_s) * dt / kPullTauS;
    grade_mps2 += (trend.grade_mps2 - grade_mps2) * dt / kGradeTauS;
    const float accel_kph_per_s = pull_kph_per_s - (trend.grade_mps2 - grade_mps2) * 3.6f;
    seen_kph_per_s += (accel_kph_per_s - seen_kph_per_s) * dt / static_cast<float>(kSpeedTrendTauS);

    const float differs = trend.accel_mps2 * 3.6f - seen_kph_per_s;
    if ((differs > 0.0f) != (differs_kph_per_s > 0.0f)) unexplained_kph = 0.0f;
    differs_kph_per_s = differs;
    const float gravity_mps2 =
        std::max(0.0f, differs > 0.0f ? -kDownhillShare * trend.grade_mps2 : kUphillShare * trend.grade_mps2);
    unexplained_kph =
        std::max(0.0f, unexplained_kph + (std::fabs(differs) - kDiffersKphPerS - gravity_mps2 * 3.6f) * dt);
}

double AdaptiveCruiseController::ClusterSteady::update(bool still, bool flat, float speed_kph, double now_s) {
    if (!still || flat != ref_flat || ref_s < 0.0 || std::fabs(speed_kph - ref_kph) > kHoldingSteadyKph) {
        ref_flat = flat;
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
    bool lead_valid = false;  // 앞차를 따른다
    bool lead_gone = false;   // 앞차가 없다(복원 지연도 지났다)
};

// 크루즈가 꺼지면 세션을 닫고, RES로 다시 걸 때 이어가도록 따로 둔다. 앞차 필터는 잊어서 다음 세션은 새로 본 거리에서
// 시작한다. 끊긴 버튼 펄스는 이어가지 않는다: 남은 프레임이 다시 걸리는 틱에 나가면 순정 설정이 한 칸 틀어진다.
void AdaptiveCruiseController::teardown_session(const AdaptiveCruiseInput &input, const Tick &tick) {
    if (input.cruise_active && !tick.driver_main_pressed) return;
    if (session_.valid) {
        previous_session_ = session_;
        previous_session_.command_button = 0;
        previous_session_.command_frames_remaining = 0;
    }
    session_ = Session{};
    lead_ = LeadFilter{};
}

// 세션 안에서 운전자가 버튼을 만지면 뗀 뒤 kDriverSettleS까지 자동 명령을 쉰다. 누른 만큼은 바로 센다: RES+는 한 칸 위,
// SET-는 한 칸 아래, 페달로 달리며(뗀 지 kPedalFreeS 안에) 누른 SET-는 지금 속도다. SET-의 천장은 우리가 앞차 때문에 낮춰
// 둔 설정이 아니라 지금 속도에서 한 칸 아래다. 길게 누른 것은 뗀 뒤 차의 움직임에서 읽는다(reanchor_after_driver).
void AdaptiveCruiseController::track_driver_adjustment(const AdaptiveCruiseInput &input, Tick *tick) {
    Session &s = session_;
    const int button = input.driver_button;
    const bool pressed =
        button != previous_driver_button_ && (button == kCruiseButtonSet || button == kCruiseButtonResume);
    previous_driver_button_ = button;
    if (pressed && s.valid) {
        const float step_kph = button == kCruiseButtonResume ? tick->step_kph : -tick->step_kph;
        const bool from_pedal = button == kCruiseButtonSet && !tick->pedal_free;
        const float ahead_kph = std::max(0.0f, input.cluster_speed_kph - s.commanded_speed_kph);
        const float going_kph = std::min(
            s.maximum_speed_kph, s.commanded_speed_kph + std::round(ahead_kph / tick->step_kph) * tick->step_kph);
        s.driver_set(button, std::max(tick->minimum_kph,
                                      from_pedal ? input.cluster_speed_kph : s.commanded_speed_kph + step_kph));
        if (button == kCruiseButtonSet && !from_pedal)
            s.maximum_speed_kph = std::max(tick->minimum_kph, going_kph + step_kph);
    } else if (pressed && button == kCruiseButtonSet) {
        previous_session_ = Session{};  // 새로 거는 SET이다
    }
    if (s.valid && (button == kCruiseButtonSet || button == kCruiseButtonResume)) s.reanchor_button = button;
    if (button != 0) {
        s.last_press_s = s.driver_press_s = input.now_s;
        s.waited_from_s = std::max(s.waited_from_s, input.now_s);
        s.last_button = 0;
    }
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
        session_.last_button = 0;
        session_.engaged_s = session_.last_press_s = input.now_s;
        session_.waited_from_s = input.now_s + kEngageDipS;
    }
}

// 차의 움직임이 추정과 어긋나면 실제 설정 속도를 읽어 돌려주고, 맞으면 음수를 돌려준다. 멎은 속도는 설정 속도다. 멎지
// 않았으면 지금의 가감속을 내는 설정 속도다(순정이 아직 메우지 못한 기울기는 뺀다).
float AdaptiveCruiseController::read_set_speed(const AdaptiveCruiseInput &input, const Tick &tick) const {
    const float speed_kph = std::max(tick.minimum_kph, input.cluster_speed_kph);
    if (tick.holding) {
        const bool confirmed = session_.confirmed_s > session_.last_press_s;
        const float error_kph = std::fabs(speed_kph - session_.commanded_speed_kph);
        return error_kph > (confirmed ? kConfirmedErrorKph : kHoldingErrorKph) ? speed_kph : -1.0f;
    }
    if (stock_.unexplained_kph < kUnexplainedKph) return -1.0f;
    const float pull_mps2 = speed_trend_.accel_mps2 + speed_trend_.grade_mps2 - stock_.grade_mps2;
    return std::max(tick.minimum_kph, input.cluster_speed_kph + set_distance_kph(pull_mps2 * 3.6f));
}

// 운전자가 만진 뒤 크루즈가 새 설정을 붙잡으면 센 값을 실측으로 바꾼다. 길게 누르기(누른 순간 하나만 센다)가 여기서
// 흡수된다. SET- 뒤에 센 값보다 빠르게 정착한 것은 내리막이라 센 값을 둔다. RES+는 천장을 낮추지 않는다: 앞차로 줄어든
// 속도에서 더 빨리 가자는 뜻이다. 천장이 걸린 일이라 평지에서 멎은 속도로만 바꾼다.
void AdaptiveCruiseController::reanchor_after_driver(const AdaptiveCruiseInput &input, const Tick &tick) {
    Session &s = session_;
    if (s.reanchor_button == 0 || !tick.holding || std::fabs(speed_trend_.grade_mps2) > kFlatRoadMps2) return;
    const float speed_kph = std::max(tick.minimum_kph, input.cluster_speed_kph);
    if (std::fabs(speed_kph - s.commanded_speed_kph) > kHoldingErrorKph &&
        (s.reanchor_button == kCruiseButtonResume || speed_kph < s.commanded_speed_kph))
        s.driver_set(s.reanchor_button, speed_kph);
    s.reanchor_button = 0;
}

// 순정이 버튼을 못 받거나 두 번 세면 추정이 어긋난다. 차의 움직임에서 읽은 설정 속도로 바꾸고, 그 차이만큼 버튼을 다시
// 누르게 한다. 어긋난 것은 버튼 몇 칸이므로 칸 단위로만 바꾼다: 끝수가 남으면 천장보다 한 칸 가까이 느린 채 멈춘다. 운전자가
// 만진 뒤 새 설정을 붙잡기 전이면 앞차를 따를 때만 바꾼다: 길게 누른 것을 되돌리지 않는다.
void AdaptiveCruiseController::correct_estimate(const AdaptiveCruiseInput &input, const Tick &tick) {
    Session &s = session_;
    if (!s.valid || (s.reanchor_button != 0 && !tick.lead_valid)) return;
    const float real_kph = read_set_speed(input, tick);
    // 평지에서 차가 추정한 속도에 멎으면 추정은 맞다. 그 뒤로 아무 버튼도 누르지 않았으면 가감속이나 비탈에서의 차이는 길
    // 때문이고, 평지에서 다시 멎은 속도만 믿는다.
    const float grade_mps2 = speed_trend_.grade_mps2;
    const bool flat = std::fabs(grade_mps2) <= kFlatRoadMps2;
    if (tick.holding && flat && std::fabs(speed_trend_.accel_mps2) <= kMovingMps2 &&
        std::fabs(input.cluster_speed_kph - s.commanded_speed_kph) <= kConfirmErrorKph)
        s.confirmed_s = input.now_s;
    const bool answered =
        s.confirmed_s > s.retried_s || (tick.holding && input.cluster_speed_kph > s.retried_kph + 0.5f * tick.step_kph);
    if (answered || (flat && input.now_s - s.retried_s > kForgetRetriesS)) s.retries = 0;
    if (real_kph < 0.0f) return;
    if (s.confirmed_s > s.last_press_s && !(flat && tick.holding)) {
        stock_.restart(speed_trend_);
        return;
    }
    const float off_kph = std::round((real_kph - s.commanded_speed_kph) / tick.step_kph) * tick.step_kph;
    if (off_kph == 0.0f) return;
    const int button = off_kph < 0.0f ? kCruiseButtonResume : kCruiseButtonSet;  // 다시 누를 버튼
    if (button != s.retried_button) s.retries = 0;
    const bool gravity = button == kCruiseButtonResume ? grade_mps2 > kFlatRoadMps2 : grade_mps2 < -kFlatRoadMps2;
    if (button == kCruiseButtonResume || (gravity && !tick.lead_valid)) {
        if (gravity && s.retries > kQuickRetries) return;
        const double wait_s = s.retries > kQuickRetries ? kSlowRetryS : kQuickRetryS * s.retries;
        if (input.now_s - s.retried_s < wait_s) return;
        ++s.retries;
    }
    s.retried_button = button;
    s.retried_s = input.now_s;
    s.retried_kph = input.cluster_speed_kph;
    s.commanded_speed_kph = std::max(tick.minimum_kph, s.commanded_speed_kph + off_kph);
    stock_.restart(speed_trend_);
}

// 앞차가 있으면 차간 보정을 더한 추종 속도, 없으면 (복원 지연 뒤) 천장. 막 놓쳤으면 더 줄이지 않고 지금 속도를 지킨다.
float AdaptiveCruiseController::target_speed(const AdaptiveCruiseInput &input, const Tick &tick) const {
    const Session &s = session_;
    float target_speed_kph = s.commanded_speed_kph;
    if (tick.lead_valid && display_scale_.valid) {
        const float ego_speed_mps = std::max(0.0f, input.ego_speed_kph / 3.6f);
        const float lead_speed_mps = std::max(0.0f, ego_speed_mps + lead_.relative_speed_mps);
        const float desired_gap_m = params_.standstill_gap_m + params_.following_time_s * ego_speed_mps;
        const float predicted_lead_distance_m =
            std::max(1.0f, lead_.distance_m + std::min(0.0f, lead_.relative_speed_mps) * kPredictionS);
        const float gap_correction_mps = clamp_float((predicted_lead_distance_m - desired_gap_m) * kGapCorrectionGain,
                                                     -kMaxSlowdownCorrectionMps, kMaxSpeedupCorrectionMps);
        // 차간·상대속도는 휠 속도 기준, 설정 속도는 클러스터 표시 기준이다. K7
        // 실측으로 클러스터가 6.6% 높아, 환산 없이 비교하면 차간이 맞아도 SET-이
        // 계속 나가 설정 속도가 바닥까지 내려갔다.
        target_speed_kph = clamp_float((lead_speed_mps + gap_correction_mps) * 3.6f * display_scale_.scale,
                                       tick.minimum_kph, s.maximum_speed_kph);
    } else if (tick.lead_gone) {
        target_speed_kph = s.maximum_speed_kph;
    } else {
        target_speed_kph = std::min(s.maximum_speed_kph, std::max(target_speed_kph, input.cluster_speed_kph));
    }
    return target_speed_kph;
}

// 버튼 판단용 목표 속도. 내려갈 때는 바로 따라가 감속을 늦추지 않고, 앞차를 따라 올라갈 때는 초당 kTargetRiseKphPerS만
// 오른다. 앞차가 없으면 거를 잡음도 없어 바로 따라간다. 오르기 시작점은 명령 속도 한 스텝 아래보다 낮지 않게 잡아, 깊이
// 내려갔던 목표가 RES+를 오래 막지 않게 한다(그 아래에서는 어차피 SET-만 나온다).
float AdaptiveCruiseController::smooth_target(const Tick &tick, float target_speed_kph, double dt_s) {
    Session &s = session_;
    if (!s.valid) return target_speed_kph;
    if (!tick.lead_valid || s.smoothed_target_kph < 0.0f || target_speed_kph <= s.smoothed_target_kph) {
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

    int output_button = 0;
    if (command_allowed && s.command_frames_remaining > 0) {
        output_button = s.command_button;
        --s.command_frames_remaining;
    } else if (command_allowed) {
        // 데드밴드는 한 스텝. 더 좁으면 한 번 누른 결과가 다시 밴드 밖으로 나가 SET-/RES+가 번갈아 나온다. 누르기
        // 시작하는 것은 두 스텝이 벌어졌거나 한 스텝이 kSmallErrorS 이어졌을 때다.
        const float band_kph = tick.step_kph - 0.01f;  // 한 스텝 차이는 반올림 오차가 있어도 누른다
        const float error_kph = target_speed_kph - s.commanded_speed_kph;
        const double since_press_s = input.now_s - s.last_press_s;
        if (std::fabs(error_kph) < band_kph || (error_kph > 0.0f) != s.error_up) {
            s.error_since_s = input.now_s;
            s.error_up = error_kph > 0.0f;
        }
        const bool start = std::fabs(error_kph) >= 2.0f * tick.step_kph ||
                           input.now_s - s.error_since_s >= kSmallErrorS || since_press_s < 2.0 * kResumeIntervalS;
        // 설정 속도를 지금 속도에서 멀리 둘수록 세게 줄고 는다. 정한 세기만큼만 벌리고, 이미 그만큼 줄거나 늘고 있으면
        // 더 누르지 않는다.
        const float above_kph = s.commanded_speed_kph - input.cluster_speed_kph;
        const float accel_kph_per_s = speed_trend_.accel_mps2 * 3.6f;
        const bool wants_set = error_kph <= -band_kph &&
                               above_kph > set_distance_kph(-params_.max_deceleration_kph_per_s) &&
                               accel_kph_per_s > -params_.max_deceleration_kph_per_s;
        const bool wants_resume = error_kph >= band_kph &&
                                  above_kph < set_distance_kph(params_.max_acceleration_kph_per_s) &&
                                  accel_kph_per_s < params_.max_acceleration_kph_per_s;
        double interval_s = kPressIntervalS;
        if (s.last_button == 0 || (wants_resume && s.last_button == kCruiseButtonSet)) {
            interval_s = kFirstPressS;
        } else if (wants_resume && above_kph > -tick.step_kph) {
            interval_s = kResumeIntervalS;
        }
        s.command_button = 0;
        if (start && (wants_set || wants_resume) && since_press_s >= interval_s) {
            s.command_button = wants_set ? kCruiseButtonSet : kCruiseButtonResume;
            if (std::fabs(above_kph) < kAwayKph) s.waited_from_s = std::max(s.waited_from_s, input.now_s);
            s.commanded_speed_kph += wants_set ? -tick.step_kph : tick.step_kph;
            s.last_button = s.command_button;
            s.last_press_s = input.now_s;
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
    speed_trend_.update(input.ego_speed_kph, input.body_accel_mps2, dt_s);
    const bool cluster_valid = std::isfinite(input.cluster_speed_kph);
    const bool flat = std::fabs(speed_trend_.grade_mps2) <= kFlatRoadMps2;
    const double cluster_held_s =
        cluster_steady_.update(cluster_valid && std::fabs(speed_trend_.accel_mps2) <= kStillAccelMps2, flat,
                               input.cluster_speed_kph, input.now_s);

    teardown_session(input, tick);
    track_driver_adjustment(input, &tick);
    begin_session_if_ready(input, tick);
    const double steady_s = flat ? kHoldingSteadyS : kSlopeSteadyS;
    const bool nearing = std::fabs(speed_trend_.accel_mps2) > kMovingMps2 &&
                         (speed_trend_.accel_mps2 > 0.0f) == (session_.commanded_speed_kph > input.cluster_speed_kph);
    tick.holding = input.cruise_active && tick.pedal_free && !nearing && cluster_held_s >= steady_s &&
                   input.now_s - session_.waited_from_s >= steady_s;
    // 크루즈가 막 걸렸거나 운전자가 페달·버튼을 쓰는 동안은 순정의 답을 알 수 없어, 그 뒤 지금 가감속에서 다시 시작한다.
    if (session_.valid && input.cruise_active && tick.pedal_free && input.driver_button == 0 && dt_s > 0.0 &&
        tick.speed_valid && cluster_valid && input.now_s - session_.engaged_s >= kEngageDipS) {
        stock_.update(session_.commanded_speed_kph - input.cluster_speed_kph, speed_trend_, dt_s);
    } else {
        stock_.restart(speed_trend_);
    }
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
