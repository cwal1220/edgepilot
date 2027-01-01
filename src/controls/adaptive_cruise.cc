#include "controls/adaptive_cruise.h"

#include "car/can_frame.h"
#include "common/utils_json.h"
#include "common/utils_math.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {

// 앞차를 따르는 식(docs/lead-flow.md의 How it follows). 순정 크루즈는 늦게 답하므로 두 차를 이만큼(s) 앞서 내다보고, 그때의
// 속도 차이(1/s)와 차간 오차(1/s²)에 비례해 줄이고 늘린다. 다가가고 있으면 속도 쪽을, 원하는 차간보다 가까우면 차간 쪽을
// 몇 배로 답한다. 더 세면 순정의 지연 때문에 앞차 뒤에서 출렁이고, 더 약하면 앞차가 줄일 때 늦다.
constexpr float kAheadS = 2.0f;
constexpr float kSpeedGain = 0.3f;
constexpr float kClosingShare = 1.3f;
constexpr float kGapGain = 0.02f;
constexpr float kNearShare = 5.0f;
// 앞차와 kUrgentGapS의 차간을 지키거나 모델의 계획을 따르는 데 이보다 센 감속(m/s²)이 들면, 설정한 감속 한계를 넘겨 순정이 낼
// 수 있는 만큼 줄인다.
constexpr float kUrgentMps2 = 0.7f;
constexpr float kUrgentGapS = 1.0f;
constexpr float kUrgentRoomM = 1.5f;
// 앞차 속도의 필터(s). 느려지는 것은 빨리, 빨라지는 것은 천천히 따라간다: 측정이 1초 안에서 0.8 m/s씩 흔들린다.
constexpr float kLeadSlowerTauS = 0.3f;
constexpr float kLeadFasterTauS = 0.8f;
constexpr float kLeadAccelTauS = 0.3f;
// 이보다 먼 앞차는 이만큼 보여야 앞차로 친다(kLeadHoldS 안의 끊김은 이어진 것으로 본다). 먼 곳의 인식은 거의 다 1초
// 안에 사라지는데, 그때마다 줄이거나 되돌리기를 처음부터 다시 세면 줄인 속도에 머문다(docs/lead-flow.md의 Coming back
// to the driver's speed).
constexpr float kNearLeadM = 60.0f;
constexpr double kLeadConfirmS = 1.5;
constexpr float kLeadHoldS = 0.6f;          // 끊긴 앞차를 있는 것으로 보는 시간
constexpr float kLeadRestoreDelayS = 2.0f;  // 앞차가 사라진 뒤 상한 속도로 돌아가기까지
// 모델이 계획한 속도를 따라 줄이는 식(docs/lead-flow.md의 Slowing for the road). kAheadS 뒤의 차가 계획한 자리에서 계획한
// 속도가 되는 데 드는 감속이 kRoadNeedKphPerS를 넘으면 줄이기 시작하고, 그 절반 아래로 kRoadQuietS 동안 내려가 있으면
// 그만둔다. 커브 안에서는 모델이 속도를 올리려 할 때까지 지킨다.
constexpr float kRoadNeedKphPerS = 1.5f;
constexpr float kRoadQuietS = 2.0f;
// 차가 줄고 있으면 모델은 까닭이 없어도 그대로 더 줄이려 한다(실측: 5초 뒤까지 지금 감속의 3.3배, 10초 뒤까지 4.6배, 드물게 그
// 두 배). 그 몫은 까닭으로 치지 않는다. 까닭이 보이면 적은 쪽을, 안 보이면 많은 쪽을 그 몫으로 친다.
constexpr float kOwnSlowingShare = 0.5f;
constexpr float kOwnSlowingMost = 1.2f;
// 까닭은 그 속도에서 길이 이만큼(m/s²) 굽었거나, 모델이 10초 안에 그 몫보다 이만큼(km/h) 넘게 줄이려 하는 것이다. 굽었으면
// 계획대로, 아니면 모델이 까닭을 보이며 가려 한 속도까지 줄인다. 까닭이 안 보이면 줄이기 시작한 속도에서 이만큼(km/h)까지만
// 천천히(km/h/s) 줄인다.
constexpr float kRoadBendMps2 = 1.5f;
constexpr float kRoadFasterMps = 0.5f;
constexpr float kRoadSteepKph = 15.0f;
constexpr float kOwnSlowingIn10S = 10.0f;
constexpr float kMostWithoutCauseKph = 10.0f;
constexpr float kWithoutCauseKphPerS = 2.0f;
// 그 뒤에는 모델이 계획한 속도보다 이만큼(km/h)만 앞서 올리고, 모델이 지금보다 느리게 가려 하지 않는 동안 그 폭을 초마다
// 이만큼(km/h) 늘린다. 단번에 올리면 모델이 조금 더 느리게 가려는 길에서 오르내리기를 되풀이한다.
constexpr float kRoadReturnAheadKph = 3.0f;
constexpr float kRoadReturnKphPerS = 1.0f;
constexpr float kRoadReturnS = 30.0f;
// 줄이는 중에 운전자가 RES+를 누르면 이만큼 계획을 보지 않는다.
constexpr double kRoadRefusedS = 10.0;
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
// 버튼을 누르고 있는 사이 차가 그쪽으로 이만큼(km/h) 넘게 움직였으면 길게 누른 것이다. 짧게 누른 것(운전자는 길어야 0.28초)은
// 순정이 가장 세게 줄 때도 1.2다.
constexpr float kHeldButtonKph = 1.5f;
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
// 버튼이 안 닿은 것으로 보고 다시 누르기까지 기다리는 시간: 두 번째는 5초, 세 번째는 10초, 그 뒤는 30초마다. 차가 못
// 따라오는 것이면 누를수록 실제 설정만 멀어지기 때문이다. 그래서 중력이 막는 비탈에서는 모두 합쳐 kMostOnSlopeKph(km/h)까지만
// 고친다. 평지에서 차가 추정한 속도나 지난번보다 빠른 속도에 멎거나 1분이 지나면 처음부터 다시 센다. 횟수는 반대쪽으로 고쳐도
// 다시 센다. SET-는 앞차 없이 가는 내리막에서만 기다린다.
constexpr int kQuickRetries = 2;
constexpr double kQuickRetryS = 5.0;
constexpr double kSlowRetryS = 30.0;
constexpr double kForgetRetriesS = 60.0;
constexpr float kMostOnSlopeKph = 38.0f;
// 노면 기울기(중력 성분, m/s²)가 이보다 크면 멎은 속도를 이만큼 더 오래 본 뒤에 믿는다: 순정이 못 버티는 것이면 그사이
// 속도가 흘러간다.
constexpr float kFlatRoadMps2 = 0.35f;
constexpr double kSlopeSteadyS = 10.0;
// 순정 크루즈의 답(K7 실측, 같은 문서): 설정 속도와 지금 속도의 차이 1 km/h마다 초당 0.27 km/h씩 줄거나 늘고, 차이가
// 커지면 초당 4.3 km/h에서 멈춘다. 차이 5·10·20 km/h에서 1.3·2.4·3.7이다. 힘은 1.7초 늦게 따라가고 노면 기울기는
// 0.4초 뒤에 메운다.
constexpr float kPullPerKph = 0.27f;
constexpr float kFullPullKphPerS = 4.3f;
constexpr float kPullTauS = 1.7f;
constexpr float kGradeTauS = 0.4f;
// 실제 가감속이 추정한 설정 속도에서 나올 값과 이만큼(km/h/s) 넘게 다르고, 그 넘는 만큼이 속도로 이만큼(km/h) 쌓이면
// 추정이 틀린 것이다. 많이 다르면 빨리, 조금 다르면 천천히 걸린다. 설정을 아는 29분에서 헛보기는 한 칸짜리 세 번이었다
// (같은 문서). 그쪽으로 미는 중력은 이 비율만큼 봐준다.
constexpr float kDiffersKphPerS = 1.1f;
constexpr float kUnexplainedKph = 0.5f;
constexpr float kDownhillShare = 0.25f;
constexpr float kUphillShare = 0.5f;
constexpr double kSpeedTrendTauS = 1.0;
// 실제와 모델의 차이가 이만큼(s) 이어지면 실제 설정이 추정과 그만큼 다른 것으로 치고 누른다(kMostHiddenKph까지): 안 세인
// 버튼 한두 개, 비탈, 모델과 다른 차다. 추정은 그대로 둔다.
constexpr float kRestTauS = 3.0f;
constexpr float kMostHiddenKph = 8.0f;
// 앞차를 따를 때는 추정이 목표와 이만큼(칸) 벌어졌거나 한 칸이 kSmallErrorS 이어질 때 누른다: 앞차 측정의 잡음으로
// SET-/RES+가 번갈아 나가지 않게 한다. 앞차가 없거나 이보다 세게(km/h/s) 줄여야 하면 바로 누른다.
constexpr float kStartSteps = 3.0f;
constexpr double kSmallErrorS = 3.0;
constexpr float kFirmKphPerS = 1.5f;
// 추정을 더 내릴 수 없는데 차가 덜 줄면 안 세인 SET-가 있는 것으로 보고, 추정은 둔 채 이 간격(s)으로 SET-를 더 누른다.
// 바닥(30 km/h)에서는 요구보다 이만큼(km/h/s) 약할 때 누른다: 바닥에 있는 순정은 SET-를 흘려버린다(2026-12-31 운전자 시험
// 23번). 세기의 한계만큼 벌렸을 때는 그 설정에서 나올 힘보다 이만큼 약하고 아직 앞차보다 kClosingMps(m/s) 넘게 빠를 때만
// 누른다: 다 세였는데 차가 약한 것이면 누를수록 앞차보다 한참 느려진다.
constexpr double kExtraIntervalS = 0.5;
constexpr float kTooWeakKphPerS = 0.5f;
constexpr float kClosingMps = 1.0f;

float minimum_speed_kph(bool speed_unit_mph) {
    return speed_unit_mph ? kMinimumCruiseSpeedMph * kMphToKph : kMinimumCruiseSpeedKph;
}

float display_step_kph(bool speed_unit_mph) { return kFixedCruiseStep * (speed_unit_mph ? kMphToKph : 1.0f); }

// 순정 크루즈가 설정 속도와 지금 속도의 차이(km/h)에 답하는 세기(km/h/s)와, 그 세기를 내려면 벌려야 하는 차이. 한계에
// 닿는 세기의 차이는 37 km/h쯤이다. 25 km/h만 벌려도 한계의 92 %지만, 그러면 급할 때 SET- 몇 개만 안 세여도 약해진다.
float stock_pull(float distance_kph) {
    return kFullPullKphPerS * std::tanh(kPullPerKph * distance_kph / kFullPullKphPerS);
}
float set_distance_kph(float strength_kph_per_s) {
    return std::atanh(clamp_float(strength_kph_per_s / kFullPullKphPerS, -0.98f, 0.98f)) * kFullPullKphPerS /
           kPullPerKph;
}
// 세기의 한계만큼 벌리는 거리. 버튼 한 칸보다 가까이는 벌릴 수 없으므로 약한 한계에서도 한 칸은 벌린다.
float limit_distance_kph(float limit_kph_per_s, float step_kph) {
    return std::max(step_kph, set_distance_kph(limit_kph_per_s));
}

bool valid_set_speed(float speed_kph) { return std::isfinite(speed_kph) && speed_kph > 0.0f && speed_kph < 300.0f; }

bool valid_vision_lead(const AdaptiveCruiseInput &input) {
    return input.vision_lead_valid && std::isfinite(input.vision_lead_distance_m) &&
           std::isfinite(input.vision_lead_relative_speed_mps) && input.vision_lead_distance_m >= 1.0f &&
           input.vision_lead_distance_m <= 150.0f && std::fabs(input.vision_lead_relative_speed_mps) <= 40.0f;
}

constexpr JsonBoolField<AdaptiveCruiseParams> kAdaptiveBools[] = {
    {"enabled", &AdaptiveCruiseParams::enabled},
    {"follow_model_slowdown", &AdaptiveCruiseParams::follow_model_slowdown},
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
    if (!input.vision_lead_updated || !valid_vision_lead(input) || !std::isfinite(input.ego_speed_kph)) return;

    const bool reacquired = last_valid_s < 0.0 || input.now_s - last_valid_s > kLeadHoldS;
    const float seen_speed_mps =
        std::max(0.0f, std::max(0.0f, input.ego_speed_kph / 3.6f) + input.vision_lead_relative_speed_mps);
    const float seen_accel_mps2 =
        std::isfinite(input.vision_lead_accel_mps2) ? clamp_float(input.vision_lead_accel_mps2, -8.0f, 4.0f) : 0.0f;
    if (reacquired) {
        first_valid_s = input.now_s;
        distance_m = input.vision_lead_distance_m;
        speed_mps = seen_speed_mps;
        accel_mps2 = seen_accel_mps2;
    } else {
        const float dt = static_cast<float>(input.now_s - last_valid_s);
        const float speed_tau_s = seen_speed_mps < speed_mps ? kLeadSlowerTauS : kLeadFasterTauS;
        const float distance_alpha = input.vision_lead_distance_m < distance_m ? 0.45f : 0.2f;
        distance_m += distance_alpha * (input.vision_lead_distance_m - distance_m);
        speed_mps += (seen_speed_mps - speed_mps) * std::min(1.0f, dt / speed_tau_s);
        accel_mps2 += (seen_accel_mps2 - accel_mps2) * std::min(1.0f, dt / kLeadAccelTauS);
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
    pull_kph_per_s = seen_kph_per_s = trend.accel_mps2 * 3.6f;
    grade_mps2 = trend.grade_mps2;
    differs_kph_per_s = unexplained_kph = rest_kph_per_s = 0.0f;
}

void AdaptiveCruiseController::StockModel::update(float distance_kph, const SpeedTrend &trend, double dt_s) {
    const float dt = static_cast<float>(dt_s);
    pull_kph_per_s += (stock_pull(distance_kph) - pull_kph_per_s) * dt / kPullTauS;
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
    rest_kph_per_s += (differs - rest_kph_per_s) * dt / kRestTauS;
}

void AdaptiveCruiseController::RoadFollower::update(const AdaptiveCruiseInput &input, float cluster_kph_per_mps,
                                                    float pull_kph_per_s, float accel_kph_per_s, float maximum_kph,
                                                    double dt_s) {
    const RoadPlan &plan = input.road;
    const float cluster_kph = input.cluster_speed_kph;
    const float ego_mps = std::max(0.0f, input.ego_speed_kph / 3.6f);
    // 줄이는 만큼만 내다본다: 올리는 중에 빨라질 속도와 견주면, 대개 지금 속도를 지키려는 모델이 늘 줄이려는 것으로 읽힌다
    const float own_kph = std::max(0.0f, cluster_kph + std::min(0.0f, pull_kph_per_s) * kAheadS);
    float need = 0.0f, top = 0.0f, end = 0.0f;
    bool bend = false;
    if (plan.valid) {
        const float own_mps = own_kph / cluster_kph_per_mps;
        const float own_m = 0.5f * (ego_mps + own_mps) * kAheadS;
        need = std::numeric_limits<float>::max();
        for (size_t i = 0; i < plan.speed_mps.size(); ++i) {
            const float way_m = std::max(3.0f, plan.distance_m[i] - own_m);
            need = std::min(need, (plan.speed_mps[i] * plan.speed_mps[i] - own_mps * own_mps) / (2.0f * way_m));
        }
        need = clamp_float(need * cluster_kph_per_mps, -12.0f, 5.0f);
        top = *std::max_element(plan.speed_mps.begin(), plan.speed_mps.end()) * cluster_kph_per_mps - cluster_kph;
        end = plan.speed_mps.back() * cluster_kph_per_mps - cluster_kph;
        const float bend_mps = slowing ? std::max(ego_mps, from_kph / cluster_kph_per_mps) : ego_mps;
        bend = plan.curvature * bend_mps * bend_mps > kRoadBendMps2;
    }
    // 차의 가감속(SpeedTrend)과 같은 필터를 쓴다: 둘이 같은 만큼 늦어야 막 줄기 시작한 것을 까닭으로 읽지 않는다
    const float alpha = std::min(1.0f, static_cast<float>(dt_s / kSpeedTrendTauS));
    need_kph_per_s += (need - need_kph_per_s) * alpha;
    top_kph += (top - top_kph) * alpha;
    end_kph += (end - end_kph) * alpha;

    const float slowing_kph_per_s = std::min(0.0f, accel_kph_per_s);
    const bool steep = end_kph < kOwnSlowingIn10S * slowing_kph_per_s - kRoadSteepKph;
    const float share = bend || steep ? kOwnSlowingShare : kOwnSlowingMost;
    if (need_kph_per_s < share * slowing_kph_per_s - kRoadNeedKphPerS && !slowing) {
        start_kph = cluster_kph;
        if (!returning) from_kph = cluster_kph;
        floor_kph = from_kph - kMostWithoutCauseKph;
        slowing = true;
        returning = false;
    }
    if (steep) floor_kph = std::min(floor_kph, cluster_kph + end_kph);
    const bool keep = bend && plan.soon_mps < ego_mps + kRoadFasterMps;
    quiet_s = keep || need_kph_per_s < -0.5f * kRoadNeedKphPerS ? 0.0f : quiet_s + static_cast<float>(dt_s);
    if (slowing && quiet_s >= kRoadQuietS) {
        slowing = false;
        returning = true;
    }
    ceiling_kph = cluster_kph + std::max(0.0f, top_kph + kRoadReturnAheadKph +
                                                   kRoadReturnKphPerS * (quiet_s - kRoadQuietS));
    if (quiet_s >= kRoadReturnS || cluster_kph > maximum_kph - kFixedCruiseStep) returning = false;

    strength_kph_per_s = std::min(0.0f, need_kph_per_s);
    if (bend) return;
    if (own_kph < floor_kph) {
        strength_kph_per_s = 0.0f;
    } else if (floor_kph >= from_kph - kMostWithoutCauseKph) {
        strength_kph_per_s = std::max(strength_kph_per_s, -kWithoutCauseKphPerS);
    }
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
    float slowdown_limit_kph_per_s = 0.0f;  // 가장 세게 줄이는 정도
    float strength_kph_per_s = 0.0f;        // 따를 세기(한계를 두기 전)
    bool firm = false;                      // kFirmKphPerS보다 세게 줄여야 한다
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
// 둔 설정이 아니라 지금 속도에서 한 칸 아래다.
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
        s.pressed_kph = input.cluster_speed_kph;
        // 줄어든 것이 느껴진 뒤의 RES+는 계획을 마다하는 것이고, 돌아가는 중의 RES+는 더 빨리 가자는 것이다
        if (button == kCruiseButtonSet) s.road_ignored_until_s = -1.0;
        if (button == kCruiseButtonResume && road_.slowing && input.cluster_speed_kph < road_.start_kph - tick->step_kph)
            s.road_ignored_until_s = input.now_s + kRoadRefusedS;
        if (button == kCruiseButtonResume) road_.returning = false;
    } else if (pressed && button == kCruiseButtonSet) {
        previous_session_ = Session{};  // 새로 거는 SET이다
    }
    if (s.valid && (button == kCruiseButtonSet || button == kCruiseButtonResume)) {
        s.reanchor_button = button;
        read_held_button(input, *tick);
    }
    if (button != 0) {
        s.last_press_s = s.driver_press_s = input.now_s;
        s.waited_from_s = std::max(s.waited_from_s, input.now_s);
        s.last_button = 0;
    }
    tick->driver_adjusting = s.driver_press_s >= 0.0 && input.now_s - s.driver_press_s < kDriverSettleS;
}

// 길게 누르면 그동안 차가 그쪽으로 움직이고, 뗀 순간의 속도가 설정 속도가 된다. 누른 시간으로 가리지 않는다: 순정이 한 칸으로
// 센 것을 지금 속도로 읽으면, 실제보다 낮은 추정으로 앞차에 다가간다. RES+를 누른 차는 돌아가던 중이라 빨라진 것일 수 있어
// 추정보다 빨라졌을 때만 친다.
void AdaptiveCruiseController::read_held_button(const AdaptiveCruiseInput &input, const Tick &tick) {
    Session &s = session_;
    if (s.pressed_kph < 0.0f) return;
    const float speed_kph = input.cluster_speed_kph;
    const bool down = s.reanchor_button == kCruiseButtonSet;
    s.pressed_kph = down ? std::max(s.pressed_kph, speed_kph) : std::min(s.pressed_kph, speed_kph);
    const bool held = down ? speed_kph < s.pressed_kph - kHeldButtonKph
                           : speed_kph > s.pressed_kph + kHeldButtonKph && speed_kph > s.commanded_speed_kph &&
                                 tick.pedal_free;
    if (held) s.driver_set(s.reanchor_button, std::max(tick.minimum_kph, speed_kph));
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
        session_.pressed_kph = -1.0f;
        session_.last_button = 0;
        session_.engaged_s = session_.last_press_s = input.now_s;
        session_.waited_from_s = input.now_s + kEngageDipS;
    }
}

// 차의 움직임이 추정과 어긋나면 실제 설정 속도를 읽어 돌려주고, 맞으면 음수를 돌려준다. 멎은 속도는 설정 속도다. 멎지
// 않았으면 가감속이 모델과 다른 만큼 설정이 다른 것이라, 그 차이에 비례해 읽는다. 차가 모델과 반대로 가면 순정의 답을
// 거꾸로 풀어 한 번에 읽는다. 답의 한계 쪽으로는 거꾸로 풀지 않는다: 조금만 달라도 20 km/h씩 튄다.
float AdaptiveCruiseController::read_set_speed(const AdaptiveCruiseInput &input, const Tick &tick) const {
    const float speed_kph = std::max(tick.minimum_kph, input.cluster_speed_kph);
    if (tick.holding) {
        const bool confirmed = session_.confirmed_s > session_.last_press_s;
        const float error_kph = std::fabs(speed_kph - session_.commanded_speed_kph);
        return error_kph > (confirmed ? kConfirmedErrorKph : kHoldingErrorKph) ? speed_kph : -1.0f;
    }
    if (stock_.unexplained_kph < kUnexplainedKph) return -1.0f;
    const float away_kph = session_.commanded_speed_kph - input.cluster_speed_kph;
    const float inverse_kph = set_distance_kph(stock_pull(away_kph) + stock_.differs_kph_per_s);
    const bool opposite = speed_trend_.accel_mps2 * stock_.seen_kph_per_s < 0.0f;
    const float read_kph = opposite && std::fabs(inverse_kph) <= std::fabs(away_kph)
                               ? inverse_kph
                               : away_kph + stock_.differs_kph_per_s / kPullPerKph;
    return std::max(tick.minimum_kph, input.cluster_speed_kph + read_kph);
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
    const bool answered = s.confirmed_s > s.retried_s || (flat && tick.holding && input.cluster_speed_kph >
                                                                                  s.retried_kph + 0.5f * tick.step_kph);
    if (answered || (flat && input.now_s - s.retried_s > kForgetRetriesS)) {
        s.retries = 0;
        s.slope_kph = 0.0f;
    }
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
    // 지난번에 고친 뒤 아직 누르지 않았으면 되풀이가 아니라 같은 어긋남을 마저 읽는 것이다
    const bool pressed_since = s.last_press_s > s.retried_s;
    if (pressed_since && (button == kCruiseButtonResume || (gravity && !tick.lead_valid))) {
        if (gravity && s.slope_kph + std::fabs(off_kph) > kMostOnSlopeKph) return;
        const double wait_s = s.retries > kQuickRetries ? kSlowRetryS : kQuickRetryS * s.retries;
        if (input.now_s - s.retried_s < wait_s) return;
        ++s.retries;
        if (gravity) s.slope_kph += std::fabs(off_kph);
    }
    s.retried_button = button;
    s.retried_s = input.now_s;
    s.retried_kph = input.cluster_speed_kph;
    s.commanded_speed_kph = std::max(tick.minimum_kph, s.commanded_speed_kph + off_kph);
    stock_.restart(speed_trend_);
}

// 앞차를 따라 줄이고 늘릴 세기를 tick에 적는다. 지금 당기는 힘으로 kAheadS 뒤에 두 차가 어디서 얼마로 가고 있을지 보고,
// 그때 모자라는 속도와 차간에 비례해 정한다. 설정한 감속으로는 늦으면 순정이 낼 수 있는 만큼으로 한계를 올린다.
void AdaptiveCruiseController::follow_strength(const AdaptiveCruiseInput &input, Tick *tick) const {
    // 차간과 앞차 속도는 휠 속도 기준, 설정 속도는 클러스터 표시 기준이다(K7은 클러스터가 6.6% 높다)
    const float cluster_kph_per_mps = 3.6f * display_scale_.scale;
    const float ego_mps = std::max(0.0f, input.ego_speed_kph / 3.6f);
    const float own_mps =
        std::max(0.0f, input.cluster_speed_kph + stock_.pull_kph_per_s * kAheadS) / cluster_kph_per_mps;
    const float lead_mps = std::max(0.0f, lead_.speed_mps + lead_.accel_mps2 * kAheadS);
    const float gap_m = lead_.distance_m + (lead_.speed_mps - ego_mps) * kAheadS;
    const float room_m = std::max(kUrgentRoomM, gap_m - params_.standstill_gap_m - kUrgentGapS * own_mps);
    const float closing_mps = std::max(0.0f, own_mps - lead_mps);
    if (closing_mps * closing_mps > 2.0f * kUrgentMps2 * room_m)
        tick->slowdown_limit_kph_per_s = std::max(tick->slowdown_limit_kph_per_s, kFullPullKphPerS);

    const float off_m = gap_m - params_.standstill_gap_m - params_.following_time_s * own_mps;
    const float speed_gain = kSpeedGain * (closing_mps > 0.0f ? kClosingShare : 1.0f);
    const float gap_gain = kGapGain * (off_m < 0.0f ? kNearShare : 1.0f);
    tick->strength_kph_per_s = speed_gain * (lead_mps - own_mps) * cluster_kph_per_mps + gap_gain * off_m * 3.6f;
}

// 실제 설정이 추정보다 이만큼(km/h) 높은 것처럼 차가 움직여 왔다.
float AdaptiveCruiseController::hidden_offset_kph() const {
    return clamp_float(stock_.rest_kph_per_s / kPullPerKph, -kMostHiddenKph, kMostHiddenKph);
}

// 앞차나 모델의 계획을 따를 세기를 내는 설정 속도, 둘 다 없으면 (복원 지연 뒤) 천장. 둘 다 있으면 더 줄이는 쪽이다. 앞차를 막
// 놓쳤으면 더 줄이지 않고 지금 속도를 지킨다.
float AdaptiveCruiseController::target_speed(const AdaptiveCruiseInput &input, Tick *tick) const {
    const Session &s = session_;
    float target_speed_kph = s.commanded_speed_kph;
    if ((tick->lead_valid || road_.slowing) && display_scale_.valid) {
        if (tick->lead_valid) follow_strength(input, tick);
        if (road_.slowing) {
            tick->strength_kph_per_s = std::min(tick->strength_kph_per_s, road_.strength_kph_per_s);
            if (road_.strength_kph_per_s < -kUrgentMps2 * 3.6f * display_scale_.scale)
                tick->slowdown_limit_kph_per_s = std::max(tick->slowdown_limit_kph_per_s, kFullPullKphPerS);
        }
        tick->firm = tick->strength_kph_per_s <= -kFirmKphPerS;
        const float distance_kph = clamp_float(set_distance_kph(tick->strength_kph_per_s),
                                               -limit_distance_kph(tick->slowdown_limit_kph_per_s, tick->step_kph),
                                               limit_distance_kph(params_.max_acceleration_kph_per_s, tick->step_kph));
        target_speed_kph = clamp_float(input.cluster_speed_kph + distance_kph - hidden_offset_kph(),
                                       tick->minimum_kph, s.maximum_speed_kph);
    } else if (tick->lead_gone) {
        target_speed_kph = s.maximum_speed_kph;
        if (road_.returning) target_speed_kph = std::min(target_speed_kph, road_.ceiling_kph);
    } else {
        target_speed_kph = std::min(s.maximum_speed_kph, std::max(target_speed_kph, input.cluster_speed_kph));
    }
    return target_speed_kph;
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
        // 데드밴드는 한 스텝. 더 좁으면 한 번 누른 결과가 다시 밴드 밖으로 나가 SET-/RES+가 번갈아 나온다.
        const float band_kph = tick.step_kph - 0.01f;  // 한 스텝 차이는 반올림 오차가 있어도 누른다
        const float error_kph = target_speed_kph - s.commanded_speed_kph;
        const double since_press_s = input.now_s - s.last_press_s;
        if (std::fabs(error_kph) < band_kph || (error_kph > 0.0f) != s.error_up) {
            s.error_since_s = input.now_s;
            s.error_up = error_kph > 0.0f;
        }
        const float down_kph = limit_distance_kph(tick.slowdown_limit_kph_per_s, tick.step_kph);
        const float up_kph = limit_distance_kph(params_.max_acceleration_kph_per_s, tick.step_kph);
        // 약한 한계에서는 목표가 세 칸까지 벌어지지 않으므로 그만큼 일찍 누른다
        const float start_kph =
            clamp_float((error_kph > 0.0f ? up_kph : down_kph) - tick.step_kph, band_kph, kStartSteps * band_kph);
        const bool start = !tick.lead_valid || tick.firm || std::fabs(error_kph) >= start_kph ||
                           input.now_s - s.error_since_s >= kSmallErrorS;
        // 설정 속도를 지금 속도에서 멀리 둘수록 세게 줄고 는다. 정한 세기만큼만 벌리고, 이미 그만큼 줄거나 늘고 있으면
        // 더 누르지 않는다.
        const float above_kph = s.commanded_speed_kph + hidden_offset_kph() - input.cluster_speed_kph;
        const float accel_kph_per_s = speed_trend_.accel_mps2 * 3.6f;
        const float wanted_kph_per_s = std::max(tick.strength_kph_per_s, -tick.slowdown_limit_kph_per_s);
        const bool too_weak = tick.firm && accel_kph_per_s > wanted_kph_per_s;  // 세게 줄여야 하는데 덜 줄고 있다
        const bool at_floor = s.commanded_speed_kph < tick.minimum_kph + band_kph &&
                              input.cluster_speed_kph > tick.minimum_kph + 2.0f * tick.step_kph &&
                              accel_kph_per_s > wanted_kph_per_s + kTooWeakKphPerS;
        const bool at_limit = above_kph < tick.step_kph - down_kph && stock_.differs_kph_per_s > kTooWeakKphPerS &&
                              tick.lead_valid && input.ego_speed_kph / 3.6f > lead_.speed_mps + kClosingMps;
        const bool extra_set = too_weak && (at_floor || at_limit) && since_press_s >= kExtraIntervalS;
        const bool wants_set = extra_set || (error_kph <= -band_kph && above_kph > -down_kph &&
                                             accel_kph_per_s > -tick.slowdown_limit_kph_per_s);
        // 덜 줄고 있는 동안에는 올리지 않는다: 추정이 실제보다 낮으면 올릴수록 앞차에 다가간다.
        const bool wants_resume = error_kph >= band_kph && !input.brake_touched && !too_weak &&
                                  above_kph < up_kph && accel_kph_per_s < params_.max_acceleration_kph_per_s;
        double interval_s = kPressIntervalS;
        if (s.last_button == 0 || (wants_resume && s.last_button == kCruiseButtonSet)) {
            interval_s = kFirstPressS;
        } else if (wants_resume && above_kph > -tick.step_kph) {
            interval_s = kResumeIntervalS;
        }
        s.command_button = 0;
        if (start && (wants_set || wants_resume) && since_press_s >= interval_s) {
            s.command_button = wants_set ? kCruiseButtonSet : kCruiseButtonResume;
            if (std::fabs(s.commanded_speed_kph - input.cluster_speed_kph) < kAwayKph)
                s.waited_from_s = std::max(s.waited_from_s, input.now_s);
            if (!extra_set) s.commanded_speed_kph += wants_set ? -tick.step_kph : tick.step_kph;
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
    tick.slowdown_limit_kph_per_s = params_.max_deceleration_kph_per_s;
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
    // 가속 페달과 줄이는 중의 RES+는 계획보다 앞선다: 그동안 잊고, 지나면 다시 본다
    if (params_.follow_model_slowdown && session_.valid && tick.speed_valid && cluster_valid &&
        display_scale_.valid && tick.accelerator_released && input.now_s >= session_.road_ignored_until_s) {
        road_.update(input, 3.6f * display_scale_.scale, stock_.pull_kph_per_s, speed_trend_.accel_mps2 * 3.6f,
                     session_.maximum_speed_kph, dt_s);
    } else {
        road_ = RoadFollower{};
    }
    reanchor_after_driver(input, tick);
    correct_estimate(input, tick);
    const float target_speed_kph = target_speed(input, &tick);
    const bool active = params_.enabled && session_.valid && input.cruise_active;
    const int output_button = pace_buttons(input, tick, target_speed_kph, active);

    previous_driver_main_button_ = input.driver_main_button;

    AdaptiveCruiseOutput output;
    output.session_valid = session_.valid && params_.enabled;
    output.active = active;
    output.lead_valid = tick.lead_valid;
    output.road_slowing = road_.slowing;
    output.maximum_speed_kph = session_.maximum_speed_kph;
    output.commanded_speed_kph = session_.commanded_speed_kph;
    output.target_speed_kph = target_speed_kph;
    output.command_button = output_button;
    return output;
}
