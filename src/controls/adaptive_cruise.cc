#include "controls/adaptive_cruise.h"

#include "car/can_frame.h"
#include "common/utils_json.h"
#include "common/utils_math.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {

// 순정 크루즈는 늦게 답하므로, 더 누르지 않으면 이만큼(s) 뒤에 두 차가 어디서 얼마로 가고 있을지를 보고 정한다.
constexpr float kAheadS = 1.8f;
// 앞차를 따르는 식(docs/lead-flow.md의 How it follows). 그때의 속도 차이(1/s)와 차간 오차(1/s²)에 비례해 줄이고 늘린다.
// 다가가고 있거나 원하는 차간보다 가까우면 몇 배로 답하고, 벌어진 것은 kMostCatchUpM까지만 본다: 먼 앞차를 너무 빨리
// 쫓아가지 않는다.
constexpr float kSpeedGain = 0.2f;
constexpr float kFirmSpeedShare = 2.5f;
constexpr float kGapGain = 0.01f;
constexpr float kNearShare = 5.0f;
constexpr float kMostCatchUpM = 30.0f;
// 앞차와 kUrgentGapS의 차간을 지키거나 모델의 계획을 따르는 데 이보다 센 감속(m/s²)이 들면, 설정한 감속 한계를 넘겨 순정이 낼
// 수 있는 만큼(km/h/s) 줄인다.
constexpr float kUrgentMps2 = 0.55f;
constexpr float kUrgentGapS = 1.0f;
constexpr float kUrgentRoomM = 1.5f;
constexpr float kHardestKphPerS = 4.3f;
// 앞차 속도의 필터(s). 느려지는 것은 빨리, 빨라지는 것은 천천히 따라간다: 측정이 1초 안에서 0.8 m/s씩 흔들린다.
constexpr float kLeadSlowerTauS = 0.2f;
constexpr float kLeadFasterTauS = 0.8f;
constexpr float kLeadAccelTauS = 0.3f;
// 카메라로 본 상대속도는 이만큼(s) 전의 우리 속도에 대한 것이다. 지금 속도를 더하면 우리가 줄일 때 앞차도 느려진 것으로 보여
// 더 줄이고, 올릴 때는 더 올린다.
constexpr float kLeadLateS = 0.4f;
// 이보다 먼 앞차는 이만큼 보여야 앞차로 친다(kLeadHoldS 안의 끊김은 이어진 것으로 본다). 먼 곳의 인식은 거의 다 1초
// 안에 사라지는데, 그때마다 줄이거나 되돌리기를 처음부터 다시 세면 줄인 속도에 머문다(docs/lead-flow.md의 Coming back
// to the driver's speed).
constexpr float kNearLeadM = 60.0f;
constexpr double kLeadConfirmS = 1.5;
constexpr float kLeadHoldS = 0.6f;  // 끊긴 앞차를 있는 것으로 보는 시간
constexpr double kSeenNowS = 0.15;  // 카메라 프레임 셋
// 앞차가 사라진 뒤 천장으로 돌아가기까지. 그동안은 누르지 않는다. 우리보다 이만큼(m/s) 넘게 느린 앞차였으면 더 기다린다: 인식은
// 1초쯤 끊겼다가 돌아오는 일이 있고, 그사이 RES+ 하나만 세여도 순정이 줄이기를 그만둔다.
constexpr float kLeadRestoreDelayS = 1.0f;
constexpr float kSlowLeadRestoreDelayS = 2.0f;
constexpr float kSlowLeadMps = 1.0f;
// 모델이 계획한 속도를 따라 줄이는 식(docs/lead-flow.md의 Slowing for the road). kAheadS 뒤의 차가 계획한 자리에서
// 계획한 속도가 되는 데 드는 감속이 kRoadNeedKphPerS를 넘으면 줄이기 시작하고, 그 절반 아래로 kRoadQuietS 동안 내려가 있으면
// 그만둔다. 커브 안에서는 모델이 속도를 올리려 할 때까지 지킨다.
constexpr float kRoadNeedKphPerS = 1.5f;
constexpr float kRoadAgainShare = 1.5f;  // 돌아가는 중에 까닭 없이 다시 줄이려면 그 몇 배여야 하나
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
// 앞차를 따르는 동안에는 길이 굽었거나, 모델이 10초 뒤에 앞차보다 이만큼(km/h) 넘게 느리려 할 때만 계획을 따른다: 그보다
// 작으면 앞차 때문에 줄이려는 것이고, 그것은 앞차를 따르는 식이 더 잘 안다.
constexpr float kRoadBelowLeadKph = 20.0f;
// 줄이는 중에 운전자가 RES+를 누르면 이만큼 계획을 보지 않는다.
constexpr double kRoadRefusedS = 10.0;
// 버튼 한 번을 이어 보내는 틱 수. 순정은 버튼이 40 ms(CLU11 두 프레임) 눌려 있어야 한 번으로 세고, 길면 도중에 끊겨 두
// 번으로 셀 수 있다. 틱마다 pandad가 되풀이해 보낸다(kCanFrameRepeat).
constexpr int kButtonPulseFrames = 4;
// 버튼 사이의 간격(s). 순정은 0.2초마다 누른 것도 모두 센다(2026-12-31 운전자 시험). 크루즈가 걸린 뒤 첫 버튼은 더 기다린다.
constexpr double kPressIntervalS = 0.2;
constexpr double kFirstPressS = 1.0;
// 버튼은 설정 속도가 바라는 자리에서 이만큼(km/h) 넘게 떨어져 있을 때 누른다. 앞차를 따를 때는 측정이 흔들려 더 멀어야 하는데,
// 줄이는 쪽은 늦으면 안 되므로 올리는 쪽보다 먼저 누른다. 방금 누른 것을 kTurnBackS 안에 되돌리려면 kTurnBackKph만큼 더 멀어야
// 한다.
constexpr float kOffKph = 1.05f;
constexpr float kOffSlowerKph = 2.0f;
constexpr float kOffFasterKph = 3.5f;
constexpr float kOffShare = 0.7f;  // 약하게 줄이고 올리는 설정이면 가장 셀 때 벌릴 거리의 이만큼까지
constexpr double kTurnBackS = 3.0;
constexpr float kTurnBackKph = 2.0f;
// 누르면 이만큼(km/h)은 가까워져야 한다: 반대쪽으로 가던 차에서 누르면 설정이 지금 속도로 뛴다(stock_set_after).
constexpr float kLeastGainKph = 0.05f;
// 앞차나 모델의 계획을 따라 줄이는 것이 아니면, 누른 것이 모두 세였을 때의 설정이 바라는 자리를 kSpareSteps칸 넘게 지난 뒤에는 한
// 번씩만, kTryAgainS부터 두 배씩 기다리며 다시 누른다: 힘이 모자란 차는 버튼이 안 세인 차와 똑같아 보이고, 누를수록 실제 설정만
// 멀어진다. 누르는 쪽을 가로막는 비탈(RES+면 오르막, SET-면 내리막)에서는 비탈이 끝나면 그 설정으로 달려 나가므로 덜 벌리고,
// 다시 누르는 것도 kMostExtraOnSlope번까지다.
constexpr float kSpareSteps = 12.0f;
constexpr float kSpareStepsOnSlope = 2.0f;
constexpr int kMostExtraOnSlope = 12;
constexpr double kTryAgainS = 3.0;
constexpr double kTryAgainMostS = 20.0;
// 차가 바라는 가감속에 이만큼까지 따라오거나, 거의 멎은 차에서 다시 눌러 본 뒤 반 칸 움직이면, 움직임으로 짐작한 설정을 믿고
// 거기서 다시 센다.
constexpr float kAnsweredKphPerS = 0.2f;
constexpr float kAnsweredShare = 0.7f;
constexpr float kAtRestKphPerS = 0.3f;
// 이보다 세게(km/h/s) 줄여야 하면 RES+는 누르지 않는다: 하나만 세여도 순정이 줄이기를 그만둔다.
constexpr float kFirmKphPerS = -0.5f;
// 가속 페달을 뗀 뒤 첫 버튼까지. 모델의 계획을 따를 때 RES+는 더 기다린다: 페달을 밟는 동안 잊은 계획이 다시 서기 전에 속도를
// 올리지 않는다.
constexpr double kAcceleratorReleaseDelayS = 0.5;
constexpr double kResumeAfterPedalS = 2.0;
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
// 차의 움직임으로 설정 속도를 읽는 것은 가속 페달을 이만큼 뗀 뒤다: 페달로 달리는 속도는 설정 속도가 아니다.
constexpr double kPedalFreeS = 3.0;
// 가속이 이보다 작고 클러스터 속도가 이 폭 안에 이만큼 머물면 순정 크루즈가 설정 속도를 붙잡고 있는 것이다. 운전자만
// 누른 27분에서 이렇게 멎은 속도의 98 %가 설정 속도와 1.8 km/h 안이었다(docs/lead-flow.md의 How the stock cruise
// answers).
constexpr float kStillAccelMps2 = 0.12f;
constexpr float kHoldingSteadyKph = 1.0f;
constexpr double kHoldingSteadyS = 4.0;
constexpr float kHoldingErrorKph = 1.5f;
constexpr float kConfirmedKph = 1.0f;  // 추정에서 이 안에 멎어 있으면 추정이 맞다
// 추정 쪽으로 아직 이만큼(m/s²) 움직이고 있으면 멎은 것이 아니다: 설정보다 조금 빠른 차는 타력으로 천천히 내려온다.
constexpr float kMovingMps2 = 0.04f;
// 크루즈가 막 걸리면 차가 잠깐 처졌다가 설정으로 돌아온다. 그동안의 움직임으로는 설정 속도를 읽지 않는다.
constexpr double kEngageDipS = 2.5;
// 노면 기울기(중력 성분, m/s²)가 이보다 크면 멎은 속도를 이만큼 더 오래 본 뒤에 믿는다: 순정이 못 버티는 것이면 그사이
// 속도가 흘러간다.
constexpr float kFlatRoadMps2 = 0.35f;
constexpr double kLongSteadyS = 10.0;
constexpr double kSpeedTrendTauS = 1.0;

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
    set_speed.reset(speed_kph);
    counted_kph = speed_kph;
    against_motion = false;
    maximum_speed_kph = button == kCruiseButtonResume ? std::max(maximum_speed_kph, speed_kph) : speed_kph;
}

void AdaptiveCruiseController::Session::settle_press() {
    if (!against_motion) return;
    against_motion = false;
    const float set_kph = set_speed.set_kph();
    maximum_speed_kph = reanchor_button == kCruiseButtonResume ? std::max(maximum_speed_kph, set_kph)
                                                               : std::min(maximum_speed_kph, set_kph);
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

void AdaptiveCruiseController::LeadFilter::update(const AdaptiveCruiseInput &input, float own_accel_mps2) {
    if (!input.vision_lead_updated || !valid_vision_lead(input) || !std::isfinite(input.ego_speed_kph)) return;

    const bool reacquired = last_valid_s < 0.0 || input.now_s - last_valid_s > kLeadHoldS;
    const float own_speed_then_mps = std::max(0.0f, input.ego_speed_kph / 3.6f) - own_accel_mps2 * kLeadLateS;
    const float seen_speed_mps = std::max(0.0f, own_speed_then_mps + input.vision_lead_relative_speed_mps);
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

void AdaptiveCruiseController::RoadFollower::update(const AdaptiveCruiseInput &input, float cluster_kph_per_mps,
                                                    float change_kph, float accel_kph_per_s, float maximum_kph,
                                                    double dt_s) {
    const RoadPlan &plan = input.road;
    const float cluster_kph = input.cluster_speed_kph;
    const float ego_mps = std::max(0.0f, input.ego_speed_kph / 3.6f);
    // 줄이는 만큼만 내다본다: 올리는 중에 빨라질 속도와 견주면, 대개 지금 속도를 지키려는 모델이 늘 줄이려는 것으로 읽힌다
    const float own_kph = std::max(0.0f, cluster_kph + std::min(0.0f, change_kph));
    float need = 0.0f, top = 0.0f, end = 0.0f;
    bend = false;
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
    const float enough = returning && !bend && !steep ? kRoadAgainShare * kRoadNeedKphPerS : kRoadNeedKphPerS;
    if (need_kph_per_s < share * slowing_kph_per_s - enough && !slowing) {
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
    if (quiet_s > 0.0f) hold_kph = cluster_kph;
    ceiling_kph =
        std::max(hold_kph, cluster_kph + top_kph + kRoadReturnAheadKph + kRoadReturnKphPerS * (quiet_s - kRoadQuietS));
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
    bool may_resume = false;  // 속도를 올려도 된다: 가속 페달을 뗀 지 충분히 지났고 브레이크에 발이 닿지 않았다
    double held_s = 0.0;      // 크루즈가 지금 속도에 멎어 있은 시간
    bool holding = false;     // 설정 속도를 붙잡고 있다(kHoldingSteadyS)
    bool lead_valid = false;  // 앞차를 따른다
    bool lead_gone = false;   // 앞차가 없다(복원 지연도 지났고, 느린 차가 멀리 보이지도 않는다)
    // 비탈이다. 평지에서 천장을 붙잡은 뒤 아무도 누르지 않았으므로, 지금 속도가 어긋난 것은 비탈 탓이다.
    bool slope_explains = false;
    bool held_back = false;                 // 앞차나 모델의 계획이 천장까지 가지 못하게 한다
    float target_kph = 0.0f;                // 두려는 설정 속도
    float slowdown_limit_kph_per_s = 0.0f;  // 가장 세게 줄이는 정도
    float accel_kph_per_s = 0.0f;           // 클러스터 척도로 본 실제 가감속(1초 필터)
    SetSpeedStep set_step() const { return {step_kph, minimum_kph}; }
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

// 세션 안에서 운전자가 버튼을 만지면 뗀 뒤 kDriverSettleS까지 자동 명령을 쉰다. 누른 만큼은 바로 센다. 페달로 달리며(뗀 지
// kPedalFreeS 안에) 누른 SET-는 지금 속도다. SET-의 천장은 우리가 앞차 때문에 낮춰 둔 설정이 아니라 지금 속도에서 한 칸
// 아래다. 차가 반대쪽으로 가고 있을 때 누른 것이 어디서 세였는지는 쉬는 동안의 움직임으로 안다(settle_after_driver).
void AdaptiveCruiseController::track_driver_adjustment(const AdaptiveCruiseInput &input, Tick *tick) {
    Session &s = session_;
    const int button = input.driver_button;
    const bool pressed =
        button != previous_driver_button_ && (button == kCruiseButtonSet || button == kCruiseButtonResume);
    previous_driver_button_ = button;
    if (pressed && s.valid) {
        s.settle_press();  // 바로 앞에 눌린 것부터
        s.extra_presses = 0;
        const float cluster_kph = input.cluster_speed_kph, set_kph = s.set_speed.set_kph();
        if (button == kCruiseButtonSet && !tick->pedal_free) {
            s.driver_set(button, std::max(tick->minimum_kph, cluster_kph));
        } else if (button == kCruiseButtonSet) {
            const float steps = std::round(std::max(0.0f, cluster_kph - set_kph) / tick->step_kph);
            const float going_kph = std::min(s.maximum_speed_kph, set_kph + steps * tick->step_kph);
            s.maximum_speed_kph = std::max(tick->minimum_kph, going_kph - tick->step_kph);
            s.against_motion = set_kph > cluster_kph + tick->step_kph;
        } else {
            s.maximum_speed_kph = std::max(s.maximum_speed_kph, set_kph + tick->step_kph);
            s.against_motion = set_kph < cluster_kph - tick->step_kph;
        }
        if (button != kCruiseButtonSet || tick->pedal_free) {
            s.set_speed.press(button, cluster_kph, tick->set_step(), true);
            s.counted_kph = stock_set_after(button, s.counted_kph, cluster_kph, tick->set_step());
        }
        s.pressed_kph = cluster_kph;
        // 줄어든 것이 느껴진 뒤의 RES+는 계획을 마다하는 것이고, 돌아가는 중의 RES+는 더 빨리 가자는 것이다
        if (button == kCruiseButtonSet) s.road_ignored_until_s = -1.0;
        if (button == kCruiseButtonResume && road_.slowing && cluster_kph < road_.start_kph - tick->step_kph)
            s.road_ignored_until_s = input.now_s + kRoadRefusedS;
        if (button == kCruiseButtonResume) road_.returning = false;
    } else if (pressed) {
        engaging_button_ = button;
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
    const bool held =
        down ? speed_kph < s.pressed_kph - kHeldButtonKph
             : speed_kph > s.pressed_kph + kHeldButtonKph && speed_kph > s.set_speed.set_kph() && tick.pedal_free;
    if (held) s.driver_set(s.reanchor_button, std::max(tick.minimum_kph, speed_kph));
}

// 세션은 크루즈가 걸리면 연다. SET으로 걸었으면 그때 속도가 천장이자 설정이다. RES로 다시 걸었으면 순정이 마지막
// 설정으로 돌아가므로 지난 세션을 이어간다. 무엇으로 걸렸는지는 걸린 뒤에 본다: 순정은 30 km/h 아래에서 누른 SET을 무시하고
// 설정을 그대로 두므로, 그 SET에 지난 세션을 잊으면 다음 RES에서 설정을 30으로 잘못 안다. 버튼 없이 다시 걸린 것은 신호가 잠깐
// 끊긴 것이라 이어간다.
void AdaptiveCruiseController::begin_session_if_ready(const AdaptiveCruiseInput &input, const Tick &tick) {
    if (input.cruise_active && !tick.driver_main_pressed && !session_.valid &&
        valid_set_speed(input.driver_set_speed_kph)) {
        session_ = engaging_button_ == kCruiseButtonSet ? Session{} : previous_session_;
        engaging_button_ = 0;
        if (!session_.valid)
            session_.driver_set(kCruiseButtonSet, std::max(tick.minimum_kph, input.driver_set_speed_kph));
        session_.valid = true;
        session_.pressed_kph = -1.0f;
        session_.last_button = 0;
        session_.engaged_s = session_.last_press_s = input.now_s;
        session_.waited_from_s = input.now_s + kEngageDipS;
    }
}

// 운전자가 만진 뒤 그 설정을 차의 움직임에서 읽는다. 차가 반대쪽으로 가고 있을 때 누른 것은 쉬는 동안 차가 간 쪽이 답이다:
// 설정에서 한 칸이었을 수도, 그때 속도에서 한 칸이었을 수도 있다. 크루즈가 새 설정을 붙잡으면 센 값을 실측으로 바꾼다. SET-
// 뒤에 센 값보다 빠르게 정착한 것은 내리막이라 센 값을 둔다. RES+는 천장을 낮추지 않는다: 앞차로 줄어든 속도에서 더 빨리
// 가자는 뜻이다. 천장이 걸린 일이라 평지에서 멎은 속도로만 바꾼다.
void AdaptiveCruiseController::settle_after_driver(const AdaptiveCruiseInput &input, const Tick &tick) {
    Session &s = session_;
    if (!s.valid || s.reanchor_button == 0) return;
    if (!tick.driver_adjusting) s.settle_press();
    const float set_kph = s.set_speed.set_kph();
    const bool up = s.reanchor_button == kCruiseButtonResume;
    if (!tick.holding || std::fabs(speed_trend_.grade_mps2) > kFlatRoadMps2) return;
    const float speed_kph = std::max(tick.minimum_kph, input.cluster_speed_kph);
    if (std::fabs(speed_kph - set_kph) > kHoldingErrorKph && (up || speed_kph < set_kph)) {
        if (tick.held_s < kLongSteadyS) return;  // 새 설정을 지나쳤다가 돌아오는 꼭대기일 수 있다
        s.driver_set(s.reanchor_button, speed_kph);
    }
    s.reanchor_button = 0;
}

// 앞차를 따라 줄이고 늘릴 세기. 더 누르지 않으면 kAheadS 뒤에 두 차가 어디서 얼마로 가고 있을지 보고, 그때 모자라는 속도와
// 차간에 비례해 정한다. 설정한 감속으로는 늦으면 순정이 낼 수 있는 만큼으로 한계를 올린다.
float AdaptiveCruiseController::follow_strength(const AdaptiveCruiseInput &input, Tick *tick) const {
    // 차간과 앞차 속도는 휠 속도 기준, 설정 속도는 클러스터 표시 기준이다(K7은 클러스터가 6.6% 높다)
    const float cluster_kph_per_mps = 3.6f * display_scale_.scale;
    const float ego_mps = std::max(0.0f, input.ego_speed_kph / 3.6f);
    const float change_kph = session_.set_speed.speed_change_kph(input.cluster_speed_kph, kAheadS);
    const float own_mps = std::max(0.0f, input.cluster_speed_kph + change_kph) / cluster_kph_per_mps;
    const float lead_mps = std::max(0.0f, lead_.speed_mps + lead_.accel_mps2 * kAheadS);
    const float gap_m = lead_.distance_m + 0.5f * (lead_.speed_mps + lead_mps - ego_mps - own_mps) * kAheadS;
    const float room_m = std::max(kUrgentRoomM, gap_m - params_.standstill_gap_m - kUrgentGapS * own_mps);
    const float closing_mps = std::max(0.0f, own_mps - lead_mps);
    // 앞차가 줄이고 있으면 그만큼이 더 든다
    const float needed_mps2 = closing_mps * closing_mps / (2.0f * room_m) + std::max(0.0f, -lead_.accel_mps2);
    if (closing_mps > 0.0f && needed_mps2 > kUrgentMps2)
        tick->slowdown_limit_kph_per_s = std::max(tick->slowdown_limit_kph_per_s, kHardestKphPerS);

    const float off_m = gap_m - params_.standstill_gap_m - params_.following_time_s * own_mps;
    const float gap_mps2 = kGapGain * (off_m < 0.0f ? kNearShare * off_m : std::min(off_m, kMostCatchUpM));
    const float speed_gain = kSpeedGain * (closing_mps > 0.0f || off_m < 0.0f ? kFirmSpeedShare : 1.0f);
    float strength_mps2 = speed_gain * (lead_mps - own_mps) + gap_mps2;
    // 원하는 차간보다 멀면, 앞차의 속도로 그 차간에 닿는 데 드는 감속까지만 줄인다: 먼 앞차의 속도는 몇 초씩 20 km/h까지
    // 틀리는데, 속도 차이에 비례해 답하면 그때마다 헛되이 줄인다
    if (off_m > 0.0f && closing_mps > 0.0f)
        strength_mps2 = std::max(strength_mps2, -closing_mps * closing_mps / (2.0f * std::max(0.1f, off_m)));
    return strength_mps2 * cluster_kph_per_mps;
}

// 순정이 kAheadS 뒤에 내 주었으면 하는 가감속과, 그때도 넘지 않을 설정 속도. 앞차를 따르는 세기와 모델의 계획을 따르는 세기
// 가운데 낮은 것이고, 둘 다 없으면 천장까지 설정한 가속으로 올린다.
SetSpeedGoal AdaptiveCruiseController::wanted_strength(const AdaptiveCruiseInput &input, Tick *tick) const {
    const Session &s = session_;
    SetSpeedGoal goal{params_.max_acceleration_kph_per_s, kAheadS, s.maximum_speed_kph};
    if (!tick->lead_valid && !road_.slowing && road_.returning)
        goal.most_kph = std::min(goal.most_kph, road_.ceiling_kph);
    if (display_scale_.valid) {
        if (tick->lead_valid) goal.kph_per_s = std::min(goal.kph_per_s, follow_strength(input, tick));
        const float lead_kph = lead_.speed_mps * 3.6f * display_scale_.scale;
        const bool for_the_lead =
            tick->lead_valid && !road_.bend && input.cluster_speed_kph + road_.end_kph > lead_kph - kRoadBelowLeadKph;
        if (road_.slowing && !for_the_lead) {
            goal.kph_per_s = std::min(goal.kph_per_s, road_.strength_kph_per_s);
            if (road_.strength_kph_per_s < -kUrgentMps2 * 3.6f * display_scale_.scale)
                tick->slowdown_limit_kph_per_s = std::max(tick->slowdown_limit_kph_per_s, kHardestKphPerS);
        }
    }
    goal.kph_per_s = std::max(goal.kph_per_s, -tick->slowdown_limit_kph_per_s);
    tick->target_kph = s.set_speed.needed_kph(input.cluster_speed_kph, goal, tick->set_step());
    tick->held_back = (tick->lead_valid || road_.slowing) && tick->target_kph < goal.most_kph - 0.5f * tick->step_kph;
    return goal;
}

// 명령 게이트와 버튼 펄스. 척도를 모르면 두 척도를 비교할 수 없으므로 아예 명령하지 않는다. 돌려주는 값이 이 틱에 보낼 버튼.
int AdaptiveCruiseController::pace_buttons(const AdaptiveCruiseInput &input, const Tick &tick, const SetSpeedGoal &goal,
                                           bool active) {
    Session &s = session_;
    const bool command_allowed = active && tick.speed_valid && std::isfinite(input.cluster_speed_kph) &&
                                 display_scale_.valid && input.controls_ready && !input.brake_pressed &&
                                 tick.accelerator_released && !tick.driver_adjusting;
    if (!command_allowed) {
        s.command_button = 0;
        s.command_frames_remaining = 0;
        return 0;
    }
    if (s.command_frames_remaining > 0) {
        --s.command_frames_remaining;
        return s.command_button;
    }

    const double since_press_s = input.now_s - s.last_press_s;
    const bool free = !tick.lead_valid && !road_.slowing;
    float off_kph = s.set_speed.off_kph(input.cluster_speed_kph, goal);
    // 앞차도 계획도 없으면 설정을 천장 아래로 내리지 않는다: 순정은 천장에 둔 설정을 2 km/h쯤 지나쳤다가 스스로 돌아온다
    if (free && off_kph < 0.0f) off_kph = std::min(0.0f, goal.most_kph - s.set_speed.set_kph());
    const int wanted_button = off_kph > 0.0f ? kCruiseButtonResume : kCruiseButtonSet;
    // 천장까지 갈 수 있고 한동안 누르지 않았으면 앞차가 있어도 마저 맞춘다
    const bool wait_for_more = tick.lead_valid && (tick.held_back || since_press_s < kTurnBackS);
    float enough_kph = kOffKph;
    // 천장에 다 오기 전에는 마지막 한 칸을 남겨 둔다: 그동안 쌓인 힘으로 천장을 지나친다
    if (free && off_kph > 0.0f && input.cluster_speed_kph < goal.most_kph - 2.0f * tick.step_kph)
        enough_kph += tick.step_kph;
    if (wait_for_more) {
        const bool faster = off_kph > 0.0f;
        const float strongest = faster ? params_.max_acceleration_kph_per_s : -tick.slowdown_limit_kph_per_s;
        enough_kph =
            std::min(faster ? kOffFasterKph : kOffSlowerKph, kOffShare * std::fabs(stock_distance_kph(strongest)));
    }
    if (s.last_button != 0 && s.last_button != wanted_button && since_press_s < kTurnBackS) enough_kph += kTurnBackKph;
    const bool allowed = wanted_button == kCruiseButtonSet || (goal.kph_per_s > kFirmKphPerS && tick.may_resume);
    const bool nearer =
        s.set_speed.gain_kph(wanted_button, input.cluster_speed_kph, goal, tick.set_step()) > kLeastGainKph;
    const int button = allowed && nearer && std::fabs(off_kph) > enough_kph ? wanted_button : 0;
    const bool just_lost = free && !tick.lead_gone;
    const double interval_s = s.last_button == 0 ? kFirstPressS : kPressIntervalS;
    s.command_button = 0;
    if (button == 0 || since_press_s < interval_s || just_lost || tick.slope_explains) return 0;
    const bool must_slow = button == kCruiseButtonSet && tick.held_back;
    const float way = button == kCruiseButtonResume ? 1.0f : -1.0f;
    const bool slope = way * speed_trend_.grade_mps2 > kFlatRoadMps2;
    const float spare_kph = (slope ? kSpareStepsOnSlope : kSpareSteps) * tick.step_kph;
    if (must_slow || way * (s.counted_kph - tick.target_kph) <= spare_kph) {
        s.extra_presses = 0;
    } else {
        const double again_s = std::min(kTryAgainMostS, std::ldexp(kTryAgainS, s.extra_presses));
        if (since_press_s < again_s || (slope && s.extra_presses >= kMostExtraOnSlope)) return 0;
        ++s.extra_presses;
        const bool at_rest = !slope && std::fabs(tick.accel_kph_per_s) < kAtRestKphPerS;
        s.tried_kph = at_rest ? input.cluster_speed_kph : std::numeric_limits<float>::quiet_NaN();
    }
    s.set_speed.press(button, input.cluster_speed_kph, tick.set_step(), false);
    s.counted_kph = stock_set_after(button, s.counted_kph, input.cluster_speed_kph, tick.set_step());
    s.command_button = s.last_button = button;
    s.command_frames_remaining = kButtonPulseFrames - 1;
    s.last_press_s = input.now_s;
    s.waited_from_s = std::max(s.waited_from_s, input.now_s);
    s.reanchor_button = 0;  // 이제부터의 속도는 운전자가 맞춘 것이 아니다
    return button;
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
    tick.may_resume = !input.brake_touched && (!params_.follow_model_slowdown || pedal_free_s >= kResumeAfterPedalS);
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
    const double steady_s = flat ? kHoldingSteadyS : kLongSteadyS;
    const bool nearing = std::fabs(speed_trend_.accel_mps2) > kMovingMps2 &&
                         (speed_trend_.accel_mps2 > 0.0f) == (session_.set_speed.set_kph() > input.cluster_speed_kph);
    if (input.cruise_active && tick.pedal_free && !nearing)
        tick.held_s = std::min(cluster_held_s, input.now_s - session_.waited_from_s);
    tick.holding = tick.held_s >= steady_s;
    lead_.update(input, speed_trend_.accel_mps2);
    const double lead_age_s =
        lead_.confirmed_s < 0.0 ? std::numeric_limits<double>::infinity() : input.now_s - lead_.confirmed_s;
    tick.lead_valid = session_.valid && tick.speed_valid && lead_age_s >= 0.0 && lead_age_s <= kLeadHoldS;
    const bool slow_lead = lead_.speed_mps < input.ego_speed_kph / 3.6f - kSlowLeadMps;
    // 아직 앞차로 치지 않은 먼 차라도 지금 보이고 우리보다 느리면 올리지 않는다
    const bool slow_ahead = slow_lead && lead_.last_valid_s >= 0.0 && input.now_s - lead_.last_valid_s <= kSeenNowS;
    tick.lead_gone = !slow_ahead && lead_age_s >= (slow_lead ? kSlowLeadRestoreDelayS : kLeadRestoreDelayS);
    // 순정의 답은 클러스터 표시 속도의 척도다. 크루즈가 막 걸렸거나 운전자가 페달·버튼을 쓰는 동안은 그 답을 알 수 없어, 그 뒤
    // 지금 가감속에서 다시 견준다. 운전자가 만진 뒤 새 설정을 붙잡기 전에는 앞차나 계획을 따를 때만 견준다: 길게 누른 것을
    // 안 세인 버튼으로 읽어 되돌리지 않는다.
    const float cluster_kph_per_mps = 3.6f * display_scale_.scale;
    const float accel_kph_per_s = tick.accel_kph_per_s = speed_trend_.accel_mps2 * cluster_kph_per_mps;
    if (tick.holding && flat && std::fabs(speed_trend_.accel_mps2) <= kMovingMps2 &&
        std::fabs(input.cluster_speed_kph - session_.set_speed.set_kph()) <= kConfirmedKph &&
        session_.set_speed.set_kph() > session_.maximum_speed_kph - tick.step_kph)
        session_.confirmed_s = input.now_s;
    tick.slope_explains = !flat && session_.confirmed_s > session_.last_press_s && !tick.lead_valid && !road_.slowing;
    // 운전자의 RES+로 갈 수 있는 것보다 빨라졌으면 실제 설정이 짐작보다 높았던 것이다: 그 속도를 운전자의 것으로 읽지 않는다
    if (session_.reanchor_button == kCruiseButtonResume && !tick.driver_adjusting && tick.pedal_free &&
        input.cluster_speed_kph > session_.maximum_speed_kph + 2.0f * tick.step_kph)
        session_.reanchor_button = 0;
    const bool settling = tick.slope_explains || (session_.reanchor_button != 0 && !session_.against_motion &&
                                                  !tick.lead_valid && !road_.slowing);
    if (session_.valid && input.cruise_active && tick.pedal_free && input.driver_button == 0 && dt_s > 0.0 &&
        !settling && tick.speed_valid && cluster_valid && input.now_s - session_.engaged_s >= kEngageDipS) {
        session_.set_speed.update(input.cluster_speed_kph, accel_kph_per_s,
                                  speed_trend_.grade_mps2 * cluster_kph_per_mps, tick.set_step(), dt_s);
    } else {
        session_.set_speed.restart(accel_kph_per_s);
    }
    // 가속 페달과 줄이는 중의 RES+는 계획보다 앞선다: 그동안 잊고, 지나면 다시 본다
    if (params_.follow_model_slowdown && session_.valid && tick.speed_valid && cluster_valid && display_scale_.valid &&
        tick.accelerator_released && input.now_s >= session_.road_ignored_until_s) {
        road_.update(input, cluster_kph_per_mps, session_.set_speed.speed_change_kph(input.cluster_speed_kph, kAheadS),
                     accel_kph_per_s, session_.maximum_speed_kph, dt_s);
    } else {
        road_ = RoadFollower{};
    }
    settle_after_driver(input, tick);
    const SetSpeedGoal goal = wanted_strength(input, &tick);
    // 차가 바라는 만큼 따라오거나 멎은 차에서 다시 눌러 본 것에 움직였으면, 버튼이 세이고 힘도 모자라지 않는 것이다
    const float way = goal.kph_per_s > 0.0f ? 1.0f : -1.0f, want = way * goal.kph_per_s;
    const bool moved_off = way * (input.cluster_speed_kph - session_.tried_kph) > 0.5f * tick.step_kph;
    if (moved_off || way * accel_kph_per_s >= std::min(kAnsweredShare * want, want - kAnsweredKphPerS)) {
        session_.counted_kph = session_.set_speed.set_kph();
        session_.tried_kph = std::numeric_limits<float>::quiet_NaN();
    }
    const bool active = params_.enabled && session_.valid && input.cruise_active;
    const int output_button = pace_buttons(input, tick, goal, active);

    previous_driver_main_button_ = input.driver_main_button;

    AdaptiveCruiseOutput output;
    output.session_valid = session_.valid && params_.enabled;
    output.active = active;
    output.lead_valid = tick.lead_valid;
    output.road_slowing = road_.slowing;
    output.maximum_speed_kph = session_.maximum_speed_kph;
    output.commanded_speed_kph = session_.set_speed.set_kph();
    output.target_speed_kph = tick.target_kph;
    output.command_button = output_button;
    return output;
}
