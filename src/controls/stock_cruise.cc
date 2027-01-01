#include "controls/stock_cruise.h"

#include "car/can_frame.h"
#include "common/utils_math.h"

#include <algorithm>
#include <cmath>

namespace {

// 설정이 지금 속도보다 1 km/h 위면 초당 0.2, 아래면 0.35 km/h씩 움직이고, 차이가 커지면 초당 6.0과 4.7에서 멈춘다. 설정보다
// kCoastKph까지 빠른 것은 내버려 둔다. 힘은 1.7초 늦게 따라가고, 노면 기울기는 그만큼보다 조금(kSlopeShare) 더 메운다.
// 2026-12-31~2027-01-01의 다섯 주행 39분에 맞춘 값이다.
constexpr float kPullUpPerKph = 0.2f;
constexpr float kPullDownPerKph = 0.35f;
constexpr float kFullPullUp = 6.0f;
constexpr float kFullPullDown = 4.7f;
constexpr float kCoastKph = 0.7f;
constexpr float kPullTauS = 1.7f;
constexpr float kSlopeShare = 0.2f;
constexpr float kSeenTauS = 1.0f;  // SpeedTrend의 필터와 같다

// 차가 설정보다 한 칸 넘게 빠르면 RES+는, 느리면 SET-는 설정이 아니라 지금 속도에서 한 칸을 센다(우리 버튼 34번). 그래도
// 설정에서 센 것일 몫을 남겨 둔다: 운전자가 그런 때 누른 기록이 없고, 다른 차는 다를 수 있다.
constexpr float kFromSetShare = 0.3f;

// 실제와 이만큼(km/h/s) 다르면 1초에 e^-0.5배로 가벼워지고, 아무리 달라도 초당 e^-6배까지다: 변속처럼 잠깐 다른 것에 맞는
// 갈래를 버리지 않는다. 비탈에서는 중력이 설명하는 쪽을 이 몫만큼 봐준다.
constexpr float kPlainErrorKphPerS = 0.45f;
constexpr float kMostErrorSquared = 12.0f;
constexpr float kDownhillShare = 0.25f;
constexpr float kUphillShare = 0.5f;
// 0.5초마다, 지금 가감속이 말하는 설정 속도와 양옆 한 칸이 적어도 이 무게(옆은 절반)를 갖게 한다: 두 번 세인 버튼, 길게 누른
// 것, 모형과 다른 차를 따라잡는다.
constexpr double kDoubtEveryS = 0.5;
constexpr float kDoubtShare = 0.03f;

constexpr float kSameSetKph = 0.75f;      // 이보다 가까운 갈래는 하나로 합친다
constexpr float kLeastWeight = 0.002f;    // 이보다 가벼운 갈래는 버린다
constexpr float kTooWeakShare = 1.6f;     // 줄여야 할 때 덜 줄이는 것을 이만큼 무겁게 센다
constexpr float kSlowingKphPerS = -0.5f;  // 이보다 세게 줄이려 할 때다

// 버튼 하나가 세인 뒤의 설정 속도
float pressed(int button, float set_kph, float speed_kph, bool from_set, const SetSpeedStep &step) {
    const bool up = button == kCruiseButtonResume;
    const float beyond_kph = up ? speed_kph - set_kph : set_kph - speed_kph;  // 버튼 반대쪽으로 떨어진 거리
    if (!from_set && beyond_kph > step.step_kph) set_kph = speed_kph;
    return up ? set_kph + step.step_kph : std::max(step.minimum_kph, set_kph - step.step_kph);
}

// 이 설정 속도에서 버튼이 세이면 순정이 낼 가감속이 wanted와 다를 만큼
float miss(float set_kph, int button, float speed_kph, float wanted_kph_per_s, const SetSpeedStep &step) {
    const auto off = [&](float kph) {
        const float over = stock_pull_kph_per_s(kph - speed_kph) - wanted_kph_per_s;
        return over > 0.0f && wanted_kph_per_s < kSlowingKphPerS ? kTooWeakShare * over : std::fabs(over);
    };
    if (button == 0) return off(set_kph);
    return (1.0f - kFromSetShare) * off(pressed(button, set_kph, speed_kph, false, step)) +
           kFromSetShare * off(pressed(button, set_kph, speed_kph, true, step));
}

}  // namespace

float stock_pull_kph_per_s(float distance_kph) {
    if (distance_kph >= 0.0f) return kFullPullUp * std::tanh(kPullUpPerKph * distance_kph / kFullPullUp);
    return kFullPullDown * std::tanh(kPullDownPerKph * std::min(0.0f, distance_kph + kCoastKph) / kFullPullDown);
}

float stock_set_after(int button, float set_kph, float speed_kph, const SetSpeedStep &step) {
    return pressed(button, set_kph, speed_kph, false, step);
}

float stock_distance_kph(float pull_kph_per_s) {
    const bool down = pull_kph_per_s < 0.0f;
    const float full = down ? kFullPullDown : kFullPullUp, per_kph = down ? kPullDownPerKph : kPullUpPerKph;
    const float distance_kph = std::atanh(clamp_float(pull_kph_per_s / full, -0.98f, 0.98f)) * full / per_kph;
    return down ? distance_kph - kCoastKph : distance_kph;
}

void SetSpeedBelief::reset(float set_kph) {
    branches_[0] = {set_kph, 0.0f, 0.0f, 1.0f};
    count_ = 1;
}

void SetSpeedBelief::restart(float accel_kph_per_s) {
    for (int i = 0; i < count_; ++i) branches_[i].pull_kph_per_s = branches_[i].seen_kph_per_s = accel_kph_per_s;
}

// 가까운 갈래를 합치고, 가벼운 것을 버리고, 무게의 합을 1로 맞춘다.
template <size_t N>
void SetSpeedBelief::keep(std::array<Branch, N> *branches, int count) {
    std::array<Branch, N> &all = *branches;
    std::sort(all.begin(), all.begin() + count, [](const Branch &a, const Branch &b) { return a.set_kph < b.set_kph; });
    int merged = 0;
    for (int i = 0; i < count; ++i) {
        if (!(all[i].weight > 0.0f)) continue;
        if (merged > 0 && all[i].set_kph - all[merged - 1].set_kph < kSameSetKph) {
            Branch &into = all[merged - 1];
            const float share = all[i].weight / (into.weight + all[i].weight);
            into.set_kph += share * (all[i].set_kph - into.set_kph);
            into.pull_kph_per_s += share * (all[i].pull_kph_per_s - into.pull_kph_per_s);
            into.seen_kph_per_s += share * (all[i].seen_kph_per_s - into.seen_kph_per_s);
            into.weight += all[i].weight;
        } else {
            all[merged++] = all[i];
        }
    }
    const auto lighter = [](const Branch &a, const Branch &b) { return a.weight > b.weight; };
    std::sort(all.begin(), all.begin() + merged, lighter);
    float sum = 0.0f;
    for (int i = 0; i < merged; ++i) sum += all[i].weight;
    count_ = 0;
    float kept = 0.0f;
    for (int i = 0; i < merged && count_ < kMostBranches && all[i].weight > kLeastWeight * sum; ++i) {
        branches_[count_++] = all[i];
        kept += all[i].weight;
    }
    for (int i = 0; i < count_; ++i) branches_[i].weight /= kept;
}

void SetSpeedBelief::press(int button, float speed_kph, const SetSpeedStep &step, float missed_share) {
    std::array<Branch, 3 * kMostBranches> next;
    int count = 0;
    const auto add = [&](Branch branch, float set_kph, float share) {
        branch.set_kph = set_kph;
        branch.weight *= share;
        next[count++] = branch;
    };
    for (int i = 0; i < count_; ++i) {
        const Branch &b = branches_[i];
        add(b, pressed(button, b.set_kph, speed_kph, false, step), (1.0f - missed_share) * (1.0f - kFromSetShare));
        add(b, pressed(button, b.set_kph, speed_kph, true, step), (1.0f - missed_share) * kFromSetShare);
        add(b, b.set_kph, missed_share);
    }
    keep(&next, count);
}

void SetSpeedBelief::update(float speed_kph, float accel_kph_per_s, float grade_kph_per_s, const SetSpeedStep &step,
                            double dt_s) {
    if (count_ == 0) return;
    const float dt = static_cast<float>(dt_s);
    const float downhill = std::max(0.0f, -kDownhillShare * grade_kph_per_s);
    const float uphill = std::max(0.0f, kUphillShare * grade_kph_per_s);
    float sum = 0.0f;
    for (int i = 0; i < count_; ++i) {
        Branch &b = branches_[i];
        b.pull_kph_per_s += (stock_pull_kph_per_s(b.set_kph - speed_kph) - b.pull_kph_per_s) * dt / kPullTauS;
        b.seen_kph_per_s += (b.pull_kph_per_s + kSlopeShare * grade_kph_per_s - b.seen_kph_per_s) * dt / kSeenTauS;
        float error = accel_kph_per_s - b.seen_kph_per_s;
        error = error > 0.0f ? std::max(0.0f, error - downhill) : std::min(0.0f, error + uphill);
        error /= kPlainErrorKphPerS;
        b.weight *= std::exp(-0.5f * std::min(error * error, kMostErrorSquared) * dt);
        sum += b.weight;
    }
    for (int i = 0; i < count_; ++i) branches_[i].weight /= sum;

    since_doubt_s_ += dt_s;
    if (since_doubt_s_ < kDoubtEveryS) return;
    since_doubt_s_ = 0.0;
    const Branch top = branches_[heaviest()];
    const float error = accel_kph_per_s - top.seen_kph_per_s;
    const float pull =
        clamp_float(stock_pull_kph_per_s(top.set_kph - speed_kph) + error, -0.95f * kFullPullDown, 0.95f * kFullPullUp);
    const float off_kph = speed_kph + stock_distance_kph(pull) - top.set_kph;
    std::array<Branch, kMostBranches + 3> next;
    std::copy_n(branches_.begin(), count_, next.begin());
    int count = count_;
    const auto at_least = [&](Branch branch, float set_kph, float weight) {
        branch.set_kph = std::max(step.minimum_kph, set_kph);
        for (int i = 0; i < count_; ++i)
            if (std::fabs(branches_[i].set_kph - branch.set_kph) < kSameSetKph) weight -= branches_[i].weight;
        branch.weight = weight;
        if (weight > 0.0f) next[count++] = branch;
    };
    at_least({0.0f, top.pull_kph_per_s + error, accel_kph_per_s, 0.0f},
             top.set_kph + std::round(off_kph / step.step_kph) * step.step_kph, kDoubtShare);
    at_least(top, top.set_kph - step.step_kph, 0.5f * kDoubtShare);
    at_least(top, top.set_kph + step.step_kph, 0.5f * kDoubtShare);
    keep(&next, count);
}

int SetSpeedBelief::heaviest() const {
    int top = 0;
    for (int i = 1; i < count_; ++i)
        if (branches_[i].weight > branches_[top].weight) top = i;
    return top;
}

float SetSpeedBelief::set_kph() const { return count_ > 0 ? branches_[heaviest()].set_kph : 0.0f; }

float SetSpeedBelief::pull_kph_per_s() const {
    float pull = 0.0f;
    for (int i = 0; i < count_; ++i) pull += branches_[i].weight * branches_[i].pull_kph_per_s;
    return pull;
}

float SetSpeedBelief::expected_miss(int button, float speed_kph, float wanted_kph_per_s,
                                    const SetSpeedStep &step) const {
    float sum = 0.0f;
    for (int i = 0; i < count_; ++i)
        sum += branches_[i].weight * miss(branches_[i].set_kph, button, speed_kph, wanted_kph_per_s, step);
    return sum;
}

float SetSpeedBelief::likely_miss(int button, float speed_kph, float wanted_kph_per_s, const SetSpeedStep &step) const {
    return miss(set_kph(), button, speed_kph, wanted_kph_per_s, step);
}
