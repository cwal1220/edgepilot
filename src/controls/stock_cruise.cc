#include "controls/stock_cruise.h"

#include "car/can_frame.h"
#include "common/utils_math.h"

#include <algorithm>
#include <cmath>

namespace {

// 설정이 지금 속도보다 1 km/h 위면 초당 0.25, 아래면 0.4 km/h씩 움직이려 하고, 차이가 커지면 4.0과 5.8에서 멈춘다. 설정보다
// kCoastKph까지 빠른 것은 내버려 둔다. 그 가운데 kAtOnceShare는 kPullTauS 만에 나오고, 나머지는 실제로 낸 것과의 차이를 초마다
// kBuildPerS씩 쌓아 메운다. 노면 기울기는 그만큼보다 조금(kSlopeShare) 더 메운다. 2026-12-26~2027-01-02의 열한 주행 66분에
// 맞춘 값이다.
constexpr float kPullUpPerKph = 0.25f;
constexpr float kPullDownPerKph = 0.4f;
constexpr float kFullPullUp = 4.0f;
constexpr float kFullPullDown = 5.8f;
constexpr float kCoastKph = 0.7f;
constexpr float kAtOnceShare = 0.45f;
constexpr float kBuildPerS = 0.18f;
constexpr float kPullTauS = 0.33f;
constexpr float kSlopeShare = 0.2f;
constexpr float kSeenTauS = 1.0f;   // SpeedTrend의 필터와 같다
constexpr float kMostAsked = 0.9f;  // 낼 수 있는 가장 센 것의 이만큼까지만 묻는다: 그 너머는 벌려도 거의 세지지 않는다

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

// 우리 버튼은 kSpellEveryS초에 한 번쯤, kSpellS초쯤씩 거의 다 안 세이고, 그 밖에는 열에 하나가 빠진다(2026-12-31~2027-01-02의
// 2,200번). 방향, 간격, 속도와는 상관없다.
constexpr float kMissedInSpell = 0.97f;
constexpr float kMissedOutside = 0.1f;
constexpr float kSpellEveryS = 10.0f;
constexpr float kSpellS = 2.0f;

constexpr float kSameSetKph = 0.75f;    // 이보다 가까운 갈래는 하나로 합친다
constexpr float kLeastWeight = 0.002f;  // 이보다 가벼운 갈래는 버린다

}  // namespace

float stock_pull_kph_per_s(float distance_kph) {
    if (distance_kph >= 0.0f) return kFullPullUp * std::tanh(kPullUpPerKph * distance_kph / kFullPullUp);
    return kFullPullDown * std::tanh(kPullDownPerKph * std::min(0.0f, distance_kph + kCoastKph) / kFullPullDown);
}

// 차가 설정보다 한 칸 넘게 빠르면 RES+는, 느리면 SET-는 설정이 아니라 지금 속도에서 한 칸을 센다.
float stock_set_after(int button, float set_kph, float speed_kph, const SetSpeedStep &step) {
    const bool up = button == kCruiseButtonResume;
    const float beyond_kph = up ? speed_kph - set_kph : set_kph - speed_kph;  // 버튼 반대쪽으로 떨어진 거리
    if (beyond_kph > step.step_kph) set_kph = speed_kph;
    return up ? set_kph + step.step_kph : std::max(step.minimum_kph, set_kph - step.step_kph);
}

float stock_distance_kph(float pull_kph_per_s) {
    const bool down = pull_kph_per_s < 0.0f;
    const float full = down ? kFullPullDown : kFullPullUp, per_kph = down ? kPullDownPerKph : kPullUpPerKph;
    const float distance_kph = std::atanh(clamp_float(pull_kph_per_s / full, -kMostAsked, kMostAsked)) * full / per_kph;
    return down ? distance_kph - kCoastKph : distance_kph;
}

void StockPull::step(float asked, float dt_s) {
    built += kBuildPerS * (asked - now) * dt_s;
    now += (kAtOnceShare * asked + built - now) * std::min(1.0f, dt_s / kPullTauS);
}

// 쌓이는 몫은 asked의 나머지로 e^(-kBuildPerS t)에 따라 다가간다(바로 나오는 몫의 늦음은 여기서 뺀다).
float StockPull::speed_change(float asked, float seconds) const {
    const float rest_s = (1.0f - std::exp(-kBuildPerS * seconds)) / kBuildPerS;
    return asked * seconds + (built - (1.0f - kAtOnceShare) * asked) * rest_s;
}

float StockPull::asked_for(float wanted, float seconds) const {
    const float left = std::exp(-kBuildPerS * seconds);
    return (wanted - built * left) / (1.0f - (1.0f - kAtOnceShare) * left);
}

void SetSpeedBelief::reset(float set_kph) {
    branches_[0] = Branch{};
    branches_[0].set_kph = set_kph;
    branches_[0].weight = 1.0f;
    count_ = 1;
}

void SetSpeedBelief::restart(float accel_kph_per_s) {
    for (int i = 0; i < count_; ++i) {
        branches_[i].pull = {accel_kph_per_s, (1.0f - kAtOnceShare) * accel_kph_per_s};  // 한참 그렇게 물어 왔다고 친다
        branches_[i].seen_kph_per_s = accel_kph_per_s;
    }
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
            into.pull.now += share * (all[i].pull.now - into.pull.now);
            into.pull.built += share * (all[i].pull.built - into.pull.built);
            into.seen_kph_per_s += share * (all[i].seen_kph_per_s - into.seen_kph_per_s);
            into.deaf += share * (all[i].deaf - into.deaf);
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

void SetSpeedBelief::press(int button, float speed_kph, const SetSpeedStep &step, bool driver) {
    std::array<Branch, 2 * kMostBranches> next;
    int count = 0;
    const auto add = [&](Branch branch, float set_kph, float share, float deaf) {
        branch.set_kph = set_kph;
        branch.weight *= share;
        branch.deaf = deaf;
        next[count++] = branch;
    };
    for (int i = 0; i < count_; ++i) {
        const Branch &b = branches_[i];
        const float after_kph = stock_set_after(button, b.set_kph, speed_kph, step);
        if (driver) {
            add(b, after_kph, 1.0f, b.deaf);
            continue;
        }
        const float missed = kMissedOutside + b.deaf * (kMissedInSpell - kMissedOutside);
        add(b, after_kph, 1.0f - missed, b.deaf * (1.0f - kMissedInSpell) / (1.0f - missed));
        add(b, b.set_kph, missed, b.deaf * kMissedInSpell / missed);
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
        b.pull.step(stock_pull_kph_per_s(b.set_kph - speed_kph), dt);
        b.deaf += ((1.0f - b.deaf) / kSpellEveryS - b.deaf / kSpellS) * dt;
        b.seen_kph_per_s += (b.pull.now + kSlopeShare * grade_kph_per_s - b.seen_kph_per_s) * dt / kSeenTauS;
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
    // 지금 가감속이 모형보다 error만큼 다른 것은, 물은 것이 그만큼의 몫으로 나눈 만큼 다르기 때문이다
    const float error = accel_kph_per_s - top.seen_kph_per_s;
    const float asked = stock_pull_kph_per_s(top.set_kph - speed_kph) + error / kAtOnceShare;
    const float off_kph = speed_kph + stock_distance_kph(asked) - top.set_kph;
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
    Branch seen = top;
    seen.pull.now += error;
    seen.seen_kph_per_s = accel_kph_per_s;
    at_least(seen, top.set_kph + std::round(off_kph / step.step_kph) * step.step_kph, kDoubtShare);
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

float SetSpeedBelief::speed_change_kph(float speed_kph, float seconds) const {
    float sum = 0.0f;
    for (int i = 0; i < count_; ++i) {
        const Branch &b = branches_[i];
        sum += b.weight * b.pull.speed_change(stock_pull_kph_per_s(b.set_kph - speed_kph), seconds);
    }
    return sum;
}

float SetSpeedBelief::needed_kph(const Branch &branch, float speed_kph, const SetSpeedGoal &goal) {
    const float asked = branch.pull.asked_for(goal.kph_per_s, goal.ahead_s);
    return std::min(goal.most_kph, speed_kph + stock_distance_kph(asked));
}

float SetSpeedBelief::needed_kph(float speed_kph, const SetSpeedGoal &goal, const SetSpeedStep &step) const {
    float sum = 0.0f;
    for (int i = 0; i < count_; ++i) sum += branches_[i].weight * needed_kph(branches_[i], speed_kph, goal);
    return std::max(step.minimum_kph, sum);
}

float SetSpeedBelief::off_kph(float speed_kph, const SetSpeedGoal &goal) const {
    float sum = 0.0f;
    for (int i = 0; i < count_; ++i)
        sum += branches_[i].weight * (needed_kph(branches_[i], speed_kph, goal) - branches_[i].set_kph);
    return sum;
}

float SetSpeedBelief::gain_kph(int button, float speed_kph, const SetSpeedGoal &goal, const SetSpeedStep &step) const {
    float sum = 0.0f;
    for (int i = 0; i < count_; ++i) {
        const Branch &b = branches_[i];
        const float needed = std::max(step.minimum_kph, needed_kph(b, speed_kph, goal));
        sum += b.weight * (std::fabs(b.set_kph - needed) -
                           std::fabs(stock_set_after(button, b.set_kph, speed_kph, step) - needed));
    }
    return sum;
}
