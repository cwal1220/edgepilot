#include "planning/lane_split.h"

#include "common/utils_time.h"  // kDtMdl

#include <algorithm>

namespace {

// 앞 폭이 기준 폭보다 kExcessStartM 넓으면 붙이기 시작해 kExcessFullM에서 다 붙인다. 폭은 kLookaheadS 앞(최소
// kMinLookaheadM)에서 잰다.
constexpr double kExcessStartM = 0.2;
constexpr double kExcessFullM = 0.5;
constexpr double kLookaheadS = 1.5;
constexpr double kMinLookaheadM = 10.0;
constexpr double kRatePerS = 2.0;  // 가중 변화율 상한(1/s)
// 바깥 선 확률이 kEdgeProb 밑이면 도로 끝 차로, kNotEdgeProb 위면 아니다(사이는 그대로 둔다)
constexpr double kEdgeProb = 0.3;
constexpr double kNotEdgeProb = 0.6;
// 붙일 선, 그리고 기준 폭을 재는 두 선의 유효 확률이 이 위여야 한다
constexpr double kLineMinProb = 0.5;
// 기준 폭: 하한, 좁아지는 쪽과 넓어지는 쪽의 시정수(s), 버리기까지 선이 흐린 프레임 수(모델 20 Hz로 1초)
constexpr double kRefMinM = 2.2;
constexpr double kRefNarrowRcS = 0.5;
constexpr double kRefWidenRcS = 3.0;
constexpr int kRefLostFrames = 20;
constexpr double kMaxDistanceM = 150.0;  // 이보다 길게 넓으면 갈라짐이 아니라 넓은 차로로 본다

}  // namespace

double LaneSplit::lookahead_m(double v_ego) { return std::max(kMinLookaheadM, v_ego * kLookaheadS); }

double LaneSplit::reference_width(double learned_width_m) const {
    if (ref_valid_) return std::clamp(ref_width_m_, kRefMinM, kMaxLaneWidthM);
    return std::min(kMaxLaneWidthM, learned_width_m);
}

// 붙일 쪽, 목표 가중, 가중, 기준 폭 순서다. 기준 폭은 이번 프레임에 갈라지는 중인지(active_)를 보고 멈추므로 가중
// 다음에 갱신한다. 꺼지면 목표 가중이 0이라 남은 가중이 초당 kRatePerS로 빠진다.
void LaneSplit::update(const LaneSplitInput &in) {
    update_side(in);
    const double excess = in.ahead_width_m - reference_width(in.learned_width_m);  // 앞 폭이 기준 폭을 넘은 만큼(m)
    const double target = target_weight(in, excess);
    // Laneless 모드는 왼쪽 깜빡이를 켜고 포켓으로 들어갈 때만 붙인다. 갈라지는 중이라는 것(active_)은 그대로 안다.
    const bool follows = !laneless_ || (in.blinker < 0 && left_edge_);
    update_weight(follows ? target : 0.0);
    active_ = target > 0.0 || weight_ > 0.0;
    update_reference(in);
}

// 도로 끝 차로인지 보고 붙일 쪽을 정한다. 가장 왼쪽 차로는 오른쪽 선에, 가장 오른쪽 차로는 왼쪽 선에 붙인다(갈라져
// 생기는 차로는 끝 쪽에 생긴다). 양쪽 다 끝이면(1차로 도로) 붙이지 않는다. 아직 쓰지 않은 깜빡이가 끝 쪽을 가리키면
// 그쪽 선에 붙는다.
void LaneSplit::update_side(const LaneSplitInput &in) {
    const auto edge = [](double prob, bool was) { return prob < kEdgeProb ? true : prob > kNotEdgeProb ? false : was; };
    left_edge_ = edge(in.outer_left_prob, left_edge_);
    right_edge_ = edge(in.outer_right_prob, right_edge_);
    wanted_side_ = left_edge_ == right_edge_ ? 0 : left_edge_ ? 1 : -1;
    if (in.blinker != 0 && (in.blinker < 0 ? left_edge_ : right_edge_)) wanted_side_ = in.blinker;
}

// 목표 가중: 넘친 폭이 kExcessStartM이면 0, kExcessFullM이면 1. 붙일 쪽이 없거나, 차선 변경 중이거나, 붙일 선이 흐리면
// 0이다.
double LaneSplit::target_weight(const LaneSplitInput &in, double excess) const {
    if (!enabled_ || wanted_side_ == 0 || in.lane_change != 0) return 0.0;
    if ((wanted_side_ > 0 ? in.right_prob : in.left_prob) <= kLineMinProb) return 0.0;
    return std::clamp((excess - kExcessStartM) / (kExcessFullM - kExcessStartM), 0.0, 1.0);
}

// 가중을 목표 쪽으로 초당 kRatePerS만큼 옮긴다. 붙인 쪽은 가중이 0이 될 때까지 붙잡는다. 붙일 쪽이 바뀌면(깜빡이를
// 켜거나 끔) 가중을 0까지 내린 뒤 새 쪽에서 올린다: 쪽만 바로 바꾸면 경로가 넘친 폭만큼 한 프레임에 건너뛴다.
void LaneSplit::update_weight(double target) {
    const bool wanted = target > 0.0;
    if (wanted && anchor_side_ == 0) anchor_side_ = wanted_side_;
    const bool switching = wanted && wanted_side_ != anchor_side_;
    const double step = kRatePerS * kDtMdl;
    weight_ = std::clamp(switching ? 0.0 : target, weight_ - step, weight_ + step);
    if (weight_ <= 0.0) anchor_side_ = wanted ? wanted_side_ : 0;
}

// 기준 폭: 두 선이 또렷하고 갈라지지 않는 동안 가까운 폭(x=0)을 거른다. 좁아지는 쪽은 빨리, 넓어지는 쪽은 천천히
// 따른다: 테이퍼가 완만하면 앞과 가까운 폭이 같이 넓어져, 대칭으로 거르면 기준이 따라 올라가 갈라짐을 늦게 알아본다.
// 차선 변경이 시작되면 버리고 새 차로에서 다시 잡는다. 갈라지지 않는데 선이 1초 넘게 흐리면 버린다(학습 폭으로
// 돌아간다). 붙이는 동안은 꺾여 나가는 선이 흐려도 버리지 않는다(기준이 바뀌면 경로가 뛴다). 갈라짐이 kMaxDistanceM
// 넘게 이어지면 넓어진 차로로 보고 다시 거른다: 넘친 폭이 줄어 가중이 빠지고 차는 넓은 차로의 가운데로 간다.
void LaneSplit::update_reference(const LaneSplitInput &in) {
    if (in.lane_change != 0) {
        ref_valid_ = false;
        distance_m_ = 0.0;
        return;
    }
    distance_m_ = active_ ? distance_m_ + std::max(0.0, in.v_ego) * kDtMdl : 0.0;
    if (in.left_prob <= kLineMinProb || in.right_prob <= kLineMinProb) {
        if (!active_ && ++ref_lost_frames_ > kRefLostFrames) ref_valid_ = false;
        return;
    }
    ref_lost_frames_ = 0;
    if (active_ && distance_m_ < kMaxDistanceM) return;
    if (!ref_valid_) {
        ref_width_m_ = in.near_width_m;
        ref_valid_ = true;
        return;
    }
    const double rc = in.near_width_m < ref_width_m_ ? kRefNarrowRcS : kRefWidenRcS;
    ref_width_m_ += kDtMdl / (rc + kDtMdl) * (in.near_width_m - ref_width_m_);
}
