#pragma once

// 도로 끝 차로가 넓어지며 갈라질 때(좌회전 포켓, 우회전 차로, 출구, 버스베이) 차선 경로를 어느 선에 붙일지 정한다(설정
// lane_split_anchor, docs/lateral-control.md의 Lane splits). 두 선의 가운데를 따르면 갈라지는 동안 두 차로 사이로
// 가다가 경계선이 그어질 때 뒤늦게 옮긴다. 그래서 가장 왼쪽 차로(바깥 왼쪽 선이 없다)는 오른쪽 선 − 기준 폭/2를, 가장
// 오른쪽 차로는 왼쪽 선 + 기준 폭/2를 따른다. 아직 쓰지 않은 깜빡이를 켠 쪽이 도로 끝이면 그쪽으로 갈라지는 차로를
// 따른다.
//
// 갈라짐 때문에 Laneless 모드가 차선 경로를 쓰는 것은 왼쪽 포켓에서, 그동안만이다(laneless_share): 오른쪽 끝(출구 램프,
// 우회전 차로)에 붙이면 모델이 가려는 차로에서 멀어진다. 나머지는 모델 경로다(계획이 짧은 동안은 플래너가 따로 정한다,
// update_short_plan_lanes).
//
// 플래너가 모델 프레임마다 update를 부르고, 경로는 플래너(LanePlanner::lane_path)가 만든다.

#include <limits>

// 경로를 만들 때 쓰는 차로 폭의 상한(m): 학습 폭과 기준 폭
constexpr double kMaxLaneWidthM = 4.0;

// 이번 프레임에 플래너가 본 자차 차로
struct LaneSplitInput {
    double v_ego = 0.0;            // m/s
    double near_width_m = 0.0;     // 두 선 사이의 폭: 차 앞(x=0)과
    double ahead_width_m = 0.0;    // LaneSplit::lookahead_m 앞
    double learned_width_m = 0.0;  // 학습 폭. 기준 폭을 잡기 전의 기준이다
    double left_prob = 0.0;        // 두 선의 유효 확률(폭·std 보정, 차선 변경 페이드 반영)
    double right_prob = 0.0;
    double outer_left_prob = 0.0;  // 바깥 선(lanes 0, 3)의 확률, 0.5초 거름
    double outer_right_prob = 0.0;
    bool lines_clear = false;  // Lane 모드가 차선 경로를 쓸 만큼 두 선이 또렷하다
    int blinker = 0;           // 아직 차선 변경·회전에 쓰지 않은 깜빡이 쪽(DesireHelper::fresh_blinker)
    int lane_change = 0;       // 차선 변경으로 선을 빼는 중인 쪽(-1 왼쪽, 1 오른쪽, 0 없음)
};

class LaneSplit {
public:
    // 설정 lane_split_anchor와 laneless_mode. 상태는 그대로 둔다: 끄면 남은 가중이 스스로 빠진다.
    void set_modes(bool enabled, bool laneless) {
        enabled_ = enabled;
        laneless_ = laneless;
    }

    // 갈라짐을 보려고 폭을 재는 앞 거리(m)
    static double lookahead_m(double v_ego);
    void update(const LaneSplitInput &in);

    // 갈라지는 중(목표 가중이나 가중이 0보다 크다). 플래너가 학습 폭을 멈춘다
    bool active() const { return active_; }
    // 붙이기의 가중(0~1)과 붙인 쪽(+1 오른쪽 선, -1 왼쪽 선, 0 없음)
    double weight() const { return weight_; }
    int side() const { return anchor_side_; }
    // 갈라짐을 재는 기준 폭(m). 붙인 선에서 그 절반인 곳을 따른다. 아직 못 잡았으면 학습 폭이다.
    double reference_width(double learned_width_m) const;
    // Laneless 모드에서 이번 프레임에 차선 경로가 갖는 몫(0~1). 0이면 모델 경로만 쓴다.
    double laneless_share(double v_ego) const;

private:
    void update_side(const LaneSplitInput &in);
    double target_weight(const LaneSplitInput &in, double excess) const;
    void update_weight(double target);
    void update_reference(const LaneSplitInput &in);
    void update_laneless_share(const LaneSplitInput &in, bool only_left_of_wide);

    bool enabled_ = true;
    bool laneless_ = false;

    bool left_edge_ = false;  // 가장 왼쪽 차로다(바깥 왼쪽 선이 없다)
    bool right_edge_ = false;
    int wanted_side_ = 0;       // 이번 프레임에 붙일 쪽(update_side)
    int anchor_side_ = 0;       // 지금 붙인 쪽. 가중이 0이 될 때까지 붙잡는다
    double weight_ = 0.0;       // 붙이기 가중(변화율 제한)
    bool active_ = false;       // 갈라지는 동안 기준 폭도 멈춘다
    double distance_m_ = 0.0;   // 이번 갈라짐에서 달린 거리
    double ref_width_m_ = 0.0;  // 기준 폭(가까운 폭을 거른 값)
    bool ref_valid_ = false;
    int ref_lost_frames_ = 0;
    double laneless_share_ = 0.0;   // Laneless 모드의 차선 경로 몫(차속을 보기 전)
    double laneless_hold_s_ = 0.0;  // 그 몫을 더 유지할 시간
    int laneless_side_ = 0;         // 그 몫이 오를 때 붙인 쪽
    // 마지막으로 왼쪽으로 가려 한 뒤(왼쪽 차선 변경, 왼쪽 선에 붙인 것) 달린 거리
    double after_left_m_ = std::numeric_limits<double>::infinity();
};
