#pragma once

// 이 차(K7)의 순정 고정형 크루즈: 설정 속도에 어떻게 답하는지와, 버튼이 실제 설정 속도를 어떻게 바꿨는지의 짐작
// (docs/lead-flow.md의 How the stock cruise answers). 설정 속도는 CAN에 없고 우리 버튼은 넷 중 하나가 안 세인다.

#include <array>
#include <cstddef>

// 설정 속도가 지금 속도와 distance_kph만큼 다를 때 순정이 내는 가감속(km/h/s)과, 그 세기를 내려면 벌려야 하는 차이.
float stock_pull_kph_per_s(float distance_kph);
float stock_distance_kph(float pull_kph_per_s);

// 설정 속도가 이 차에서 움직이는 칸과 바닥
struct SetSpeedStep {
    float step_kph = 2.0f;
    float minimum_kph = 30.0f;
};

// 버튼 하나(kCruiseButtonSet, kCruiseButtonResume)가 세인 뒤의 설정 속도
float stock_set_after(int button, float set_kph, float speed_kph, const SetSpeedStep &step);

// 실제 설정 속도의 짐작. 버튼마다 "세였다"와 "안 세였다"를 모두 들고 가며, 갈래마다 순정이 냈을 가감속을 차의 실제 가감속과
// 견주어 맞는 쪽에 무게를 옮긴다.
class SetSpeedBelief {
public:
    // 설정 속도를 안다.
    void reset(float set_kph);
    // 페달이나 버튼 때문에 순정의 답을 모르던 동안이 끝났다: 지금 가감속에서 다시 견준다.
    void restart(float accel_kph_per_s);
    // 버튼 하나. missed_share는 안 세였을 몫이다.
    void press(int button, float speed_kph, const SetSpeedStep &step, float missed_share);
    // 실제 가감속과 노면 기울기(오르막이 +), 둘 다 km/h/s이고 1초 필터를 거친 값이다.
    void update(float speed_kph, float accel_kph_per_s, float grade_kph_per_s, const SetSpeedStep &step, double dt_s);

    bool empty() const { return count_ == 0; }
    float set_kph() const;         // 가장 그럴듯한 값
    float pull_kph_per_s() const;  // 순정이 지금 내고 있을 힘의 기댓값
    // 이 버튼이 세이면(0이면 누르지 않으면) 순정이 낼 가감속이 wanted와 다를 만큼의 기댓값(km/h/s). 줄여야 할 때는 모자라는
    // 쪽을 더 무겁게 센다.
    float expected_miss(int button, float speed_kph, float wanted_kph_per_s, const SetSpeedStep &step) const;
    // 가장 그럴듯한 설정 속도만 보았을 때의 같은 값
    float likely_miss(int button, float speed_kph, float wanted_kph_per_s, const SetSpeedStep &step) const;

private:
    struct Branch {
        float set_kph = 0.0f;
        float pull_kph_per_s = 0.0f;  // 늦게 따라가는 힘
        float seen_kph_per_s = 0.0f;  // 실제 가감속과 같은 필터로 본 값
        float weight = 0.0f;
    };
    static constexpr int kMostBranches = 20;

    template <size_t N>
    void keep(std::array<Branch, N> *branches, int count);
    int heaviest() const;

    std::array<Branch, kMostBranches> branches_{};
    int count_ = 0;
    double since_doubt_s_ = 0.0;
};
