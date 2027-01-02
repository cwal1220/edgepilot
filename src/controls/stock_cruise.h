#pragma once

// 이 차(K7)의 순정 고정형 크루즈: 설정 속도에 어떻게 답하는지와, 버튼이 실제 설정 속도를 어떻게 바꿨는지의 짐작
// (docs/lead-flow.md의 How the stock cruise answers). 설정 속도는 CAN에 없고 우리 버튼은 넷 중 하나가 안 세인다.

#include <array>
#include <cstddef>

// 설정 속도가 지금 속도와 distance_kph만큼 다를 때 순정이 끝내 내는 가감속(km/h/s)과, 그 세기를 내려면 벌려야 하는 차이.
float stock_pull_kph_per_s(float distance_kph);
float stock_distance_kph(float pull_kph_per_s);

// 순정이 내는 가감속(km/h/s). 물은 것의 절반쯤은 바로 내고 나머지는 몇 초에 걸쳐 쌓는다. 설정을 되돌려도 쌓인 몫은 그만큼 천천히
// 풀린다.
struct StockPull {
    float now = 0.0f;
    float built = 0.0f;  // 쌓인 몫

    void step(float asked, float dt_s);
    // 이대로 seconds 동안 물으면 그사이 바뀔 속도(km/h)
    float speed_change(float asked, float seconds) const;
    // seconds 뒤에 wanted를 내게 하려면 지금 물어야 하는 가감속
    float asked_for(float wanted, float seconds) const;
};

// 설정 속도가 이 차에서 움직이는 칸과 바닥
struct SetSpeedStep {
    float step_kph = 2.0f;
    float minimum_kph = 30.0f;
};

// 버튼 하나(kCruiseButtonSet, kCruiseButtonResume)가 세인 뒤의 설정 속도
float stock_set_after(int button, float set_kph, float speed_kph, const SetSpeedStep &step);

// 내고 싶은 가감속: ahead_s 뒤에 kph_per_s, 설정 속도는 most_kph까지
struct SetSpeedGoal {
    float kph_per_s = 0.0f;
    float ahead_s = 0.0f;
    float most_kph = 0.0f;
};

// 실제 설정 속도의 짐작. 버튼마다 "세였다"와 "안 세였다"를 모두 들고 가며, 갈래마다 순정이 냈을 가감속을 차의 실제 가감속과
// 견주어 맞는 쪽에 무게를 옮긴다.
class SetSpeedBelief {
public:
    // 설정 속도를 안다.
    void reset(float set_kph);
    // 페달이나 버튼 때문에 순정의 답을 모르던 동안이 끝났다: 지금 가감속에서 다시 견준다.
    void restart(float accel_kph_per_s);
    // 버튼 하나. 운전자의 버튼(driver)은 모두 세인다.
    void press(int button, float speed_kph, const SetSpeedStep &step, bool driver);
    // 실제 가감속과 노면 기울기(오르막이 +), 둘 다 km/h/s이고 1초 필터를 거친 값이다.
    void update(float speed_kph, float accel_kph_per_s, float grade_kph_per_s, const SetSpeedStep &step, double dt_s);

    float set_kph() const;  // 가장 그럴듯한 값
    // 누르지 않고 seconds가 지나면 바뀌어 있을 속도의 기댓값(km/h)
    float speed_change_kph(float speed_kph, float seconds) const;
    // goal을 이루는 설정 속도의 기댓값
    float needed_kph(float speed_kph, const SetSpeedGoal &goal, const SetSpeedStep &step) const;
    // 거기까지 설정을 얼마나(km/h) 올려야 하나, 내려야 하면 음수. 바닥에서도 모자라는 만큼을 그대로 말한다
    float off_kph(float speed_kph, const SetSpeedGoal &goal) const;
    // 이 버튼이 세이면 설정이 그 자리에 얼마나(km/h) 가까워지나: 지나치면 음수다
    float gain_kph(int button, float speed_kph, const SetSpeedGoal &goal, const SetSpeedStep &step) const;

private:
    struct Branch {
        float set_kph = 0.0f;
        StockPull pull;
        float seen_kph_per_s = 0.0f;  // 실제 가감속과 같은 필터로 본 값
        float weight = 0.0f;
        float deaf = 0.2f;  // 우리 버튼이 통째로 안 세이는 동안일 확률
    };
    static constexpr int kMostBranches = 20;

    template <size_t N>
    void keep(std::array<Branch, N> *branches, int count);
    int heaviest() const;
    static float needed_kph(const Branch &branch, float speed_kph, const SetSpeedGoal &goal);  // 바닥은 보지 않는다

    std::array<Branch, kMostBranches> branches_{};
    int count_ = 0;
    double since_doubt_s_ = 0.0;
};
