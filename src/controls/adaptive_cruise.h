#pragma once

// 비전 크루즈. 모델 앞차(앞차 추적이 있으면 그것)로 순정 고정형 크루즈의 설정 속도를 정하고 SET+/SET- 버튼 펄스
// (CLU11)로 맞춘다. 이 차는 설정 속도를 알려 주지 않아 세션마다 버튼과 차의 움직임으로 추정한다(stock_cruise.h).

#include "controls/stock_cruise.h"

#include <array>
#include <limits>
#include <string>

// params/adaptive_cruise.json. 원하는 차간은 standstill_gap_m + following_time_s x 속도다.
struct AdaptiveCruiseParams {
    bool enabled = false;
    float standstill_gap_m = 5.0f;
    float following_time_s = 1.8f;
    // 가장 세게 올리고 줄이는 정도(km/h/s). 순정 크루즈는 설정 속도와 지금 속도의 차이만큼 세게 답하므로 설정 속도를 지금
    // 속도에서 이만큼에 맞는 거리까지만 벌린다.
    float max_acceleration_kph_per_s = 2.0f;
    float max_deceleration_kph_per_s = 3.5f;
    // 앞차가 없어도 모델이 줄이려는 곳(커브, 신호등)에서 그 속도를 따라 줄인다.
    bool follow_model_slowdown = false;
};

bool load_adaptive_cruise_params(const std::string &path, AdaptiveCruiseParams *params, std::string *error);

// 모델이 계획한 길과 속도. 휠 속도 기준이고, 점은 5~10초 뒤의 다섯이다.
struct RoadPlan {
    bool valid = false;
    std::array<float, 5> speed_mps{};
    std::array<float, 5> distance_m{};
    float soon_mps = 0.0f;   // 3.5초 뒤의 속도
    float curvature = 0.0f;  // 10초 안의 가장 급한 곡률(1/m)
};

struct AdaptiveCruiseInput {
    double now_s = 0.0;
    bool controls_ready = false;
    bool cruise_active = false;
    bool brake_pressed = false;
    // 페달에 발이 닿았다. 순정 크루즈는 걸려 있으므로 앞차를 따라 줄이는 것은 이어 가고 올리지만 않는다.
    bool brake_touched = false;
    bool gas_pressed = false;
    bool driver_accelerator_override = false;
    bool speed_unit_mph = false;
    int driver_button = 0;
    int driver_main_button = 0;
    float ego_speed_kph = 0.0f;
    // 클러스터 표시 속도. 설정 속도와 같은 척도이고 휠 속도와는 다르다
    // (K7 실측 6.6% 높음). 두 척도를 잇는 비율을 여기서 학습한다.
    float cluster_speed_kph = 0.0f;
    // 차체 앞뒤 가속도(ESP12, 가속이 +). 중력 성분이 들어 있어 속도 변화를 빼면 노면 기울기다. 모르면 NaN.
    float body_accel_mps2 = std::numeric_limits<float>::quiet_NaN();
    float driver_set_speed_kph = 0.0f;
    bool vision_lead_updated = false;
    // 모델 앞차가 유효하고 고정한 확률 문턱(kLeadProbabilityThreshold)을 넘었다. 문턱은 controlsd가 본다.
    bool vision_lead_valid = false;
    float vision_lead_distance_m = 0.0f;
    float vision_lead_relative_speed_mps = 0.0f;
    float vision_lead_accel_mps2 = 0.0f;  // 모델이 본 앞차의 가속. 실제보다 작게 나오지만 부호가 맞는다
    RoadPlan road;
};

struct AdaptiveCruiseOutput {
    bool session_valid = false;
    bool active = false;
    bool lead_valid = false;
    bool road_slowing = false;  // 모델의 계획을 따라 줄이거나 줄인 속도를 지키고 있다
    float maximum_speed_kph = 0.0f;
    float commanded_speed_kph = 0.0f;
    float target_speed_kph = 0.0f;
    int command_button = 0;
};

class AdaptiveCruiseController {
public:
    explicit AdaptiveCruiseController(AdaptiveCruiseParams params = AdaptiveCruiseParams());

    void update_params(const AdaptiveCruiseParams &params);
    AdaptiveCruiseOutput update(const AdaptiveCruiseInput &input);

private:
    // 한 update()가 입력에서 파생한 값. 아래 단계 함수들이 이 순서로 공유한다.
    struct Tick;

    // 크루즈 세션 하나의 상태. 순정 크루즈가 걸리면 열고, 꺼지거나 메인 버튼을 누르면 닫는다.
    struct Session {
        bool valid = false;
        // 운전자가 의도한 상한. 운전자의 버튼만 바꾼다.
        float maximum_speed_kph = 0.0f;
        SetSpeedBelief set_speed;      // 차의 실제 설정 속도
        float followed_kph = 0.0f;     // 앞차를 마지막으로 따르던 때의 설정 속도
        bool followed_firmly = false;  // 그때 세게 줄이고 있었다(kFirmKphPerS)
        double engaged_s = -1.0;       // 크루즈가 걸린 시각
        double last_press_s = -1.0;    // 우리나 운전자가 마지막으로 누른 시각
        int last_button = 0;           // 우리가 마지막으로 누른 버튼
        int unanswered = 0;            // 그쪽으로 이어서 누른 횟수. 차가 따라오면 다시 센다(kMostUnanswered)
        float answered_kph = 0.0f;     // 그렇게 세기 시작한 속도
        float counted_kph = 0.0f;      // 평지에서 마지막으로 안 설정에서, 그 뒤 누른 것이 모두 세였을 때의 설정 속도
        int extra_presses = 0;         // 이미 넉넉히 눌렀는데도 더 누른 횟수
        double waited_from_s = -1.0;   // 이때부터 차가 멎어 있으면 그 속도가 설정 속도다(kHoldingSteadyS)
        double confirmed_s = -1.0;     // 평지에서 천장을 붙잡고 있는 것을 마지막으로 본 시각
        double driver_press_s = -1.0;  // 운전자가 마지막으로 누른 시각. 그 뒤 kDriverSettleS는 자동 명령을 쉰다
        // 그 버튼을 누르고 있는 동안 SET-면 가장 빠른, RES+면 가장 느린 속도. 크루즈를 건 버튼이면 음수
        float pressed_kph = -1.0f;
        int reanchor_button = 0;             // 실측을 기다리는 운전자 버튼. 0이면 없다
        bool against_motion = false;         // 그 버튼을 차가 반대쪽으로 가고 있을 때 눌렀다
        double road_ignored_until_s = -1.0;  // 운전자가 RES+로 마다한 모델의 계획을 이때까지 보지 않는다
        // 누르고 있는 버튼과 남은 프레임
        int command_button = 0;
        int command_frames_remaining = 0;

        // 운전자가 버튼으로 맞춘 설정이 이 속도인 것을 안다. SET-면 천장도 그 속도, RES+면 천장보다 높을 때만 올린다.
        void driver_set(int button, float speed_kph);
        // 차가 반대쪽으로 가고 있을 때 눌린 버튼이 있으면, 지금 가장 그럴듯한 설정 속도로 천장을 정한다.
        void settle_press();
    };

    // 비전 앞차의 거리·속도·가속 필터. 가까워지는 거리와 느려지는 속도는 빨리, 반대는 천천히 따라가고,
    // kLeadHoldS보다 오래 끊겼다가 다시 보이면 새 값에서 시작한다. 먼 앞차는 kLeadConfirmS 동안 보여야 앞차로 친다.
    struct LeadFilter {
        float distance_m = 0.0f;
        float speed_mps = 0.0f;
        float accel_mps2 = 0.0f;
        double first_valid_s = -1.0;  // 이어서 보이기 시작한 시각
        double last_valid_s = -1.0;   // 유효한 앞차를 마지막으로 본 시각
        double confirmed_s = -1.0;    // 앞차로 친 뒤 마지막으로 본 시각
        void update(const AdaptiveCruiseInput &input);
    };

    // 클러스터/휠 속도 비. 두 속도가 학습 속도 위일 때 따라가고, 허용 범위를 벗어나면 신호가 깨진
    // 것으로 보고 무효로 돌린다. 무효면 두 척도를 비교할 수 없어 명령하지 않는다.
    struct DisplayScale {
        float scale = 1.0f;
        bool valid = false;
        void update(const AdaptiveCruiseInput &input, double dt_s);
    };

    // 클러스터 속도가 정착했는지 본다. 가감속이 있거나(still이 아니다) 평지와 비탈이 바뀌면 처음부터 다시 센다.
    struct ClusterSteady {
        bool ref_flat = true;
        float ref_kph = 0.0f;
        double ref_s = -1.0;
        // 클러스터 속도가 폭 안에 머문 시간
        double update(bool still, bool flat, float speed_kph, double now_s);
    };

    // 휠 속도로 본 실제 가감속과, 차체 가속도에서 그것을 뺀 노면 기울기(오르막이 +). 둘 다 1초 필터.
    struct SpeedTrend {
        float accel_mps2 = 0.0f;
        float grade_mps2 = 0.0f;
        float last_kph = -1.0f;
        void update(float speed_kph, float body_accel_mps2, double dt_s);
    };

    // 모델이 계획한 속도를 따라 줄일 세기(follow_model_slowdown). 모델은 까닭이 없어도 차가 줄고 있으면 계속 줄이려 하므로,
    // 그 몫보다 뚜렷이 더 줄이려 할 때만 따른다.
    struct RoadFollower {
        float need_kph_per_s = 0.0f;  // 계획한 자리에서 계획한 속도가 되는 데 드는 가감속(필터)
        float strength_kph_per_s = 0.0f;
        bool slowing = false;      // 줄이거나 줄인 속도를 지키고 있다
        bool returning = false;    // 그 뒤 운전자의 속도로 돌아가고 있다
        float start_kph = 0.0f;    // 줄이기 시작한 속도
        float from_kph = 0.0f;     // 그 가운데 처음 것: 돌아가는 도중 다시 줄여도 그대로다
        float floor_kph = 0.0f;    // 길이 굽지 않았으면 여기까지만 줄인다
        float ceiling_kph = 0.0f;  // 돌아가는 동안은 여기까지만 올린다
        float hold_kph = 0.0f;     // 그 도중 모델이 더 느리게 가려 하기 시작한 속도: 그동안은 이 속도를 지킨다
        float quiet_s = 0.0f;      // 더 줄일 까닭 없이 지난 시간
        float top_kph = 0.0f;      // 계획한 속도 가운데 가장 빠른 것 - 지금 속도(필터)
        float end_kph = 0.0f;      // 10초 뒤의 속도 - 지금 속도(필터)
        void update(const AdaptiveCruiseInput &input, float cluster_kph_per_mps, float pull_kph_per_s,
                    float accel_kph_per_s, float maximum_kph, double dt_s);
    };

    void teardown_session(const AdaptiveCruiseInput &input, const Tick &tick);
    void track_driver_adjustment(const AdaptiveCruiseInput &input, Tick *tick);
    void read_held_button(const AdaptiveCruiseInput &input, const Tick &tick);
    void begin_session_if_ready(const AdaptiveCruiseInput &input, const Tick &tick);
    void settle_after_driver(const AdaptiveCruiseInput &input, const Tick &tick);
    float follow_strength(const AdaptiveCruiseInput &input, Tick *tick) const;
    float wanted_strength(const AdaptiveCruiseInput &input, Tick *tick) const;
    int pace_buttons(const AdaptiveCruiseInput &input, const Tick &tick, float wanted_kph_per_s, bool active);

    AdaptiveCruiseParams params_;
    Session session_;
    Session previous_session_;  // 브레이크나 취소로 끝난 세션. RES로 다시 걸면 이어간다
    LeadFilter lead_;
    RoadFollower road_;
    DisplayScale display_scale_;
    ClusterSteady cluster_steady_;
    SpeedTrend speed_trend_;
    int previous_driver_main_button_ = 0;
    int previous_driver_button_ = 0;
    int engaging_button_ = 0;  // 크루즈가 꺼진 뒤 마지막으로 누른 SET이나 RES. 걸리면 0이다
    double last_accelerator_override_s_ = -1.0;
    double last_update_s_ = -1.0;
};
