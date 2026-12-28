#pragma once

// 비전 크루즈. 모델 앞차(앞차 추적이 있으면 그것)로 순정 고정형 크루즈의 설정 속도를 정하고 SET+/SET- 버튼 펄스
// (CLU11)로 맞춘다. 이 차는 설정 속도를 알려 주지 않아 세션마다 운전자 버튼과 계기판 속도로 추정한다.

#include <string>

// params/adaptive_cruise.json. 원하는 차간은 standstill_gap_m + following_time_s x 속도다.
struct AdaptiveCruiseParams {
    bool enabled = false;
    float standstill_gap_m = 5.0f;
    float following_time_s = 1.8f;
    // SET-로 설정 속도를 낮췄을 때 차가 실제로 줄이는 속도(km/h/s). 고정형 크루즈는 가속만 끊고 브레이크를 쓰지 않아
    // 약하다. 앞차에 다가가는 속도 한계와 예상 차간거리에 쓴다.
    float deceleration_rate_kph_per_s = 0.5f;
};

bool load_adaptive_cruise_params(const std::string &path, AdaptiveCruiseParams *params, std::string *error);

struct AdaptiveCruiseInput {
    double now_s = 0.0;
    bool controls_ready = false;
    bool cruise_active = false;
    bool brake_pressed = false;
    bool gas_pressed = false;
    bool driver_accelerator_override = false;
    bool speed_unit_mph = false;
    int driver_button = 0;
    int driver_main_button = 0;
    float ego_speed_kph = 0.0f;
    // 클러스터 표시 속도. 설정 속도와 같은 척도이고 휠 속도와는 다르다
    // (K7 실측 6.6% 높음). 두 척도를 잇는 비율을 여기서 학습한다.
    float cluster_speed_kph = 0.0f;
    float driver_set_speed_kph = 0.0f;
    bool vision_lead_updated = false;
    // 모델 앞차가 유효하고 고정한 확률 문턱(kLeadProbabilityThreshold)을 넘었다. 문턱은 controlsd가 본다.
    bool vision_lead_valid = false;
    float vision_lead_distance_m = 0.0f;
    float vision_lead_relative_speed_mps = 0.0f;
};

struct AdaptiveCruiseOutput {
    bool session_valid = false;
    bool active = false;
    bool lead_valid = false;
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
        // 운전자가 의도한 상한. 운전자의 버튼만 바꾼다(driver_set).
        float maximum_speed_kph = 0.0f;
        // 차량의 실제 설정 속도에 대한 우리 추정. 이 차는 설정 속도를 CAN으로
        // 보고하지 않으므로(SCC 없음) 자기 명령을 적산하고, 차의 움직임으로 고친다
        // (correct_estimate, reanchor_after_driver).
        float commanded_speed_kph = 0.0f;
        double last_press_s = -1.0;  // 우리나 운전자가 마지막으로 누른 시각
        int unconfirmed_button = 0;  // 추정이 맞은 것을 본 뒤 마지막으로 누른 버튼. 0이면 누르지 않았다
        float settled_kph = -1.0f;   // 추정을 고친 정착 속도. 차가 거기를 벗어나면 음수로 지운다
        // 버튼 판단에 쓰는 목표 속도. 내려갈 때는 바로, 앞차를 따라 올라갈 때는 천천히 따라간다(smooth_target).
        // 음수면 없음.
        float smoothed_target_kph = -1.0f;
        double driver_press_s = -1.0;  // 운전자가 마지막으로 누른 시각. 그 뒤 kDriverSettleS는 자동 명령을 쉰다
        int reanchor_button = 0;       // 실측을 기다리는 운전자 버튼. 0이면 없다
        int presses_ahead = 0;         // 차가 한창 빨라지는 동안 누른 RES+ 수
        // 누르고 있는 버튼과 남은 프레임
        int command_button = 0;
        int command_frames_remaining = 0;

        // 운전자가 버튼을 눌러 설정이 이 속도가 됐다. SET-면 천장도 그 속도, RES+면 천장보다 높을 때만 올린다.
        void driver_set(int button, float speed_kph);
    };

    // 비전 앞차 거리·상대속도 필터. 가까워지는 거리는 빨리, 멀어지는 거리는 천천히 따라가고,
    // kLeadHoldS보다 오래 끊겼다가 다시 보이면 새 값에서 시작한다. 먼 앞차는 kLeadConfirmS 동안 보여야 앞차로 친다.
    struct LeadFilter {
        float distance_m = 0.0f;
        float relative_speed_mps = 0.0f;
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

    // 클러스터 속도가 정착했는지 본다. 막 줄기 시작했거나 오르내리는 꼭대기의 속도를 설정 속도로 읽지 않게, 가감속이
    // 있으면(still이 아니면) 처음부터 다시 센다.
    struct ClusterSteady {
        float ref_kph = 0.0f;
        double ref_s = -1.0;
        // 클러스터 속도가 폭 안에 머문 시간
        double update(bool still, float speed_kph, double now_s);
    };

    // 휠 속도로 본 실제 가감속(1초 필터). 차가 이미 설정 속도 쪽으로 움직이는지 판단한다.
    struct SpeedTrend {
        float accel_mps2 = 0.0f;
        float peak_mps2 = 0.0f;  // 크루즈가 최근에 낸 가장 큰 가속. kPeakAccelDecayS로 잊는다
        float last_kph = -1.0f;
        void update(float speed_kph, double dt_s, bool pedal_free);
    };

    void teardown_session(const AdaptiveCruiseInput &input, const Tick &tick);
    void track_driver_adjustment(const AdaptiveCruiseInput &input, Tick *tick);
    void begin_session_if_ready(const AdaptiveCruiseInput &input, const Tick &tick);
    void reanchor_after_driver(const AdaptiveCruiseInput &input, const Tick &tick);
    void correct_estimate(const AdaptiveCruiseInput &input, const Tick &tick);
    float target_speed(const AdaptiveCruiseInput &input, const Tick &tick) const;
    float smooth_target(const Tick &tick, float target_speed_kph, double dt_s);
    int pace_buttons(const AdaptiveCruiseInput &input, const Tick &tick, float target_speed_kph, bool active);

    AdaptiveCruiseParams params_;
    Session session_;
    Session previous_session_;  // 브레이크나 취소로 끝난 세션. RES로 다시 걸면 이어간다
    LeadFilter lead_;
    DisplayScale display_scale_;
    ClusterSteady cluster_steady_;
    SpeedTrend speed_trend_;
    int previous_driver_main_button_ = 0;
    int previous_driver_button_ = 0;
    double last_accelerator_override_s_ = -1.0;
    double last_update_s_ = -1.0;
};
