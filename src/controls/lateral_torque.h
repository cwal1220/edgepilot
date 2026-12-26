#pragma once

// openpilot latcontrol_torque(v0.11)의 C++ 이식.

#include <cstdint>

#include "controls/control_params.h"

// 보내는 조향 토크의 부호. 이 코드의 횡제어는 오른쪽이 양수이고 MDPS 토크(LKAS11 요청, MDPS12 운전자
// 토크)는 왼쪽이 양수다(현대·기아 공통, openpilot과 같다). 토크 제한과 운전자 토크 비교는 MDPS 쪽 부호로
// 한다.
constexpr int kTorqueOutputSign = -1;

// 학습값. 상류 controlsd가 vehicleParameters·lateralTorqueParameters를 쓰는 자리다. *_learned가 거짓인 쪽은
// SteeringParams를 그대로 쓴다. 학습기는 값을 낸 적이 있으면 참으로 내고(LateralLearners::live), 컨트롤러는 설정
// 스위치(use_live_*_params)가 꺼져 있으면 거짓으로 바꿔 넘긴다(LateralController::live_params).
struct LiveLateralParams {
    bool vehicle_learned = false;  // paramsd: SR·강성·영점 합계·롤
    float steer_ratio = 0.0f;
    float stiffness_factor = 1.0f;
    float angle_offset_deg = 0.0f;
    float roll_rad = 0.0f;        // 양수 = 오른쪽이 낮다
    bool torque_learned = false;  // torqued 필터값
    float lat_accel_factor = 0.0f;
    float lat_accel_offset = 0.0f;
    float friction = 0.0f;
};

// 단일 트랙 차량 모델(opendbc VehicleModel, 단위 질량). 학습값을 쓰면(live.vehicle_learned) paramsd의 SR·강성
// 배율·조향각 영점 합계·롤, 아니면 SteeringParams의 사전값이다. 값이라 상태도 호출 순서도 없다.
struct VehicleModel {
    float steer_ratio = 1.0f;
    float slip_factor = 0.0f;  // 상류 calc_slip_factor(단위 질량), 늘 음수
    float angle_offset_deg = 0.0f;
    bool use_roll = false;  // 학습 롤을 곡률에 넣는다(vehicle_learned)
    float roll_rad = 0.0f;

    static VehicleModel make(const SteeringParams &params, const LiveLateralParams &live = LiveLateralParams{});
    // 조향각(rad, 영점 뺀 값)이 만드는 곡률(상류 calc_curvature 부호, 롤 없음)
    float curvature(float steering_angle_rad, float speed_mps) const;
    // opendbc VehicleModel.roll_compensation
    float roll_compensation(float speed_mps) const;
    // 조향각(도, MDPS 부호)이 만드는 곡률(영점·롤 포함, 제어 부호). 컨트롤러의 실제 곡률과, 운전자가 넘겨받은 회전을
    // 계획과 견주는 판정(plan_vs_wheel)이 쓴다.
    float curvature_at_angle(float speed_mps, float steering_angle_deg) const;
};

// 토크 컨트롤러의 출력 한계(정규화, 0..1): steer_torque_max / kHyundaiSteerMax. 출력·적분기 묶음과 포화 판정이 쓴다.
float torque_output_limit(const SteeringParams &params);

class TorqueController {
public:
    // update의 측정과 요청(틱마다). 기본값은 학습값·편경사가 없고 운전자가 핸들을 잡지 않은 상태다.
    struct Input {
        // 상류 CC.latActive. 거짓이면 토크 0을 내고 PID 상태를 지운다(상류 #24606은 적분기를 남기지만 폐루프
        // 재생에서 정차 뒤 차선 오차를 키워 지운다, update 참고). 요청 버퍼와 저크 필터는 늘 갱신한다. 다시 참이 된
        // 뒤 지연 틱 수만큼은 오차 없이 피드포워드만 낸다.
        bool active = false;
        float speed_mps = 0.0f;
        float desired_curvature = 0.0f;
        float steering_angle_deg = 0.0f;
        bool steering_pressed = false;
        bool steer_limited_by_safety = false;
        // 비교 지연(상류 LatControlTorque.update의 lat_delay). 요청 버퍼에서 이만큼 전의 요청을 지금 측정과
        // 비교한다. 컨트롤러는 torque_compare_delay(기본 0.3초)를 넘기고, 0이면 경로 지연(lagd 추정 또는
        // steer_actuator_delay)을 넘긴다(LateralController::torque_compare_delay_s).
        float lat_delay_s = 0.0f;
        float yaw_rate_rad_s = 0.0f;
        bool yaw_rate_valid = false;
        float road_bank_lat_accel = 0.0f;
        // 차로 유지 법칙이 조향하는 몫(LateralTarget::lane_keeping_share). 이만큼의 토크를 inverse_torque가 낸다.
        float lane_keeping_share = 0.0f;
        LiveLateralParams live{};
    };

    // openpilot LatControlTorque와 같은 형태로 조향 토크를 계산한다. PID는 횡가속 공간에서 돈다.
    int update(const Input &in, const SteeringParams &params);

    // 현재 조향각/속도에서 차량 모델로 실제 곡률을 내고, 로그용 조향각·요레이트 곡률을 남긴다.
    float estimate_actual_curvature(float speed_mps, float steering_angle_deg, const VehicleModel &model,
                                    float yaw_rate_rad_s = 0.0f, bool yaw_rate_valid = false);

    float normalized_output() const { return normalized_output_; }
    float error() const { return error_; }
    float feedforward() const { return feedforward_; }
    // PID 적분항(횡가속도 공간, 상류 LateralTorqueState.i)
    float integral() const { return i_; }
    // 유한하지 않은 입력(오차·피드포워드·이득) 때문에 토크 0을 낸 틱 수(처음부터 센다)
    uint64_t nonfinite_ticks() const { return nonfinite_ticks_; }
    float actual_curvature() const { return actual_curvature_; }
    // 마지막 틱에 오차를 쓰지 않았는가: 비활성이거나, 조향을 다시 시작한 뒤 비교 지연이 아직 지나지 않았다.
    bool ignores_error() const { return ignores_error_; }
    // 조향각 차량 모델 곡률(제어가 쓰는 실제 곡률)과 ESP12 요레이트 곡률(주행 로그용).
    float actual_curvature_vm() const { return actual_curvature_vm_; }
    float actual_curvature_yaw() const { return actual_curvature_yaw_; }

private:
    // 상류 torque_params: torqued를 쓰면 학습값, 아니면 SteeringParams의 사전값.
    struct TorqueTuning {
        float lat_accel_factor = 1.0f;
        float friction = 0.0f;  // 토크 공간(상류도 그렇다)
        float lat_accel_offset = 0.0f;
    };
    static TorqueTuning torque_tuning(const SteeringParams &params, const LiveLateralParams &live);

    // 상류 common/pid.py PIDController.update(k_d 0). 횡가속도 공간에서 돌고 출력과 적분기는
    // ±limit(= latAccelFactor, 상류 update_limits)로 묶인다. kp는 속도별 곡선에 저속 직선 배율을 곱한 값이다.
    float pid_update(float error, float feedforward, bool freeze_integrator, float kp, float ki, float limit);

    // 핸들 플랜트의 역으로 낸 토크(정규화, 오른쪽이 +): 요청대로 핸들을 돌리는 데 드는 토크에, 핸들이 늦게 따라오는
    // 만큼과 마찰을 미리 더하고 남은 오차를 PI로 지운다. 요청을 PID보다 0.06~0.1초 일찍 따르며, 차로 유지 법칙의
    // 가중치와 함께 맞췄다.
    float inverse_torque(const Input &in, const SteeringParams &params, float actual_lat_accel, bool freeze_integrator,
                         float limit, float pid_torque);

    // back 틱 전에 낸 요청(횡가속도, 0이면 이번 틱)
    float request_before(int back) const {
        return lat_accel_request_[(request_head_ - back + kRequestBufferLen) % kRequestBufferLen];
    }

    // PID 항(횡가속도 공간). 비활성이면 지운다.
    float p_ = 0.0f;
    float i_ = 0.0f;
    float f_ = 0.0f;
    float normalized_output_ = 0.0f;
    float error_ = 0.0f;
    float feedforward_ = 0.0f;
    uint64_t nonfinite_ticks_ = 0;
    float actual_curvature_ = 0.0f;
    float actual_curvature_vm_ = 0.0f;
    float actual_curvature_yaw_ = 0.0f;

    // 지연 보정 링버퍼(100Hz 1초): 오차 = delay 전 요청 - 지금 측정.
    static constexpr int kRequestBufferLen = 100;
    float lat_accel_request_[kRequestBufferLen] = {};
    int request_head_ = 0;
    // 조향을 시작한 뒤 지난 활성 틱 수(kRequestBufferLen에서 멈춘다). 지연 틱 수보다 작으면 오차를 쓰지 않는다(update).
    int active_ticks_ = 0;
    bool ignores_error_ = true;
    // 저크 선행 마찰용 1.2Hz 저역통과 상태
    float jerk_filtered_ = 0.0f;
    // inverse_torque의 요청 기울기(m/s³)와 적분항(m/s²)
    float inverse_slope_ = 0.0f;
    float inverse_i_ = 0.0f;
};
