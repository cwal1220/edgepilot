#pragma once

// 차 제원과 차량 모델 기준값. 상류 opendbc car/__init__.py의 CarSpecs(이 차의 값), VehicleDynamicsParams(시빅
// 기준값), scale_tire_stiffness_per_mass와 같다.

#include <algorithm>
#include <utility>

// KIA K7 YG HEV: 축거, 무게중심에서 앞차축까지(축거 비율). 상류도 차종 상수다.
constexpr float kWheelbaseM = 2.855f;
constexpr float kCenterToFrontRatio = 0.4f;
constexpr float kCenterToFrontM = kWheelbaseM * kCenterToFrontRatio;

// 카메라 레버(m) = kCameraLeverM − kCameraLeverPerV2·v²(0 밑이면 0): 곡선에서 카메라 점의 진행 방향이 차체 축보다
// 레버·곡률만큼 바깥이다(타이어 미끄럼). 정상 곡선에서 카메라 위치의 차선 방향 대 곡률로 쟀다(51~88 km/h의 네 점,
// docs/closed-loop-replay.md의 Pose correction). 차선 MPC의 회전 반경(lateral_planner)과 폐루프 재생의 카메라 점
// 이동(replay_closed_loop)이 같이 쓴다.
constexpr double kCameraLeverM = 2.33;
constexpr double kCameraLeverPerV2 = 0.0029;

inline double camera_lever_m(double speed_mps) {
    return std::max(0.0, kCameraLeverM - kCameraLeverPerV2 * speed_mps * speed_mps);
}

// 뒷차축에서 카메라까지의 앞뒤 거리(m). 27 km/h 아래에서는 타이어가 거의 미끄러지지 않아 카메라 점이 이만큼 앞에서
// 돈다. 녹화의 모델 pose(옆 속도/앞 속도 대 곡률)로 쟀다: 1.5~7.5 m/s에서 2.0~2.1 m.
constexpr double kCameraAheadM = 2.05;

// 차선 MPC의 회전 반경(m): 카메라 레버를 이 값에서 묶는다(60 km/h 아래에서만 달라진다). 레버 식은 51~88 km/h의 네 점에
// 맞춘 것이라 그 아래는 잰 값이 없고, 식 그대로면 60 km/h 아래 곡선에서 차가 바깥에 섰다(docs/closed-loop-replay.md의
// Pose correction).
constexpr double kLaneMpcRotationRadiusMaxM = 1.5;

inline double lane_mpc_rotation_radius_m(double speed_mps) {
    return std::min(kLaneMpcRotationRadiusMaxM, camera_lever_m(speed_mps));
}

// VehicleDynamicsParams: 시빅(1326 kg + 짐 136 kg). 강성과 관성은 이 질량으로 나눈 값으로 쓴다. 강성이 질량에
// 비례해 차량 모델에서 질량이 약분되므로 상류처럼 단위 질량으로 계산한다.
constexpr double kCivicMass = 1462.0;
constexpr double kCivicWheelbase = 2.70;
constexpr double kCivicCenterToFrontRatio = 0.4;
constexpr double kCivicInertia = 2500.0;
constexpr double kCivicTireStiffnessFront = 192150.0;
constexpr double kCivicTireStiffnessRear = 202500.0;

// opendbc scale_tire_stiffness_per_mass: (앞, 뒤) 강성. 연산 순서도 상류와 같다.
template <typename T>
std::pair<T, T> scale_tire_stiffness_per_mass(T wheelbase, T center_to_front, T tire_stiffness_factor) {
    const T civic_wheelbase = static_cast<T>(kCivicWheelbase);
    const T civic_center_to_front = civic_wheelbase * static_cast<T>(kCivicCenterToFrontRatio);
    const T civic_center_to_rear = civic_wheelbase - civic_center_to_front;
    const T center_to_rear = wheelbase - center_to_front;
    const T front = static_cast<T>(kCivicTireStiffnessFront) * tire_stiffness_factor / static_cast<T>(kCivicMass) *
                    (center_to_rear / wheelbase) / (civic_center_to_rear / civic_wheelbase);
    const T rear = static_cast<T>(kCivicTireStiffnessRear) * tire_stiffness_factor / static_cast<T>(kCivicMass) *
                   (center_to_front / wheelbase) / (civic_center_to_front / civic_wheelbase);
    return {front, rear};
}
