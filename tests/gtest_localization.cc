// locationd(PoseKalman·LocationEstimator)와 lagd(LateralLagEstimator) 이식 검사.
// lagd의 상관·신뢰도는 upstream 식을 그대로 옮긴 파이썬(FFT 방식)과 같은 입력에서 대조한다.
#include "common/ipc_messages.h"
#include "localization/lateral_lag.h"
#include "localization/localization_pipeline.h"
#include "localization/location_estimator.h"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;

// 파이썬 upstream 이식(lagd.py actuator_delay, FFT 마스크 정규화 상관)으로 구한 값.
// 같은 식의 입력: 0.33 s 늦고 0.9배인 응답 + 13 rad/s 잡음, 7초마다 한 구간씩 마스크.
TEST(Localization, LagdMatchesUpstreamCorrelation) {
    const int n = 1200;
    std::vector<double> des(n), act(n);
    std::vector<bool> mask(n);
    for (int i = 0; i < n; ++i) {
        const double t = i * 0.05, td = t - 0.33;
        des[i] = std::sin(0.7 * t) + 0.5 * std::sin(1.9 * t + 1.0);
        act[i] = 0.9 * (std::sin(0.7 * td) + 0.5 * std::sin(1.9 * td + 1.0)) + 0.05 * std::sin(13.0 * t);
        mask[i] = std::fmod(std::floor(t / 7.0), 3.0) != 0.0;
    }
    const auto e = LateralLagEstimator::masked_smooth(des, mask);
    const auto a = LateralLagEstimator::masked_smooth(act, mask);
    const auto r = LateralLagEstimator::actuator_delay(e, a, mask, 0.05, 0.15, 0.65);
    EXPECT_NEAR(r.lag, 0.330126928, 1e-6);
    EXPECT_NEAR(r.corr, 0.998941686, 1e-6);
    EXPECT_NEAR(r.confidence, 0.6, 1e-9);
}

// 봉우리가 하나뿐인 정상 추정의 신뢰도도 upstream과 같다. upstream은 구간을 고르는 키가 실제 봉우리보다 min_lag
// 표본만큼 앞이라 -1이 되는데, numpy에서 -1은 마지막 구간이라 그 봉우리 구간을 집는다. 예전 이식은 '구간 없음'으로
// 보고 신뢰도 0을 내 거의 모든 추정을 버렸다(lagd가 멈춰 보였다). 기준값은 upstream 함수를 그대로 돌린 것이다.
TEST(Localization, LagdConfidenceOfASinglePeakMatchesUpstream) {
    const int n = 1200;
    const double freqs[] = {0.31, 0.53, 0.89, 1.37, 1.91, 2.63, 3.17};
    const double phases[] = {0.0, 1.1, 2.3, 0.4, 1.7, 2.9, 0.8};
    const auto signal = [&](double t) {
        double s = 0.0;
        for (int i = 0; i < 7; ++i) s += std::sin(freqs[i] * 2.0 * kPi * t * 0.3 + phases[i]) / (1 + i);
        return s;
    };
    struct Case {
        double lag, est, corr, confidence;
    };
    for (const Case c : {Case{0.40, 0.400078884, 0.999741055, 0.75}, Case{0.62, 0.6, 0.999324928, 0.70}}) {
        std::vector<double> des(n), act(n);
        std::vector<bool> mask(n, true);
        for (int i = 0; i < n; ++i) {
            const double t = i * 0.05;
            des[i] = signal(t);
            act[i] = 0.9 * signal(t - c.lag) + 0.03 * std::sin(13.0 * t);
        }
        auto e = LateralLagEstimator::masked_smooth(des, mask);
        auto a = LateralLagEstimator::masked_smooth(act, mask);
        const auto r = LateralLagEstimator::actuator_delay(e, a, mask, 0.05, 0.15, 0.65);
        EXPECT_NEAR(r.lag, c.est, 1e-6) << c.lag;
        EXPECT_NEAR(r.corr, c.corr, 1e-6) << c.lag;
        EXPECT_NEAR(r.confidence, c.confidence, 1e-9) << c.lag;
    }
}

// 20 Hz로 60초 넘게 조건을 만족하는 주행을 넣으면 블록이 차고 진짜 지연을 낸다. 두 사인파의
// 합은 상관 봉우리가 넓어 upstream 신뢰도가 0.6이라, 블록 로직을 보려고 기준만 0.5로 낮춘다
// (신뢰도 계산 자체는 위 검사가 upstream과 대조한다).
TEST(Localization, LagdEstimatesDelayFromDriving) {
    LateralLagConfig config;
    config.initial_lag = 0.34;
    config.min_confidence = 0.5;
    LateralLagEstimator lag(config);
    const double true_lag = 0.28, v = 20.0;
    auto kappa = [](double t) { return 0.002 * std::sin(0.9 * t) + 0.001 * std::sin(2.3 * t + 0.5); };
    int estimates = 0;
    for (int i = 0; i < 20 * 400; ++i) {
        const double t = 100.0 + i * 0.05;
        LateralLagInput in;
        in.t = t;
        in.lat_active = true;
        in.v_ego = v;
        in.desired_curvature = kappa(t);
        in.yaw_rate = kappa(t - true_lag) * v;
        in.pose_valid = in.calib_valid = true;
        lag.update_points(in);
        if (i % 5 == 0 && lag.update_estimate()) ++estimates;
        const LateralLagOutput so_far = lag.output();
        if (so_far.valid_blocks < 5) {
            ASSERT_EQ(so_far.lateral_delay, config.initial_lag) << "5블록 전에는 초기값";
        }
    }
    const LateralLagOutput out = lag.output();
    EXPECT_GE(out.valid_blocks, 5) << "추정 " << estimates << "개";
    EXPECT_EQ(out.status, LateralLagStatus::Estimated);
    EXPECT_NEAR(out.lateral_delay, true_lag, 0.02);
    // 저장한 추정으로 다시 시작하면 블록과 값을 이어 간다
    LateralLagEstimator again(config);
    ASSERT_TRUE(again.restore(lag.persist_data()));
    EXPECT_EQ(again.output().valid_blocks, out.valid_blocks);
    EXPECT_NEAR(again.output().lateral_delay, out.estimate, 1e-5);
    // steer_actuator_delay(초기값)를 바꿔도 측정한 블록은 차의 지연이라 이어 쓴다(상류도 차종·버전만 본다)
    LateralLagConfig changed = config;
    changed.initial_lag = 0.42;
    LateralLagEstimator retuned(changed);
    ASSERT_TRUE(retuned.restore(lag.persist_data()));
    EXPECT_EQ(retuned.output().valid_blocks, out.valid_blocks);
    EXPECT_NEAR(retuned.output().estimate, out.estimate, 1e-5);
}

// 조향이 쉬는 동안에는 60초 창에 쓸 수 있는 점이 아직 많아도 새로 추정하지 않는다: 같은 점으로 다시 재면 블록이
// 거저 차서 측정이 끝난 것처럼 보인다.
TEST(Localization, LagdNeedsNewPointsForEachEstimate) {
    LateralLagConfig config;
    config.min_confidence = 0.5;
    LateralLagEstimator lag(config);
    auto kappa = [](double t) { return 0.002 * std::sin(0.9 * t) + 0.001 * std::sin(2.3 * t + 0.5); };
    int driving = 0, resting = 0;
    size_t points_at_rest = 0;
    for (int i = 0; i < 20 * 140; ++i) {
        const bool steering = i < 20 * 120;
        LateralLagInput in;
        in.t = 100.0 + i * 0.05;
        in.lat_active = steering;
        in.v_ego = 20.0;
        in.desired_curvature = kappa(in.t);
        in.yaw_rate = kappa(in.t - 0.3) * in.v_ego;
        in.pose_valid = in.calib_valid = true;
        lag.update_points(in);
        if (i % 5 == 0 && lag.update_estimate()) ++(steering ? driving : resting);
        points_at_rest = lag.okay_points();
    }
    EXPECT_GT(driving, 100);
    EXPECT_GE(points_at_rest, 500u) << "창에는 추정할 만큼 남아 있다";
    EXPECT_LE(resting, 1) << "마지막 새 점까지만 추정한다";
}

// steering.json의 steer_actuator_delay가 lagd 초기값이 된다: controlsd 로더와 같은 범위로 자르고, 없으면 기본값을
// 둔다
TEST(Localization, InitialLagFromSteeringJson) {
    LateralLagConfig config;
    const double prior = config.initial_lag;
    apply_steering_initial_lag(R"({"steer_actuator_delay": 0.55})", &config);
    EXPECT_NEAR(config.initial_lag, 0.55, 1e-6);
    config.initial_lag = prior;
    apply_steering_initial_lag(R"({"steer_max": 384})", &config);
    EXPECT_EQ(config.initial_lag, prior) << "키가 없으면 그대로";
    apply_steering_initial_lag(R"({"steer_actuator_delay": 3})", &config);
    EXPECT_NEAR(config.initial_lag, 1.0, 1e-6) << "controlsd처럼 1.0으로 자른다";
}

// 40 km/h 아래(min_vego)는 쓰지 않는다. 같은 곡률을 그 위에서 달리면 추정이 쌓인다.
TEST(Localization, LagdSkipsLowSpeed) {
    const auto progress_at = [](double v_ego) {
        LateralLagConfig config;
        config.min_confidence = 0.5;  // LagdEstimatesDelayFromDriving과 같은 사인파
        LateralLagEstimator lag(config);
        const auto kappa = [](double t) { return 0.005 * std::sin(0.9 * t) + 0.0025 * std::sin(2.3 * t + 0.5); };
        for (int i = 0; i < 20 * 100; ++i) {
            LateralLagInput in;
            in.t = 50.0 + i * 0.05;
            in.lat_active = in.pose_valid = in.calib_valid = true;
            in.v_ego = v_ego;
            in.desired_curvature = kappa(in.t);
            in.yaw_rate = kappa(in.t - 0.28) * v_ego;
            lag.update_points(in);
            if (i % 5 == 0) lag.update_estimate();
        }
        return lag.output().cal_perc;
    };
    EXPECT_GT(progress_at(12.0), 0);
    EXPECT_EQ(progress_at(10.0), 0);
}
// 정차: 기울어진 보드의 가속도(중력)와 자이로 바이어스를 넣으면 roll·pitch와 바이어스가 수렴한다.
TEST(Localization, PoseKalmanConvergesAtRest) {
    LocationEstimator loc;
    const double pitch = 3.0 * kPi / 180.0, roll = -1.5 * kPi / 180.0;
    const double g = 9.81;
    // 기기 좌표계 중력 측정: device_from_ned · (0,0,−g)
    const double ax = g * std::sin(pitch), ay = -g * std::cos(pitch) * std::sin(roll),
                 az = -g * std::cos(pitch) * std::cos(roll);
    const double bias_z = 0.02;  // rad/s, 기기 z
    // 칩 좌표로 되돌린다: device = (−z, x, −y) → chip = (y_dev, −z_dev, −x_dev)
    const float accel_chip[3] = {static_cast<float>(ay), static_cast<float>(-az), static_cast<float>(-ax)};
    const float gyro_chip[3] = {0.0f, static_cast<float>(-bias_z), 0.0f};
    const float zero[3] = {0, 0, 0}, small[3] = {0.05f, 0.05f, 0.05f};
    const double calib[3] = {0, 0, 0};
    loc.handle_calibration(calib);
    loc.set_imu_extrinsic(calib);  // 칩 축만 본다
    for (int i = 0; i < 104 * 60; ++i) {
        const double t = 10.0 + i / 104.0;
        loc.handle_car_speed(t, 0.0, true);  // 정차(CAN 차속 0)
        loc.handle_imu(t, accel_chip, gyro_chip);
        if (i % 5 == 0) loc.handle_camera_odometry(t + 0.02, zero, zero, small, small);
    }
    const LivePoseEstimate p = loc.estimate(10.0 + 60.0);
    EXPECT_TRUE(p.filter_valid && p.inputs_ok && p.sensors_ok && p.posenet_ok);
    EXPECT_NEAR(p.orientation_ned[0], roll, 0.2 * kPi / 180.0);
    EXPECT_NEAR(p.orientation_ned[1], pitch, 0.2 * kPi / 180.0);
    EXPECT_NEAR(loc.filter().x()[PoseKalman::kGyroBias + 2], bias_z, 0.003);
    EXPECT_NEAR(p.angular_velocity_device[2], 0.0, 0.003);
}

// 일정한 오른쪽 선회: 자이로와 카메라 회전이 같은 요레이트를 말하면 각속도가 그 값이다.
TEST(Localization, PoseKalmanTracksYawRate) {
    LocationEstimator loc;
    const double w = 0.1, v = 15.0, g = 9.81;
    const float gyro_chip[3] = {0.0f, static_cast<float>(-w), 0.0f};  // 기기 z(아래) = −칩 y
    // 원심: 기기 y 가속 = w·v(ω×v의 y), 중력 z = −g
    const float accel_chip[3] = {static_cast<float>(w * v), static_cast<float>(g), 0.0f};
    const float trans[3] = {static_cast<float>(v), 0, 0};
    const float rot[3] = {0, 0, static_cast<float>(w)};
    const float stds[3] = {0.1f, 0.1f, 0.1f};
    const double calib[3] = {0, 0, 0};
    loc.handle_calibration(calib);
    loc.set_imu_extrinsic(calib);
    for (int i = 0; i < 104 * 30; ++i) {
        const double t = 20.0 + i / 104.0;
        loc.handle_car_speed(t, v, true);
        loc.handle_imu(t, accel_chip, gyro_chip);
        if (i % 5 == 0) loc.handle_camera_odometry(t + 0.05, trans, rot, stds, stds);
    }
    const LivePoseEstimate p = loc.estimate(50.0);
    EXPECT_NEAR(p.angular_velocity_device[2], w, 0.005);
    EXPECT_NEAR(p.velocity_device[0], v, 0.3);
    const double calib_rpy[3] = {0, 0, 0};
    EXPECT_NEAR(calibrate_pose(p, calib_rpy).angular_velocity[2], w, 0.005) << "보정 좌표계 요레이트";
}

// 카메라는 IMU 묶음(~100 ms) 앞에 몰려 들어가 마지막 프레임 하나가 자이로 ~10표본을 가린다.
// 상류(도착 순서, 프레임당 ~5표본)처럼 나쁜 프레임 하나로는 inputs_ok가 내려가지 않고, 연달아
// 나쁘면 내려간다.
TEST(Localization, GyroCrossCheckToleratesOneBadCameraFrame) {
    const double w = 0.1, v = 15.0, g = 9.81;
    const float gyro_chip[3] = {0.0f, static_cast<float>(-w), 0.0f};
    const float accel_chip[3] = {static_cast<float>(w * v), static_cast<float>(g), 0.0f};
    const float trans[3] = {static_cast<float>(v), 0, 0};
    const float rot[3] = {0, 0, static_cast<float>(w)};
    const float stds[3] = {0.1f, 0.1f, 0.1f};
    const float bad_rot[3] = {0, 0, static_cast<float>(w - 0.5)};  // 급회전 중 모델이 틀린 요레이트
    const float tight[3] = {0.001f, 0.001f, 0.001f};               // ×10 → 교차검사 한계 0.3 rad/s
    const double calib[3] = {0, 0, 0};
    for (const int bad_frames : {1, 2}) {
        SCOPED_TRACE(bad_frames);
        LocationEstimator loc;
        loc.handle_calibration(calib);
        loc.set_imu_extrinsic(calib);
        int i = 0;
        auto imu = [&](int n) {
            for (int k = 0; k < n; ++k, ++i) {
                const double t = 20.0 + i / 104.0;
                loc.handle_car_speed(t, v, true);
                loc.handle_imu(t, accel_chip, gyro_chip);
            }
        };
        while (i < 104 * 20) {  // imu()가 i를 올린다
            const double t = 20.0 + i / 104.0;
            if (i % 5 == 0) loc.handle_camera_odometry(t + 0.1, trans, rot, stds, stds);
            imu(1);
        }
        ASSERT_TRUE(loc.estimate(20.0 + i / 104.0).inputs_ok);
        for (int f = 0; f < bad_frames; ++f) {
            loc.handle_camera_odometry(20.0 + i / 104.0 + 0.1, trans, bad_rot, stds, tight);
            imu(11);  // 묶음 하나가 이 프레임 뒤에 통째로 들어온다
        }
        EXPECT_GE(loc.counters().gyro_cross_check, 11u * bad_frames) << "가린 자이로는 버린다";
        const bool gyro_invalid = (loc.invalid_service_mask() & kLocalizationInvalidGyro) != 0;
        EXPECT_EQ(gyro_invalid, bad_frames == 2);
    }
}

// 늦게 온 관측을 되감아 넣으면, 처음부터 시간순으로 넣은 것과 결과가 같다.
TEST(Localization, PoseKalmanRewindMatchesInOrder) {
    using K = PoseKalman::Kind;
    PoseKalman in_order, rewound;
    struct Obs {
        double t;
        K kind;
        PoseKalman::Vec3 z;
    };
    std::vector<Obs> obs;
    for (int i = 0; i < 60; ++i) {
        const double t = 1.0 + i * 0.01;
        obs.push_back({t, K::Gyro, {0.001 * i, -0.002, 0.05}});
        obs.push_back({t, K::Accel, {0.1, 0.2, -9.8}});
    }
    const Obs late = {1.25, K::CameraRotation, {0.0, 0.0, 0.06}};
    std::vector<Obs> sorted = obs;
    sorted.push_back(late);
    std::stable_sort(sorted.begin(), sorted.end(), [](const Obs &a, const Obs &b) { return a.t < b.t; });
    for (const Obs &o : sorted) in_order.predict_and_observe(o.t, o.kind, o.z, PoseKalman::default_noise(o.kind));
    for (const Obs &o : obs) rewound.predict_and_observe(o.t, o.kind, o.z, PoseKalman::default_noise(o.kind));
    ASSERT_TRUE(rewound.predict_and_observe(late.t, late.kind, late.z, PoseKalman::default_noise(late.kind)));
    for (int i = 0; i < PoseKalman::kN; ++i) EXPECT_NEAR(rewound.x()[i], in_order.x()[i], 1e-9) << "상태 " << i;
    EXPECT_FALSE(rewound.predict_and_observe(0.2, K::Gyro, {0, 0, 0}, PoseKalman::default_noise(K::Gyro)))
        << "0.8초보다 오래된 관측은 거부";
}

// 같은 시각의 카메라 회전·이동을 한 번에 넣으면(되감기 한 번) 하나씩 넣은 것과 비트까지 같다. 과거 시각이든
// 지금이든 같다.
TEST(Localization, PoseKalmanSameTimeObservationsMatchOneByOne) {
    using K = PoseKalman::Kind;
    PoseKalman one_by_one, together;
    for (int i = 0; i < 60; ++i) {
        const double t = 1.0 + i * 0.01;
        for (PoseKalman *kf : {&one_by_one, &together}) {
            kf->predict_and_observe(t, K::Gyro, {0.001 * i, -0.002, 0.05}, PoseKalman::default_noise(K::Gyro));
            kf->predict_and_observe(t, K::Accel, {0.1, 0.2, -9.8}, PoseKalman::default_noise(K::Accel));
        }
    }
    const PoseKalman::Vec3 rot = {0.0, 0.01, 0.06}, trans = {20.0, 0.1, -0.05}, noise = {0.01, 0.02, 0.03};
    for (const double t : {1.25, 1.75}) {  // 1.25는 과거(되감기), 1.75는 필터보다 뒤
        SCOPED_TRACE(t);
        ASSERT_TRUE(one_by_one.predict_and_observe(t, K::CameraRotation, rot, noise));
        ASSERT_TRUE(one_by_one.predict_and_observe(t, K::CameraTranslation, trans, noise));
        ASSERT_TRUE(
            together.predict_and_observe(t, {{K::CameraRotation, rot, noise}, {K::CameraTranslation, trans, noise}}));
        EXPECT_EQ(together.t(), one_by_one.t());
        for (int i = 0; i < PoseKalman::kN; ++i) {
            EXPECT_EQ(together.x()[i], one_by_one.x()[i]) << "상태 " << i;
            for (int j = 0; j < PoseKalman::kN; ++j)
                ASSERT_EQ(together.p()[i][j], one_by_one.p()[i][j]) << i << "," << j;
        }
    }
}

// 파이프라인: 조향 지연 lag만큼 늦게 따라오는 선회를 IMU 묶음·모델 상태·제어 상태로 넣는다.
// 모델 상태는 캡처보다 늦게, IMU는 묶음으로 도착한다(보드와 같은 순서).
struct PipelineRun {
    LocalizationState last{};
    LateralLagOutput lag{};
    int outputs = 0;
};

// hud_flags·driver_torque는 모든 제어 상태에 그대로 싣는다(lagd 입력 판정 시험).
PipelineRun run_pipeline(double batch_s, double true_lag, double seconds, uint32_t hud_flags = 0,
                         int driver_torque = 0) {
    LateralLagConfig config;
    config.min_confidence = 0.5;  // 합성 사인파의 신뢰도(LagdEstimatesDelayFromDriving 참고)
    LocalizationPipeline pipeline(config);
    const double v = 20.0, g = 9.81, t0 = 100.0;
    auto kappa = [](double t) { return 0.002 * std::sin(0.9 * t) + 0.001 * std::sin(2.3 * t + 0.5); };
    auto yaw = [&](double t) { return kappa(t - true_lag) * v; };
    PipelineRun run;
    ImuBatch batch{};
    double next_model = t0, next_control = t0, batch_start = t0;
    for (int i = 0; i < static_cast<int>(seconds * 104); ++i) {
        const double t = t0 + i / 104.0;
        while (next_control <= t) {
            ControlState cs{};
            cs.timestamp_ns = static_cast<uint64_t>(next_control * 1e9);
            cs.active = 1;
            cs.vehicle_fresh = 1;
            cs.ego_speed_kph = static_cast<float>(v * 3.6);
            cs.desired_curvature = static_cast<float>(kappa(next_control));
            cs.hud_flags = hud_flags;
            cs.driver_torque = driver_torque;
            pipeline.on_control(cs);
            next_control += 0.01;
        }
        // 캡처 0.07초 뒤에 도착하는 모델 상태
        while (next_model + 0.07 <= t) {
            ModelState ms{};
            ms.capture_timestamp_ns = static_cast<uint64_t>(next_model * 1e9);
            ms.calibration.status = 1;
            ms.pose.valid = 1;
            ms.pose.trans[0] = static_cast<float>(v);
            ms.pose.rot[2] = static_cast<float>(yaw(next_model - LocationEstimator::kCamOdoPoseDelay));
            for (int k = 0; k < 3; ++k) ms.pose.trans_std[k] = ms.pose.rot_std[k] = 0.1f;
            pipeline.on_model(ms);
            next_model += 0.05;
        }
        ImuSample &s = batch.samples[batch.count++];
        s.timestamp_ns = static_cast<uint64_t>(t * 1e9);
        const double w = yaw(t);
        // 칩 축: 기기 z(아래) = −칩 y, 기기 y = 칩 x. 원심 w·v, 중력 −g(기기 z)
        s.gyro_rad_s[1] = static_cast<float>(-w);
        s.accel_mps2[0] = static_cast<float>(w * v);
        s.accel_mps2[1] = static_cast<float>(g);
        if (t - batch_start >= batch_s - 1e-9 || batch.count == kImuBatchMaxSamples) {
            if (pipeline.on_imu(batch, t + 0.002, &run.last)) ++run.outputs;
            batch.count = 0;
            batch_start = t;
        }
    }
    run.lag = pipeline.lag().output();
    return run;
}

TEST(Localization, PipelineOutputsPoseAndLagIndependentOfImuBatching) {
    for (const double batch_s : {0.05, 0.1}) {
        const PipelineRun run = run_pipeline(batch_s, 0.3, 360.0);
        SCOPED_TRACE(batch_s);
        const uint32_t ok = kLocalizationFilterValid | kLocalizationInputsOk | kLocalizationSensorsOk |
                            kLocalizationPosenetOk | kLocalizationCalibValid;
        EXPECT_EQ(run.last.flags & ok, ok);
        // 샘플 간격(9.6 ms)으로 묶음이 조금 길어진다: 묶음마다 한 번 발행
        EXPECT_GT(run.outputs, 360.0 / batch_s * 0.8);
        EXPECT_LE(run.outputs, 360.0 / batch_s);
        EXPECT_NEAR(run.last.velocity_device[0], 20.0, 0.3);
        EXPECT_GE(run.lag.valid_blocks, 5);
        // 묶음 주기와 무관하게 점은 20 Hz 격자라 지연이 같아야 한다
        EXPECT_NEAR(run.lag.lateral_delay, 0.3, 0.03);
        EXPECT_EQ(run.last.lag_valid_blocks, run.lag.valid_blocks);
        EXPECT_EQ(run.last.input_flags, 0U) << "맞는 카메라는 차속 가드에 걸리지 않는다";
    }
}

// lagd의 핸들 조작·포화 입력은 controlsd의 판정(hud_flags 13·14, 15가 있을 때)이다. 상류 lagd처럼
// carState.steeringPressed와 lateralControlState.saturated(0.4초 누적)를 쓴다. 핸들 조작은 학습기 판정(16, 상류 현대
// 150, 17이 있을 때)이고 그 전 녹화는 컨트롤러 판정(13, 설정 문턱)이다. 비트 15가 없는 옛 녹화는 예전처럼 순간값으로
// 어림한다.
TEST(Localization, LagdTakesPressedAndSaturatedFromControlsd) {
    const auto points = [](uint32_t flags, int torque) {
        return run_pipeline(0.1, 0.3, 30.0, flags, torque).last.lag_points;
    };
    const uint32_t points_free = points(kHudFlagLagInputs, 0);
    EXPECT_GT(points_free, 100u);
    EXPECT_EQ(points(kHudFlagLagInputs, 300), points_free)
        << "controlsd가 조작이 아니라고 했으면 토크로 다시 재지 않는다";
    EXPECT_EQ(points(kHudFlagLagInputs | kHudFlagSteeringPressed, 0), 0u) << "controlsd가 조작이라고 했다";
    EXPECT_EQ(points(kHudFlagLagInputs | kHudFlagLatSaturated, 0), 0u) << "controlsd가 포화라고 했다";
    EXPECT_EQ(points(0, 300), 0u) << "옛 녹화: 토크 150을 넘으면 조작";
    EXPECT_EQ(points(kHudFlagSteeringPressed, 0), points_free) << "비트 15가 없으면 13을 믿지 않는다";
    const uint32_t learner = kHudFlagLagInputs | kHudFlagLearnerInputs;
    EXPECT_EQ(points(learner | kHudFlagLearnerSteeringPressed, 0), 0u) << "학습기 판정(150)이 조작이라고 했다";
    EXPECT_EQ(points(learner | kHudFlagSteeringPressed, 0), points_free)
        << "학습기 판정이 있으면 컨트롤러 판정(설정 문턱)은 보지 않는다";
}

// 차로 유지 법칙이 조향하는 동안에는 지연을 배우지 않는다: 그 토크는 요청을 PID보다 일찍 따른다
TEST(Localization, LagdSkipsTheLaneKeepingLaw) {
    EXPECT_GT(run_pipeline(0.1, 0.3, 30.0, kHudFlagLagInputs).last.lag_points, 100u);
    EXPECT_EQ(run_pipeline(0.1, 0.3, 30.0, kHudFlagLagInputs | kHudFlagLaneKeeping).last.lag_points, 0u);
}

// 정차 중 모델이 가짜 움직임(2026-09-29 책상: 전진 15 m/s, 요 −0.25 rad/s)을 내도, CAN 차속이
// 0이면 카메라를 쓰지 않아 자세가 IMU 중력 기울기에 머물고 입력도 정상으로 남는다.
// 차속을 모를 때(부팅 직후)도 카메라를 쓰지 않는다.
TEST(Localization, CameraSpeedGuardKeepsPoseWhenStopped) {
    const float accel[3] = {0.16f, 9.76f, 0.08f}, gyro[3] = {0.0396f, 0.0157f, -0.0222f};  // 보드 책상 실측
    const float rot_std[3] = {0.0009f, 0.0009f, 0.0009f}, trans_std[3] = {0.05f, 0.05f, 0.05f};
    const double calib[3] = {0, 0, 0};
    // speed_known_from: 이 시각부터 CAN 차속이 들어온다(부팅 직후에는 없다)
    auto run = [&](double speed_known_from, double *roll, double *pitch, bool *inputs_ok, uint64_t *guarded) {
        LocationEstimator loc;
        loc.handle_calibration(calib);
        loc.set_imu_extrinsic(calib);
        for (int i = 0; i < 104 * 240; ++i) {
            const double t = 10.0 + i / 104.0;
            const bool fake = t >= 70.0 && t < 190.0;
            loc.handle_car_speed(t, 0.0, t >= speed_known_from);
            loc.handle_imu(t, accel, gyro);
            if (i % 5 == 0) {
                const float trans[3] = {fake ? 15.0f : 0.0f, 0, 0};
                const float rot[3] = {fake ? 0.015f : 0.0f, fake ? 0.029f : 0.0f, fake ? -0.25f : 0.0f};
                loc.handle_camera_odometry(t + 0.1, trans, rot, trans_std, rot_std);
            }
        }
        const LivePoseEstimate p = loc.estimate(10.0 + 240.0);
        *roll = p.orientation_ned[0] * 180.0 / kPi;
        *pitch = p.orientation_ned[1] * 180.0 / kPi;
        *inputs_ok = p.inputs_ok;
        *guarded = loc.counters().camera_speed_guard;
    };
    // 칩 가속도의 중력 기울기: 기기 (−z, x, −y) = (−0.08, 0.16, −9.76)
    const double true_roll = std::atan2(-0.16, 9.76) * 180.0 / kPi, true_pitch = std::asin(-0.08 / 9.81) * 180.0 / kPi;
    double roll, pitch;
    bool inputs_ok;
    uint64_t guarded;
    run(0.0, &roll, &pitch, &inputs_ok, &guarded);
    EXPECT_NEAR(roll, true_roll, 0.5);
    EXPECT_NEAR(pitch, true_pitch, 0.5);
    EXPECT_TRUE(inputs_ok);
    EXPECT_NEAR(static_cast<double>(guarded), 120.0 * 104.0 / 5.0, 5.0);  // 가짜 구간의 카메라 관측 전부
    // 부팅: 가짜 움직임이 나오는 동안 차속을 모르다가(10~130 s) 이후 CAN 차속 0이 들어온다.
    // 모르는 동안 카메라를 쓰지 않아 자이로가 버려지지 않고, 차속이 오면 정상 기울기로 돌아온다
    // (예전에는 모르면 가드가 없어 책상처럼 틀어지고 inputs_ok가 7분 가까이 떨어졌다).
    run(130.0, &roll, &pitch, &inputs_ok, &guarded);
    EXPECT_NEAR(roll, true_roll, 0.5);
    EXPECT_NEAR(pitch, true_pitch, 0.5);
    EXPECT_TRUE(inputs_ok);
    EXPECT_GE(static_cast<double>(guarded), 120.0 * 104.0 / 5.0) << "모르는 동안의 관측은 쓰지 않는다";
}

// 부팅 직후 차속을 모르는 동안은 카메라를 못 써서 IMU만으로 돈다(자세가 틀어진다). 첫 카메라
// 관측에서 필터를 새로 시작하고, 그 뒤 3초는 무효로 낸다: 유효해졌을 때 자세가 맞아야 한다
// (예전에는 120초 뒤 첫 관측 순간부터 유효였고 자세가 40° 넘게 틀려 있었다).
TEST(Localization, BootWithoutSpeedSettlesBeforeValid) {
    const float accel[3] = {0.16f, 9.76f, 0.08f}, gyro[3] = {0.0396f, 0.0157f, -0.0222f};  // 보드 책상 실측
    const float rot_std[3] = {0.0009f, 0.0009f, 0.0009f}, trans_std[3] = {0.05f, 0.05f, 0.05f};
    const float zero[3] = {0, 0, 0};
    const double calib[3] = {0, 0, 0};
    const double true_roll = std::atan2(-0.16, 9.76), true_pitch = std::asin(-0.08 / 9.81);
    for (const double speed_known_from : {12.0, 130.0}) {
        SCOPED_TRACE(speed_known_from);
        LocationEstimator loc;
        loc.handle_calibration(calib);
        loc.set_imu_extrinsic(calib);
        double first_valid = -1.0, worst_after_valid = 0.0;
        for (int i = 0; i < 104 * 140; ++i) {
            const double t = 10.0 + i / 104.0;
            loc.handle_car_speed(t, 0.0, t >= speed_known_from);
            loc.handle_imu(t, accel, gyro);
            if (i % 5 == 0) loc.handle_camera_odometry(t + 0.1, zero, zero, trans_std, rot_std);
            const LivePoseEstimate p = loc.estimate(t);
            if (!p.filter_valid) {
                ASSERT_LT(first_valid, 0.0) << "한 번 유효해지면 계속 유효";
                continue;
            }
            if (first_valid < 0.0) first_valid = t;
            worst_after_valid = std::fmax(worst_after_valid, std::fmax(std::fabs(p.orientation_ned[0] - true_roll),
                                                                       std::fabs(p.orientation_ned[1] - true_pitch)));
        }
        ASSERT_GT(first_valid, 0.0);
        EXPECT_GE(first_valid, speed_known_from + 3.0 - 0.2) << "첫 카메라 관측 뒤 3초는 무효";
        EXPECT_LT(worst_after_valid * 180.0 / kPi, 1.0) << "유효한 동안 자세 오차 1° 미만";
    }
}

// 외부 회전: 칩이 카메라 대비 앞 2.2°·오른쪽 1.0° 기운 보드를 수평에 두면, 원시 가속도는 그만큼
// 기운 중력을 보이지만 기본 외부 회전을 적용한 추정은 수평이다.
TEST(Localization, ImuExtrinsicLevelsTiltedChip) {
    const double r = LocationEstimator::kDefaultImuExtrinsicRpy[0], p = LocationEstimator::kDefaultImuExtrinsicRpy[1];
    const double g = 9.81;
    // 기기(수평) 중력 측정 (0,0,−g)을 IMU 좌표로: imu = device_from_imuᵀ · device
    const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p);
    // rotation_from_rpy(r,p,0)ᵀ(tools/model/model_warp.py)의 셋째 열 × (−g)
    const double ix = -g * (-sp), iy = -g * (cp * sr), iz = -g * (cp * cr);
    // 기기 → 칩: chip = (y, −z, −x)
    const float accel_chip[3] = {static_cast<float>(iy), static_cast<float>(-iz), static_cast<float>(-ix)};
    const float zero[3] = {0, 0, 0}, small[3] = {0.05f, 0.05f, 0.05f};
    const double calib[3] = {0, 0, 0};
    for (const bool apply : {true, false}) {
        LocationEstimator loc;
        loc.handle_calibration(calib);
        if (!apply) loc.set_imu_extrinsic(calib);
        for (int i = 0; i < 104 * 60; ++i) {
            const double t = 10.0 + i / 104.0;
            loc.handle_car_speed(t, 0.0, true);
            loc.handle_imu(t, accel_chip, zero);
            if (i % 5 == 0) loc.handle_camera_odometry(t + 0.02, zero, zero, small, small);
        }
        const LivePoseEstimate e = loc.estimate(70.0);
        SCOPED_TRACE(apply);
        if (apply) {
            EXPECT_NEAR(e.orientation_ned[0], 0.0, 0.1 * kPi / 180.0);
            EXPECT_NEAR(e.orientation_ned[1], 0.0, 0.1 * kPi / 180.0);
        } else {
            EXPECT_NEAR(e.orientation_ned[0], r, 0.15 * kPi / 180.0) << "보정 없으면 칩 기울기가 그대로";
            EXPECT_NEAR(e.orientation_ned[1], p, 0.15 * kPi / 180.0);
        }
    }
}

}  // namespace
