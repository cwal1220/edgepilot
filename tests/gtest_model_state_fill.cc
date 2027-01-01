// modeld가 채우고(fill_model_state) overlayd가 HUD가 그리는 것만 되돌리는(parsed_from_model_state) ModelState. 채운 값,
// 왕복에서 남는 값과 빠지는 값(차선 점의 x는 고정 격자), 보정 상태 칸.
#include "hud/hud_state.h"
#include "model/model_state_fill.h"

#include <gtest/gtest.h>

namespace {

ParsedModelOutput distinct_output() {
    ParsedModelOutput out;
    out.valid = true;
    for (int i = 0; i < kTrajectorySize; ++i) {
        const float t = model_t_idx(i);
        out.plan.points[i] = {15.0f * t, 0.01f * i, -0.002f * i};
        out.plan.yaw[i] = 0.001f * i;
        out.plan.yaw_rate[i] = -0.0005f * i;
        for (int lane = 0; lane < 4; ++lane)
            out.lanes[lane].points[i] = {model_x_idx(i), -5.4f + 3.6f * lane + 0.001f * i, 1.2f};
        for (int edge = 0; edge < 2; ++edge)
            out.road_edges[edge].points[i] = {model_x_idx(i), edge == 0 ? -7.0f : 7.0f, 1.2f};
    }
    for (int lane = 0; lane < 4; ++lane) {
        out.lanes[lane].probability = 0.2f + 0.2f * lane;
        out.lanes[lane].std = 0.1f + 0.05f * lane;
    }
    for (int edge = 0; edge < 2; ++edge) {
        out.road_edges[edge].std = 0.3f + edge;
    }
    for (int i = 0; i < kDesireLen; ++i) out.meta.desire_state[i] = 0.1f * i;
    for (int i = 0; i < kMetaPressHorizons; ++i) out.meta.gas_press[i] = 0.05f * i;
    out.action = {0.4f, -1.1f};
    out.lead = {0.7f, 30.0f, 0.5f, 12.0f, -0.5f};
    for (int i = 0; i < 3; ++i) {
        out.pose.trans[i] = 1.0f + i;
        out.pose.rot[i] = 0.01f * i;
        out.pose.trans_std[i] = 0.1f;
        out.pose.rot_std[i] = 0.02f;
        out.pose.road_trans[i] = 9.0f;
    }
    return out;
}

TEST(ModelState, RoundTripKeepsWhatTheHudDraws) {
    const ParsedModelOutput in = distinct_output();
    OnlineCalibrator::Snapshot calibration;
    calibration.status = CalibrationStatus::Calibrated;
    calibration.valid_blocks = 7;
    calibration.spread[1] = 0.002f;
    calibration.rpy[1] = -0.02f;
    const ModelState state = fill_model_state(in, calibration, 42, 123456789ULL, 15.5f);

    ASSERT_EQ(state.frame_id, 42);
    ASSERT_EQ(state.capture_timestamp_ns, 123456789ULL);
    ASSERT_NE(state.model_timestamp_ns, 0) << "발행 시각은 채울 때의 monotonic_now_ns";
    ASSERT_EQ(state.calibration.status, 1);
    ASSERT_EQ(state.calibration.valid_blocks, 7);
    ASSERT_FLOAT_EQ(state.calibration.pitch, -0.02f);
    ASSERT_FLOAT_EQ(state.calibration.spread[1], 0.002f);
    ASSERT_FLOAT_EQ(state.action_lat_accel, 0.4f);
    ASSERT_FLOAT_EQ(state.action_accel, -1.1f);
    for (int i = 0; i < kTrajectorySize; ++i) {
        ASSERT_FLOAT_EQ(state.plan_yaw[i], in.plan.yaw[i]);
        ASSERT_FLOAT_EQ(state.plan_yaw_rate[i], in.plan.yaw_rate[i]);
    }
    for (int lane = 0; lane < 4; ++lane) ASSERT_FLOAT_EQ(state.lane_stds[lane], in.lanes[lane].std);
    ASSERT_FLOAT_EQ(state.desire_state[5], in.meta.desire_state[5]);
    ASSERT_FLOAT_EQ(state.gas_press_probs[1], in.meta.gas_press[1]);
    ASSERT_EQ(state.pose.valid, 1);
    ASSERT_FLOAT_EQ(state.pose.trans[2], in.pose.trans[2]);

    const ParsedModelOutput out = parsed_from_model_state(state);
    ASSERT_TRUE(out.valid);
    for (int i = 0; i < kTrajectorySize; ++i) {
        ASSERT_FLOAT_EQ(out.plan.points[i].x, in.plan.points[i].x);
        ASSERT_FLOAT_EQ(out.plan.points[i].y, in.plan.points[i].y);
        for (int lane = 0; lane < 4; ++lane) {
            ASSERT_FLOAT_EQ(out.lanes[lane].points[i].x, model_x_idx(i)) << "차선 점의 x는 X_IDXS 격자";
            ASSERT_FLOAT_EQ(out.lanes[lane].points[i].y, in.lanes[lane].points[i].y);
        }
        for (int edge = 0; edge < 2; ++edge)
            ASSERT_FLOAT_EQ(out.road_edges[edge].points[i].y, in.road_edges[edge].points[i].y);
    }
    for (int lane = 0; lane < 4; ++lane) ASSERT_FLOAT_EQ(out.lanes[lane].probability, in.lanes[lane].probability);
    ASSERT_FLOAT_EQ(out.road_edges[1].std, in.road_edges[1].std);

    ASSERT_EQ(state.lead.valid, 1) << "출발 알림과 크루즈가 본다";
    ASSERT_FLOAT_EQ(out.lead.probability, 0.7f);
    ASSERT_FLOAT_EQ(out.lead.x, 30.0f);
    ASSERT_FLOAT_EQ(out.pose.road_trans[0], 0.0f) << "road_transform은 ModelState에 없다";
}

}  // namespace
