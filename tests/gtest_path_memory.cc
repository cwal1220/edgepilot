// 아주 느릴 때의 경로 기억(planning/path_memory): 계획이 짧아진 프레임에 바로 넘겨받는지, 차가 움직인 만큼 길을
// 제대로 옮기는지(뒷차축보다 앞에 있는 카메라), 무엇을 기억하고 언제 돌려주고 버리는지 본다. 플래너와 잇는 것은
// gtest_lateral_planner가 본다.
#include "planning/path_memory.h"

#include "car/car_specs.h"
#include "common/ipc_messages.h"
#include "common/utils_time.h"  // kDtMdl

#include <gtest/gtest.h>
#include <cmath>
#include <limits>

namespace {

constexpr double kSpeedMps = 2.0;

// 곡률 curvature로 도는 차가 reach_m을 가는 계획. 점은 뒷차축보다 kCameraAheadM 앞에 있는 카메라가 지나는 곳이다.
ModelState arc_plan(double reach_m, double curvature = 0.0) {
    ModelState model{};
    for (int i = 0; i < kTrajectorySize; ++i) {
        const double s = reach_m * i / (kTrajectorySize - 1), yaw = curvature * s;
        const double axle_x = curvature == 0.0 ? s : std::sin(yaw) / curvature;
        const double axle_y = curvature == 0.0 ? 0.0 : (1.0 - std::cos(yaw)) / curvature;
        model.plan[i] = {static_cast<float>(axle_x + kCameraAheadM * (std::cos(yaw) - 1.0)),
                         static_cast<float>(axle_y + kCameraAheadM * std::sin(yaw)), 0.0f};
        model.plan_yaw[i] = static_cast<float>(yaw);
    }
    return model;
}

// 50 ms마다 한 프레임씩 넣는다
struct Drive {
    PathMemory memory;
    PathMemoryInput in;
    uint64_t capture_ns = 1'000'000'000ULL;

    Drive() { in.v_ego = kSpeedMps; }
    void frame(ModelState model, double dt = kDtMdl) {
        capture_ns += static_cast<uint64_t>(std::llround(dt * 1e9));
        model.capture_timestamp_ns = capture_ns;
        memory.update(model, in);
    }
    void frames(const ModelState &model, int n) {
        for (int i = 0; i < n; ++i) frame(model);
    }
};

// 계획을 쓸 수 없는 첫 프레임부터 몫이 1이고, 계획이 다시 0.25초 이어지면 0.25초에 걸쳐 돌려준다
TEST(PathMemory, TakesOverAtOnceAndHandsBack) {
    Drive drive;
    drive.frames(arc_plan(12.0), 20);
    EXPECT_FALSE(drive.memory.plan_short());
    EXPECT_EQ(drive.memory.share(), 0.0) << "계획을 쓸 수 있으면 계획만 쓴다";
    for (int i = 0; i < 20; ++i) {
        drive.frame(arc_plan(3.0));
        ASSERT_TRUE(drive.memory.plan_short());
        ASSERT_EQ(drive.memory.share(), 1.0) << i;
        ASSERT_NEAR(drive.memory.curvature(), 0.0, 1e-6) << i;
    }
    for (int i = 0; i < 5; ++i) {
        drive.frame(arc_plan(12.0));
        ASSERT_EQ(drive.memory.share(), 1.0) << i;
    }
    for (const double share : {0.8, 0.6, 0.4, 0.2, 0.0, 0.0}) {
        drive.frame(arc_plan(12.0));
        ASSERT_NEAR(drive.memory.share(), share, 1e-9);
    }
    // 돌려주는 도중에 다시 짧아지면 바로 기억한 길로 간다
    drive.frame(arc_plan(3.0));
    EXPECT_EQ(drive.memory.share(), 1.0);
}

// 도는 길을 그 곡률로 가는 차에는 그 곡률이 남는다. 카메라가 앞에 있는 것을 빼면 1.8배를 요청한다. 차가 덜 돌면 더
// 돌린다.
TEST(PathMemory, FollowsABendWithTheCameraAheadOfTheAxle) {
    for (const double curvature : {0.04, -0.04}) {
        Drive drive;
        drive.in.wheel_curvature = drive.in.desired_curvature = curvature;
        drive.frames(arc_plan(20.0, curvature), 5);
        Drive straight = drive;
        straight.in.wheel_curvature = 0.0;
        for (int i = 0; i < 40; ++i) {  // 4 m
            drive.frame(arc_plan(3.0, curvature));
            ASSERT_EQ(drive.memory.share(), 1.0) << i;
            ASSERT_NEAR(drive.memory.curvature(), curvature, 0.03 * std::fabs(curvature)) << i;
        }
        EXPECT_NEAR(drive.memory.y_at(4.0), curvature * (2.0 + kCameraAheadM) * 4.0, 0.01);
        straight.frames(arc_plan(3.0, curvature), 15);
        ASSERT_EQ(straight.memory.share(), 1.0);
        EXPECT_GT(straight.memory.curvature() / curvature, 1.15) << "바깥으로 벗어난 만큼 더 돌린다";
    }
}

// 넘겨받은 곡률은 내던 곡률에서 출발해 시정수 0.2초로 길의 곡률로 옮겨 간다
TEST(PathMemory, StartsFromTheCurvatureInUse) {
    Drive drive;
    drive.in.desired_curvature = 0.05;
    drive.frames(arc_plan(12.0), 5);
    drive.frame(arc_plan(3.0));
    EXPECT_NEAR(drive.memory.curvature(), 0.05 * 0.8, 1e-6);
    drive.frames(arc_plan(3.0), 20);
    EXPECT_NEAR(drive.memory.curvature(), 0.0, 1e-3);
}

// 서려는 계획의 마지막 1 m는 한자리에 모여 옆으로 흩어진다. 그 점들은 길이 아니다.
TEST(PathMemory, ThrowsTheLooseEndAway) {
    ModelState plan = arc_plan(6.0);
    for (int i = 0; i < kTrajectorySize; ++i) {
        if (plan.plan[i].x <= 5.05f) continue;
        plan.plan[i].y = i % 2 ? 0.8f : 0.5f;
        plan.plan_yaw[i] = 0.6f;
    }
    Drive drive;
    drive.frames(plan, 5);
    for (int i = 0; i < 40; ++i) {
        drive.frame(arc_plan(3.0));
        ASSERT_EQ(drive.memory.share(), 1.0) << i;
        ASSERT_NEAR(drive.memory.curvature(), 0.0, 1e-6) << i;
    }
}

// 기억한 길은 계획의 끝 너머로 5 m 곧게 이어 쓰고 3 m가 남으면 다한다. 6 m짜리 계획은 끝의 1 m를 버려 4.5 m 점까지다.
TEST(PathMemory, RunsOut) {
    Drive drive;
    drive.frames(arc_plan(6.0), 1);
    double driven_m = 0.0;
    while (driven_m < 20.0) {
        drive.frame(arc_plan(3.0));
        driven_m += kSpeedMps * kDtMdl;
        if (drive.memory.share() <= 0.0) break;
    }
    EXPECT_NEAR(driven_m, 4.5 + 5.0 - 3.0, 0.15);
    drive.frames(arc_plan(3.0), 5);
    EXPECT_EQ(drive.memory.share(), 0.0);
}

// 조향하던 계획을 이어 간다: 앞의 차를 비켜 가며 짧아지는 계획(9 m에서 5 m로)은 그 전의 길고 곧은 계획이 아니라 그
// 비켜 가는 길로 남는다
TEST(PathMemory, GoesOnWithTheLastPlanNotTheLongest) {
    Drive drive;
    drive.frames(arc_plan(15.0), 10);
    for (double reach = 9.0; reach > 5.1; reach -= 0.25) drive.frame(arc_plan(reach, -0.04));
    ASSERT_EQ(drive.memory.share(), 0.0);
    drive.frame(arc_plan(3.0));
    ASSERT_EQ(drive.memory.share(), 1.0);
    EXPECT_LT(drive.memory.aim_y(), -0.5) << "왼쪽으로 비켜 간다";
    drive.in.wheel_curvature = -0.04;
    for (int i = 0; i < 15; ++i) {
        drive.frame(arc_plan(3.0));
        ASSERT_LT(drive.memory.curvature(), i < 10 ? -0.005 : -0.015) << i;
    }
}

// 기억한 길로 도는 동안 계획이 잠깐(0.25초까지) 길어진 것은 믿지 않는다. 더 이어지면 그 계획이 새 길이다.
TEST(PathMemory, DoesNotTrustAnOddFrame) {
    const double curvature = 0.06;
    Drive drive;
    drive.in.wheel_curvature = drive.in.desired_curvature = curvature;
    drive.frames(arc_plan(20.0, curvature), 10);
    drive.frames(arc_plan(3.0), 5);
    for (const int odd_frames : {1, 5}) {
        Drive flickers = drive;
        flickers.frames(arc_plan(12.0), odd_frames);
        for (int i = 0; i < 20; ++i) {
            flickers.frame(arc_plan(3.0));
            ASSERT_EQ(flickers.memory.share(), 1.0) << odd_frames << ", " << i;
            ASSERT_NEAR(flickers.memory.curvature(), curvature, 0.05 * curvature) << odd_frames << ", " << i;
        }
    }
    drive.frames(arc_plan(12.0), 6);
    drive.frames(arc_plan(3.0), 20);
    EXPECT_LT(drive.memory.curvature(), 0.3 * curvature);
}

// 핸들을 300도 넘게 돌리는 길(반지름 8 m)에서도 카메라가 바깥으로 도는 몫을 벗어난 것으로 보지 않고, 80도를 도는 동안
// 길을 놓지 않는다
TEST(PathMemory, KeepsATightTurnToItsEnd) {
    const double curvature = 0.125;
    Drive drive;
    drive.in.wheel_curvature = drive.in.desired_curvature = curvature;
    drive.frames(arc_plan(13.5, curvature), 1);
    double turned = 0.0;
    while (turned < 1.4) {
        drive.frame(arc_plan(3.0));
        turned += curvature * kSpeedMps * kDtMdl;
        ASSERT_EQ(drive.memory.share(), 1.0) << turned;
    }
}

// 운전자가 돌려 차가 길에서 벗어나면 버린다: 옆으로 0.5 m, 또는 길과 14도. 조금 벗어난 것은 따라 돌아온다.
TEST(PathMemory, LeavesAPathTheDriverLeft) {
    const auto frames_kept = [](double curvature, int there, int back) {
        Drive drive;
        drive.frames(arc_plan(20.0), 5);
        int kept = 0;
        for (int i = 0; i < there + back; ++i) {
            drive.in.wheel_curvature = i < there ? curvature : -curvature;
            drive.frame(arc_plan(3.0));
            if (drive.memory.share() == 0.0) break;
            ++kept;
        }
        return kept;
    };
    EXPECT_LT(frames_kept(0.13, 20, 0), 3) << "핸들을 크게 돌리면 카메라가 나아가는 방향이 바로 길과 다르다";
    EXPECT_EQ(frames_kept(0.03, 20, 20), 40);
    const int offset_only = frames_kept(0.04, 36, 36);  // 3.6 m씩 S자로 비켜 간다. 방향은 13도까지다
    EXPECT_GT(offset_only, 25);
    EXPECT_LT(offset_only, 72);

    // 플래너가 운전자의 손을 보고 놓으라고 하면 바로 버리고, 쓸 수 있는 계획이 있으면 기다리지 않고 그 계획으로 간다
    Drive hands;
    hands.frames(arc_plan(20.0), 5);
    hands.frames(arc_plan(3.0), 3);
    Drive long_again = hands;
    hands.in.hands_away = long_again.in.hands_away = true;
    hands.frame(arc_plan(3.0));
    EXPECT_EQ(hands.memory.share(), 0.0);
    EXPECT_FALSE(hands.memory.followable());
    long_again.frame(arc_plan(12.0));
    EXPECT_EQ(long_again.memory.share(), 0.0);
    long_again.in.hands_away = false;
    long_again.frame(arc_plan(3.0));
    EXPECT_EQ(long_again.memory.share(), 1.0);
}

// 서 있거나 18 km/h보다 빠르면 쓰지 않지만 잊지도 않는다
TEST(PathMemory, ActsOnlyWhileRollingSlowly) {
    EXPECT_FALSE(PathMemory::slow(0.5));
    EXPECT_TRUE(PathMemory::slow(0.51));
    EXPECT_TRUE(PathMemory::slow(4.99));
    EXPECT_FALSE(PathMemory::slow(5.0));
    EXPECT_FALSE(PathMemory::slow(std::numeric_limits<double>::quiet_NaN()));
    Drive drive;
    drive.frames(arc_plan(15.0), 5);
    for (const double v : {0.0, 0.4, 5.5}) {
        drive.in.v_ego = v;
        drive.frames(arc_plan(3.0), 5);
        EXPECT_EQ(drive.memory.share(), 0.0) << v;
        drive.in.v_ego = 1.0;
        drive.frame(arc_plan(3.0));
        EXPECT_EQ(drive.memory.share(), 1.0) << v;
    }
}

// 프레임이 0.25초 넘게 끊기면 지난 길을 버린다
TEST(PathMemory, ForgetsAcrossAGap) {
    Drive gap;
    gap.frames(arc_plan(15.0), 5);
    Drive kept = gap;
    gap.frame(arc_plan(3.0), 0.3);
    gap.frames(arc_plan(3.0), 5);
    EXPECT_EQ(gap.memory.share(), 0.0);
    EXPECT_FALSE(gap.memory.followable());
    kept.frame(arc_plan(3.0), 0.2);
    EXPECT_EQ(kept.memory.share(), 1.0);
}

// 회전 desire는 도는 도중에 켜지고 꺼지고 6.5초마다 한 프레임 쉰다: 그래도 같은 길이다. 차선 변경이나 반대쪽 회전은
// 다른 길이다.
TEST(PathMemory, ATurnDesireDoesNotEndThePathButALaneChangeDoes) {
    const auto survives = [](Desire before, Desire after) {
        Drive drive;
        drive.in.desire = before;
        drive.frames(arc_plan(15.0), 5);
        drive.frames(arc_plan(3.0), 2);
        EXPECT_EQ(drive.memory.share(), 1.0);
        drive.in.desire = after;
        drive.frames(arc_plan(3.0), 3);
        const bool kept = drive.memory.share() == 1.0;
        drive.frames(arc_plan(15.0), 1);
        drive.frame(arc_plan(3.0));
        EXPECT_EQ(drive.memory.share(), 1.0) << "새 desire로 낸 계획은 기억한다";
        return kept;
    };
    for (const Desire turn : {Desire::TurnLeft, Desire::TurnRight}) {
        EXPECT_TRUE(survives(Desire::None, turn));
        EXPECT_TRUE(survives(turn, Desire::None));
        EXPECT_FALSE(survives(turn, Desire::LaneChangeLeft));
    }
    EXPECT_FALSE(survives(Desire::TurnLeft, Desire::TurnRight));
    for (const Desire change : {Desire::LaneChangeLeft, Desire::LaneChangeRight}) {
        EXPECT_FALSE(survives(Desire::None, change));
        EXPECT_FALSE(survives(change, Desire::None));
    }
}

// 첫 프레임과 유한하지 않은 입력에서는 조향하지 않고, 그 값이 뒤에 남지 않는다
TEST(PathMemory, SurvivesBrokenInput) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Drive drive;
    drive.frame(arc_plan(3.0));
    EXPECT_EQ(drive.memory.share(), 0.0);
    const auto recovers = [&] {
        drive.in.v_ego = kSpeedMps, drive.in.wheel_curvature = drive.in.desired_curvature = 0.0;
        drive.frames(arc_plan(12.0), 15);
        drive.frames(arc_plan(3.0), 3);
        EXPECT_EQ(drive.memory.share(), 1.0);
        EXPECT_NEAR(drive.memory.curvature(), 0.0, 1e-3);
    };
    recovers();
    drive.in.v_ego = nan;
    drive.frame(arc_plan(3.0));
    EXPECT_EQ(drive.memory.share(), 0.0);
    recovers();
    drive.in.wheel_curvature = nan;
    drive.frame(arc_plan(3.0));
    EXPECT_EQ(drive.memory.share(), 0.0);
    recovers();
    drive.in.desired_curvature = nan;
    drive.frames(arc_plan(12.0), 15);
    drive.frame(arc_plan(3.0));
    EXPECT_NEAR(drive.memory.curvature(), 0.0, 1e-6);
    recovers();
    ModelState broken = arc_plan(12.0);
    for (int i = 2; i < kTrajectorySize; ++i) broken.plan[i].y = static_cast<float>(nan);
    drive.frames(broken, 15);
    drive.frame(arc_plan(3.0));
    EXPECT_TRUE(drive.memory.share() == 0.0 || std::isfinite(drive.memory.curvature()));
    recovers();
}

}  // namespace
