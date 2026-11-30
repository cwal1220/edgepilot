// 결합 상태 기계(controls/engagement.h): 버튼, 해제·결합 거부, SoftDisable 3초, 입력 끊김의 예고와 해제, Panda 허가 유예.
// LateralController를 거친 같은 동작은 gtest_lateral_controller가 본다.

#include "car/can_frame.h"
#include "controls/engagement.h"

#include <gtest/gtest.h>

namespace {

// SET을 눌렀다 놓는다. 놓는 틱의 차단 분류가 kind다.
EngagementOutput press_set(Engagement &e, double now_s, BlockKind kind = BlockKind::None, bool soft = false) {
    e.on_button(kCruiseButtonSet, now_s);
    e.update(BlockKind::Reject, false, now_s);  // 아직 결합 전: NotEngaged
    e.on_button(0, now_s + 0.01);
    return e.update(kind, soft, now_s + 0.01);
}

// 버튼 없이 한 틱
EngagementOutput tick(Engagement &e, double now_s, BlockKind kind, bool soft = false) {
    e.on_button(0, now_s);
    return e.update(kind, soft, now_s);
}

}  // namespace

TEST(Engagement, SetReleaseEngagesAndCancelDisengages) {
    Engagement e;
    EXPECT_FALSE(e.engaged());
    e.on_button(kCruiseButtonSet, 1.0);
    EXPECT_FALSE(e.engaged()) << "누르는 동안은 아직 아니다";
    e.on_button(0, 1.1);
    EXPECT_TRUE(e.engaged()) << "놓는 틱에 결합한다";
    const EngagementOutput out = e.update(BlockKind::None, false, 1.1);
    EXPECT_TRUE(out.engaged && out.active);
    EXPECT_FALSE(out.engage_rejected || out.disengaged || out.soft_disabling);

    EXPECT_TRUE(e.on_button(kCruiseButtonCancel, 2.0)) << "CANCEL로 해제했다고 알린다";
    EXPECT_FALSE(e.engaged());
    EXPECT_EQ(e.last_disengage_s(), 2.0);
    EXPECT_FALSE(e.on_button(kCruiseButtonCancel, 2.01)) << "누르고 있는 동안 다시 알리지 않는다";
}

TEST(Engagement, HardBlockDisengagesAtOnce) {
    Engagement e;
    press_set(e, 1.0);
    const EngagementOutput out = tick(e, 2.0, BlockKind::Hard);
    EXPECT_TRUE(out.disengaged);
    EXPECT_FALSE(out.engaged || out.active || out.engage_rejected);
    EXPECT_FALSE(e.engaged());
    EXPECT_EQ(e.last_disengage_s(), 2.0);
}

TEST(Engagement, RejectsAnEngageRequestOnAStaticGate) {
    for (BlockKind kind : {BlockKind::Hard, BlockKind::Interrupt, BlockKind::SoftDisable}) {
        Engagement e;
        const EngagementOutput out = press_set(e, 1.0, kind, kind == BlockKind::SoftDisable);
        EXPECT_TRUE(out.engage_rejected && out.disengaged) << static_cast<int>(kind);
        EXPECT_FALSE(out.engaged) << static_cast<int>(kind);
        EXPECT_FALSE(e.engaged()) << static_cast<int>(kind);
    }
    // 정차·경로 무효는 대기라 받아들이지만, SoftDisable 사유(보정 등)가 뒤에 있으면 거부한다
    Engagement waits;
    EXPECT_FALSE(press_set(waits, 1.0, BlockKind::Availability).engage_rejected);
    EXPECT_TRUE(waits.engaged());
    Engagement soft;
    EXPECT_TRUE(press_set(soft, 1.0, BlockKind::Availability, true).engage_rejected);
    EXPECT_FALSE(soft.engaged());
}

TEST(Engagement, SoftDisableWarnsForThreeSecondsThenDisengages) {
    Engagement e;
    press_set(e, 1.0);
    EngagementOutput out = tick(e, 2.0, BlockKind::SoftDisable, true);
    EXPECT_TRUE(out.engaged && out.active && out.soft_disabling) << "예고를 띄운 채 조향을 이어 간다";
    // 정차 같은 앞선 사유가 끼어도 타이머는 이어 센다(그동안 조향은 쉰다)
    out = tick(e, 3.0, BlockKind::Availability, true);
    EXPECT_TRUE(out.engaged && out.soft_disabling);
    EXPECT_FALSE(out.active);
    out = tick(e, 2.0 + kSoftDisableS - 0.01, BlockKind::SoftDisable, true);
    EXPECT_TRUE(out.engaged && out.active && out.soft_disabling);
    out = tick(e, 2.0 + kSoftDisableS, BlockKind::SoftDisable, true);
    EXPECT_TRUE(out.disengaged);
    EXPECT_FALSE(out.engaged || out.active || out.soft_disabling);

    // 사유가 사라지면 타이머도 처음으로 돌아간다
    Engagement again;
    press_set(again, 1.0);
    tick(again, 2.0, BlockKind::SoftDisable, true);
    tick(again, 4.0, BlockKind::None);
    out = tick(again, 4.5, BlockKind::SoftDisable, true);
    EXPECT_TRUE(out.engaged && out.soft_disabling);
    EXPECT_TRUE(tick(again, 5.5, BlockKind::SoftDisable, true).engaged) << "다시 3초를 센다";
}

TEST(Engagement, InterruptPausesThenWarnsThenDisengages) {
    Engagement e;
    press_set(e, 1.0);
    EngagementOutput out = tick(e, 2.0, BlockKind::Interrupt);
    EXPECT_TRUE(out.engaged);
    EXPECT_FALSE(out.active || out.soft_disabling) << "조향은 바로 쉬고, 짧은 끊김에는 예고가 없다";
    EXPECT_FALSE(tick(e, 2.0 + kInterruptAlertS - 0.01, BlockKind::Interrupt).soft_disabling);
    EXPECT_TRUE(tick(e, 2.0 + kInterruptAlertS, BlockKind::Interrupt).soft_disabling);
    out = tick(e, 3.0, BlockKind::None);
    EXPECT_TRUE(out.engaged && out.active) << "그 안에 돌아오면 다시 조향한다";
    EXPECT_FALSE(out.soft_disabling);

    tick(e, 4.0, BlockKind::Interrupt);
    EXPECT_TRUE(tick(e, 4.0 + kInterruptDisengageS - 0.01, BlockKind::Interrupt).engaged);
    out = tick(e, 4.0 + kInterruptDisengageS, BlockKind::Interrupt);
    EXPECT_TRUE(out.disengaged);
    EXPECT_FALSE(out.engaged || out.soft_disabling);
}

// Panda 허가는 SET 해제보다 한두 틱 늦게 올 수 있다: 1초까지 기다리고, 그 안에 오면 결합을 유지한다.
TEST(Engagement, WaitsForThePandaPermissionForOneSecond) {
    Engagement arrives;
    EngagementOutput out = press_set(arrives, 1.0, BlockKind::Transient);
    EXPECT_TRUE(out.engaged) << "허가를 기다리는 동안은 결합으로 둔다";
    EXPECT_FALSE(out.engage_rejected || out.active || out.soft_disabling);
    out = tick(arrives, 1.5, BlockKind::None);
    EXPECT_TRUE(out.engaged && out.active);
    // 결합한 뒤 허가가 빠지면 입력 끊김으로 다룬다(유예가 아니다)
    EXPECT_FALSE(tick(arrives, 2.0, BlockKind::Transient).active);
    EXPECT_TRUE(tick(arrives, 2.0 + kInterruptAlertS, BlockKind::Transient).soft_disabling);

    Engagement never;
    press_set(never, 1.0, BlockKind::Transient);
    EXPECT_TRUE(tick(never, 1.9, BlockKind::Transient).engaged);
    out = tick(never, 2.02, BlockKind::Transient);
    EXPECT_TRUE(out.engage_rejected && out.disengaged) << "1초가 지나도 오지 않으면 거부한다";
    EXPECT_FALSE(never.engaged());

    // 기다리는 동안 다른 차단이 나오면 조용히 결합해 두지 않는다: 입력 끊김은 그때 거부하고, 차량 결함은 해제한다
    Engagement interrupted;
    press_set(interrupted, 1.0, BlockKind::Transient);
    out = tick(interrupted, 1.2, BlockKind::Interrupt);
    EXPECT_TRUE(out.engage_rejected && out.disengaged);
    EXPECT_FALSE(interrupted.engaged());
    Engagement fault;
    press_set(fault, 1.0, BlockKind::Transient);
    out = tick(fault, 1.2, BlockKind::Hard);
    EXPECT_TRUE(out.disengaged);
    EXPECT_FALSE(out.engage_rejected || out.engaged);
}

TEST(Engagement, ForceEngagedStaysEngaged) {
    Engagement e(true);
    EXPECT_TRUE(e.engaged());
    EngagementOutput out = tick(e, 1.0, BlockKind::None);
    EXPECT_TRUE(out.engaged && out.active);
    out = tick(e, 2.0, BlockKind::Hard);
    EXPECT_TRUE(out.disengaged) << "제어 상태는 처음으로 돌린다";
    EXPECT_TRUE(out.engaged) << "강제 결합은 풀리지 않는다";
    EXPECT_FALSE(out.active);
    EXPECT_TRUE(e.on_button(kCruiseButtonCancel, 3.0));
    EXPECT_TRUE(e.engaged());
}
