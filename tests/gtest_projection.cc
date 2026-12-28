// project_point_subpixel: 화면 크기가 달라도(800x480, MaixCAM2 640x480) 같은 도로 점이 화면의
// 같은 비율 위치에 놓여야 한다. 폭을 하드코딩하면 오버레이가 영상과 어긋난다.
#include "common/ipc_messages.h"
#include "common/projection.h"
#include "hud/hud_state.h"

#include <cmath>

#include <gtest/gtest.h>

namespace {

struct Point {
    int x;
    int y;
};

Point project(const ProjectionState &p, float fwd, float left, float up, int w, int h) {
    Point out{};
    float x = 0.0f, y = 0.0f;
    EXPECT_TRUE(project_point_subpixel(p, fwd, left, up, w, h, &x, &y));
    out.x = static_cast<int>(std::round(x));
    out.y = static_cast<int>(std::round(y));
    return out;
}

TEST(Projection, SameRelativePositionAcrossLandscapeWidths) {
    const ProjectionState p = make_projection_state(0.0f, 0.02f, -0.01f);
    const float points[][3] = {{50.0f, 0.0f, 1.2f}, {20.0f, 1.8f, 0.0f}, {10.0f, -1.8f, 0.0f}};
    for (const auto &pt : points) {
        const Point wide = project(p, pt[0], pt[1], pt[2], 800, 480);
        const Point compact = project(p, pt[0], pt[1], pt[2], 640, 480);
        EXPECT_NEAR(compact.x, (wide.x + 0.5f) * 640.0f / 800.0f - 0.5f, 1.0f);
        EXPECT_NEAR(compact.y, wide.y, 1.0f);
    }
}

// 투영 = 카메라 내부 파라미터 · 축 바꿈 · Rz(yaw)·Ry(pitch)·Rx(roll) (openpilot rot_from_euler). 세 각을 모두 크게 준
// 값을 numpy로 따로 계산했다.
TEST(Projection, MatchesTheRotationWrittenOut) {
    const ProjectionState p = make_projection_state(0.1f, -0.05f, 0.08f);
    const Point right = project(p, 15.0f, 3.0f, 1.2f, 640, 480), left = project(p, 15.0f, -3.0f, 1.2f, 640, 480);
    EXPECT_EQ(right.x, 450);
    EXPECT_EQ(right.y, 323);
    EXPECT_EQ(left.x, 248);
    EXPECT_EQ(left.y, 300);
}

// 카메라 장착 오프셋(set_camera_mount): 가상 카메라가 실제보다 오프셋만큼 오른쪽이라 모델은 실제 점
// y를 y − 오프셋으로 본다(gtest_model_input_transform CameraMountShiftsGroundPlane). HUD는 모델 점을
// 실제 위치에 그려야 한다.
TEST(Projection, CameraOffsetDrawsModelPointsAtRealPosition) {
    const ProjectionState plain = make_projection_state(0.0f, 0.02f, -0.01f);
    ProjectionState shifted = plain;
    shifted.lateral_offset_m = 0.3f;
    for (const float fwd : {8.0f, 15.0f, 30.0f}) {
        const float y_model = 1.0f, z = 1.2f;  // 모델 좌표: 오른쪽·아래 양수
        const Point drawn = project(shifted, fwd, y_model, z, 640, 480);
        const Point real = project(plain, fwd, y_model + 0.3f, z, 640, 480);
        EXPECT_EQ(drawn.x, real.x) << fwd;
        EXPECT_EQ(drawn.y, real.y) << fwd;
    }
    // 오른쪽 점은 화면 오른쪽에 찍힌다(모델 y는 오른쪽 양수)
    EXPECT_GT(project(plain, 15.0f, 1.8f, 1.2f, 640, 480).x, 320);
    EXPECT_LT(project(plain, 15.0f, -1.8f, 1.2f, 640, 480).x, 320);
}

// HUD는 modeld가 그 프레임 워프에 쓴 오프셋(ModelState)으로 그린다
TEST(Projection, ModelStateCarriesCameraOffset) {
    ModelState ms;
    ms.camera_offset_m = 0.25f;
    EXPECT_FLOAT_EQ(projection_from_model_state(ms).lateral_offset_m, 0.25f);
}

}  // namespace
