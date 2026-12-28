#include "common/projection.h"
#include "common/app_config.h"

#include <cmath>

void rotation_from_rpy(float roll, float pitch, float yaw, float *rot) {
    const float cr = std::cos(roll);
    const float sr = std::sin(roll);
    const float cp = std::cos(pitch);
    const float sp = std::sin(pitch);
    const float cy = std::cos(yaw);
    const float sy = std::sin(yaw);

    rot[0] = cy * cp;
    rot[1] = cy * sp * sr - sy * cr;
    rot[2] = cy * sp * cr + sy * sr;
    rot[3] = sy * cp;
    rot[4] = sy * sp * sr + cy * cr;
    rot[5] = sy * sp * cr - cy * sr;
    rot[6] = -sp;
    rot[7] = cp * sr;
    rot[8] = cp * cr;
}

ProjectionState make_projection_state(float roll, float pitch, float yaw) {
    ProjectionState state{};
    float rot[9] = {};
    rotation_from_rpy(roll, pitch, yaw, rot);

    // view_from_device = [[0,1,0],[0,0,1],[1,0,0]]
    for (int col = 0; col < 3; ++col) {
        state.view_from_calib[0 * 3 + col] = rot[1 * 3 + col];
        state.view_from_calib[1 * 3 + col] = rot[2 * 3 + col];
        state.view_from_calib[2 * 3 + col] = rot[0 * 3 + col];
    }
    return state;
}

bool project_point_subpixel(const ProjectionState &projection, float x_forward, float y_right, float z_down, int width,
                            int height, float *px, float *py) {
    if (x_forward < 0.5f || x_forward > 120.0f) return false;
    // 가상 카메라가 오프셋만큼 오른쪽이라 모델은 실제 점을 y − 오프셋으로 본다. 실제 위치로 되돌린다.
    y_right += projection.lateral_offset_m;

    const float *m = projection.view_from_calib;
    const float vx = m[0] * x_forward + m[1] * y_right + m[2] * z_down;
    const float vy = m[3] * x_forward + m[4] * y_right + m[5] * z_down;
    const float vz = m[6] * x_forward + m[7] * y_right + m[8] * z_down;
    if (vz <= 0.1f) return false;

    // 화면(가로, MaixCAM2 640x480)은 카메라 영상 가운데의 kPreviewAspect 영역(1080p 기준 폭
    // kPreviewCropWidth1080)을 담는다(overlayd가 IVPS로 같은 영역을 자른다). 세로 패널로 돌리는 것은
    // HudCanvas가 한다.
    const float sx = static_cast<float>(width) / kPreviewCropWidth1080;
    const float sy = static_cast<float>(height) / static_cast<float>(kIntrinsicsHeight);
    const float crop_x = (static_cast<float>(kIntrinsicsWidth) - kPreviewCropWidth1080) * 0.5f;
    *px = kCameraFx * sx * vx / vz + (kCameraCx - crop_x) * sx;
    *py = kCameraFy * sy * vy / vz + kCameraCy * sy;
    return *px > -200.0f && *px < static_cast<float>(width + 200) && *py > -200.0f &&
           *py < static_cast<float>(height + 200);
}
