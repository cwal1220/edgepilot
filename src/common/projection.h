#pragma once

// 모델 도로 좌표를 화면 좌표로 옮긴다(openpilot식 view_from_calib). 화면 영상 레이어와 같은 4:3 미리보기 자르기를
// 쓴다(app_config.h). HUD 장면과 차선 안 위치가 쓴다.

struct ProjectionState {
    // 모델 출력 좌표계의 원점(가상 카메라, set_camera_mount)이 실제 카메라에서 오른쪽(+)으로
    // 떨어진 거리. 화면에 그릴 때 모델 점을 실제 카메라 기준으로 되돌린다.
    float lateral_offset_m = 0.0f;
    float view_from_calib[9] = {0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f};
};

ProjectionState make_projection_state(float roll, float pitch, float yaw);
// 모델 출력 좌표(가상 카메라 기준, x 앞·y 오른쪽·z 아래, 모델 점을 그대로 넘긴다)의 점을
// 화면 픽셀로. 반올림하지 않는다(HUD 안티앨리어싱이 소수 화소까지 쓴다).
bool project_point_subpixel(const ProjectionState &projection, float x_forward, float y_right, float z_down, int width,
                            int height, float *px, float *py);

// RPY(rad) -> 3x3 회전행렬(row-major), Rz*Ry*Rx.
void rotation_from_rpy(float roll, float pitch, float yaw, float *rot);
