#pragma once

// 웹 콘솔이 카메라 JPEG를 보내 달라는 요청. BEV의 실제 영상을 보는 동안 웹 콘솔(bev_camera.py)이 1초마다 파일 하나에
// 지금 시각(CLOCK_BOOTTIME ns)을 쓰고, streamd는 그 시각이 kCameraStreamRequestTimeoutNs 안일 때만 인코딩한다: 보는
// 페이지가 없어지거나 웹 콘솔이 죽으면 저절로 멈춘다. 파일은 /dev/shm(메모리)에 있다.

#include "common/utils_file.h"
#include "common/utils_process.h"

#include <cstdint>
#include <cstdlib>
#include <string>

constexpr uint64_t kCameraStreamRequestTimeoutNs = 3'000'000'000ULL;

inline std::string camera_stream_request_path() {
    return env_string("EDGEPILOT_CAMERA_STREAM_REQUEST_PATH", "/dev/shm/edgepilot_camera_stream_request");
}

// 요청이 살아 있는가. 파일이 없거나 숫자가 아니면 거짓이다.
inline bool camera_stream_requested(const std::string &path, uint64_t now_ns) {
    const uint64_t stamp_ns = std::strtoull(read_text_file(path).c_str(), nullptr, 10);
    return stamp_ns != 0 && now_ns < stamp_ns + kCameraStreamRequestTimeoutNs;
}
