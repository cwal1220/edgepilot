#pragma once

// 웹 기기 설정(params/display.json) 중 런타임이 읽는 값. modeld(카메라 장착, 보정 출처), overlayd(백라이트, 알림음),
// obdd(OBD 연결)가 각자 메인 루프에서 poll()을 부른다. 1초에 한 번만 stat하고 파일이 바뀌었을 때만 다시 읽는다.

#include "common/model_output.h"
#include "common/utils_file.h"
#include "common/utils_json.h"
#include "common/utils_process.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>

// 여기 기본값은 파일에 키가 없을 때의 값이라 중립값이다(오프셋 0, 포즈 보정, 밝기·음량은 시작할 때 그대로). 저장소의
// params/display.json은 이 차의 설정이라 다르다(오프셋 0.05 m, 광류 보정, 음량 40).
struct DeviceSettings {
    // LCD 백라이트. overlayd만 PWM에 쓴다(웹 콘솔은 파일만 쓴다). 밝기가 없으면 NAN(시작할 때 켠 밝기 유지).
    bool display_enabled = true;
    float brightness_percent = NAN;
    float alert_volume_percent = NAN;  // 없으면 NAN(시작 크기 유지)
    bool lane_change_sound = true;     // 차선 변경이 시작될 때의 알림음(overlayd)
    bool obd_enabled = true;           // OBD 포트의 블루투스 ELM327에 붙는다(obdd)
    float camera_offset_m = 0.0f;      // 가상 카메라를 오른쪽(+)으로: 차가 왼쪽으로 간다
    float camera_height_m = kModelHeight;
    // 워프 보정의 pitch·yaw를 광류 추정에서 가져온다(쓸 만할 때만, 아니면 모델 포즈 보정). 결합 중에 바뀌면
    // 해제될 때까지 기다린다(model/calibration_source).
    bool calibration_use_flow = false;
};

// 허용 범위(벗어나면 클램프). 웹 콘솔의 min/max와 같아야 한다(check_web_console.py가 대조).
// 카메라 오프셋 ±0.35 m는 sunnypilot과 같은 한계(넘으면 물체가 기운다).
inline constexpr JsonFloatField<DeviceSettings> kDeviceSettingsFloats[] = {
    {"brightness_percent", 1.0f, 100.0f, &DeviceSettings::brightness_percent},
    {"alert_volume_percent", 0.0f, 100.0f, &DeviceSettings::alert_volume_percent},
    {"camera_offset_m", -0.35f, 0.35f, &DeviceSettings::camera_offset_m},
    {"camera_height_m", 0.8f, 2.0f, &DeviceSettings::camera_height_m},
};

inline constexpr JsonBoolField<DeviceSettings> kDeviceSettingsBools[] = {
    {"enabled", &DeviceSettings::display_enabled},
    {"calibration_use_flow", &DeviceSettings::calibration_use_flow},
    {"lane_change_sound", &DeviceSettings::lane_change_sound},
    {"obd_enabled", &DeviceSettings::obd_enabled},
};

// 표의 허용 범위로 자른다(환경 변수로 받은 값 등).
inline float clamp_device_setting(float DeviceSettings::*member, float value) {
    for (const auto &field : kDeviceSettingsFloats)
        if (field.member == member) return value < field.lo ? field.lo : value > field.hi ? field.hi : value;
    return value;
}

// 다른 파라미터 파일과 같은 로더: 값이 잘못되면(숫자가 아님, NaN) 예외 대신 false와 error.
inline bool load_device_settings(const std::string &path, DeviceSettings *out, std::string *error) {
    DeviceSettings settings;
    if (!load_json_param_file(
            path,
            [&settings](const JsonValue &root) {
                parse_json_fields(root, kDeviceSettingsFloats, &settings);
                parse_json_fields(root, kDeviceSettingsBools, &settings);
            },
            error))
        return false;
    *out = settings;
    return true;
}

class DeviceSettingsFile {
public:
    explicit DeviceSettingsFile(std::string path = param_path("display.json"))
        : watch_(std::move(path), 1'000'000'000ULL) {}

    // 새로 읽었으면 true. 첫 호출은 파일이 있으면 항상 읽는다. 잘못된 파일(지워진 것 포함)은 한 번 알리고 이전 값을
    // 그대로 둔다(다시 바뀔 때 읽는다).
    bool poll(uint64_t now_ns, DeviceSettings *out) {
        if (!watch_.changed(now_ns)) return false;
        std::string error;
        if (!load_device_settings(watch_.path(), out, &error)) {
            std::fprintf(stderr, "device settings %s: %s (keeping previous values)\n", watch_.path().c_str(),
                         error.c_str());
            return false;
        }
        return true;
    }

private:
    FileWatch watch_;
};
