#pragma once

// 프로세스 사이를 /dev/shm으로 건너가는 메시지 전부: 채널 매직·버전과 이름, 크기 상한, 채널
// 헤더, 상태 스냅샷. 채널 구현은 ipc_channels.h에, ModelState를 채우고 되돌리는 변환은
// model_state_fill.h와 hud_state.h에 있다. 메시지를 쓰기만 하는 코드는 이 헤더만 본다.

#include "common/app_config.h"
#include "common/model_output.h"
#include "common/utils_time.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

// ---- 채널 매직·버전 ----
constexpr uint32_t kIpcMagic = 0x4b323349;
constexpr uint32_t kIpcVersion = 1;
constexpr uint32_t kFrameRingMagic = 0x4b465249;
constexpr uint32_t kFrameRingVersion = 5;
constexpr uint32_t kCanQueueMagic = 0x4b435151;
constexpr uint32_t kCanQueueVersion = 2;  // 2: 머리에 futex 깨움 단어(wake)

// ---- 채널 이름 ----
constexpr char kRoadAiFrameRing[] = "/edgepilot_road_ai";
constexpr char kRoadAiFrameTopic[] = "/edgepilot_road_ai_frame";
constexpr char kRecordFrameTopic[] = "/edgepilot_record_frame";
constexpr char kModelStateTopic[] = "/edgepilot_model_state";
constexpr char kManagerStateTopic[] = "/edgepilot_manager_state";
constexpr char kCanTopic[] = "/edgepilot_can";
constexpr char kSendCanTopic[] = "/edgepilot_sendcan";
constexpr char kCanLogTopic[] = "/edgepilot_can_log";
constexpr char kSendCanLogTopic[] = "/edgepilot_sendcan_log";
constexpr char kPandaStateTopic[] = "/edgepilot_panda_state";
constexpr char kControlStateTopic[] = "/edgepilot_control_state";
constexpr char kLearnerStateTopic[] = "/edgepilot_learner_state";
constexpr char kImuTopic[] = "/edgepilot_imu";
constexpr char kLocalizationStateTopic[] = "/edgepilot_localization";
constexpr char kRecordStateTopic[] = "/edgepilot_record_state";
constexpr char kGpsLocationTopic[] = "/edgepilot_gps_location";
constexpr char kCameraJpegTopic[] = "/edgepilot_camera_jpeg";

// ---- 크기 ----
constexpr unsigned kFrameSlots = 8;
constexpr unsigned kMaxProcesses = 12;
constexpr unsigned kAiFrameBytes = kAiWidth * kAiHeight * 3 / 2;
constexpr unsigned kCanBatchMaxFrames = 256;
constexpr unsigned kCanQueueSlots = 64;

struct IpcHeader {
    uint32_t magic = kIpcMagic;
    uint32_t version = kIpcVersion;
    uint32_t payload_capacity = 0;
    // futex 단어: C++ 발행마다 하나 늘리고 늘 깨운다(LatestChannel::read_new가 기다린다). Python 매니저의
    // ManagerState 발행은 0으로 쓰고 깨우지 않으므로, 그 채널은 기다리지 않고 읽는다(overlayd).
    std::atomic<uint32_t> wake{0};
    std::atomic<uint64_t> seq{0};
    std::atomic<uint64_t> timestamp_ns{0};
    std::atomic<uint32_t> payload_size{0};
    uint32_t reserved = 0;
};

static_assert(sizeof(IpcHeader) == 40, "IpcHeader layout is part of the Python manager ABI");
static_assert(sizeof(std::atomic<uint32_t>) == 4 && std::atomic<uint32_t>::is_always_lock_free,
              "IpcHeader::wake is a futex word");

struct FrameRingHeader {
    uint32_t magic = kFrameRingMagic;
    uint32_t version = kFrameRingVersion;
    uint32_t slot_count = kFrameSlots;
    uint32_t width = kAiWidth;
    uint32_t height = kAiHeight;
    uint32_t frame_bytes = kAiFrameBytes;
    uint32_t reserved0 = 0;
    uint32_t reserved1 = 0;
    std::atomic<uint64_t> slot_seq[kFrameSlots]{};
    std::atomic<uint64_t> slot_frame_id[kFrameSlots]{};
    // 슬롯 픽셀이 있는 CMM 블록의 물리 주소. 0이면 아직 붙지 않았다.
    uint64_t slot_phys[kFrameSlots]{};
};

struct RoadAiFrame {
    uint64_t frame_id = 0;
    uint64_t timestamp_ns = 0;
    uint32_t slot = 0;
    uint32_t width = kAiWidth;
    uint32_t height = kAiHeight;
};

// 웹 콘솔 BEV의 실제 영상(streamd). 이 머리 바로 뒤에 JPEG가 jpeg_bytes만큼 이어진다. 내부 파라미터는 JPEG 크기
// 기준이다. 페이지(static/bev_camera.js)가 자리로 읽는다.
struct CameraJpegHeader {
    uint64_t frame_id = 0;
    uint64_t capture_timestamp_ns = 0;  // 같은 프레임의 ModelState.capture_timestamp_ns
    uint32_t width = 0;
    uint32_t height = 0;
    float fx = 0.0f;
    float fy = 0.0f;
    float cx = 0.0f;
    float cy = 0.0f;
    uint32_t jpeg_bytes = 0;
    uint32_t reserved = 0;
};
static_assert(sizeof(CameraJpegHeader) == 48 && offsetof(CameraJpegHeader, capture_timestamp_ns) == 8 &&
                  offsetof(CameraJpegHeader, width) == 16 && offsetof(CameraJpegHeader, fx) == 24 &&
                  offsetof(CameraJpegHeader, jpeg_bytes) == 40,
              "web BEV reads CameraJpegHeader by position");
constexpr uint32_t kCameraJpegMaxBytes = 512 * 1024;

struct IpcPoint {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

// 차선·도로 경계의 점. 앞 거리 x는 openpilot X_IDXS 격자(model_x_idx(i))로 고정이라 싣지 않는다.
struct IpcLanePoint {
    float y = 0.0f;
    float z = 0.0f;
};

struct LeadState {
    uint32_t valid = 0;
    float probability = 0.0f;
    float x = 0.0f;
    float y = 0.0f;
    float velocity = 0.0f;
    float acceleration = 0.0f;
};

// 모델 앞차를 앞차로 쓸 수 있는가: 있고, 거리와 속도가 유한하고, 존재 확률이 kLeadProbabilityThreshold 이상이다.
// 비전 크루즈(controlsd)와 앞차 트랙(modeld)이 같은 규칙을 쓴다.
inline bool lead_usable(const LeadState &lead) {
    return lead.valid != 0 && lead.probability >= kLeadProbabilityThreshold && std::isfinite(lead.x) &&
           std::isfinite(lead.velocity);
}

struct PoseState {
    uint32_t valid = 0;
    float trans[3] = {};
    float rot[3] = {};
    float trans_std[3] = {};
    float rot_std[3] = {};
};

// CalibrationState.status와 CalibrationSourceState.pose_status의 값(상류 calibrationd 상태, model/calibration_online).
enum class CalibrationStatus : uint32_t {
    Uncalibrated = 0,
    Calibrated = 1,
    Invalid = 2,
    Recalibrating = 3,  // 장착이 바뀐 것으로 보고 마지막 블록부터 다시 모으는 중
};

// 모델 입력 워프의 보정. 모든 필드가 워프에 쓴 보정과 그 출처(calibration_source.source)의 것이다.
// - 포즈 출처: status·valid_blocks·spread는 포즈 보정기 그대로(5블록이면 Calibrated, spread는 블록 범위).
// - 광류 출처: status는 Calibrated(쓸 만할 때만 쓴다), valid_blocks는 광류 추정에 든 블록 수(3블록부터 쓴다),
//   spread는 roll이 포즈 보정기 범위, pitch·yaw가 광류 블록 중앙값의 표준편차다.
// 출처마다 블록의 크기와 통계가 다르니 출처와 함께 읽는다.
struct CalibrationState {
    uint32_t status = 0;
    int32_t valid_blocks = 0;
    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;
    float spread[3] = {};
};

// 광류 보정기(model/flow_calibration)의 상태. 카메라가 실제로 움직이는 방향을 영상에서 직접 잰
// 절대 측정이다. 웹 기기 설정이 광류이고 추정이 쓸 만하면 워프의 pitch·yaw가 된다(calibration_source).
// 각도는 calibration과 같은 규약(rad)이다.
struct FlowCalibrationState {
    uint64_t window_frame_id = 0;  // 마지막으로 받아들인 측정 창의 끝 프레임(0이면 아직 없음)
    uint32_t status = 0;           // FlowCalibrationStatus
    uint32_t windows = 0;          // 받아들인 측정 창 수
    // 끝난 블록 수(창 kFlowBlockWindows개마다 하나). 이 실행에서 센 것에 복원한 블록 수를 더한 것이다: 저장 파일은
    // 최근 kFlowMaxBlocks개만 남기므로 다시 시작하면 그 수에서 다시 센다.
    uint32_t blocks = 0;
    float pitch = 0.0f;  // 블록 중앙값들의 평균
    float yaw = 0.0f;
    float sd_pitch = 0.0f;  // 블록 중앙값의 표준편차(v10 녹화는 이 자리가 spread_*, 범위였다)
    float sd_yaw = 0.0f;
    float window_pitch = 0.0f;  // 마지막 창 하나의 결과
    float window_yaw = 0.0f;
    float window_rotation = 0.0f;  // 그 창(0.4초) 동안 카메라가 돈 각도
    uint32_t window_tracks = 0;    // 끝까지 따라간 점
    uint32_t window_inliers = 0;   // 그중 풀이에 맞는 점
    // 녹화 v11부터
    uint32_t mount_changes = 0;     // 장착 변경으로 보고 예전 블록을 버린 횟수(저장 파일과 함께 이어진다)
    float window_parallax = 0.0f;   // 마지막으로 푼 창의 점 이동량 중앙값(px). 작으면 방향이 서지 않아 버린다
    uint32_t estimate_blocks = 0;   // 지금 추정에 든 블록 수(최대 kFlowMaxBlocks)
    uint32_t rejected_windows = 0;  // 끝까지 갔지만 풀이가 맞지 않거나 이동량이 작아 버린 창
};
static_assert(sizeof(FlowCalibrationState) == 72, "FlowCalibrationState is recorded as-is");
enum class FlowCalibrationStatus : uint32_t {
    Off = 0,
    Collecting = 1,  // 블록이 모자란다
    Estimate = 2,    // 추정이 있다(kFlowMinBlocks 이상)
};

// 워프에 쓴 보정의 출처와 모델 포즈 보정기 자신의 추정(녹화 v11부터). calibration은 언제나 워프에 쓴
// 값이다. 포즈 보정기는 자기 값이 워프를 맡을 때만 돈다(upstream 루프는 모델이 자기 값으로 워프된 영상을
// 봤다고 가정한다). 광류가 워프를 맡는 동안 pose_*는 멈춘 마지막 추정이다.
struct CalibrationSourceState {
    uint32_t source = 0;     // CalibrationSource
    uint32_t requested = 0;  // CalibrationSource: 웹 기기 설정(display.json calibration_use_flow). 결합 중에는 기다린다
    uint32_t flags = 0;      // kCalibrationSource* 비트
    uint32_t pose_status = 0;  // 포즈 보정기의 CalibrationStatus
    int32_t pose_valid_blocks = 0;
    float pose_roll = 0.0f;  // rad
    float pose_pitch = 0.0f;
    float pose_yaw = 0.0f;
};
static_assert(sizeof(CalibrationSourceState) == 32, "CalibrationSourceState is recorded as-is");
enum class CalibrationSource : uint32_t { Pose = 0, Flow = 1 };  // 모델 포즈 보정기, 광류 보정기
constexpr uint32_t kCalibrationSourceFlowUsable = 1U << 0;       // 광류 추정을 워프에 쓸 수 있다
constexpr uint32_t kCalibrationSourcePending = 1U << 1;          // 설정이 바뀌었지만 결합 중이라 해제를 기다린다
constexpr uint32_t kCalibrationSourceRamping = 1U << 2;          // 워프가 새 목표로 천천히 옮겨 가는 중

// 앞차 확대율(녹화 v12부터, model/lead_flow). 모델 앞차 상자 안의 점을 광류로 따라가 창(약 0.5초) 동안의 크기 비를
// 잰다. 상대 속도(거리 변화율)는 -lead_x * expansion_rate(m/s, 음수면 가까워진다),
// 충돌까지 시간은 1 / expansion_rate다. 모델이 내는 앞차 속도는 25 m 밖에서 실제 접근 속도를 거의 따라가지 못해
// 따로 잰다.
struct LeadFlowState {
    uint64_t frame_id = 0;        // 창의 끝 프레임
    uint32_t valid = 0;           // 1이면 expansion_rate가 있다
    uint32_t points = 0;          // 창 내내 따라가 다듬은 점(맞춤에 넣은 수)
    uint32_t inliers = 0;         // 그중 같은 확대·이동에 맞는 점
    float expansion_rate = 0.0f;  // 1/s, ln(크기 비) / window_s. +면 가까워진다
    float window_s = 0.0f;        // 창 길이(s)
    float lead_x = 0.0f;          // 창 끝 프레임의 모델 앞차 거리(m, 카메라 기준)
};
static_assert(sizeof(LeadFlowState) == 32, "LeadFlowState is recorded as-is");

// 앞차 추적(녹화 v13부터, model/lead_tracker). 모델 앞차 거리와 광류 확대율을 칼만 필터로 섞은 거리와
// 상대 속도. 비전 크루즈가 쓴다(controls_tick observe_cruise_lead).
constexpr uint32_t kLeadTrackFlowUsed = 1U << 0;          // 이 프레임에 확대율을 넣었다
constexpr uint32_t kLeadTrackFlowRejected = 1U << 1;      // 확대율이 문 밖이라 버렸다
constexpr uint32_t kLeadTrackDistanceRejected = 1U << 2;  // 모델 거리가 문 밖이라 버렸다
constexpr uint32_t kLeadTrackStarted = 1U << 3;           // 이 프레임에 (다시) 시작했다
struct LeadTrackState {
    uint32_t valid = 0;               // 1이면 아래 값이 있다
    uint32_t flags = 0;               // kLeadTrack*
    float distance_m = 0.0f;          // 앞차 거리(m, 카메라 기준: lead.x와 같다)
    float relative_speed_mps = 0.0f;  // 앞차 - 자차(m/s, 음수면 가까워진다)
    float distance_std_m = 0.0f;      // 필터의 표준편차
    float relative_speed_std_mps = 0.0f;
};
static_assert(sizeof(LeadTrackState) == 24, "LeadTrackState is recorded as-is");

// 모델 시각 격자(model_t_idx)와 차선 점의 거리(model_x_idx)는 고정이라 싣지 않는다.
struct ModelState {
    uint64_t frame_id = 0;
    uint64_t capture_timestamp_ns = 0;
    uint64_t model_timestamp_ns = 0;
    float model_execution_ms = 0.0f;
    uint32_t valid = 0;
    IpcPoint plan[kTrajectorySize] = {};
    IpcLanePoint lanes[4][kTrajectorySize] = {};
    float lane_probabilities[4] = {};
    float lane_stds[4] = {};
    IpcLanePoint road_edges[2][kTrajectorySize] = {};
    float road_edge_stds[2] = {};
    float desire_state[kDesireLen] = {};
    LeadState lead;
    PoseState pose;
    CalibrationState calibration;
    // plan의 yaw·yaw rate(laneless 모드가 openpilot 메인처럼 곡률을 만든다).
    float plan_yaw[kTrajectorySize] = {};
    float plan_yaw_rate[kTrajectorySize] = {};
    // 이 프레임 워프에 쓴 카메라 장착(웹 기기 설정, modeld가 천천히 옮긴 값). 모델 점은 이만큼 오른쪽 가상 카메라
    // 기준이라 HUD가 같은 값으로 되돌려 그린다.
    float camera_offset_m = 0.0f;
    float camera_height_m = 0.0f;
    // 운전자가 0, 2, …, 10초 뒤 가속 페달을 밟고 있을 확률(모델 meta). 정차 출발 알림이 2초 확률로 녹색 신호를
    // 잡는다(경로보다 빨리, 경로가 안 열려도 오른다).
    float gas_press_probs[kMetaPressHorizons] = {};
    FlowCalibrationState flow_calibration;      // 광류 보정기의 상태
    CalibrationSourceState calibration_source;  // 워프 보정의 출처와 포즈 보정기 자신의 추정
    LeadFlowState lead_flow;                    // 광류로 잰 앞차 확대율
    LeadTrackState lead_track;                  // 모델 앞차와 확대율을 섞은 앞차 추적
    // 모델의 action: 지금 낼 횡가속(Action 모드의 조향)과 종가속(기록만 한다), m/s². 그 출력이 없는 모델과 v15까지의
    // 녹화에서는 NaN이다.
    float action_lat_accel = std::numeric_limits<float>::quiet_NaN();
    float action_accel = std::numeric_limits<float>::quiet_NaN();
};

// 이 크기가 녹화 ModelState 레코드의 페이로드 크기다. 바뀌면 recording_format.h의 kRecordingVersion도 함께
// 올리고 tools/model/recording_reader.py를 맞춘다.
static_assert(sizeof(ModelState) == 2656 && offsetof(ModelState, plan_yaw) == 2192 &&
                  offsetof(ModelState, camera_offset_m) == 2456 && offsetof(ModelState, gas_press_probs) == 2464 &&
                  offsetof(ModelState, flow_calibration) == 2488 && offsetof(ModelState, calibration_source) == 2560 &&
                  offsetof(ModelState, lead_flow) == 2592 && offsetof(ModelState, lead_track) == 2624 &&
                  offsetof(ModelState, action_lat_accel) == 2648 && offsetof(ModelState, action_accel) == 2652,
              "ModelState layout is shared with the recording reader");
// 웹 콘솔(web_console/state_layout.py MODEL_CALIBRATION_AT, MODEL_FLOW_CALIBRATION_AT,
// MODEL_CALIBRATION_SOURCE_AT)이 이 위치에서 보정 상태를 읽는다.
static_assert(offsetof(ModelState, calibration) == 2160 && sizeof(CalibrationState) == 32,
              "ModelState.calibration is read by the web console");
// 웹 BEV 탭(scripts/web_console/static/bev_data.js)이 위치로 읽는 필드. 서버는 페이로드를 그대로 보내고
// 웹 콘솔(web_console/state_layout.py MODEL_STATE_AT)이 페이지에 위치를 알려 준다(check_web_console.py가
// 대조).
#define EDGEPILOT_MODEL_STATE_AT(field, expected) \
    static_assert(offsetof(ModelState, field) == (expected), "ModelState." #field " moved: web BEV")
EDGEPILOT_MODEL_STATE_AT(capture_timestamp_ns, 8);
EDGEPILOT_MODEL_STATE_AT(model_timestamp_ns, 16);
EDGEPILOT_MODEL_STATE_AT(valid, 28);
EDGEPILOT_MODEL_STATE_AT(plan, 32);
EDGEPILOT_MODEL_STATE_AT(lanes, 428);
EDGEPILOT_MODEL_STATE_AT(lane_probabilities, 1484);
EDGEPILOT_MODEL_STATE_AT(road_edges, 1516);
EDGEPILOT_MODEL_STATE_AT(road_edge_stds, 2044);
EDGEPILOT_MODEL_STATE_AT(lead, 2084);
EDGEPILOT_MODEL_STATE_AT(pose, 2108);
EDGEPILOT_MODEL_STATE_AT(calibration, 2160);
EDGEPILOT_MODEL_STATE_AT(camera_offset_m, 2456);
EDGEPILOT_MODEL_STATE_AT(camera_height_m, 2460);
EDGEPILOT_MODEL_STATE_AT(gas_press_probs, 2464);
EDGEPILOT_MODEL_STATE_AT(lead_flow, 2592);
EDGEPILOT_MODEL_STATE_AT(lead_track, 2624);
#undef EDGEPILOT_MODEL_STATE_AT
static_assert(offsetof(PoseState, valid) == 0 && offsetof(PoseState, rot) == 16 &&
                  offsetof(CalibrationState, roll) == 8 && offsetof(CalibrationState, pitch) == 12 &&
                  offsetof(CalibrationState, yaw) == 16,
              "web BEV reads PoseState and CalibrationState by position");
static_assert(sizeof(IpcPoint) == 12 && sizeof(IpcLanePoint) == 8 && sizeof(LeadState) == 24 &&
                  offsetof(LeadState, valid) == 0 && offsetof(LeadState, probability) == 4 &&
                  offsetof(LeadState, x) == 8 && offsetof(LeadState, y) == 12 && offsetof(LeadState, velocity) == 16 &&
                  offsetof(LeadState, acceleration) == 20,
              "web BEV reads IpcPoint, IpcLanePoint and LeadState by position");
static_assert(offsetof(LeadFlowState, valid) == 8 && offsetof(LeadFlowState, expansion_rate) == 20 &&
                  offsetof(LeadFlowState, lead_x) == 28,
              "web BEV reads LeadFlowState by position");
static_assert(offsetof(LeadTrackState, valid) == 0 && offsetof(LeadTrackState, distance_m) == 8 &&
                  offsetof(LeadTrackState, relative_speed_mps) == 12,
              "web BEV reads LeadTrackState by position");

struct ProcessState {
    char name[16] = {};
    uint32_t running = 0;
};

static_assert(sizeof(ProcessState) == 20, "ProcessState layout is shared with the Python manager");

struct ManagerState {
    uint64_t timestamp_ns = 0;
    uint32_t process_count = 0;
    uint32_t reserved = 0;
    ProcessState processes[kMaxProcesses] = {};
};

static_assert(sizeof(ManagerState) == 256, "ManagerState layout is shared with the Python manager");

struct IpcCanFrame {
    uint32_t address = 0;
    uint32_t src = 0;
    uint32_t bus_time = 0;
    uint32_t data_len = 0;
    uint32_t flags = 0;  // kCanFrame*(0이면 차에서 받은 프레임)
    uint8_t data[64] = {};
};
// IpcCanFrame.flags(녹화된 RecordedCanFrame.flags도 같다). USB 와이어 형식(panda_can_codec)과 비트 순서가 다르다.
constexpr uint32_t kCanFrameReturned = 1U << 0;  // Panda가 돌려준 송신 에코. pandad가 버리므로 지금은 싣지 않는다
constexpr uint32_t kCanFrameRejected = 1U << 1;  // Panda safety가 거부한 송신
// 송신 프레임: pandad가 다음 묶음이 올 때까지 되풀이해 보낸다. 크루즈 버튼이 쓴다: 클러스터도 같은 ID로 "안 눌림"을 20 ms마다
// 보내고 순정 제어기는 마지막에 받은 값만 읽으므로, 10 ms에 한 번 보내면 셋 중 하나는 세지 않았다(docs/k7-panda-port.md의
// Cruise buttons).
constexpr uint32_t kCanFrameRepeat = 1U << 2;

struct CanBatch {
    uint64_t timestamp_ns = 0;
    uint32_t valid = 0;
    uint32_t count = 0;
    uint32_t dropped = 0;
    uint32_t reserved = 0;
    IpcCanFrame frames[kCanBatchMaxFrames] = {};
};

inline bool can_batch_is_fresh(const CanBatch &batch, uint64_t now_ns, uint64_t max_age_ns) {
    return batch.valid && timestamp_fresh_ns(batch.timestamp_ns, now_ns, max_age_ns);
}

// 프레임 size개를 batch에 담는다. 256개를 넘는 꼬리는 dropped로 센다. fill(dst, src)이 프레임별 필드를 옮긴다(dst는
// 비운 프레임이다). controlsd(CanFrame)와 pandad(PandaCanFrame)가 같은 껍데기를 쓴다. 머리와 앞쪽 count개만 쓰므로
// 호출하는 쪽이 묶음 하나를 계속 다시 쓴다: 새로 만들면 틱마다 21.5 KB를 0으로 채운다(큐는 count개까지만 옮긴다).
template <class Frame, class Fill>
void fill_can_batch(CanBatch *batch, const Frame *frames, size_t size, Fill fill) {
    batch->timestamp_ns = monotonic_now_ns();
    batch->valid = 1;
    batch->count = static_cast<uint32_t>(std::min<size_t>(size, kCanBatchMaxFrames));
    batch->dropped = static_cast<uint32_t>(size - batch->count);
    batch->reserved = 0;
    for (uint32_t i = 0; i < batch->count; ++i) {
        batch->frames[i] = IpcCanFrame{};
        fill(&batch->frames[i], frames[i]);
    }
}

// wake는 pop_wait의 futex 깨움 단어다(IpcHeader와 같은 방식: push가 늘 깨운다).
struct CanQueueHeader {
    uint32_t magic = kCanQueueMagic;
    uint32_t version = kCanQueueVersion;
    uint32_t slot_count = kCanQueueSlots;
    std::atomic<uint32_t> wake{0};
    std::atomic<uint64_t> write_seq{0};
    std::atomic<uint64_t> read_seq{0};
    uint32_t reserved0 = 0;
    uint32_t reserved1 = 0;
    uint64_t reserved2 = 0;
};
static_assert(sizeof(CanQueueHeader) == 48 && offsetof(CanQueueHeader, wake) == 12 &&
                  offsetof(CanQueueHeader, write_seq) == 16,
              "CanQueueHeader layout");

struct PandaState {
    uint64_t timestamp_ns = 0;
    uint32_t connected = 0;
    uint32_t comms_healthy = 0;
    uint32_t tx_enabled = 0;
    uint32_t controls_allowed = 0;
    uint32_t ignition_line = 0;
    uint32_t ignition_can = 0;
    uint32_t safety_mode = 0;
    uint32_t safety_param = 0;
    uint32_t panda_type = 0;
    uint32_t can_rx_errs = 0;
    uint32_t can_send_errs = 0;
    uint32_t can_fwd_errs = 0;
    uint32_t blocked_msg_cnt = 0;
    uint32_t heartbeat_lost = 0;
    uint32_t usb_tx_timeouts = 0;
    uint32_t usb_tx_retries = 0;
    uint32_t malformed_rx_batches = 0;
    uint32_t faults = 0;
    uint32_t fault_status = 0;
    uint32_t voltage = 0;
    uint32_t current = 0;
};

// ---- ControlState::hud_flags 비트 ----
// 이름과 달리 HUD만 읽지 않는다: 제어 상태를 한 비트씩 싣는 자리라 lagd(13~17, 20), 재생 도구, 웹 콘솔, 주행 요약
// 도구도 읽는다. 녹화와 Python·JS 읽기 코드가 이 필드 이름과 비트 번호를 쓰므로 이름은 그대로 둔다.
constexpr uint32_t kHudFlagLaneless = 1U << 0;
constexpr uint32_t kHudFlagBrakeHold = 1U << 1;
constexpr uint32_t kHudFlagSoftDisabling = 1U << 2;      // 3초 뒤 해제 예고(active_block이 사유)
constexpr uint32_t kHudFlagSteerSaturated = 1U << 3;     // 커브가 조향 한계를 넘음
constexpr uint32_t kHudFlagLaneChangePending = 1U << 4;  // 차선 변경 대기: 운전자가 그쪽으로 핸들을 밀어야 시작
constexpr uint32_t kHudFlagLaneChanging = 1U << 5;       // 차선 변경 중(시작·마무리)
constexpr uint32_t kHudFlagLaneChangeRight = 1U << 6;    // 차선 변경 방향(없으면 왼쪽)
constexpr uint32_t kHudFlagSteerPaused = 1U << 7;        // 운전자가 85도 위에서 넘겨받은 회전이라 조향 요청을 끄고 쉰다
// 늘 kHudFlagSteerPaused와 같이 켠다. 2026-12-05 전 기록에서는 7만 켜진 쉼이 85도 아래로 올 때까지 쉰 것이었다
// (기록 도구가 둘을 가른다).
constexpr uint32_t kHudFlagSteerPausedByDriver = 1U << 8;
constexpr uint32_t kHudFlagBrakeLights = 1U << 9;  // 자차 브레이크등(페달 스트로크 또는 AUTO HOLD, brake_lights_on)
// 비트 12는 다시 쓰지 않는다: 2026-10-16~12-13 녹화에서 지금은 뺀 학습 토크 모델이 피드포워드를 낸 틱이다.
// lagd(locationd) 입력: controlsd의 판정을 그대로 넘긴다(상류 lagd는 carState.steeringPressed와
// lateralControlState.saturated를 읽는다). 비트 15가 있어야 13·14를 믿는다(2026-10-19 전 녹화와 controlsd에는
// 없다).
constexpr uint32_t kHudFlagSteeringPressed = 1U << 13;  // 운전자 핸들 조작(설정 문턱, 5틱 히스테리시스)
constexpr uint32_t kHudFlagLatSaturated = 1U << 14;     // 횡제어 출력 포화 0.4초 누적(LatControl.sat_time)
constexpr uint32_t kHudFlagLagInputs = 1U << 15;        // 13·14 비트를 채웠다
// 학습기의 운전자 조작: 상류 현대 carState.steeringPressed(150, 5틱 히스테리시스)로, torqued와 같은 판정이다.
// 컨트롤러의 설정 문턱(13번, 차는 200)과 따로 lagd가 쓴다. 17번은 16번을 채웠다는 표시다(2026-12-01 전 녹화에는
// 없다).
constexpr uint32_t kHudFlagLearnerSteeringPressed = 1U << 16;
constexpr uint32_t kHudFlagLearnerInputs = 1U << 17;
// 켜 달라는 방향지시등(DesireHelper::blinker_request, 결합 중에만): 웹 콘솔 명령으로 켜고 기다리는 동안과 그 변경을
// 마칠 때까지. obdd가 읽어 통합 게이트웨이로 켠다(2026-12-02 전 녹화에는 없다).
constexpr uint32_t kHudFlagBlinkerRequestLeft = 1U << 18;
constexpr uint32_t kHudFlagBlinkerRequestRight = 1U << 19;
// 토크에 핸들 플랜트의 역이 들어간 틱(SteeringParams::lane_keeping_law, action_mode). lagd는 이때의 요청으로 지연을
// 배우지 않는다: 역의 토크는 요청을 PID보다 일찍 따르고, 배운 지연은 PID가 조향할 때 쓴다.
constexpr uint32_t kHudFlagLaneKeeping = 1U << 20;
// Action 모드(SteeringParams::action_mode)가 모델의 action으로 낸 계획이다(kHudFlagLaneless도 함께 켜진다)
constexpr uint32_t kHudFlagAction = 1U << 21;

// ControlState.departure_alert_type
enum class DepartureAlertType : uint32_t { None = 0, LeadDeparted = 1, GreenLight = 2 };

struct ControlState {
    uint64_t timestamp_ns = 0;
    uint32_t enabled = 0;
    uint32_t engaged = 0;
    uint32_t active = 0;
    uint32_t should_send = 0;
    uint32_t path_usable = 0;
    uint32_t seeds_ready = 0;
    uint32_t vehicle_fresh = 0;
    uint32_t steering_fault = 0;
    uint32_t left_blinker = 0;
    uint32_t right_blinker = 0;
    uint32_t cruise_active = 0;
    int32_t gear = 0;
    float cluster_speed_kph = 0.0f;
    float cruise_max_speed_kph = 0.0f;
    float cruise_command_speed_kph = 0.0f;
    float steering_angle_deg = 0.0f;
    float desired_curvature = 0.0f;
    float actual_curvature = 0.0f;
    float normalized_output = 0.0f;
    int32_t desired_torque = 0;
    int32_t apply_torque = 0;
    int32_t driver_torque = 0;
    uint32_t desire = 0;
    char active_block[32] = {};
    uint32_t radar_lead_valid = 0;  // 레이더 앞차(SCC11). K7 HEV에는 없지만 있는 차를 위해 둔다
    float radar_lead_distance_m = 0.0f;
    float radar_lead_relative_speed_mps = 0.0f;
    uint32_t departure_alert_type = 0;
    uint32_t departure_alert_event_id = 0;
    uint32_t green_light_alert_armed = 0;
    uint32_t tpms_valid = 0;
    uint32_t tpms_unit = 0;
    float tpms_pressure_fl = 0.0f;
    float tpms_pressure_fr = 0.0f;
    float tpms_pressure_rl = 0.0f;
    float tpms_pressure_rr = 0.0f;
    uint32_t tpms_warning = 0;
    uint32_t hud_flags = 0;
    uint32_t engage_event_id = 0;
    uint32_t disengage_event_id = 0;
    uint32_t engage_reject_event_id = 0;
    char engage_reject_block[32] = {};
    float ego_speed_kph = 0.0f;
    // 컨트롤러 출력 한계(MDPS raw, steering.json steer_torque_max). HUD는 "한계에 가까움"(주황)을 이 값에 대어 본다.
    // 0이면 2026-12-09 전 녹화·controlsd이고 그때 한계는 kHyundaiSteerMax였다(그 전에는 0으로 채운 정렬 꼬리였다).
    int32_t steer_torque_limit = 0;
};

// paramsd·torqued 출력(상류 vehicleParameters·lateralTorqueParameters). controlsd가
// paramsd 출력마다(20 Hz) 발행하고 recordd가 LearnerState로 저장한다.
constexpr uint32_t kLearnerVehicleInputsOk = 1U << 0;
constexpr uint32_t kLearnerVehicleValid = 1U << 1;
constexpr uint32_t kLearnerSensorValid = 1U << 2;
constexpr uint32_t kLearnerSteerRatioValid = 1U << 3;
constexpr uint32_t kLearnerStiffnessValid = 1U << 4;
constexpr uint32_t kLearnerOffsetAverageValid = 1U << 5;
constexpr uint32_t kLearnerOffsetValid = 1U << 6;
constexpr uint32_t kLearnerTorqueInputsOk = 1U << 7;
constexpr uint32_t kLearnerTorqueValid = 1U << 8;
constexpr uint32_t kLearnerUseVehicle = 1U << 9;  // 스위치 적용 후 실제 사용
constexpr uint32_t kLearnerUseTorque = 1U << 10;
constexpr uint32_t kLearnerVehicleRestored = 1U << 11;
constexpr uint32_t kLearnerTorqueRestored = 1U << 12;
constexpr uint32_t kLearnerUseDelay = 1U << 13;         // 경로 지연에 lagd 추정 사용 중
constexpr uint32_t kLearnerLocalizerInputs = 1U << 14;  // paramsd·torqued 입력이 locationd(아니면 ESP12로 돌아감)
// 15번(2026-11-27 전에는 16번)은 다시 쓰지 않는다: 2026-10-16부터의 녹화에서 지금은 뺀 학습 토크 모델을 읽어 두었다는
// 표시다.

struct LearnerState {
    uint64_t timestamp_ns = 0;
    uint32_t flags = 0;
    float steer_ratio = 0.0f;
    float stiffness_factor = 0.0f;
    float roll_rad = 0.0f;
    float angle_offset_average_deg = 0.0f;
    float angle_offset_deg = 0.0f;
    float steer_ratio_std = 0.0f;
    float stiffness_factor_std = 0.0f;
    float angle_offset_average_std = 0.0f;
    float angle_offset_fast_std = 0.0f;
    float yaw_bias_rad_s = 0.0f;
    float lat_accel_factor_raw = 0.0f;
    float lat_accel_offset_raw = 0.0f;
    float friction_raw = 0.0f;
    float lat_accel_factor = 0.0f;
    float lat_accel_offset = 0.0f;
    float friction = 0.0f;
    float decay = 0.0f;
    float max_resets = 0.0f;
    int32_t total_bucket_points = 0;
    int32_t cal_perc = 0;
    float road_bank_lat_accel = 0.0f;  // 쓰지 않는다. 2026-12-28 전의 녹화에는 직선에서 잰 편경사가 있다
    // 학습기 사전값. controlsd 시작 때 파라미터에서 고정된다.
    float prior_steer_ratio = 0.0f;
    float prior_lat_accel_factor = 0.0f;
    float prior_friction = 0.0f;
    int16_t bucket_points[8] = {};
    float plan_delay_s = 0.0f;  // 실제 쓴 경로 지연(lagd 사용 중이면 추정값). 예전 기록은 0
};
// recordd가 그대로 저장하고 tools/model/recording_reader.py LEARNER_STATE와
// 웹 콘솔(web_console/learner_monitor.py LEARNER_FIELDS)이 위치로 읽는다(check_web_console.py가 대조).
#define EDGEPILOT_LEARNER_STATE_AT(field, expected) \
    static_assert(offsetof(LearnerState, field) == (expected), "LearnerState." #field " moved")
EDGEPILOT_LEARNER_STATE_AT(flags, 8);
EDGEPILOT_LEARNER_STATE_AT(steer_ratio, 12);
EDGEPILOT_LEARNER_STATE_AT(yaw_bias_rad_s, 48);
EDGEPILOT_LEARNER_STATE_AT(lat_accel_factor_raw, 52);
EDGEPILOT_LEARNER_STATE_AT(max_resets, 80);
EDGEPILOT_LEARNER_STATE_AT(total_bucket_points, 84);
EDGEPILOT_LEARNER_STATE_AT(road_bank_lat_accel, 92);
EDGEPILOT_LEARNER_STATE_AT(prior_steer_ratio, 96);
EDGEPILOT_LEARNER_STATE_AT(bucket_points, 108);
EDGEPILOT_LEARNER_STATE_AT(plan_delay_s, 124);
#undef EDGEPILOT_LEARNER_STATE_AT
static_assert(sizeof(LearnerState) == 128, "LearnerState size");

// 보드 IMU(LSM6DSOW, i2c-1 0x6B) 원시 샘플. imud가 104 Hz로 읽어 100 ms마다 묶어 발행하고
// recordd가 RecordType::Imu로 그대로 남긴다. 축은 칩 좌표(보정·회전 없음)이고 자이로
// 바이어스도 빼지 않는다: 차량/카메라 축과의 관계와 바이어스는 분석에서 구한다.
struct ImuSample {
    uint64_t timestamp_ns = 0;  // CLOCK_BOOTTIME, 데이터 준비를 본 시각
    float accel_mps2[3] = {};
    float gyro_rad_s[3] = {};
    float temperature_c = 0.0f;
    uint32_t reserved = 0;
};

static_assert(sizeof(ImuSample) == 40, "ImuSample layout is shared with the recording reader");

constexpr unsigned kImuBatchMaxSamples = 16;

struct ImuBatch {
    uint64_t timestamp_ns = 0;  // 발행 시각
    uint32_t count = 0;
    uint32_t dropped = 0;  // 누적: 읽기 전에 덮어쓰인 샘플(데이터 준비 두 번 이상 놓침)
    ImuSample samples[kImuBatchMaxSamples] = {};
};

static_assert(sizeof(ImuBatch) == 16 + 40 * kImuBatchMaxSamples, "ImuBatch layout is shared with the recording reader");
static_assert(offsetof(ImuBatch, count) == 8 && offsetof(ImuBatch, samples) == 16 &&
                  offsetof(ImuSample, timestamp_ns) == 0 && offsetof(ImuSample, gyro_rad_s) == 20,
              "web BEV reads ImuBatch by position");

// locationd 출력: 자세 칼만 필터(상류 livePose)와 조향 지연 추정(상류 liveDelay).
// IMU 묶음마다(약 10 Hz) 발행하고 recordd가 RecordType::Localization으로 그대로 남긴다.
// 보정(차량) 좌표계는 x 앞, y 오른쪽, z 아래라 요레이트는 오른쪽 회전이 양수(곡률 관례와 같다).
constexpr uint32_t kLocalizationFilterValid = 1U << 0;
constexpr uint32_t kLocalizationInputsOk = 1U << 1;
constexpr uint32_t kLocalizationSensorsOk = 1U << 2;
constexpr uint32_t kLocalizationPosenetOk = 1U << 3;
constexpr uint32_t kLocalizationCalibValid = 1U << 4;
constexpr uint32_t kLocalizationLagRestored = 1U << 5;
// input_flags: 거부 누적이 한도를 넘은 입력(inputs_ok를 떨어뜨린 것)과 차속 가드
constexpr uint32_t kLocalizationInvalidAccel = 1U << 0;
constexpr uint32_t kLocalizationInvalidGyro = 1U << 1;
constexpr uint32_t kLocalizationInvalidCamera = 1U << 2;
constexpr uint32_t kLocalizationCameraGuarded = 1U << 3;

// 조향 지연 추정의 상태(LocalizationState.lag_status)
enum class LateralLagStatus : uint32_t { Unestimated = 0, Estimated = 1, Invalid = 2 };

struct LocalizationState {
    uint64_t timestamp_ns = 0;  // 추정 시각 = 마지막 IMU 샘플 시각(CLOCK_BOOTTIME)
    uint32_t flags = 0;
    uint32_t lag_status = 0;               // LateralLagStatus
    float orientation_calib[3] = {};       // roll(오른쪽 아래 +), pitch, yaw
    float orientation_std[3] = {};         // 기기 좌표계 표준편차
    float angular_velocity_calib[3] = {};  // rad/s
    float angular_velocity_calib_std[3] = {};
    float velocity_device[3] = {};  // m/s
    float velocity_device_std[3] = {};
    float acceleration_calib[3] = {};  // m/s², 중력 제외
    float lateral_delay_s = 0.0f;      // 쓸 지연: 추정되면 추정, 아니면 초기값
    float lag_estimate_s = 0.0f;       // 진행 중 블록 포함 평균
    float lag_estimate_std_s = 0.0f;
    int32_t lag_valid_blocks = 0;
    int32_t lag_cal_perc = 0;
    uint32_t lag_points = 0;   // 창 안의 조건 만족 점 수
    uint32_t input_flags = 0;  // kLocalizationInvalid*, kLocalizationCameraGuarded
};
static_assert(sizeof(LocalizationState) == 128, "LocalizationState layout is shared with the recording reader");

// GPS 측정 하나. gpsd가 GPS 모듈의 1초 묶음마다(gps/nmea.h) 발행하고 recordd가 RecordType::GpsLocation으로 그대로
// 남긴다. overlayd가 HUD에 보이고 제어에는 쓰지 않는다. 위치는 WGS84다. 위치를 못 잡은 묶음도 kGpsNoFix로 낸다(업스트림
// gpsLocationExternal이 hasFix=false로 내듯이).
constexpr uint32_t kGpsSpeedValid = 1U << 0;     // speed_mps를 쓸 수 있다(정확도는 옛 폰 레코드에만 있다)
constexpr uint32_t kGpsCourseValid = 1U << 1;    // course_deg를 쓸 수 있다
constexpr uint32_t kGpsAltitudeValid = 1U << 2;  // altitude_m을 쓸 수 있다
constexpr uint32_t kGpsSimulated = 1U << 3;      // 소스가 소프트웨어로 만든 위치라고 알렸다(옛 폰 레코드)
// 위치를 못 잡았다: 위치·속도·방향·고도가 없다(업스트림 hasFix의 반대라 위치만 있던 옛 폰 레코드는 0이다)
constexpr uint32_t kGpsNoFix = 1U << 4;

// GpsLocation::source: 측정을 낸 곳(업스트림 gpsLocation.source처럼).
constexpr uint32_t kGpsSourcePhone = 0;  // 옛 아이폰 앱(2026-12-10에 뺐다): 그 전 v15 녹화의 GPS 레코드
constexpr uint32_t kGpsSourceNmea = 1;   // UART의 NMEA GPS 모듈(ATGM336H, gps/nmea.h)

struct GpsLocation {
    uint64_t timestamp_ns = 0;  // CLOCK_BOOTTIME, 보드가 받은 시각(모듈은 묶음의 첫 줄을 받은 때)
    int64_t fix_unix_ms = 0;    // 소스의 측정 시각(UTC, Unix ms). 모듈이 아직 시각을 모르면 0
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    float altitude_m = 0.0f;             // 해발 고도
    float horizontal_accuracy_m = 0.0f;  // 위치 불확실 반경(모듈은 GST 위도·경도 1σ의 합성). 0이면 모른다
    float vertical_accuracy_m = 0.0f;
    float speed_mps = 0.0f;
    float speed_accuracy_mps = 0.0f;
    float course_deg = 0.0f;  // 진행 방향, 진북에서 시계 방향
    float course_accuracy_deg = 0.0f;
    uint32_t flags = 0;     // kGps*
    uint32_t sequence = 0;  // 측정 번호(gpsd가 묶음마다 1씩 올린다. 옛 폰 레코드는 앱이 매겼다)
    uint32_t source = 0;    // kGpsSource*
};
static_assert(sizeof(GpsLocation) == 72, "GpsLocation layout is shared with the recording reader");

// RecordState::storage_blocked: 녹화를 거부했거나 멈춘 까닭(0이면 막히지 않음)
constexpr uint32_t kStorageBlockedSdReserve = 1;  // SD 여유가 예비분(5 GiB와 10%) 밑
constexpr uint32_t kStorageBlockedStaging = 2;    // SD가 기록을 따라오지 못해 tmpfs 스테이징이 참

// recordd가 0.5초마다 발행하고 overlayd가 녹화 표시(REC)에 쓴다.
struct RecordState {
    uint64_t timestamp_ns = 0;
    uint32_t active = 0;           // route를 쓰는 중
    uint32_t storage_blocked = 0;  // kStorageBlocked*: 저장 공간 때문에 녹화를 거부했거나 멈춤
};

// controlsd가 발행하고 overlayd/recordd가 읽는 공유 레이아웃이다. 녹화는 이 구조체를 그대로 저장하고
// tools/model/recording_reader.py가 위치로 디코드하므로 필드 순서까지 전부 고정한다. 같은 크기 필드 둘을 맞바꿔도
// 여기서 걸린다.
#define EDGEPILOT_CONTROL_STATE_AT(field, expected) \
    static_assert(offsetof(ControlState, field) == (expected), "ControlState." #field " moved: recording layout")
EDGEPILOT_CONTROL_STATE_AT(timestamp_ns, 0);
EDGEPILOT_CONTROL_STATE_AT(enabled, 8);
EDGEPILOT_CONTROL_STATE_AT(engaged, 12);
EDGEPILOT_CONTROL_STATE_AT(active, 16);
EDGEPILOT_CONTROL_STATE_AT(should_send, 20);
EDGEPILOT_CONTROL_STATE_AT(path_usable, 24);
EDGEPILOT_CONTROL_STATE_AT(seeds_ready, 28);
EDGEPILOT_CONTROL_STATE_AT(vehicle_fresh, 32);
EDGEPILOT_CONTROL_STATE_AT(steering_fault, 36);
EDGEPILOT_CONTROL_STATE_AT(left_blinker, 40);
EDGEPILOT_CONTROL_STATE_AT(right_blinker, 44);
EDGEPILOT_CONTROL_STATE_AT(cruise_active, 48);
EDGEPILOT_CONTROL_STATE_AT(gear, 52);
EDGEPILOT_CONTROL_STATE_AT(cluster_speed_kph, 56);
EDGEPILOT_CONTROL_STATE_AT(cruise_max_speed_kph, 60);
EDGEPILOT_CONTROL_STATE_AT(cruise_command_speed_kph, 64);
EDGEPILOT_CONTROL_STATE_AT(steering_angle_deg, 68);
EDGEPILOT_CONTROL_STATE_AT(desired_curvature, 72);
EDGEPILOT_CONTROL_STATE_AT(actual_curvature, 76);
EDGEPILOT_CONTROL_STATE_AT(normalized_output, 80);
EDGEPILOT_CONTROL_STATE_AT(desired_torque, 84);
EDGEPILOT_CONTROL_STATE_AT(apply_torque, 88);
EDGEPILOT_CONTROL_STATE_AT(driver_torque, 92);
EDGEPILOT_CONTROL_STATE_AT(desire, 96);
EDGEPILOT_CONTROL_STATE_AT(active_block, 100);
EDGEPILOT_CONTROL_STATE_AT(radar_lead_valid, 132);
EDGEPILOT_CONTROL_STATE_AT(radar_lead_distance_m, 136);
EDGEPILOT_CONTROL_STATE_AT(radar_lead_relative_speed_mps, 140);
EDGEPILOT_CONTROL_STATE_AT(departure_alert_type, 144);
EDGEPILOT_CONTROL_STATE_AT(departure_alert_event_id, 148);
EDGEPILOT_CONTROL_STATE_AT(green_light_alert_armed, 152);
EDGEPILOT_CONTROL_STATE_AT(tpms_valid, 156);
EDGEPILOT_CONTROL_STATE_AT(tpms_unit, 160);
EDGEPILOT_CONTROL_STATE_AT(tpms_pressure_fl, 164);
EDGEPILOT_CONTROL_STATE_AT(tpms_pressure_fr, 168);
EDGEPILOT_CONTROL_STATE_AT(tpms_pressure_rl, 172);
EDGEPILOT_CONTROL_STATE_AT(tpms_pressure_rr, 176);
EDGEPILOT_CONTROL_STATE_AT(tpms_warning, 180);
EDGEPILOT_CONTROL_STATE_AT(hud_flags, 184);
EDGEPILOT_CONTROL_STATE_AT(engage_event_id, 188);
EDGEPILOT_CONTROL_STATE_AT(disengage_event_id, 192);
EDGEPILOT_CONTROL_STATE_AT(engage_reject_event_id, 196);
EDGEPILOT_CONTROL_STATE_AT(engage_reject_block, 200);
EDGEPILOT_CONTROL_STATE_AT(ego_speed_kph, 232);
EDGEPILOT_CONTROL_STATE_AT(steer_torque_limit, 236);
#undef EDGEPILOT_CONTROL_STATE_AT
static_assert(sizeof(ControlState) == 240, "ControlState layout is shared by controlsd, overlayd and the recording");
// recordd가 RecordType::PandaState로 그대로 저장한다.
static_assert(sizeof(PandaState) == 96, "PandaState is recorded as-is: bump kRecordingVersion");
