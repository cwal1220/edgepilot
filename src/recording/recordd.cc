// 주행 녹화기. modeld가 실제로 쓴 프레임(recordFrame)을 하드웨어 H.264 인코더(VENC)로
// 압축하고, CAN과 모델·제어·판다·학습기 상태를 함께 RecordingWriter 형식(세그먼트별
// .h264 + 인덱스 + 이벤트 로그)으로 남긴다. 링 슬롯은 IVPS로 인코더 전용 버퍼에 복사한 뒤
// 슬롯이 그동안 덮어써지지 않았을 때만 인코더에 넣는다(maix_venc.h). 녹화 on/off는
// params/recording.json을 따르고, 녹화 중인지는 recordState로 HUD에 알린다.

#include "common/build_version.h"
#include "common/ipc_channels.h"
#include "common/utils_file.h"
#include "common/utils_json.h"
#include "common/utils_process.h"
#include "common/utils_time.h"
#include "maixcam2/maix_venc.h"
#include "recording/recording_writer.h"
#include "recording/state_recorder.h"

#include <signal.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

volatile sig_atomic_t g_stop = 0;
constexpr unsigned kRecordingFps = 20;
// 10 Mbit/s를 넘기면 스테이징 상한(recording_writer.cc의 160 MiB)에 옮기는 중인 세그먼트와 쓰는 중인 세그먼트가 함께
// 들어가지 않아 세그먼트마다 기록이 멈춘다(SD로 3 MiB/s 옮길 때)
constexpr unsigned kRecordingBitrate = 8'000'000;
constexpr uint64_t kConfigPollIntervalNs = 250'000'000ULL;
constexpr uint64_t kMaximumFrameAgeNs = 100'000'000ULL;
constexpr uint64_t kStatePublishIntervalNs = 500'000'000ULL;
constexpr uint64_t kEncoderDrainTimeoutNs = 500'000'000ULL;  // 녹화를 닫을 때 남은 패킷을 기다리는 한도
constexpr uint64_t kLogIntervalNs = 1'000'000'000ULL;
constexpr unsigned kIdleSleepUs = 100000;  // 기록이 꺼진 동안의 대기(CAN 로그 큐 64칸 = 640 ms보다 짧게)

// params/recording.json(웹 콘솔과 HUD가 쓴다)
struct RecordingSettings {
    bool enabled = false;
};

constexpr JsonBoolField<RecordingSettings> kRecordingBools[] = {{"enabled", &RecordingSettings::enabled}};

// 잘못된 파일이면 false와 error이고 settings는 그대로다.
bool load_recording_settings(const std::string &path, RecordingSettings *settings, std::string *error) {
    RecordingSettings loaded;
    if (!load_json_param_file(
            path, [&loaded](const JsonValue &root) { parse_json_fields(root, kRecordingBools, &loaded); }, error))
        return false;
    *settings = loaded;
    return true;
}

}  // namespace

int main() {
    install_stop_signal_handlers(&g_stop);
    log_build_version("recordd");

    try {
        const std::string config_path = param_path("recording.json");
        const std::string recording_root = env_string("EDGEPILOT_RECORD_ROOT", "recordings");

        FrameRing frame_ring;
        while (!g_stop && !frame_ring.open(false)) {
            std::fprintf(stderr, "recordd: waiting for road AI frame ring\n");
            usleep(250000);
        }
        if (!frame_ring.valid()) return 1;

        LatestChannel record_frame_sub;
        if (!record_frame_sub.open(kRecordFrameTopic, sizeof(RoadAiFrame), true))
            throw std::runtime_error("open recordFrame IPC failed");
        // HUD 표시용이라 못 열어도 녹화는 계속한다.
        LatestChannel record_state_pub;
        if (!record_state_pub.open(kRecordStateTopic, sizeof(RecordState), true))
            std::fprintf(stderr, "recordd: open recordState IPC failed; HUD shows no REC\n");

        CanQueue can_log_sub;
        CanQueue sendcan_log_sub;
        if (!can_log_sub.open(kCanLogTopic, kCanQueueSlots, true) ||
            !sendcan_log_sub.open(kSendCanLogTopic, kCanQueueSlots, true)) {
            throw std::runtime_error("open CAN recording queues failed");
        }

        VideoEncoder encoder(static_cast<int>(frame_ring.width()), static_cast<int>(frame_ring.height()), kRecordingFps,
                             kRecordingBitrate);
        RecordingWriter writer(recording_root, params_dir(), frame_ring.width(), frame_ring.height(), kRecordingFps,
                               kRecordingBitrate);

        // 인코더는 넣은 순서대로 내놓는다. 패킷의 frame_id로 넣을 때의 메타데이터를 찾는다.
        std::array<RoadAiFrame, 16> in_flight{};
        auto on_config = [&writer](const uint8_t *data, size_t size) { writer.set_codec_config(data, size); };
        auto on_packet = [&writer, &in_flight](const VideoEncoder::Packet &packet) {
            const RoadAiFrame &frame = in_flight[packet.frame_id % in_flight.size()];
            if (frame.frame_id != packet.frame_id) return;
            writer.write_encoded_frame(frame, packet.data, packet.size, packet.keyframe);
        };
        auto drain_encoder = [&]() {
            const uint64_t deadline_ns = monotonic_now_ns() + kEncoderDrainTimeoutNs;
            while (encoder.submitted() != encoder.encoded() && monotonic_now_ns() < deadline_ns)
                encoder.drain(on_config, on_packet, 10);
        };

        StateRecorder states;
        // 100 Hz ControlState는 발행마다 기다려 쓰는 스레드가 맡는다(StateRecorder 머리 주석). write_state는 녹화가
        // 꺼져 있으면 버리므로 늘 돌아도 된다. writer보다 먼저 멈추도록 뒤에 선언한다.
        std::atomic<bool> stop_control{false};
        std::thread control_thread([&] {
            while (!stop_control) states.record_control(writer, 20);
        });
        struct JoinControl {
            std::atomic<bool> &stop;
            std::thread &thread;
            ~JoinControl() {
                stop = true;
                if (thread.joinable()) thread.join();
            }
        } join_control{stop_control, control_thread};
        uint64_t frame_seq = 0;
        FileWatch config_watch(config_path, kConfigPollIntervalNs);
        uint64_t next_state_publish_ns = 0;
        uint64_t next_log_ns = monotonic_now_ns() + kLogIntervalNs;
        uint64_t selected_frames = 0;
        uint64_t dropped_frames = 0;
        uint64_t stale_frames = 0;
        uint64_t frame_sync_failures = 0;
        bool warmed = false;
        CanBatch can_batch;  // 루프마다 21.5 KB를 0으로 채우지 않게 밖에 둔다(pop은 count까지 채운다)

        while (!g_stop) {
            const uint64_t now_ns = monotonic_now_ns();
            if (config_watch.changed(now_ns)) {
                RecordingSettings settings;
                std::string error;
                if (load_recording_settings(config_path, &settings, &error)) {
                    if (!settings.enabled && writer.requested_enabled()) drain_encoder();
                    writer.set_enabled(settings.enabled, now_ns);
                } else {
                    std::fprintf(stderr, "recordd: config error: %s\n", error.c_str());
                }
            }
            writer.poll_storage(now_ns);

            if (record_state_pub.valid() && now_ns >= next_state_publish_ns) {
                next_state_publish_ns = now_ns + kStatePublishIntervalNs;
                RecordState state;
                state.timestamp_ns = now_ns;
                state.active = writer.active() ? 1U : 0U;
                state.storage_blocked = writer.storage_blocked();
                record_state_pub.publish(&state, sizeof(state));
            }

            const bool need_video_frame = !warmed || writer.requested_enabled();
            RoadAiFrame frame;
            if (need_video_frame && record_frame_sub.read_new(&frame_seq, &frame, sizeof(frame), 10)) {
                ++selected_frames;

                const uint64_t frame_now_ns = monotonic_now_ns();
                const uint64_t age_ns =
                    frame_now_ns >= frame.timestamp_ns ? frame_now_ns - frame.timestamp_ns : UINT64_MAX;
                if (age_ns <= kMaximumFrameAgeNs) {
                    // 슬롯(CMM)을 IVPS로 인코더 버퍼에 복사한다. CPU는 픽셀을 만지지 않는다.
                    uint64_t slot_seq = 0;
                    const unsigned long long phys = frame_ring.slot_phys(frame.slot);
                    if (phys == 0 || !frame_ring.read_begin(frame.slot, frame.frame_id, &slot_seq)) {
                        ++frame_sync_failures;
                    } else {
                        in_flight[frame.frame_id % in_flight.size()] = frame;
                        bool torn = false;
                        const bool submitted = encoder.submit(phys, frame.frame_id, [&] {
                            torn = !frame_ring.read_still_valid(frame.slot, frame.frame_id, slot_seq);
                            return !torn;
                        });
                        if (submitted)
                            warmed = true;
                        else if (torn)
                            ++frame_sync_failures;
                        else
                            ++dropped_frames;
                    }
                } else {
                    ++stale_frames;
                }
            } else if (!need_video_frame) {
                // 기록이 꺼진 동안은 설정(250 ms마다)과 CAN 로그 큐(64칸, 10 ms마다 한 묶음)만 비우면 되므로 길게
                // 잔다. 10 ms로 자면 할 일 없이 초당 100번 깨어난다.
                usleep(kIdleSleepUs);
            }
            if (encoder.submitted() != encoder.encoded()) encoder.drain(on_config, on_packet);

            while (can_log_sub.pop(&can_batch)) writer.write_can(RecordType::CanRx, can_batch);
            while (sendcan_log_sub.pop(&can_batch)) writer.write_can(RecordType::CanTx, can_batch);

            if (writer.requested_enabled()) states.record(writer);

            if (now_ns >= next_log_ns) {
                next_log_ns = now_ns + kLogIntervalNs;
                std::fprintf(
                    stderr,
                    "recordd: enabled=%u active=%u warmed=%u selected=%llu "
                    "submitted=%llu encoded=%llu dropped=%llu stale=%llu sync=%llu queues=%llu/%llu "
                    "frames=%llu write_queue_drops=%llu moves=%llu%s\n",
                    writer.requested_enabled() ? 1 : 0, writer.active() ? 1 : 0, warmed ? 1 : 0,
                    static_cast<unsigned long long>(selected_frames),
                    static_cast<unsigned long long>(encoder.submitted()),
                    static_cast<unsigned long long>(encoder.encoded()), static_cast<unsigned long long>(dropped_frames),
                    static_cast<unsigned long long>(stale_frames), static_cast<unsigned long long>(frame_sync_failures),
                    static_cast<unsigned long long>(can_log_sub.depth()),
                    static_cast<unsigned long long>(sendcan_log_sub.depth()),
                    static_cast<unsigned long long>(writer.video_frames()),
                    static_cast<unsigned long long>(writer.queue_drops()),
                    static_cast<unsigned long long>(writer.pending_moves()),
                    writer.storage_blocked() == kStorageBlockedStaging ? " staging-full"
                    : writer.storage_blocked() != 0                    ? " storage-blocked"
                                                                       : "");
            }
        }

        stop_control = true;
        if (control_thread.joinable()) control_thread.join();
        drain_encoder();
        writer.close();
        std::fprintf(stderr, "recordd: stopped\n");
        return 0;
    } catch (const std::exception &error) {
        std::fprintf(stderr, "recordd error: %s\n", error.what());
        return 1;
    }
}
