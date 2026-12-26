// 웹 콘솔 BEV의 실제 영상 보기(docs/bev-camera.md)에 카메라를 보내는 프로세스. modeld가 쓴 프레임(recordFrame)을 링
// 슬롯에서 바로 하드웨어 JPEG로 인코딩해 kCameraJpegTopic에 낸다(CameraJpegHeader + JPEG). 같은 프레임의 모델 상태와
// 짝이 맞도록 카메라의 최신 프레임이 아니라 modeld가 고른 프레임을 따른다. 요청(stream_request.h)이 없으면 하드웨어를
// 열지 않고 잔다. 녹화(recordd)와는 인코더도 상태도 나누지 않는다.

#include "camera/stream_request.h"
#include "common/app_config.h"
#include "common/build_version.h"
#include "common/ipc_channels.h"
#include "common/utils_process.h"
#include "common/utils_time.h"
#include "maixcam2/maix_jpeg.h"

#include <signal.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

volatile sig_atomic_t g_stop = 0;

// 페이지는 차가 0.75 m 움직일 때마다 프레임 하나를 남긴다(bev_camera.js KEYFRAME_M): 50 km/h까지는 초당 10장이 그보다
// 성기고, 그 위로는 간격이 벌어질 뿐이라 이만큼이면 된다. 카메라 20 fps의 두 장마다 하나다.
constexpr uint64_t kMinFrameGapNs = 75'000'000ULL;
constexpr int kJpegQuality = 80;
constexpr unsigned kIdleSleepUs = 200000;
constexpr uint64_t kRequestCheckNs = 500'000'000ULL;
constexpr uint64_t kLogIntervalNs = 10'000'000'000ULL;
constexpr unsigned kRetrySleepUs = 5'000'000;  // 인코더를 열지 못했을 때

CameraJpegHeader header_for(const AppConfig &config, const RoadAiFrame &frame, size_t jpeg_bytes) {
    CameraJpegHeader header;
    header.frame_id = frame.frame_id;
    header.capture_timestamp_ns = frame.timestamp_ns;
    header.width = frame.width;
    header.height = frame.height;
    header.fx = config.input_warp_fx;
    header.fy = config.input_warp_fy;
    header.cx = config.input_warp_cx;
    header.cy = config.input_warp_cy;
    header.jpeg_bytes = static_cast<uint32_t>(jpeg_bytes);
    return header;
}

}  // namespace

int main() {
    install_stop_signal_handlers(&g_stop);
    log_build_version("streamd");

    try {
        AppConfig config = AppConfig::from_env_defaults();
        const std::string request_path = camera_stream_request_path();
        FrameRing ring;
        LatestChannel jpeg_pub;
        if (!jpeg_pub.open(kCameraJpegTopic, sizeof(CameraJpegHeader) + kCameraJpegMaxBytes, true))
            throw std::runtime_error("open cameraJpeg IPC failed");
        Subscription<RoadAiFrame> frames;
        if (!frames.open(kRecordFrameTopic)) throw std::runtime_error("open recordFrame IPC failed");

        std::unique_ptr<JpegEncoder> encoder;
        std::vector<uint8_t> message(sizeof(CameraJpegHeader) + kCameraJpegMaxBytes);
        uint64_t next_request_check_ns = 0, next_log_ns = 0, last_capture_ns = 0;
        unsigned sent = 0, torn = 0, failed = 0;
        uint64_t sent_bytes = 0;

        while (!g_stop) {
            const uint64_t now_ns = monotonic_now_ns();
            if (now_ns >= next_request_check_ns) {
                next_request_check_ns = encoder ? now_ns + kRequestCheckNs : 0;
                if (!camera_stream_requested(request_path, now_ns)) {
                    if (encoder) std::fprintf(stderr, "streamd: no viewer, encoder closed\n");
                    encoder.reset();
                    usleep(kIdleSleepUs);
                    continue;
                }
            }
            if (!ring.valid() && !ring.open(false)) {  // camerad가 아직 링을 만들지 않았다
                usleep(kIdleSleepUs);
                continue;
            }
            if (!encoder) {
                try {
                    config.set_warp_source(ring.width(), ring.height());
                    encoder =
                        std::make_unique<JpegEncoder>(static_cast<int>(ring.width()), static_cast<int>(ring.height()),
                                                      kJpegQuality, kCameraJpegMaxBytes);
                    std::fprintf(stderr, "streamd: viewer connected, encoding %ux%u\n", ring.width(), ring.height());
                } catch (const std::exception &error) {
                    std::fprintf(stderr, "streamd: %s\n", error.what());
                    usleep(kRetrySleepUs);
                    continue;
                }
                next_log_ns = now_ns + kLogIntervalNs;
            }
            if (!frames.poll(100)) continue;
            const RoadAiFrame &frame = frames.latest();
            if (frame.slot >= ring.slot_count() || frame.width != ring.width() || frame.height != ring.height() ||
                frame.timestamp_ns - last_capture_ns < kMinFrameGapNs)
                continue;

            // 링 슬롯은 8개(0.4초)라 인코딩 한 번(수 ms) 동안 덮어써지지 않지만, 끝난 뒤 seqlock으로 확인한다.
            uint64_t slot_seq = 0;
            const unsigned long long phys = ring.slot_phys(frame.slot);
            if (phys == 0 || !ring.read_begin(frame.slot, frame.frame_id, &slot_seq)) {
                ++torn;
                continue;
            }
            if (!encoder->encode(phys)) {
                ++failed;
                continue;
            }
            if (!ring.read_still_valid(frame.slot, frame.frame_id, slot_seq)) {
                ++torn;
                continue;
            }
            const CameraJpegHeader header = header_for(config, frame, encoder->size());
            std::memcpy(message.data(), &header, sizeof(header));
            std::memcpy(message.data() + sizeof(header), encoder->data(), encoder->size());
            jpeg_pub.publish(message.data(), sizeof(header) + encoder->size());
            last_capture_ns = frame.timestamp_ns;
            ++sent;
            sent_bytes += encoder->size();

            if (now_ns >= next_log_ns) {
                std::fprintf(stderr, "streamd: sent=%u (%.0f kB each) torn=%u failed=%u\n", sent,
                             static_cast<double>(sent_bytes) / sent / 1000.0, torn, failed);
                next_log_ns = now_ns + kLogIntervalNs;
                sent = torn = failed = 0;
                sent_bytes = 0;
            }
        }
        std::fprintf(stderr, "streamd: stopped\n");
        return 0;
    } catch (const std::exception &error) {
        std::fprintf(stderr, "streamd error: %s\n", error.what());
        return 1;
    }
}
