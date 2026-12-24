// recordd 녹화(이벤트 파일)에서 횡제어 분석용 CSV를 뽑는다. CAN 디코드와 부호 규약은 런타임과 같은 vehicle_can을
// 그대로 쓴다. 레코드는 기록 시각 순으로 읽는다(RouteEvents): 행마다 그 시각까지 들어온 CAN만 본다(controlsd가 그
// 틱에 본 것).
// 사용: extract_lateral_dataset <out.csv> <events.bin...>
#include "car/hyundai_can.h"
#include "car/vehicle_can.h"
#include "common/ipc_messages.h"
#include "common/utils_time.h"
#include "controls/control_params.h"
#include "controls/lateral_torque.h"
#include "controls/road_bank.h"
#include "recorded_vehicle_can.h"
#include "recording/event_log_reader.h"
#include "recording/recording_format.h"
#include "route_events.h"
#include "tool_output.h"

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace {

constexpr float kGravity = 9.81f;  // 컨트롤러·학습기와 같다

}  // namespace

int main(int argc, char **argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s <out.csv> <events.bin...>\n", argv[0]);
        return 2;
    }

    if (!tool_output_allowed(argv[1])) return 2;
    std::FILE *out = std::fopen(argv[1], "w");
    if (!out) {
        std::fprintf(stderr, "cannot open %s\n", argv[1]);
        return 1;
    }
    std::fprintf(out,
                 "t,v,active,desire,block,angle,driver_tq,apply_tq,tq_norm,des_tq_norm,"
                 "lat,lat_valid,yaw,long,bank,roll,"
                 "des_curv,act_curv,des_la,"
                 "toi_active,steer_fault,blinker,eps_out_tq\n");

    const float torque_scale = static_cast<float>(kTorqueOutputSign) / static_cast<float>(kHyundaiSteerMax);

    VehicleCanState vehicle{};
    RoadBankEstimator road_bank;  // 컨트롤러와 같은 편경사 추정(직선에서만 갱신, 30초 낡으면 0으로)
    double last_row_s = -1.0;
    double route_start_s = -1.0;
    uint64_t rows = 0;

    // 8-19 route처럼 tmpfs가 차서 끊긴 파일은 0으로 채워진 구간이 남는다. 리더는 재동기화하지 않고 거기서 끝내고
    // RouteEvents가 알린다.
    RouteEvents events(std::vector<std::string>(argv + 2, argv + argc));
    TimeOrderedEvents::Record record;
    while (events.next(&record)) {
        const EventRecordHeader &rh = record.header;
        const RecordType type = record_type(rh);
        const std::vector<char> &buf = record.payload;
        const double now_s = record_time_s(rh);
        if (route_start_s < 0.0) route_start_s = now_s;

        if (type == RecordType::CanRx) {
            apply_recorded_can(buf.data(), rh.payload_size, now_s, &vehicle);
            continue;
        }

        ControlState cs{};
        if (type != RecordType::ControlState || !read_record(buf, &cs)) continue;

        const float v = vehicle_speed_kph(vehicle, now_s, kVehicleStateTimeoutS) / 3.6f;
        const bool yaw_fresh =
            signal_time_fresh(vehicle.esp12_time_s, now_s, kVehicleStateTimeoutS) && vehicle.yaw_rate_valid;

        // 편경사: 컨트롤러와 같은 추정기를 100 Hz 대신 ControlState 간격(dt)으로 돌린다.
        const double dt = last_row_s < 0.0 ? 0.0 : now_s - last_row_s;
        last_row_s = now_s;
        if (dt > 0.0 && dt < 0.5) {
            road_bank.update(static_cast<float>(dt), v, vehicle.lat_accel_mps2, vehicle.lat_accel_valid,
                             vehicle.yaw_rate_rad_s, yaw_fresh);
        }
        const float bank = road_bank.lat_accel();
        const float roll = bank / kGravity;

        const float des_la = cs.desired_curvature * v * v;
        // EPS 상태: ToiActive는 MDPS가 LKAS 토크를 실제로 받아 쓰는 중이라는 뜻이다. OutTq는 MDPS가 실제로 낸 토크다.
        // MDPS12가 낡았으면 0.
        const bool mdps_fresh = signal_time_fresh(vehicle.mdps12_time_s, now_s, kVehicleStateTimeoutS);
        const Mdps12Values mdps = decode_mdps12(vehicle.mdps12_seed);
        std::fprintf(out,
                     "%.3f,%.3f,%u,%u,%s,%.2f,%d,%d,%.5f,%.5f,"
                     "%.3f,%d,%.5f,%.3f,%.4f,%.5f,"
                     "%.7f,%.7f,%.4f,"
                     "%d,%d,%d,%d\n",
                     now_s - route_start_s, v, cs.active, cs.desire, cs.active_block[0] ? cs.active_block : "-",
                     cs.steering_angle_deg, cs.driver_torque, cs.apply_torque,
                     static_cast<float>(cs.apply_torque) * torque_scale,
                     static_cast<float>(cs.desired_torque) * torque_scale, vehicle.lat_accel_mps2,
                     vehicle.lat_accel_valid ? 1 : 0, vehicle.yaw_rate_rad_s, vehicle.long_accel_mps2, bank, roll,
                     cs.desired_curvature, cs.actual_curvature, des_la, mdps_fresh && mdps.toi_active ? 1 : 0,
                     vehicle.steer_fault_temporary ? 1 : 0, vehicle.left_blinker || vehicle.right_blinker ? 1 : 0,
                     mdps_fresh ? mdps.output_torque : 0);
        ++rows;
    }

    std::fclose(out);
    std::fprintf(stderr, "%s: %llu rows\n", argv[1], static_cast<unsigned long long>(rows));
    return events.exit_code();
}
