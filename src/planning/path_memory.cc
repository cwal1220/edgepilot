#include "planning/path_memory.h"

#include "car/car_specs.h"
#include "common/ipc_messages.h"
#include "common/utils_time.h"  // kDtMdl
#include "controls/control_holds.h"
#include "controls/control_params.h"  // kStandstillSpeedMps

#include <algorithm>
#include <cmath>

namespace {

// 이보다 빠르면 짧은 계획은 서려는 것이 아니라 모델이 틀린 것이다: 전처럼 조향을 쉰다
constexpr double kMaxSpeedMps = 5.0;
constexpr double kPointGapM = 0.5;   // 기억하는 점 사이의 가장 작은 간격
constexpr double kLookaheadM = 5.0;  // 기억한 길에서 겨누는 점까지의 거리
// 서려는 계획의 마지막 점들은 한자리에 모여 옆으로 흩어진다. 끝의 kLooseEndM은 버리고, 거기서 모델이 낸 방향각으로
// 곧게 kExtendM 더 간다.
constexpr double kLooseEndM = 1.0;
constexpr double kExtendM = 5.0;
constexpr double kMinRemainingM = 3.0;  // 기억한 길이 이만큼도 남지 않으면 따라가지 않는다
// 차가 기억한 길에서 이만큼 벗어났으면(운전자가 돌렸다) 그 길은 이제 갈 길이 아니다
constexpr double kMaxOffsetM = 0.5;
constexpr double kMaxHeadingRad = 0.25;
constexpr double kMaxFrameGapS = 0.25;
constexpr double kFollowS = 0.2;     // 내던 곡률에서 기억한 길의 곡률로 옮겨 가는 시정수
constexpr int kReturnFrames = 5;     // 계획이 다시 길어지고 이만큼 이어져야 믿는다(0.25초)
constexpr double kReturnPerS = 4.0;  // 돌려주는 빠르기(1/s)

// 기억한 길의 desire와 지금 desire가 서로 다른 곳으로 간다. 회전 desire는 도는 도중에 켜지고 꺼지고(핸들 45도와 15도)
// 6.5초마다 한 프레임 쉬므로, None과 회전 사이에서는 같은 길이다.
bool leads_elsewhere(Desire path, Desire now) {
    const auto turn = [](Desire d) { return d == Desire::TurnLeft || d == Desire::TurnRight; };
    if (path == now) return false;
    return !((path == Desire::None && turn(now)) || (turn(path) && now == Desire::None));
}

}  // namespace

bool PathMemory::slow(double v_ego) { return v_ego > kStandstillSpeedMps && v_ego < kMaxSpeedMps; }

// 곡률 k로 도는 카메라는 s 앞에서 k·(s²/2 + 뒷차축까지의 거리·s)만큼 옆에 있다
double PathMemory::y_at(double distance_m) const {
    return curvature_ * (0.5 * distance_m + kCameraAheadM) * distance_m;
}

void PathMemory::forget() {
    count_ = 0;
    share_ = 0.0;
}

// 차가 distance_m 가며 turn_rad 돈 뒤의 좌표로 옮긴다. 원점인 카메라는 돌 때 옆으로도 움직인다.
void PathMemory::move(double distance_m, double turn_rad) {
    const double dx = distance_m, dy = (0.5 * distance_m + kCameraAheadM) * turn_rad;
    const double c = std::cos(turn_rad), s = std::sin(turn_rad);
    for (int i = 0; i < count_; ++i) {
        const double x = x_[i] - dx, y = y_[i] - dy;
        x_[i] = c * x + s * y;
        y_[i] = c * y - s * x;
    }
}

// 차에서 kPointGapM 이상 더 멀어진 점만 기억한다. 느린 계획의 첫 점들은 몇 cm 사이라 그 기울기가 길의 방향이 아니고,
// 양자화된 계획은 끝에서 뒤로 뛴다.
void PathMemory::store(const ModelState &model, Desire desire) {
    double reach = 0.0;
    for (const IpcPoint &point : model.plan) reach = std::max<double>(reach, std::hypot(point.x, point.y));
    count_ = 0;
    double last = 0.0, yaw = 0.0;
    for (int i = 0; i < kTrajectorySize; ++i) {
        const IpcPoint &point = model.plan[i];
        const double away = std::hypot(point.x, point.y);
        if (count_ > 0 && (away < last + kPointGapM || away > reach - kLooseEndM)) continue;
        x_[count_] = point.x;
        y_[count_] = point.y;
        yaw = model.plan_yaw[i];
        last = away;
        ++count_;
    }
    x_[count_] = x_[count_ - 1] + kExtendM * std::cos(yaw);
    y_[count_] = y_[count_ - 1] + kExtendM * std::sin(yaw);
    ++count_;
    desire_ = desire;
}

// 기억한 길에서 겨누는 점을 찾는다. 길이 모자라거나 차가 그 길에서 벗어났으면 거짓이다.
bool PathMemory::find_aim(double wheel_curvature) {
    int ahead = 0;
    while (ahead < count_ && x_[ahead] <= 0.0) ++ahead;
    if (ahead == 0 || ahead >= count_) return false;
    const double dx = x_[ahead] - x_[ahead - 1], dy = y_[ahead] - y_[ahead - 1];
    const double offset = y_[ahead - 1] - x_[ahead - 1] * dy / dx;
    // 도는 차의 카메라는 차체 축보다 뒷차축까지의 거리·곡률만큼 바깥으로 간다. 그 몫은 벗어난 것이 아니다.
    const double heading = std::atan2(dy, dx) - std::atan(kCameraAheadM * wheel_curvature);
    // 유한하지 않은 값이 있어도 거짓이다
    if (!(std::fabs(offset) <= kMaxOffsetM && std::fabs(heading) <= kMaxHeadingRad)) return false;
    const double end = std::hypot(x_[count_ - 1], y_[count_ - 1]);
    if (!(end >= kMinRemainingM)) return false;
    const double lookahead = std::min(kLookaheadM, end);
    int i = ahead;
    while (i < count_ - 1 && std::hypot(x_[i], y_[i]) < lookahead) ++i;
    const double far = std::hypot(x_[i], y_[i]), near = std::hypot(x_[i - 1], y_[i - 1]);
    const double p = far > near ? std::clamp((lookahead - near) / (far - near), 0.0, 1.0) : 1.0;
    aim_x_ = x_[i - 1] + p * (x_[i] - x_[i - 1]);
    aim_y_ = y_[i - 1] + p * (y_[i] - y_[i - 1]);
    return std::isfinite(aim_x_) && std::isfinite(aim_y_);
}

void PathMemory::update(const ModelState &model, const PathMemoryInput &in) {
    const double dt = static_cast<double>(static_cast<int64_t>(model.capture_timestamp_ns - capture_ns_)) * 1e-9;
    const bool continuous = capture_ns_ != 0 && dt > 0.0 && dt <= kMaxFrameGapS;
    const bool measured = std::isfinite(in.v_ego) && std::isfinite(in.wheel_curvature);
    capture_ns_ = model.capture_timestamp_ns;
    if (!continuous || !measured || in.hands_away || leads_elsewhere(desire_, in.desire)) forget();
    move(in.v_ego * dt, in.v_ego * dt * in.wheel_curvature);

    usable_frames_ = path_from_plan(model).usable_for_steering ? usable_frames_ + 1 : 0;
    // 계획으로 조향하는 동안은 그 계획을 기억한다: 짧아지면 바로 그 길을 이어 간다. 기억한 길로 가는 동안 계획이 잠깐
    // 길어진 것은 믿지 않는다.
    if (usable_frames_ > 0 && measured && (count_ == 0 || share_ <= 0.0 || usable_frames_ > kReturnFrames))
        store(model, in.desire);

    followable_ = find_aim(in.wheel_curvature);
    if (!followable_ || !slow(in.v_ego) || (usable_frames_ > 0 && share_ <= 0.0)) {
        share_ = 0.0;
        return;
    }
    const double wanted = aim_y_ / (0.5 * (aim_x_ * aim_x_ + aim_y_ * aim_y_) + kCameraAheadM * aim_x_);
    if (share_ <= 0.0) curvature_ = std::isfinite(in.desired_curvature) ? in.desired_curvature : wanted;
    curvature_ += kDtMdl / (kFollowS + kDtMdl) * (wanted - curvature_);
    share_ = usable_frames_ > kReturnFrames ? std::max(0.0, share_ - kReturnPerS * kDtMdl) : 1.0;
}
