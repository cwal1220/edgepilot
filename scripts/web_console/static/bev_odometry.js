// 차가 움직인 자리, three.js 없이: 프레임마다 카메라가 어디에서 어느 쪽을 봤는지(Odometry)와, 그때와 지금의 좌표 사이를 옮기는
// 것(carried, cameraMatrix). 지나온 길의 기억(bev_memory.js)과 실제 영상(bev_camera.js)이 쓴다. BEV 좌표는 앞 범퍼가 원점이고
// x 앞, y 왼쪽, z 위(m)다.
import {Attitude, LEVEL, STILL, turned, within, yawed} from "./bev_attitude.js";
import {add} from "./bev_math.js";

export const RADAR_TO_CAMERA = 1.52;    // 범퍼에서 카메라까지, m: model_output.h kRadarToCameraDistanceM (check_web_console.py)

const KEEP_S = 3;              // 영상은 모델 상태보다 늦어도 1초 안에 온다
const GAP_S = 1;               // 이보다 오래 모델 상태가 끊기면 그동안 간 거리를 모른다: 처음부터 다시 센다
const AHEAD_S = 0.3;           // 영상이 제 모델 상태보다 먼저 오면 마지막 속도로 이만큼까지 앞을 셈한다
export const SETTLE_S = 0.5;   // 자이로가 늦게 오므로 이만큼 지난 위치까지는 다시 셈한다
// 차에서 바라보는 쪽으로 곧장 가는 점은 뒷바퀴 근처고, 카메라는 그보다 앞에 있어 차가 돌면 옆으로도 간다. 모델 포즈의
// 이동 방향으로 구한 그 앞선 거리, m(2026-11~12 주행 5개, 곡률 0.002 1/m 넘는 7,600프레임).
const LEVER_M = 1.8;

// 카메라 바로 아래 노면의 자리 {at [x, y, z], axes(그곳 노면의 앞, 왼쪽, 위)}를 속도와 회전으로 잇는다. 회전은
// turn(a, b)(시각 a에서 b까지, bev_attitude.js)이 알면 그 값이고, null이면 모델의 요 레이트(왼쪽 +)다. 모델은 회전을 60~70 ms
// 늦게 내므로 두 프레임 사이의 것은 그다음 프레임이 오면 그 값으로 고친다. epoch는 처음부터 다시 셀 때마다 하나 는다: 그 전의
// 위치와는 견줄 수 없다.
export class Odometry {
  constructor(turn = () => null) {
    this.turn = turn;
    this.poses = [];
    this.epoch = 0;
  }

  // 캡처 시각 t(s)의 모델 상태 하나. 같은 프레임을 다시 넣으면 아무 일도 없다.
  add(t, speed, yawRate) {
    const poses = this.poses, last = this.now;
    if (last && t === last.t) return;
    if (!last || t < last.t || t - last.t > GAP_S) {
      this.poses = [{t, at: [0, 0, 0], axes: LEVEL, speed, yawRate}];
      this.epoch++;
      return;
    }
    poses.push({t, speed, yawRate});
    // 그사이 자이로나 다음 프레임이 온 구간까지 다시 잇는다. 이미 내준 자리(now)도 그 자리에서 고쳐진다
    let i = poses.length - 1;
    while (i > 1 && poses[i - 1].t > t - SETTLE_S) i--;
    for (; i < poses.length; i++) Object.assign(poses[i], this.after(poses[i - 1], poses[i].t, (poses[i + 1] || poses[i]).yawRate));
    while (poses[0].t < t - KEEP_S) poses.shift();
  }

  // pose에서 시각 t까지 간 자리. yawRate는 자이로가 없을 때의 요 레이트다.
  after(pose, t, yawRate = pose.yawRate) {
    const dt = t - pose.t, turn = this.turn(pose.t, t) ?? yawed(Math.abs(pose.speed) < STILL ? 0 : yawRate * dt);
    const axes = turn.map((axis) => turned(pose.axes, axis)), go = add(pose.axes[0], axes[0]).map((v) => v / 2);
    return {at: add(add(pose.at, go, pose.speed * dt), add(axes[0], pose.axes[0], -1), LEVER_M), axes};
  }

  get now() { return this.poses[this.poses.length - 1] || null; }

  // 시각 t의 위치. 가진 범위를 벗어나면 null이다.
  at(t) {
    const poses = this.poses, last = this.now;
    if (!last || t < poses[0].t || t > last.t + AHEAD_S) return null;
    let i = poses.length - 1;
    while (poses[i].t > t) i--;
    return {t, ...this.after(poses[i], t)};
  }
}

// now의 카메라 바닥 좌표에서 본 pose의 자리 [x 앞, y 왼쪽, z 위].
export const placeOf = (pose, now) => within(now.axes, add(pose.at, now.at, -1));

// pose에서의 BEV 좌표로 쓴 노면 위의 점 [x, y]를 now의 BEV 좌표 [x, y, z]로.
export function carried(pose, now, [x, y]) {
  const [a, b, c] = within(now.axes, add(add(add(pose.at, now.at, -1), pose.axes[0], x + RADAR_TO_CAMERA), pose.axes[1], y));
  return [a - RADAR_TO_CAMERA, b, c];
}

// 차의 움직임: 스트림이 준 장면(bev_data.js scene()) 하나하나로 자세(bev_attitude.js)와 위치를 잇는다. 그리지 않고 건너뛴 장면도
// 빠짐없이 넣어야 거리가 맞는다.
export class Motion {
  constructor() {
    this.attitude = new Attitude();
    this.odometry = new Odometry((from, to) => this.attitude.turn(from, to));
    this.time = NaN;                  // 마지막 장면의 캡처 시각, s
  }

  // 장면 하나. 차속이나 모델의 포즈가 없어 움직인 거리를 모르면 false다.
  track({camera, ahead, slope, speedKph, reverse}) {
    if (!camera) return false;
    this.time = camera.t;
    const speed = this.speed = (reverse ? -1 : 1) * speedKph / 3.6;      // 바퀴 속도에는 부호가 없다
    if (!Number.isFinite(speed) || !Number.isFinite(camera.yawRate)) return false;
    this.attitude.addModel(camera.t, camera.rollRate, camera.yawRate, ahead, slope, speed);
    this.odometry.add(camera.t, speed, camera.yawRate);
    return true;
  }
}

// 보정 rpy(rad, openpilot liveCalibration)인 카메라가 본 차의 앞·왼쪽·위 방향: 카메라 좌표(x 오른쪽, y 아래, z 앞)의
// 단위 벡터 셋. openpilot의 euler2rot(기기 좌표 x 앞, y 오른쪽, z 아래)과 같다.
export function mountAxes({roll, pitch, yaw}) {
  const [cr, sr, cp, sp, cy, sy] = [roll, pitch, yaw].flatMap((a) => [Math.cos(a), Math.sin(a)]);
  const forward = [cy * cp, sy * cp, -sp];
  const right = [cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr];
  const down = [cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr];
  const camera = ([x, y, z], sign) => [sign * y, sign * z, sign * x];
  return {forward: camera(forward, 1), left: camera(right, -1), up: camera(down, -1)};
}

// 지금의 BEV 점 [x, y, z, 1]을 pose에 있던 카메라의 좌표(x 오른쪽, y 아래, z 앞)로 옮기는 4x4 행렬(열 우선 16개).
// mount는 mountAxes()에 height(노면에서 카메라까지, m)와 offset(카메라가 차 중심선에서 왼쪽으로 벗어난 거리, m)을 더한 것이다.
export function cameraMatrix(pose, now, {forward, left, up, height, offset}) {
  const seen = (v) => turned([forward, left, up], within(pose.axes, v));      // 바깥 좌표의 방향을 그 카메라의 좌표로
  const [along, across, over] = now.axes.map(seen);
  const start = add(add(add(seen(add(now.at, pose.at, -1)), up, -height), along, RADAR_TO_CAMERA), across, -offset);
  return [...along, 0, ...across, 0, ...over, 0, ...start, 1];
}
