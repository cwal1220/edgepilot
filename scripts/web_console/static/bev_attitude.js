// 카메라가 노면에서 기운 각과 차가 돈 회전. BEV의 실제 영상(bev_camera.js)이 영상마다 찍힌 순간의 기울기를 되돌려, 뒤에서
// 따라가는 화면이 요철이나 가감속에 차와 함께 흔들리지 않게 한다. three.js 없이.
//
// 화면의 기준은 차가 놓인 노면이다. 차체가 앞뒤로 돈 것에서 길이 꺾여 따라 돈 것(bev_road.js RoadMap이 앞에서 미리 본 것)을
// 빼면 서스펜션이 움직인 것, 곧 기울기가 남는다. 빼지 않으면 언덕이 시작하고 끝날 때마다 1~2.4도를 거꾸로 되돌린다. 그러고도
// 남은 느린 것(HOLD_S)은 노면이 그렇게 놓인 것으로 본다. 크게 돌 때는(TURNING) 길의 좌우 기울기가 빠르게 바뀌어 섞이므로
// 그만큼 덜 되돌린다. 회전은 축마다 따로 더하지 않고 3차원으로 잇는다: 기울여 놓은 길을 돌면 차체는 앞뒤로도 계속 돈다
// (초당 1도쯤).
//
// 기울기는 노면 좌표에서 기기 좌표로 가는 openpilot rpy(보정과 같은 규약, bev_odometry.js mountAxes)에 더할 rad다: pitch는
// 차 앞이 숙일 때 +, roll은 왼쪽이 내려갈 때 +. 좌표축은 BEV의 앞, 왼쪽, 위다. 방향 셋을 묶은 [앞, 왼쪽, 위]가 회전 하나다.
// - 보드 자이로(ImuBatch, 100 Hz): 영상에서 직접 잰 피치 속도와 상관 0.97, 배율 1.0이다(2026-11~12 주행).
// - 자이로가 없으면(리허설, IMU 없는 보드) 모델 값: 피치는 모델 노면의 기울기에서 지도의 것을 뺀 것, 롤은 포즈의 롤 속도에
//   MODEL.roll을 곱해 적분한 것(모델은 크기를 0.6배로 낸다)이고, 회전은 포즈의 요 레이트뿐이다. 흔들림이 절반쯤 남는다.

import {RoadMap, slopeAhead} from "./bev_road.js";

const HOLD_S = {pitch: 2.5, roll: 1.5};   // 느린 회전으로 보는 시상수(1차 둘). 굽은 길의 기울기는 금방 바뀌어 롤은 짧다
const TURNING = 0.1;            // 요 레이트가 이만큼(rad/s)이면 반만 되돌린다
const BIAS_S = 20;              // 자이로의 치우침(0점, 이 칩은 초당 1도쯤)을 평균하는 시간
const LEARN_S = 2;              // 치우침을 이만큼 배운 뒤부터 자이로를 쓴다
const KEEP_S = 5;               // 남겨 두는 기간: 늦게 온 영상을 놓는 데 쓰는 것보다 길다
const GAP_S = 0.35;             // 자이로가 이보다 오래 비면 그동안 돈 각을 모른다: 처음부터 다시. 묶음 두셋이 빠진 것은 잇는다
const LATE_S = 0.3;             // 자이로는 100 ms마다 묶여 온다: 마지막 값이 이만큼 묵을 때까지는 그대로 쓴다
export const STILL = 0.3;       // 이보다 느리면(m/s) 서 있다: 자이로가 내는 것은 모두 치우침이다
export const MODEL = {lag: 0.05, roll: 1.6, moving: 1};   // 모델 값이 늦는 만큼(s), 롤의 배율, 이보다 느리면(m/s) 노면 기울기를 믿지 않는다

const add = (a, b, k = 1) => [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit = (a) => add([0, 0, 0], a, 1 / Math.hypot(...a));

// 회전 axes의 좌표로 쓴 v를 그 바깥 좌표로(turned), 바깥 좌표의 v를 axes의 좌표로(within).
export const turned = ([f, l, u], v) => add(add(add([0, 0, 0], f, v[0]), l, v[1]), u, v[2]);
export const within = (axes, v) => axes.map((axis) => dot(axis, v));
export const LEVEL = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
// 위(z)를 축으로 왼쪽으로 angle만큼 돈 회전
export const yawed = (angle) => [[Math.cos(angle), Math.sin(angle), 0], [-Math.sin(angle), Math.cos(angle), 0], [0, 0, 1]];

const trust = (yawRate) => 1 / (1 + (yawRate / TURNING) ** 2);

// 앞과 왼쪽을 직각으로 맞춘다: 작은 회전을 거듭해 생긴 오차가 쌓이지 않게.
function squared(forward, left) {
  const f = unit(forward), l = unit(add(left, f, -dot(left, f)));
  return [f, l, cross(f, l)];
}

// 차체 좌표에서 본 노면의 방향 셋: 차 앞이 pitch만큼 숙이고 왼쪽이 roll만큼 내려간 때.
const roadIn = ({roll, pitch}) => squared([Math.cos(pitch), 0, Math.sin(pitch)], [0, Math.cos(roll), Math.sin(roll)]);

// 각 하나에서 느린 부분을 뺀 것. 일정하게 도는 것(기울여 놓은 굽은 길)도 0이 되도록 1차 고역 통과를 두 번 한다.
export class HighPass {
  constructor(hold = HOLD_S.pitch) {
    this.hold = hold;
    this.slow = [NaN, NaN];
  }

  next(angle, dt) {
    return this.slow.reduce((value, slow, i) => {
      this.slow[i] = Number.isFinite(slow) ? slow + (value - slow) * Math.min(1, dt / this.hold) : value;
      return value - this.slow[i];
    }, angle);
  }
}

// 시각마다의 {t, tilt {roll, pitch}, body}, 오래된 것부터. body는 차체의 회전(시작할 때의 차체 좌표에서).
class Track {
  constructor() { this.rows = []; }
  get last() { return this.rows[this.rows.length - 1] || null; }

  push(row) {
    this.rows.push(row);
    while (this.rows[0].t < row.t - KEEP_S) this.rows.shift();
  }

  // t에 가장 가까운 앞 행(표본 간격이 10 ms라 사이를 잇지 않는다), 첫 행보다 앞이면 null.
  at(t) {
    const rows = this.rows;
    if (!rows.length || t < rows[0].t) return null;
    let lo = 0, hi = rows.length;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (rows[mid].t <= t) lo = mid;
      else hi = mid;
    }
    return rows[lo];
  }
}

export class Attitude {
  constructor() {
    this.road = new RoadMap();
    this.model = {track: new Track(), roll: 0, t: NaN, s: 0, rate: NaN, speed: NaN};
    this.restartGyro();
  }

  restartGyro() {
    this.gyro = {track: new Track(), body: LEVEL, angle: {roll: 0, pitch: 0}, bias: [0, 0, 0], learned: [0, 0, 0],
                 roll: new HighPass(HOLD_S.roll), pitch: new HighPass(HOLD_S.pitch), rates: null};
  }

  // 자이로 표본 하나: 시각 t(s), 칩 축의 각속도 [x, y, z](rad/s). 칩은 x 오른쪽, y 위, z 뒤다(location_estimator.cc
  // handle_imu).
  addGyro(t, [x, y, z]) {
    const last = this.gyro.track.last;
    if (last && t <= last.t) return;
    if (last && t - last.t > GAP_S) this.restartGyro();
    const g = this.gyro, dt = g.track.last ? t - g.track.last.t : 0, still = this.model.speed < STILL;
    // 앞, 왼쪽, 위 축의 각속도. 치우침: 앞뒤와 좌우는 오래 보면 평균이 0이고, 요는 오래 보면 모델의 요 레이트와 같다
    const rates = [-z, -x, y], before = g.rates || rates, truths = [0, 0, still ? 0 : this.model.rate];
    g.rates = rates;
    const spin = rates.map((now, i) => {
      const rate = (before[i] + now) / 2, truth = truths[i];
      if (dt > 0 && Number.isFinite(truth)) {
        g.learned[i] += dt;
        g.bias[i] += dt / Math.min(g.learned[i], BIAS_S) * (rate - truth - g.bias[i]);
      }
      return still ? 0 : (rate - g.bias[i]) * dt;
    });
    const [f, l] = g.body.map((axis) => add(axis, turned(g.body, cross(spin, within(g.body, axis)))));
    g.body = squared(f, l);
    g.angle.roll -= spin[0];
    g.angle.pitch += spin[1];
    if (dt > 0 && !still && this.model.speed > 0) g.angle.pitch += this.road.turn(this.driven(t - dt), this.driven(t));
    const share = trust(y - g.bias[2]), roll = share * g.roll.next(g.angle.roll, dt), pitch = share * g.pitch.next(g.angle.pitch, dt);
    g.track.push({t, body: g.body, tilt: {roll, pitch}});
  }

  // 시각 t까지 달린 거리, m: 모델 프레임 사이는 그 속도로.
  driven(t) { return this.model.s + this.model.speed * (t - this.model.t); }

  // 모델 프레임 하나: 캡처 시각 t(s), 포즈의 롤 속도(기기 좌표, 오른쪽이 내려가면 +)와 요 레이트(왼쪽 +, rad/s), 모델 노면의
  // 모양 {xs, hs}(bev_road.js RoadMap.add)와 기울기 slope(roadSlope, 모르면 NaN), 차속 m/s.
  addModel(t, rollRate, yawRate, {xs, hs}, slope, speed) {
    const m = this.model, gap = t - m.t, dt = gap > 0 && gap < 1 ? gap : 0;
    if (gap === 0) return;
    if (!dt) {
      this.road.restart();
      Object.assign(m, {track: new Track(), roll: 0, s: 0, hold: new HighPass(HOLD_S.roll), slope: new HighPass(HOLD_S.pitch), pitch: 0});
    }
    m.roll -= MODEL.roll * rollRate * dt;
    m.s += speed * dt;
    Object.assign(m, {t, rate: yawRate, speed});
    this.road.add(m.s, xs, hs);
    if (Number.isFinite(slope)) m.pitch = m.slope.next(slope - slopeAhead(this.profile([10, 20, 30, 40, 50])), dt);
    m.track.push({t: t - MODEL.lag, tilt: {roll: m.hold.next(m.roll, dt) * trust(yawRate), pitch: speed > MODEL.moving ? m.pitch : 0}});
  }

  // 마지막 모델 프레임의 차에서 본 노면, 앞 거리 xs(m)까지.
  profile(xs) { return this.road.profile(this.model.s, xs); }

  // 자이로가 시각 t를 봤으면(slack s까지는 마지막 값으로) 그 행, 아니면 null.
  seen(t, slack = 0) {
    const {track, learned} = this.gyro;
    return Math.min(...learned) > LEARN_S && t <= track.last.t + slack ? track.at(t) : null;
  }

  // 시각 t에 카메라가 노면에서 기운 각 {roll, pitch}.
  tilt(t) {
    return (this.seen(t, LATE_S) || this.model.track.at(t))?.tilt ?? {roll: 0, pitch: 0};
  }

  // 시각 a의 노면 좌표에서 본 시각 b의 노면의 방향 셋. 자이로가 다 보지 못했으면 null.
  turn(a, b) {
    const from = this.seen(a), to = this.seen(b);
    if (!from || !to) return null;
    const [p, q] = [from, to].map((row) => roadIn(row.tilt).map((axis) => turned(row.body, axis)));
    return q.map((axis) => within(p, axis));
  }
}
