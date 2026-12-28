// BEV가 쓰는 차의 움직임(scripts/web_console/static/bev_odometry.js): 주행 거리계, 늦게 온 회전으로 다시 잇기, 그때와 지금의
// 좌표 사이를 옮기는 것. check_web_console.py가 jsc(macOS)나 node가 있으면 이 파일을 돌린다.
import {yawed} from "../scripts/web_console/static/bev_attitude.js";
import {cameraMatrix, carried, Motion, mountAxes, Odometry, placeOf, RADAR_TO_CAMERA} from "../scripts/web_console/static/bev_odometry.js";

const say = globalThis.print ?? console.log;
let failures = 0;
const check = (ok, what) => {
  if (!ok) failures++;
  say(`${ok ? "ok  " : "FAIL"} ${what}`);
};
const near = (a, b, eps = 1e-9) => Math.abs(a - b) < eps;
const all = (a, b, eps) => a.every((v, i) => near(v, b[i], eps));
const project = (m, [x, y, z]) => [0, 1, 2].map((i) => m[i] * x + m[4 + i] * y + m[8 + i] * z + m[12 + i]);
const LEVER = 1.8;                    // bev_odometry.js LEVER_M: 카메라는 곧장 가는 점보다 이만큼 앞에 있다

// 곧게: 10 m/s로 1초면 10 m. 가진 범위 안은 이어 셈하고, 살짝 앞(영상이 먼저 온 때)은 마지막 속도로, 멀리 앞이나 뒤는 없다
{
  const o = new Odometry();
  for (let i = 0; i <= 20; i++) o.add(100 + i * 0.05, 10, 0);
  check(all(o.now.at, [10, 0, 0], 1e-6) && o.epoch === 1, "straight");
  check(near(o.at(100.525).at[0], 5.25, 1e-6) && near(o.at(101.1).at[0], 11, 1e-6), "between and just ahead");
  check(o.at(101.5) === null && o.at(99) === null, "out of range");
  o.add(101, 10, 0);
  check(o.poses.length === 21, "the same frame twice");
}

// 왼쪽으로 도는 원(+요 레이트): 곧장 가는 점은 반지름 20 m로 돌아 90도 뒤에 (20, 20)에 있고, 카메라는 그보다 LEVER 앞에 있다
{
  const o = new Odometry(), speed = 10, rate = speed / 20, steps = 200, dt = Math.PI / 2 / rate / steps;
  for (let i = 0; i <= steps; i++) o.add(i * dt, speed, rate);
  check(all(o.now.at, [20 - LEVER, 20 + LEVER, 0], 0.01) && all(o.now.axes[0], [0, 1, 0], 1e-6), "left quarter circle");
}

// 서 있으면 모델의 요 레이트가 0이 아니어도 돌지 않는다
{
  const o = new Odometry();
  for (let i = 0; i <= 200; i++) o.add(i * 0.05, 0, 0.01);
  check(all(o.now.axes[0], [1, 0, 0]) && all(o.now.at, [0, 0, 0]), "standing still");
}

// 두 프레임 사이의 회전은 다음 프레임이 오면 그 요 레이트로 고친다(모델은 회전을 한 프레임 넘게 늦게 낸다)
{
  const o = new Odometry(), heading = (pose) => Math.atan2(pose.axes[0][1], pose.axes[0][0]);
  o.add(0, 10, 0);
  o.add(0.05, 10, 0);
  const pose = o.now;
  check(near(heading(pose), 0), "before the next frame");
  o.add(0.1, 10, 0.2);
  check(near(heading(pose), 0.01) && near(heading(o.now), 0.02), "the next frame corrects the last turn in place");
}

// 자이로가 알려 준 회전은 그 구간이 늦게 채워져도 이미 지난 자리까지 고친다
{
  let known = 0;                      // 자이로가 여기까지 봤다
  const o = new Odometry((a, b) => (b <= known ? yawed(0.4 * (b - a)) : null));
  for (let i = 0; i <= 10; i++) o.add(i * 0.05, 10, 0);
  check(all(o.now.axes[0], [1, 0, 0]), "no gyro yet");
  known = 1;
  o.add(0.55, 10, 0);
  check(near(Math.atan2(o.now.axes[0][1], o.now.axes[0][0]), 0.4 * 0.55, 0.4 * 0.11), "late gyro turns the settled part too");
}

// 오래 끊기거나 시각이 거꾸로 가면 처음부터: epoch가 는다
{
  const o = new Odometry();
  o.add(10, 10, 0);
  o.add(10.9, 10, 0);
  check(o.epoch === 1 && near(o.now.at[0], 9, 1e-6), "a gap under a second is bridged");
  o.add(12.5, 10, 0);
  check(o.epoch === 2 && o.now.at[0] === 0, "a longer gap starts over");
  o.add(5, 10, 0);
  check(o.epoch === 3, "time running backwards starts over");
}

// 장착 각: openpilot rpy. pitch -0.02 rad면 차의 앞이 화면 아래쪽에, yaw -0.01 rad면 왼쪽에 있다
{
  const level = mountAxes({roll: 0, pitch: 0, yaw: 0});
  check(all(level.forward, [0, 0, 1]) && all(level.left, [-1, 0, 0]) && all(level.up, [0, -1, 0]), "level mount");
  const tilted = mountAxes({roll: 0, pitch: -0.02, yaw: -0.01}).forward;
  check(near(tilted[1], 0.02, 1e-4) && near(tilted[0], -0.01, 1e-4), "pitch and yaw");
}

const at = (x, y, yaw = 0, z = 0) => ({at: [x, y, z], axes: yawed(yaw)});

// 지금 BEV의 점을 5 m 뒤, 왼쪽으로 1 m 떨어져 있던 카메라로: 앞으로 12 m(범퍼에서), 왼쪽 2 m인 노면의 점
{
  const mount = {...mountAxes({roll: 0, pitch: 0, yaw: 0}), height: 1.22, offset: 0.08}, now = at(5, -1), then = at(0, 0);
  const [right, down, ahead] = project(cameraMatrix(then, now, mount), [12, 2, 0]);
  check(near(ahead, 12 + RADAR_TO_CAMERA + 5) && near(right, -(2 - 0.08 - 1)) && near(down, 1.22), "a point seen from an earlier place");
  check(all(placeOf(then, now), [-5, 1, 0]), "where that camera was");
  check(all(carried(then, now, [12, 2]), [7, 3, 0]), "a point seen then, in today's coordinates");
}

// 돌고 난 뒤에도: 지금 카메라 자리 바로 아래 노면은 그때 카메라에서 본 placeOf의 반대편에 있다
{
  const mount = {...mountAxes({roll: 0, pitch: 0, yaw: 0}), height: 1.2, offset: 0};
  const then = at(3, 4, 0.3), now = at(3 + 10 * Math.cos(0.3), 4 + 10 * Math.sin(0.3), 0.8);
  const [right, down, ahead] = project(cameraMatrix(then, now, mount), [-RADAR_TO_CAMERA, 0, 0]);
  check(near(ahead, 10) && near(right, 0) && near(down, 1.2), "after a turn");
}

// 오르막에 올라서면 지나온 노면은 뒤로 내려간다
{
  const climb = 0.05, now = {at: [10, 0, 0], axes: [[Math.cos(climb), 0, Math.sin(climb)], [0, 1, 0], [-Math.sin(climb), 0, Math.cos(climb)]]};
  check(near(placeOf(at(0, 0), now)[2], 10 * Math.sin(climb)) && placeOf(at(0, 0), now)[0] < 0, "the road behind a climb");
}

// 장면을 잇는다: 차속이나 포즈가 없으면 움직인 거리를 모른다고 답하지만, 시각은 간다
{
  const m = new Motion(), scene = (t, speedKph, yawRate = 0) => ({camera: {t, rollRate: 0, yawRate}, ahead: {xs: [], hs: []}, slope: 0, speedKph});
  check(m.track(scene(1, 36)) && m.track(scene(1.05, 36)) && near(m.odometry.now.at[0], 0.5), "scenes add up");
  check(!m.track(scene(1.1, NaN)) && !m.track(scene(1.15, 36, NaN)) && m.time === 1.15, "unknown speed or pose");
  check(!m.track({camera: null, ahead: null, slope: NaN, speedKph: 36}) && m.time === 1.15, "no model");
}

// 후진: 바퀴 속도에는 부호가 없으므로 기어로 정한다. 온 만큼 물러나면 제자리 가까이이고, 물러나며 돈 각도 자이로로 센다
{
  const m = new Motion(), scene = (i, reverse) => ({camera: {t: i * 0.05, rollRate: 0, yawRate: reverse ? 0.2 : 0}, ahead: {xs: [], hs: []}, slope: 0, speedKph: 18, reverse});
  for (let i = 0; i <= 80; i++) {
    for (let k = 0; k < 5; k++) m.attitude.addGyro((i + k / 5) * 0.05, [0, i > 40 ? 0.2 : 0, 0]);
    m.track(scene(i, i > 40));
  }
  const {at, axes} = m.odometry.now;
  check(near(at[0], 0, 1) && near(Math.atan2(axes[0][1], axes[0][0]), 0.4, 0.05), "backing up");
}

if (failures) throw new Error(`${failures} failed`);
say("all passed");
