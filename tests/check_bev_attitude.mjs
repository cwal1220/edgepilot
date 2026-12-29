// 카메라가 노면에서 기운 각(scripts/web_console/static/bev_attitude.js): 자이로에서 빠른 흔들림만 가려내기, 언덕에서 길을 따라
// 돈 것 빼기, 치우침 배우기, 끊김, 자이로가 없을 때의 모델 값. check_web_console.py가 jsc(macOS)나 node가 있으면 이 파일을 돌린다.
import {Attitude, HighPass, MODEL} from "../scripts/web_console/static/bev_attitude.js";

const say = globalThis.print ?? console.log;
let failures = 0;
const check = (ok, what) => {
  if (!ok) failures++;
  say(`${ok ? "ok  " : "FAIL"} ${what}`);
};
const near = (a, b, eps = 1e-9) => Math.abs(a - b) < eps;
const DEG = Math.PI / 180, BIAS = [1.2 * DEG, 0.6 * DEG, -0.1 * DEG];     // 칩 축의 치우침

const XS = Array.from({length: 16}, (_, i) => 192 * ((i + 7) / 32) ** 2 - 1.52), LEVEL_ROAD = {xs: XS, hs: XS.map(() => 0)};

// 차를 seconds 동안 평지에서 달린다. rates(t)는 차체의 {roll(왼쪽이 내려가면 +), pitch(앞이 숙이면 +), yaw(왼쪽 +)} 속도(rad/s)고, 칩은
// x 오른쪽, y 위, z 뒤다. 모델은 요만 본다.
function drive(a, from, seconds, rates, {speed = 15, gyro = true} = {}) {
  for (let i = 0; i < Math.round(seconds * 100); i++) {
    const t = from + i * 0.01, {roll = 0, pitch = 0, yaw = 0} = rates(t);
    if (i % 5 === 0) a.addModel(t, 0, yaw, LEVEL_ROAD, 0, speed);
    if (gyro) a.addGyro(t, [-pitch + BIAS[0], yaw + BIAS[1], roll + BIAS[2]]);
  }
  return from + seconds;
}
const still = () => ({});
// 0.25 s 동안 숙였다가 0.25 s 동안 돌아오는 요철: 가운데에서 size rad
const bump = (at, size) => (t) => ({pitch: t < at || t >= at + 0.5 ? 0 : t < at + 0.25 ? size / 0.25 : -size / 0.25});

// 느린 것을 뺀다: 갑자기 바뀐 각은 그대로 나왔다가 0으로 돌아가고, 일정하게 도는 것도 0이 된다
{
  const h = new HighPass(1);
  h.next(0, 0);
  check(near(h.next(1, 0.01), 1, 0.03), "a step passes");
  let v;
  for (let i = 0; i < 1000; i++) v = h.next(1, 0.01);
  check(near(v, 0, 1e-3), "and dies away");
  const ramp = new HighPass(1);
  for (let i = 0; i < 1500; i++) v = ramp.next(0.02 * i * 0.01, 0.01);
  check(near(v, 0, 1e-4), "a steady turn counts as slow");
}

// 요철: 치우침이 있어도 숙인 각이 그대로 나오고, 지나가면 0이다
{
  const a = new Attitude();
  let t = drive(a, 0, 20, still);
  drive(a, t, 2, bump(t + 1, 1 * DEG));
  check(near(a.tilt(t + 1.24).pitch, 1 * DEG, 0.15 * DEG), `the nose dips (${(a.tilt(t + 1.24).pitch / DEG).toFixed(2)} deg)`);
  check(near(a.tilt(t + 1.9).pitch, 0, 0.15 * DEG) && near(a.tilt(t + 0.9).pitch, 0, 0.02 * DEG), "level before and after");
  check(near(a.tilt(t + 1.24).roll, 0, 0.02 * DEG), "no roll in it");
}

// 왼쪽이 내려가면 롤이 +다
{
  const a = new Attitude(), t = drive(a, 0, 20, still);
  drive(a, t, 0.5, () => ({roll: 2 * DEG}));
  check(near(a.tilt(t + 0.49).roll, 1 * DEG, 0.35 * DEG) && a.tilt(t + 0.49).roll > 0, "the left side dips");
}

// 크게 도는 동안에는 덜 되돌린다: 그때는 길의 기울기가 섞인다
{
  const dip = (yaw) => {
    const a = new Attitude(), t = drive(a, 0, 20, () => ({yaw}));
    drive(a, t, 1, (at) => ({yaw, ...bump(t + 0.5, 1 * DEG)(at)}));
    return a.tilt(t + 0.74).pitch;
  };
  check(dip(0.2) > 0 && dip(0.2) < 0.35 * dip(0), "less is undone in a sharp turn");
}

// 회전: 자이로가 본 만큼 돈다. 보지 못한 시각이 끼면 모른다고 답한다
{
  const a = new Attitude(), t = drive(a, 0, 20, still);
  drive(a, t, 1, () => ({yaw: 0.3}));
  const [forward] = a.turn(t, t + 0.9);
  check(near(Math.atan2(forward[1], forward[0]), 0.27, 0.01), "a left turn");
  check(a.turn(t, t + 1.2) === null && a.turn(-100, t) === null, "outside what the gyro saw");
}

// 언덕: 20초를 달린 뒤 20 m에 걸쳐 6 % 오르막이 시작한다. 차는 길을 따라 3.4도를 돌지만 노면에서 기운 것은 아니다. 앞을 본 모양을
// 모르면 그것을 흔들림으로 안다. 언덕에서도 요철은 그대로 보이고, 자이로가 없어도 마찬가지다
{
  const speed = 15, start = 300, slope = (s) => 0.06 * Math.min(1, Math.max(0, (s - start) / 20));
  const height = (s) => (s < start ? 0 : s < start + 20 ? 0.0015 * (s - start) ** 2 : 0.6 + 0.06 * (s - start - 20));
  const climb = ({sees = true, gyro = true, nod = () => 0} = {}) => {
    const a = new Attitude(), tilts = [];
    let before = 0;
    for (let i = 0; i < 2600; i++) {
      const t = i * 0.01, s = speed * t, pitch = nod(t) - slope(s), rise = (x) => height(s + x) - height(s) - (slope(s) - nod(t)) * x;
      if (i % 5 === 0) a.addModel(t, 0, 0, sees ? {xs: XS, hs: XS.map(rise)} : LEVEL_ROAD, (rise(46.48) - rise(10.48)) / 36, speed);
      if (gyro) a.addGyro(t, [-(pitch - before) / 0.01 + BIAS[0], BIAS[1], BIAS[2]]);
      before = pitch;
      if (t > 15) tilts.push(a.tilt(t).pitch / DEG);
    }
    return tilts;
  };
  const most = (tilts) => Math.max(...tilts.map(Math.abs));
  check(most(climb()) < 0.35 && most(climb({sees: false})) > 1, `the start of a hill (${most(climb()).toFixed(2)} deg, not seen ahead ${most(climb({sees: false})).toFixed(2)})`);
  const dip = (t) => (t < 20.5 || t > 21 ? 0 : 1 * DEG * Math.sin((t - 20.5) * 2 * Math.PI) ** 2);
  check(near(Math.max(...climb({nod: dip})), 1, 0.35), "a bump on it still shows");
  check(most(climb({gyro: false})) < 0.35, `without the gyro too (${most(climb({gyro: false})).toFixed(2)} deg)`);
}

// 늦게 온 자이로는 마지막 값으로 잠깐 버티고, 더 묵으면 모델 값으로 간다
{
  const a = new Attitude(), t = drive(a, 0, 20, still);
  const end = drive(a, t, 0.25, () => ({pitch: 4 * DEG}));
  for (let i = 1; i <= 12; i++) a.addModel(end + i * 0.05, 0, 0, LEVEL_ROAD, 0, 15);
  check(a.tilt(end + 0.2).pitch > 0.7 * DEG && near(a.tilt(end + 0.5).pitch, 0), "a late batch, then the model");
}

// 묶음 하나가 빠진 것은 잇고, 길게 끊기면 처음부터 다시 배운다
{
  const a = new Attitude(), t = drive(a, 0, 5, still);
  drive(a, t + 0.2, 0.5, still);
  check(a.seen(t + 0.5) !== null && a.seen(1) !== null, "a lost batch is bridged");
  drive(a, t + 2, 1, still);
  check(a.seen(t + 2.9) === null, "after a long gap the bias is learned anew");
  drive(a, t + 3, 2, still);
  check(a.seen(t + 4.9) !== null, "and used again");
}

// 페이지를 연 채 보드가 다시 켜지면 시각이 처음부터 간다: 새 표본을 버리지 않고 처음부터 배운다
{
  const a = new Attitude();
  drive(a, 1000, 5, still);
  drive(a, 1, 1, still);
  check(a.seen(1.9) === null, "after a reboot the bias is learned anew");
  drive(a, 2, 3, still);
  check(a.seen(4.9) !== null, "and used again after the reboot");
}

// 자이로가 없으면(리허설) 모델 값: 노면 기울기의 빠른 부분과 롤 속도. 서 있을 때의 기울기는 믿지 않는다
{
  const a = new Attitude(), model = (t, {rollRate = 0, slope = 0, speed = 15} = {}) => a.addModel(t, rollRate, 0, LEVEL_ROAD, slope, speed);
  for (let i = 0; i < 200; i++) model(i * 0.05, {slope: 0.03});
  model(10, {slope: 0.05});
  check(near(a.tilt(10 - MODEL.lag).pitch, 0.02, 0.001), "the model's road tips by the dip");
  model(10.05, {rollRate: -0.1, slope: 0.03});
  check(near(a.tilt(10.05 - MODEL.lag).roll, 0.1 * MODEL.roll * 0.05, 1e-3), "its roll rate, scaled up");
  model(10.1, {slope: 0.2, speed: 0.5});
  check(a.tilt(10.1 - MODEL.lag).pitch === 0, "not at a crawl");
  check(a.tilt(3).pitch === 0 && new Attitude().tilt(1).roll === 0, "level when nothing is known");
}

if (failures) throw new Error(`${failures} failed`);
say("all passed");
