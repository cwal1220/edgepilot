// 지나온 길의 기억(scripts/web_console/static/bev_memory.js): 범퍼 가까이의 선을 앞에서 잘 보였을 때의 자리로 고치고 차 뒤로
// 잇는다. check_web_console.py가 jsc(macOS)나 node가 있으면 이 파일을 돌린다.
import {RoadMemory} from "../scripts/web_console/static/bev_memory.js";
import {Odometry} from "../scripts/web_console/static/bev_odometry.js";

const say = globalThis.print ?? console.log;
let failures = 0;
const check = (ok, what) => {
  if (!ok) failures++;
  say(`${ok ? "ok  " : "FAIL"} ${what}`);
};
const near = (a, b, eps = 1e-9) => Math.abs(a - b) < eps;
const XS = [-1.5, -0.8, 0.2, 1.5, 3.2, 5.2, 7.7, 10.5, 13.7, 17];         // 모델이 내는 점의 앞 거리
const SEEN = [5, 6, 7];
const atX = (points, x) => points.find((p) => near(p[0], x, 1e-6))?.[1];

// 앞으로 speed m/s로 seconds 동안. truth(x)는 세상에 그려진 선의 y(지금 차 좌표)고, 모델은 5 m 안쪽에서 bend만큼 안으로 굽힌다
function drive({seconds = 3, speed = 10, lines, memory = new RoadMemory(), odometry = new Odometry(), from = 0}) {
  let out;
  for (let i = 0; i <= Math.round(seconds * 20); i++) {
    const t = from + i * 0.05;
    odometry.add(t, speed, 0);
    out = memory.next(odometry, lines(odometry.now.at[0], t).map(({y, bend = 0, trust = 1, kind = "lane"}) => {
      const points = XS.map((x) => [x, y(x) - bend * Math.max(0, 1 - Math.max(0, x) / 5)]);
      return {kind, trust, points, seen: SEEN.map((k) => points[k])};
    }));
  }
  return {out, memory, odometry, t: from + seconds};
}

// 모델이 범퍼 옆에서 30 cm 굽혀 낸 곧은 선은 곧게 펴지고, 차 뒤로도 이어진다. 먼 쪽은 모델의 것 그대로다
{
  const {out: [line]} = drive({lines: () => [{y: () => 1.7, bend: 0.3}]});
  check(line.every(([, y]) => near(y, 1.7, 1e-6)), "a bent near end is straightened");
  check(line[0][0] === -10 && line[line.length - 1][0] === 17 && line.every(([x], i) => i === 0 || x > line[i - 1][0]), "it runs on beside the car");
}

// 차가 비스듬히 가면(선에 다가가면) 지나온 쪽은 그만큼 벌어져 있다
{
  const slant = (at) => (x) => 1.7 - 0.05 * (at + x);     // 세상에 곧은 선, 차는 x축으로 간다
  const {out: [line], odometry} = drive({lines: (at) => [{y: slant(at), bend: 0.3}]}), at = odometry.now.at[0];
  check(line.every(([x, y]) => near(y, slant(at)(x), 1e-6)), "a slanted line stays where it was painted");
}

// 처음에는 본 적이 없다: 모델의 선을 그대로 두고 뒤로 잇지 않는다
{
  const {out: [line]} = drive({seconds: 0, lines: () => [{y: () => 1.7, bend: 0.3}]});
  check(line.length === XS.length && near(atX(line, 0.2), 1.7 - 0.3 * (1 - 0.2 / 5)), "nothing remembered yet");
}

// 차로를 바꾸면 모델의 선 번호가 한 칸 밀린다: 자리로 이으므로 굽은 끝이 돌아오지 않는다
{
  const lane = (offset) => ({y: () => offset, bend: 0.3 * Math.sign(offset)});
  const {memory, odometry, t} = drive({lines: () => [lane(5.2), lane(1.7), lane(-1.8), lane(-5.3)]});
  const {out} = drive({seconds: 0.05, from: t + 0.05, memory, odometry, lines: () => [lane(1.7), lane(-1.8), lane(-5.3), lane(-8.8)]});
  check([1.7, -1.8, -5.3].every((y, i) => out[i].every((p) => near(p[1], y, 1e-6))), "the lines are followed by place, not by number");
  check(out[3].length === XS.length, "the new outer line starts from the model");
}

// 갑자기 1 m 옮겨 간 선은 다른 선이다. 도로 경계는 가까이 있어도 차선과 잇지 않는다
{
  const {memory, odometry, t} = drive({lines: () => [{y: () => 1.7}, {y: () => 5, kind: "edge"}]});
  const {out} = drive({seconds: 0, from: t + 0.05, memory, odometry, lines: () => [{y: () => 2.8}, {y: () => 1.8, kind: "edge"}]});
  check(out.every((line) => line.length === XS.length), "a jump, or another kind, starts anew");
}

// 믿지 못할 선을 본 것은 가볍게 센다
{
  const {out: [line]} = drive({lines: (at, t) => [Math.round(t * 20) % 2 ? {y: () => 1.9, trust: 0.1} : {y: () => 1.7}]});
  check(line.every(([x, y]) => x > 5 || near(y, (1.7 + 0.1 * 1.9) / 1.1, 0.02)), "a line seen well counts for more");
  const {out: [faint]} = drive({lines: () => [{y: () => 1.7, bend: 0.3, trust: 0.01}]});
  check(faint.length === XS.length, "a line hardly seen is not remembered");
}

// 서 있으면 기억도 그대로고, 거리를 처음부터 다시 세면 잊는다
{
  const {memory, odometry, t} = drive({lines: () => [{y: () => 1.7, bend: 0.3}]}), before = memory.places.length;
  const {out: [line], t: later} = drive({seconds: 5, speed: 0, from: t + 0.05, memory, odometry, lines: () => [{y: () => 1.7, bend: 0.3}]});
  check(line.every(([, y]) => near(y, 1.7, 1e-6)) && memory.places.length <= before + 2, "standing still");
  const {out: [again]} = drive({seconds: 0, from: later + 5, memory, odometry, lines: () => [{y: () => 1.7, bend: 0.3}]});
  check(again.length === XS.length && memory.places.length === 1, "forgotten after a gap");
}

if (failures) throw new Error(`${failures} failed`);
say("all passed");
