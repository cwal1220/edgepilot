// BEV의 노면 높이(scripts/web_console/static/bev_road.js): 모델 선들의 높이를 범퍼 기준 상대 높이로 무게 평균한
// 노면과 그 읽기, 달리며 모은 길의 모양. check_web_console.py가 jsc(macOS)나 node가 있으면 이 파일을 돌린다.
import {FLAT, RoadMap, RoadProfile, roadProfile, roadSlope, slopeAhead} from "../scripts/web_console/static/bev_road.js";

const say = globalThis.print ?? console.log;
let failures = 0;
const check = (ok, what) => {
  if (!ok) failures++;
  say(`${ok ? "ok  " : "FAIL"} ${what}`);
};
const near = (a, b, eps = 1e-9) => Math.abs(a - b) < eps;

// 읽기: 범퍼 뒤는 0, 점 사이는 직선, 마지막 점 너머는 마지막 높이. 기울기는 그 구간의 것이다
{
  const road = new RoadProfile([0, 10, 30], [0, 1, 1.5]);
  check(road.at(-3) === 0 && near(road.at(5), 0.5) && near(road.at(20), 1.25) && road.at(80) === 1.5, "height");
  check(near(road.slope(5), 0.1) && near(road.slope(20), 0.025) && road.slope(-1) === 0 && road.slope(40) === 0, "slope");
  check(FLAT.at(-5) === 0 && FLAT.at(0) === 0 && FLAT.at(50) === 0 && FLAT.slope(50) === 0, "flat");
}

// 선 높이(z, 아래가 +)는 범퍼에서 0으로 맞춘다: 모델 노면이 카메라 높이 설정과 통째로 어긋나도 노면은 같다
const LINE_X = [-1.5, 0.5, 10, 20, 40];
const uphill = (x) => 1.22 - 0.05 * x;     // 5 % 오르막
{
  const one = roadProfile([{xs: LINE_X, zs: LINE_X.map(uphill), weight: 1}], [10, 20, 40]);
  const shifted = roadProfile([{xs: LINE_X, zs: LINE_X.map((x) => uphill(x) + 0.12), weight: 1}], [10, 20, 40]);
  check(one.xs.join() === "0,10,20,40" && near(one.at(20), 1) && near(one.at(40), 2), "relative to the bumper");
  check(one.hs.every((h, i) => near(h, shifted.hs[i])), "a whole-road offset drops out");
}

// 무게 평균: 확률 0.9와 0.1의 두 선은 9:1로. 무게가 0이거나 NaN인 선과 범퍼를 덮지 않는 선은 빠진다
{
  const flat = {xs: LINE_X, zs: LINE_X.map(() => 1.2), weight: 0.1};
  const rising = {xs: LINE_X, zs: LINE_X.map(uphill), weight: 0.9};
  const road = roadProfile([flat, rising, {...rising, weight: 0}, {...rising, weight: NaN},
                            {xs: [2, 40], zs: [5, -5], weight: 1}], [20]);
  check(near(road.at(20), 0.9 * 1 + 0.1 * 0), `weighted (${road.at(20).toFixed(3)} m)`);
}

// 한 선이 끝난 뒤의 knot은 남은 선으로, 어느 선도 덮지 않는 knot은 건너뛴다(그 너머는 마지막 높이)
{
  const short = {xs: [-1.5, 0.5, 10], zs: [1.22, 1.22, 0.72], weight: 1};
  const long = {xs: LINE_X, zs: LINE_X.map(uphill), weight: 1};
  const road = roadProfile([short, long], [10, 20, 60]);
  check(road.xs.join() === "0,10,20" && near(road.at(10), 0.5) && near(road.at(20), 1) && near(road.at(60), 1),
        "knots past every line are skipped");
  check(roadProfile([], [10, 20]).xs.join() === "0", "no lines: flat");
}

// 기울기: 10.5~46.5 m 구간을 덮는 선만으로 무게 평균한다. 덮는 선이 없으면 모른다
{
  const long = [-1.5, 0.5, 10, 20, 60], level = {xs: long, zs: long.map(() => 1.2), weight: 1}, rising = {xs: long, zs: long.map(uphill), weight: 3};
  check(near(roadSlope([level, rising, {xs: [0, 20], zs: [5, 0], weight: 9}]), 0.05 * 0.75), "slope of the road ahead");
  check(Number.isNaN(roadSlope([{xs: LINE_X, zs: LINE_X.map(uphill), weight: 1}])) && Number.isNaN(roadSlope([])), "unknown when nothing reaches");
}

// 길의 모양 지도: 100 m에서 110 m 사이에 5 % 오르막이 시작하는 길을 달리며, 차가 출렁이는 채로 앞을 본다. 차 앞이 숙이면(dip)
// 모델의 노면은 그만큼 올라가 보인다
{
  const slope = (s) => 0.05 * Math.min(1, Math.max(0, (s - 100) / 10)), height = (s) => (s < 100 ? 0 : s < 110 ? 0.0025 * (s - 100) ** 2 : 0.25 + 0.05 * (s - 110));
  const level = (s, x) => height(s + x) - height(s) - slope(s) * x;      // s에 평평하게 선 차에서 본 높이
  const map = new RoadMap(), xs = Array.from({length: 16}, (_, i) => 192 * ((i + 7) / 32) ** 2 - 1.52);
  let turned = 0, worst = 0, behind = 0;
  for (let s = 0; s < 160; s += 0.75) {
    const dip = 0.02 * Math.sin(s * 0.8);
    map.add(s, xs, xs.map((x) => level(s, x) + dip * x));
    if (s > 60) turned += map.turn(s - 0.75, s);
    if (s < 60) continue;
    const road = map.profile(s, xs);
    worst = Math.max(worst, ...xs.filter((x) => x < 40).map((x) => Math.abs(road.at(x) - level(s, x))));
    behind = Math.max(behind, Math.abs(road.at(-10) - level(s, -10)));
  }
  check(near(turned, 0.05, 0.003), `the hill turned the car by its slope (${turned.toFixed(4)})`);
  check(worst < 0.25 && behind < 0.06, `the road drawn does not nod (${worst.toFixed(2)} m ahead, ${behind.toFixed(2)} m behind)`);
  check(map.turn(1000, 1001) === 0 && map.sums.length < 300, "unseen road is taken to be straight, and old road is dropped");
  // 서서 오래 본 틀린 모양(앞을 막은 차)도 달리며 본 것을 누르지 않는다
  const stopped = new RoadMap(), wrong = xs.map((x) => 0.001 * x * x);
  for (let i = 0; i < 1200; i++) stopped.add(0, xs, wrong);
  for (let s = 0.5; s < 25; s += 0.5) stopped.add(s, xs, xs.map(() => 0));
  check(Math.abs(stopped.profile(25, [10, 20]).at(20)) < 0.1, `a minute at a stop counts little (${stopped.profile(25, [10, 20]).at(20).toFixed(3)} m)`);
  map.restart();
  map.add(5, xs, xs.map(() => 0));
  check(map.profile(5, [20, 40]).at(40) === 0, "started over");
}

// 지도로 그린 노면의 기울기는 roadSlope와 같은 구간에서 잰다
check(near(slopeAhead(new RoadProfile([0, 10, 60], [0, 0.5, 3])), 0.05), "slope of a drawn road");

if (failures) throw new Error(`${failures} failed`);
say("all passed");
