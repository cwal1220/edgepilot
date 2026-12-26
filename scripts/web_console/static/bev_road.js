// BEV의 노면 높이: bev.js가 차선선, 도로 경계, 경로, 앞차와 바닥을 그 위에 놓는다. 모델은 차선선, 도로 경계와 경로의
// 점마다 높이(카메라 기준 z, 아래가 +)를 내는데, 그것을 앞 거리 x 하나의 함수로 만든다. 선마다 자차 앞 범퍼(x = 0)
// 높이를 0으로 맞춘 상대 높이로 바꿔 무게 평균하고, 점 사이는 직선으로 읽는다.
// - 범퍼 기준인 까닭: 모델의 노면은 카메라 높이 설정과 프레임마다 어긋난다(2026-09~11 주행 프레임의 5 %가 12 cm 넘게
//   낮다). 그 어긋남은 앞 거리 전체에 같아서 상대 높이에서는 빠지고, 자차는 늘 노면 위에 선다.
// - 좌우 기울기는 보지 않는다: 두 자차 차선선의 높이 차는 95 %가 ±6 cm 안이다.
// - 흔들림: 차가 앞뒤로 기울면 모델의 노면도 통째로 기운다. RoadMap은 기울기가 아니라 휘어짐을 모으므로, 그것으로 그린 길은
//   요철이나 제동에 출렁이지 않는다. 오르막은 그대로 남는다.
// 같은 주행들에서 48 m 앞 노면은 자차 노면보다 많게는 +3.6 m, -3.5 m였다(상위 1 %가 ±1 m를 넘는다).

// 노면의 기울기를 재는 구간, 앞 거리 m. 이 기울기는 자이로로 잰 피치와 상관 0.8~0.9, 배율 1.0이다(2026-11~12 주행 5개).
const SLOPE_FROM = 10.48, SLOPE_TO = 46.48;

// x에서 꺾은선 (xs, ys)의 값(xs는 커지는 순서, 점 둘 이상). xs 범위 밖이면 NaN이고, 값이 유한하지 않으면 그대로 퍼진다.
function lineAt(xs, ys, x) {
  const n = xs.length;
  if (!(x >= xs[0] && x <= xs[n - 1])) return NaN;
  let j = 0;
  while (j < n - 2 && xs[j + 1] < x) j++;
  const span = xs[j + 1] - xs[j];
  return span > 0 ? ys[j] + (ys[j + 1] - ys[j]) * (x - xs[j]) / span : ys[j];
}

// 앞 거리 xs(m, 커지는 순서)에서 높이 hs(m, 위가 +)인 노면. 범퍼(x = 0)의 높이가 0이다.
export class RoadProfile {
  constructor(xs, hs) {
    this.xs = xs;
    this.hs = hs;
  }

  // x에서의 높이: 점 사이는 직선, 양 끝 너머는 그 끝의 높이.
  at(x) {
    const xs = this.xs, last = xs.length - 1;
    if (x <= xs[0]) return this.hs[0];
    if (x >= xs[last]) return this.hs[last];
    return lineAt(xs, this.hs, x);
  }

  // x에서의 오르막 기울기(높이 / 앞 거리): x가 든 구간의 것, 양 끝 너머는 0.
  slope(x) {
    const xs = this.xs;
    if (x <= xs[0] || x >= xs[xs.length - 1]) return 0;
    let j = 0;
    while (xs[j + 1] < x) j++;
    return (this.hs[j + 1] - this.hs[j]) / (xs[j + 1] - xs[j]);
  }
}

export const FLAT = new RoadProfile([0], [0]);

// sources [{xs, zs, weight}]: 선 하나의 앞 거리(m, 범퍼 기준, 커지는 순서), 그 점의 모델 높이(z, 아래가 +)와 무게.
// knots: 노면 높이를 낼 앞 거리(0보다 크고 커지는 순서). knot마다 그 점을 덮는 선들의 상대 높이(범퍼에서의 z - 그 점의
// z)를 무게 평균한다. 무게가 없거나 범퍼를 덮지 않는 선은 빠지고, 어느 선도 덮지 않는 knot은 건너뛴다.
export function roadProfile(sources, knots) {
  const used = [];
  for (const {xs, zs, weight} of sources) {
    const base = weight > 0 && xs.length >= 2 ? lineAt(xs, zs, 0) : NaN;
    if (Number.isFinite(base)) used.push({xs, zs, weight, base});
  }
  const xs = [0], hs = [0];
  for (const x of knots) {
    let sum = 0, total = 0;
    for (const line of used) {
      const z = lineAt(line.xs, line.zs, x);
      if (Number.isFinite(z)) {
        sum += line.weight * (line.base - z);
        total += line.weight;
      }
    }
    if (total > 0) {
      xs.push(x);
      hs.push(sum / total);
    }
  }
  return new RoadProfile(xs, hs);
}

// sources(roadProfile의 것)의 SLOPE_FROM에서 SLOPE_TO까지 오르막 기울기, 무게 평균. 그 구간을 덮는 선이 없으면 NaN.
export function roadSlope(sources) {
  let sum = 0, total = 0;
  for (const {xs, zs, weight} of sources) {
    const rise = weight > 0 && xs.length >= 2 ? lineAt(xs, zs, SLOPE_FROM) - lineAt(xs, zs, SLOPE_TO) : NaN;
    if (!Number.isFinite(rise)) continue;
    sum += weight * rise / (SLOPE_TO - SLOPE_FROM);
    total += weight;
  }
  return total > 0 ? sum / total : NaN;
}

// 길의 모양 지도: 모델이 앞에서 본 노면의 휘어짐(기울기가 바뀌는 정도, 1/m)을 달린 거리로 쌓아 평균한다. 휘어짐은 한 프레임 안의
// 기울기 차이라 그 순간 차가 앞뒤로 기운 각이 빠진다. 그래서 두 가지를 할 수 있다(bev_attitude.js).
// - 차가 그 자리를 지날 때 길이 꺾여 차가 따라 돈 각을 안다: 자이로에서 빼면 서스펜션이 움직인 것만 남는다. 언덕이 시작하고
//   끝날 때 자이로의 느린 회전(표준편차 0.4도)을 상관 0.87~0.93으로 맞춘다(2026-12-13 주행 16분).
// - 여러 프레임의 평균이라 출렁이지 않는 노면을 그린다. 지나온 쪽도 안다.
const CELL_M = 0.5, KEEP_M = 26;                  // 칸의 길이, 지나온 쪽으로 남기는 거리
const HALF_M = 15;                                // 이 앞 거리에서 본 것은 무게가 반이다: 멀수록 어림이다
// 한 프레임에 이만큼 달렸으면 온전히 세고, 덜 달렸으면 그만큼(적어도 LEAST) 센다: 신호에 서서 멀리 본 것이 쌓여, 출발해 가까이서
// 본 것을 누르지 않게(정차 뒤 60 m에서 남는 오차 0.34 -> 0.24도)
const FULL_M = 0.25, LEAST = 0.01;
const PAST = Array.from({length: 12}, (_, i) => -24 + 2 * i);

export class RoadMap {
  constructor() { this.restart(); }

  restart() {
    this.first = null;                            // 첫 칸의 번호(달린 거리 / CELL_M)
    this.last = -Infinity;                        // 마지막으로 본 자리, 달린 거리
    this.sums = [];                               // 칸마다 휘어짐의 무게 합과 무게
    this.weights = [];
  }

  // 달린 거리 s(m)에서 본 노면: 앞 거리 xs(m, 커지는 순서)의 높이 hs(m, 위 +). 범퍼 가까이는 모델이 못 보므로 넣지 않는다.
  add(s, xs, hs) {
    const start = Math.floor((s - KEEP_M) / CELL_M), share = Math.min(1, Math.max(LEAST, (s - this.last) / FULL_M));
    this.last = s;
    this.first ??= start;
    while (this.first < start) {
      this.first++;
      this.sums.shift();
      this.weights.shift();
    }
    const middle = (i) => (xs[i] + xs[i + 1]) / 2, slope = (i) => (hs[i + 1] - hs[i]) / (xs[i + 1] - xs[i]);
    for (let i = 0; i + 2 < xs.length; i++) {
      const from = middle(i), to = middle(i + 1), bend = (slope(i + 1) - slope(i)) / (to - from);
      const weight = share / (1 + (xs[i + 1] / HALF_M) ** 2);
      if (!Number.isFinite(bend)) continue;
      for (let k = Math.floor((s + from) / CELL_M) - this.first, end = Math.floor((s + to) / CELL_M) - this.first; k <= end; k++) {
        this.sums[k] = (this.sums[k] || 0) + weight * bend;
        this.weights[k] = (this.weights[k] || 0) + weight;
      }
    }
  }

  bend(s) {
    const k = Math.floor(s / CELL_M) - this.first;
    return this.weights[k] ? this.sums[k] / this.weights[k] : 0;
  }

  // 달린 거리 from에서 to까지 길의 기울기가 바뀐 만큼, rad(오르막 쪽 +). 짧은 구간이다.
  turn(from, to) { return this.bend((from + to) / 2) * (to - from); }

  // 달린 거리 s에 평평하게 선 차에서 본 노면: 지나온 PAST와 앞의 xs(m)에서.
  profile(s, xs) {
    const at = (knots, step) => {                 // 차에서 멀어지는 순서의 거리마다 높이
      let x = 0, slope = 0, height = 0;
      return knots.map((to) => {
        while (Math.abs(x) < Math.abs(to) - 1e-6) {
          const dx = step * Math.min(CELL_M, Math.abs(to) - Math.abs(x)), bend = this.bend(s + x + dx / 2);
          height += dx * (slope + 0.5 * bend * dx);
          slope += bend * dx;
          x += dx;
        }
        return height;
      });
    };
    return new RoadProfile([...PAST, 0, ...xs], [...at([...PAST].reverse(), -1).reverse(), 0, ...at(xs, 1)]);
  }
}

// 노면 road의 SLOPE_FROM에서 SLOPE_TO까지 오르막 기울기: roadSlope가 재는 것과 같은 구간이다.
export const slopeAhead = (road) => (road.at(SLOPE_TO) - road.at(SLOPE_FROM)) / (SLOPE_TO - SLOPE_FROM);
