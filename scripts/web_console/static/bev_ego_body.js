// 자차(bev_ego.js)의 차체 메시: 잰 곡면(bev_ego_shape.js)을 삼각형으로 나누고, 점마다 도장 그림(bev_ego_skin.js)의 자리를 단다.
// 다른 파일과 같이 쓰는 차의 치수, 그림의 좌표, 겉모습의 뜻도 여기에 있다.
import {edge, folds, PERIMETER, side, top} from "./bev_ego_shape.js";
import {add, archBottom, boundary, cross, interpolate, sub, times, unit} from "./bev_math.js";

export const EGO_SIZE = {length: 4.97, width: 1.87, height: 1.47};
export const AXLES = [1.51, -1.345];                  // 앞뒤 차축의 x. 휠베이스 2855 mm
export const TRACK = 0.803;                           // 바퀴 가운데의 y
export const TYRE = {radius: 0.339, width: 0.225, rim: 0.2159};       // 225/55R17
const ARCH = {radius: 0.386, fillet: 0.07, inner: 0.52, floor: 0.2};  // 휠 아치와 그 아래 모서리의 반지름, 바퀴집 안벽의 y와 바닥의 z

// 도장 그림의 자리: m를 그림의 0~1(왼쪽 위가 0)로 잇는 표. 옆면 띠 [s, z]는 아래 7할에 담되 앞뒤 끝을 더 촘촘히, 윗면은 위에서
// 본 [x, y]로 그 위에 담는다.
export const STRIP = {s: [[0, 0], [1.3, 0.24], [4.72, 0.64], [PERIMETER, 1]], z: [[0.17, 1], [1.45, 0.3]]};
export const PLAN = {x: [[-2.52, 0], [2.48, 1]], y: [[0, 0.3], [0.9, 0]]};
export const strip = ([s, z]) => [interpolate(STRIP.s, s), interpolate(STRIP.z, z)];
export const plan = ([x, y]) => [interpolate(PLAN.x, x), interpolate(PLAN.y, y)];

// -- 겉모습 {colour, rough, metal, up, turn} -----------------------------------------------------------
// colour는 화면 색(sRGB), rough는 거칠기(GLASSY 아래면 유리다), metal은 금속이면 1, up은 위로 기운 정도(1이면 옆이 아니라 하늘이
// 비친다), turn은 방향지시등이면 1. metal부터는 없으면 0이다.
export const GLASSY = 0.02;
export const PAINT = {colour: "#141519", rough: 0.03}, GLOSS = {colour: "#060607", rough: 0.05};
export const DARK = {colour: "#19191b", rough: 0.95};
// colour를 셰이더가 그림을 읽을 때처럼 선형으로
const inks = new Map();
function linear(colour) {
  if (!inks.has(colour)) inks.set(colour, [1, 3, 5].map((i) => (parseInt(colour.slice(i, i + 2), 16) / 255) ** 2.2));
  return inks.get(colour);
}

// -- 삼각형 모으기 ------------------------------------------------------------------------------------
// makers는 삼각형을 채워 넣는 것들이다: body, parts, wheel, ...
export class Soup {
  constructor(...makers) {
    Object.assign(this, {position: [], normal: [], uv: [], tint: [], surface: [], index: []});
    for (const make of makers) make(this);
  }

  // 점 하나와 법선. 겉모습은 도장 그림의 uv에서 읽거나 look을 그대로 쓴다. 그 번호를 돌려준다.
  add({p, n, uv = [0, 0], look = null}) {
    this.position.push(...p);
    this.normal.push(...n);
    this.uv.push(...uv);
    this.tint.push(...(look ? [...linear(look.colour), look.turn || 0] : [0, 0, 0, 0]));
    this.surface.push(...(look ? [look.rough, look.metal || 0, look.up || 0, 0] : [0, 0, 0, 1]));       // 마지막 1은 그림을 쓴다는 표시
    return this.position.length / 3 - 1;
  }

  // 점의 격자 rows[i][j]. 접혀서 넓이가 없는 면은 뺀다. 재질이 양면이라 도는 방향은 따지지 않는다.
  grid(rows) {
    const at = rows.map((row) => row.map((v) => this.add(v)));
    const triangle = (...corners) => {
      const [a, b, c] = corners.map(([i, j]) => rows[i][j].p);
      if (Math.hypot(...cross(sub(b, a), sub(c, a))) >= 1e-9) this.index.push(...corners.map(([i, j]) => at[i][j]));
    };
    for (let i = 0; i + 1 < rows.length; i++) {
      for (let j = 0; j + 1 < rows[i].length; j++) {
        triangle([i, j], [i + 1, j], [i + 1, j + 1]);
        triangle([i, j], [i + 1, j + 1], [i, j + 1]);
      }
    }
  }

  // 볼록한 다각형
  fan(points) {
    const at = points.map((v) => this.add(v));
    for (let i = 1; i + 1 < at.length; i++) this.index.push(at[0], at[i], at[i + 1]);
  }
}

// -- 옆면을 나누는 자리 ---------------------------------------------------------------------------------
// x가 있는 s: 옆구리에서는 x가 s를 따라 줄기만 한다.
const sAt = (x) => boundary(0.6, 5.3, (s) => side(s, 0.5).p[0] > x);

// 열의 s: 굽은 앞뒤 끝과 후드 옆은 촘촘히, 휠 아치는 그 둘레를 따라
function columns() {
  const marks = STRIP.s.map(([s]) => s), step = (s) => (s < 1.4 || s > 4.2 ? 0.022 : s > 1.7 && s < 2.6 ? 0.018 : 0.045);
  for (let s = 0; s < PERIMETER; s += step(s)) marks.push(s);
  for (const axle of AXLES) {
    for (let k = 0; k <= 22; k++) marks.push(sAt(axle + ARCH.radius * 0.9999 * Math.cos(Math.PI * k / 22)));
    for (const d of [0.004, 0.012, 0.025, 0.045, 0.07]) marks.push(sAt(axle + ARCH.radius + d), sAt(axle - ARCH.radius - d));
  }
  marks.sort((a, b) => a - b);
  return marks.filter((s, i) => i === marks.length - 1 || marks[i + 1] - s > 0.002);
}

// 아래끝 low에서 모서리 high까지 나누는 높이: 아래는 고정하고(뒤 범퍼의 턱이 촘촘하다), 그 위로는 고르게 나눠 줄이 모서리와 나란하다
const LOWER = [0.18, 0.2, 0.22, 0.24, 0.26, 0.28, 0.3, 0.32, 0.34, 0.37, 0.4, 0.42, 0.44, 0.455, 0.47, 0.485, 0.5, 0.515, 0.53,
               0.55, 0.57, 0.59, 0.605, 0.62, 0.63, 0.64, 0.65, 0.66, 0.67, 0.68, 0.7, 0.72];
const UPPER = 26;
function heights(low, high) {
  const from = Math.max(LOWER.at(-1), low);
  return [...LOWER.map((z) => Math.max(z, low)), ...times(UPPER, (k) => from + (high - from) * (k + 1) / UPPER)];
}

// 차체의 아래끝: 범퍼와 문턱, 휠 아치. 아치의 끝은 둥글게 문턱으로 이어진다
const SILL = [[0, 0.215], [0.9, 0.205], [1.5, 0.19], [3.8, 0.19], [4.7, 0.235], [5.0, 0.27], [5.3, 0.29], [PERIMETER, 0.295]];
const outside = (x) => Math.min(...AXLES.map((axle) => Math.abs(x - axle))) - ARCH.radius;        // 휠 아치에서 벗어난 거리, 그 안이면 음수
function bottom(s) {
  const [x] = side(s, 0.5).p, sill = interpolate(SILL, s), out = outside(x);
  if (out < 0) return archBottom(x, AXLES, ARCH.radius, TYRE.radius, sill);
  return sill + ARCH.fillet * (1 - Math.sqrt(1 - Math.max(0, 1 - out / ARCH.fillet) ** 2));
}

// -- 윗면을 나누는 자리 ---------------------------------------------------------------------------------
export const COWL = 1.1;                              // 후드와 앞유리가 만나는 x
const CAPS = [0.22, 5.52];                            // 앞과 뒤의 마지막 열. 그 너머에서는 윗면이 모서리와 겹치다시피 한다

// 중심선 0에서 모서리 1까지 나누는 t. 앞유리부터 트렁크까지는 모서리 쪽이 더 굽어 촘촘하다
const ROOF_STEPS = times(19, (k) => 1 - (1 - k / 18) ** 1.4);
// 후드는 주름이 꺾이는 두 곳(folds)의 앞뒤 1 cm를 따로 나눈다. 앞 끝에서 후드가 좁아지면 그만큼 오므린다. HOOD는 구간마다 나누는 수
const HOOD = [10, 2, 6, 2, 12];
function hoodSteps(s) {
  const corner = 0.01 / edge(s)[1], [a, b] = folds(s), k = Math.min(1, 0.8 / (b + corner));
  const marks = [...[0, a - corner, a + corner, b - corner, b + corner].map((t) => t * k), 1];
  return [...HOOD.flatMap((n, i) => times(n, (j) => marks[i] + (j / n) * (marks[i + 1] - marks[i]))), 1];
}

// 옆면과 윗면이 만나는 모서리의 법선: 두 면의 가운데라 이은 자국이 보이지 않는다. 앞뒤 끝에서는 윗면의 폭이 0이 되어 그 법선을 쓰지
// 못한다
function seam(s) {
  const {n} = side(s, edge(s)[2] - 0.004);
  return s < CAPS[0] ? n : unit(add(n, s > CAPS[1] ? [0, 0, 1] : top(s, 1).n));
}

// -- 차체 --------------------------------------------------------------------------------------------
const mirrored = ({p, n, ...rest}, sign) => ({p: [p[0], sign * p[1], p[2]], n: [n[0], sign * n[1], n[2]], ...rest});

export function body(soup) {
  const ss = columns(), low = ss.map(bottom);
  const wall = ss.map((s, i) => {
    const high = edge(s)[2];
    return heights(low[i], high).map((z) => {
      const {p, n} = side(s, z);
      return {p, n: z > high - 1e-9 ? seam(s) : n, uv: strip([s, z])};
    });
  });

  const point = (p, n) => ({p, n, uv: plan(p)});
  const column = (s, steps) => steps.map((t) => {
    const {p, n} = top(s, t);
    return point(p, t === 1 ? seam(s) : n);
  });
  // 마지막 열은 그 너머(end 쪽) 모서리에서 y가 같은 곳과 바로 잇는다
  const cap = (s, end, steps) => steps.map((t) => {
    const y = top(s, t).p[1], at = boundary(s, end, (q) => edge(q)[1] > y);
    return point(edge(at), seam(at));
  });
  const [front, rear] = CAPS, inner = ss.filter((s) => s > front && s < rear), cowl = inner.findIndex((s) => edge(s)[0] < COWL);
  const hood = [front, ...inner.slice(0, cowl + 1)].map((s) => column(s, hoodSteps(s)));
  const roof = [...inner.slice(cowl), rear].map((s) => column(s, ROOF_STEPS));
  hood.unshift(cap(front, 0, hoodSteps(front)));
  roof.push(cap(rear, PERIMETER, ROOF_STEPS));

  // 바퀴집과 바닥: 아래끝에서 가운데까지 검게 닫는다. 바퀴집은 안벽을 따라 바닥으로 내려온다
  const under = ss.map((s, i) => {
    const [x, y, z] = side(s, low[i]).p, [inner, floor] = outside(side(s, 0.5).p[0]) < 0 ? [ARCH.inner, ARCH.floor] : [0, z];
    const dark = (across, up, n) => ({p: [x, across, up], n, look: DARK}), down = [0, 0, -1];
    return [dark(y, z, down), dark(inner, z, down), dark(inner, floor, [0, 1, 0]), dark(0, floor, down)];
  });

  for (const sign of [1, -1]) {
    for (const part of [wall, hood, roof, under]) soup.grid(part.map((line) => line.map((v) => mirrored(v, sign))));
  }
}
