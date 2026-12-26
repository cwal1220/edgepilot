// 자차(bev_ego.js)의 차체 곡면: 2017 Kia K7(YG)을 둘레 72방향에서 찍은 스튜디오 사진에서 잰 것. 사진은 담지 않는다. 좌우 대칭이라
// 왼쪽 절반만 있다. 미터 단위, x는 앞, y는 왼쪽, z는 위, 원점은 차 가운데의 지면이다.
//
//   옆면 S(s, z)  앞 가운데(s = 0)에서 왼쪽을 돌아 뒤 가운데(s = PERIMETER)까지 이어지는 한 장의 띠. 밑곡선 base(s)에서 바깥으로
//                 offset(s, z)만큼 나간 곳이다. 범퍼, 펜더, 문, 옆 창과 필러가 모두 이 띠에 있다. s와 z는 차를 펴 놓은 도면의
//                 좌표이기도 하다: 램프와 문틈은 이 좌표로 그린다(bev_ego_skin.js).
//   윗면 T(s, t)  옆면이 끝나는 모서리(t = 1: 후드 끝, 펜더 위, A필러, 지붕 레일, C필러, 트렁크 립)에서 같은 x의 중심선(t = 0)까지,
//                 높이 height(s, t): 후드, 앞유리, 지붕, 뒷유리, 데크. 후드에는 그 위에 주름(crease)을 더한다.
//
// 셋 다 고른 간격의 3차 B-스플라인이라 굽은 정도까지 끊김이 없다: 검은 도장에는 1 mm의 물결도 비친다. 그 조절점의 표는
// bev_ego_table.js에 있다.
// 재는 법: 사진마다의 특징점 수천 개로 카메라 72대를 한꺼번에 맞추고(어긋남 0.6화소, 2 mm), 모든 방향의 윤곽 안에 드는 자리를 1 mm씩
// 찾은 뒤, 도장에 비친 천장 조명의 가장자리로 면이 기운 각도까지 재어 맞췄다(윤곽과의 차 2 mm). 문은 펜더에 가려 문틈과 손잡이로 쟀다.
// 폭과 높이는 제원(1870, 1470 mm)과 맞고, 사진의 차는 뒤 오버행이 6 cm 짧아 길이가 제원(4970 mm)이 되게 뒤 차축 뒤를 늘였다.

import {clamp, cross, unit} from "./bev_math.js";
import {CREASE, PERIMETER, SIDE, TOP} from "./bev_ego_table.js";

export {PERIMETER};
const SPACING = PERIMETER / (SIDE.columns - 1);          // 옆면 조절점의 s 간격

function unpack({perMm, text}) {
  const bytes = Uint8Array.from(atob(text), (c) => c.charCodeAt(0)), view = new DataView(bytes.buffer);
  return Float32Array.from({length: bytes.length / 2}, (_, i) => view.getInt16(2 * i, true) / (1000 * perMm));
}
const BASE = unpack(SIDE.base), OFFSET = unpack(SIDE.offset), HEIGHT = unpack(TOP.height);

// -- B-스플라인 ---------------------------------------------------------------------------------------
// 자리 f(조절점 단위)에 닿는 네 조절점(at부터)의 무게와, 그 1차와 2차 미분.
function basis(f, first, last) {
  const i = clamp(Math.floor(f), first, last), u = f - i, v = 1 - u;
  return {
    at: i - 1,
    value: [v ** 3 / 6, (4 - 6 * u * u + 3 * u ** 3) / 6, (4 - 6 * v * v + 3 * v ** 3) / 6, u ** 3 / 6],
    slope: [-v * v / 2, (3 * u * u - 4 * u) / 2, (4 * v - 3 * v * v) / 2, u * u / 2],
    bend: [v, 3 * u - 2, 3 * v - 2, u],
  };
}
const alongside = (s, n) => basis(s / PERIMETER * (n - 1), 0, n - 2);
// n개의 양 끝 너머에 있는 조절점은 거울이다.
const mirrored = (k, n) => (k < 0 ? -k : k > n - 1 ? 2 * (n - 1) - k : k);

// s 방향이 n칸인 표의 값과 두 방향의 미분(조절점 단위) [값, s, 다른 쪽]. read(칸, 줄)
function surface(n, a, b, read) {
  const sum = [0, 0, 0];
  for (let i = 0; i < 4; i++) {
    const k = mirrored(a.at + i, n);
    for (let j = 0; j < 4; j++) {
      const c = read(k, b.at + j);
      sum[0] += a.value[i] * b.value[j] * c;
      sum[1] += a.slope[i] * b.value[j] * c;
      sum[2] += a.value[i] * b.slope[j] * c;
    }
  }
  return sum;
}

// -- 표가 뜻하는 면 -------------------------------------------------------------------------------------
// 옆면의 점과 s, z 방향의 미분.
function sheet(s, z) {
  const a = alongside(s, SIDE.columns), p = [0, 0], d = [0, 0], c = [0, 0];          // 밑곡선의 자리와 1차, 2차 미분
  for (let i = 0; i < 4; i++) {
    const k = mirrored(a.at + i, SIDE.columns), left = k === a.at + i ? 1 : -1, xy = [BASE[2 * k], left * BASE[2 * k + 1]];
    for (let q = 0; q < 2; q++) {
      p[q] += a.value[i] * xy[q];
      d[q] += a.slope[i] * xy[q] / SPACING;
      c[q] += a.bend[i] * xy[q] / SPACING ** 2;
    }
  }
  // 바깥 방향 n과, s를 따라 그것이 도는 빠르기
  const l = Math.hypot(d[0], d[1]), n = [d[1] / l, -d[0] / l], turn = (d[0] * c[1] - d[1] * c[0]) / (l * l);
  const levels = basis((z - SIDE.lowest) / SIDE.step, 1, SIDE.levels - 3);
  const [far, ds, dz] = surface(SIDE.columns, a, levels, (k, j) => OFFSET[k * SIDE.levels + j]);
  return {
    p: [p[0] + n[0] * far, p[1] + n[1] * far, z],
    ds: [d[0] - n[1] * turn * far + n[0] * ds / SPACING, d[1] + n[0] * turn * far + n[1] * ds / SPACING, 0],
    dz: [n[0] * dz / SIDE.step, n[1] * dz / SIDE.step, 1],
  };
}

// 윗면의 높이와 s, t 방향의 미분. 모서리 너머의 조절점은 곧게 잇는다.
function height(s, t) {
  const across = basis(t * (TOP.across - 1), 0, TOP.across - 2);
  const [h, ds, dt] = surface(TOP.columns, alongside(s, TOP.columns), across, (k, j) => {
    const row = k * TOP.across, last = row + TOP.across - 1;
    return j < TOP.across ? HEIGHT[row + Math.abs(j)] : 2 * HEIGHT[last] - HEIGHT[last - 1];
  });
  return [h, ds * (TOP.columns - 1) / PERIMETER, dt * (TOP.across - 1)];
}

// x에서 주름의 조절점 list를 잇는 법 {value(list), slope(list)}. 후드를 벗어난 x에서는 끝의 값이 이어진다.
function creaseAt(x) {
  const last = CREASE.from.length - 1, f = (x - CREASE.x) / CREASE.step, b = basis(clamp(f, 0, last), 0, last - 1);
  const knot = (list, k) => (k < 0 ? 2 * list[0] - list[1] : k > last ? 2 * list[last] - list[last - 1] : list[k]);
  const blend = (list, weights) => weights.reduce((sum, w, i) => sum + w * knot(list, b.at + i), 0);
  return {value: (list) => blend(list, b.value), slope: (list) => (f > 0 && f < last ? blend(list, b.slope) / CREASE.step : 0)};
}

// 0에서 꺾여 기울기 1로 오르는 선과 그 미분. 꺾인 곳은 양쪽 corner m에 걸쳐 둥글다.
function ramp(u) {
  const {corner} = CREASE;
  if (u < -corner) return [0, 0];
  return u > corner ? [u, 1] : [(u + corner) ** 2 / (4 * corner), (u + corner) / (2 * corner)];
}

// 주름이 (x, y)에서 더하는 높이와, x와 y 방향의 미분. 앞유리부터는 주름이 없다.
function crease(x, y) {
  if (x <= CREASE.x - CREASE.step) return [0, 0, 0];
  const {from, to, steep} = CREASE, {value, slope} = creaseAt(x);
  const [a, da] = ramp(y - value(from)), [b, db] = ramp(y - value(to)), k = value(steep);
  return [k * (b - a), slope(steep) * (b - a) + k * (da * slope(from) - db * slope(to)), k * (db - da)];
}

// -- 부르는 쪽이 쓰는 것: 점 p [x, y, z]와 거기서 바깥을 향하는 법선 n ------------------------------------------------------
export function side(s, z) {
  const {p, ds, dz} = sheet(s, z);
  return {p, n: unit(cross(ds, dz))};
}

// 옆면과 윗면이 만나는 모서리의 점.
export const edge = (s) => sheet(s, height(s, 1)[0]).p;

// t는 중심선 0에서 모서리 1까지. 주름은 모서리에서 0이 되게 더한다: 모서리의 높이는 표만으로 정해진다. s를 따라 모서리는 (dx, dy)로
// 움직이고, 그 안쪽의 점은 y에서 그 t만큼만 움직인다. 폭이 0인 앞뒤 끝에서는 법선이 없다.
export function top(s, t) {
  const [z, rise] = height(s, 1), {p: [x, y], ds, dz} = sheet(s, z), [h, hs, ht] = height(s, t);
  const dx = ds[0] + dz[0] * rise, dy = ds[1] + dz[1] * rise;
  const [c, cx, cy] = crease(x, y * t), [e, ex, ey] = crease(x, y);
  return {
    p: [x, y * t, h + c - e],
    n: unit(cross([0, y, ht + cy * y], [dx, dy * t, hs + (cx - ex) * dx + (cy * t - ey) * dy])),
  };
}

// 후드에서 주름이 꺾이는 두 곳의 t: 메시의 줄을 여기에 맞춘다.
export function folds(s) {
  const [x, y] = edge(s), {value} = creaseAt(x);
  return [CREASE.from, CREASE.to].map((list) => value(list) / y);
}
