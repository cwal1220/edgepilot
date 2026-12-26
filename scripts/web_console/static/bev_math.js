// BEV 모듈(bev.js, bev_data.js, bev_car.js, bev_ego*.js)이 같이 쓰는 작은 수학: 범위 자르기, 매끈한 계단, 표와 곡선 읽기, 3차원
// 벡터, 두 차 모델의 휠 아치.
export const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
// x가 a에서 b로 갈 때 0에서 1로 매끈하게(smoothstep). a > b면 거꾸로 줄어든다.
export const smoothstep = (a, b, x) => {
  const u = clamp((x - a) / (b - a), 0, 1);
  return u * u * (3 - 2 * u);
};
// 길이 n의 배열, i마다 make(i).
export const times = (n, make) => Array.from({length: n}, (_, i) => make(i));

// x가 커지는 [x, 값]들을 곧게 이은 선에서 x의 값. 양 끝 너머는 끝 구간을 그대로 늘인다.
export function interpolate(knots, x) {
  let i = 0;
  while (i < knots.length - 2 && x > knots[i + 1][0]) i++;
  const [[a, u], [b, v]] = [knots[i], knots[i + 1]];
  return u + (v - u) * (x - a) / (b - a);
}
// from에서 to로 가다가 inside가 참에서 거짓으로 바뀌는 곳.
export function boundary(from, to, inside) {
  for (let i = 0; i < 40; i++) {
    const middle = (from + to) / 2;
    if (inside(middle)) from = middle;
    else to = middle;
  }
  return from;
}
// 점 [a, b]들을 지나는 매끈한 곡선(Catmull-Rom)에서 f번째 자리(점 사이는 소수). closed면 끝이 처음과 이어진다.
export function splineAt(points, f, closed = false) {
  const n = points.length, i = Math.floor(f), u = f - i;
  const [a, b, c, d] = [i - 1, i, i + 1, i + 2].map((k) => points[closed ? (k + n) % n : clamp(k, 0, n - 1)]);
  return b.map((v, q) => v + 0.5 * u * (c[q] - a[q] + u * (2 * a[q] - 5 * v + 4 * c[q] - d[q] + u * (3 * (v - c[q]) + d[q] - a[q]))));
}

// a + k·b
export const add = (a, b, k = 1) => [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]];
export const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const unit = (a) => add([0, 0, 0], a, 1 / Math.hypot(...a));
// 점들의 가운데
export const mean = (points) => points[0].map((_, k) => points.reduce((sum, p) => sum + p[k], 0) / points.length);

// 밑면 높이 bottom을, 높이 zc를 중심으로 한 반지름 ra의 휠 아치마다 그 둘레에서 들어 올린다.
export function archBottom(x, centres, ra, zc, bottom) {
  let z = bottom;
  for (const c of centres) {
    const dx = Math.abs(x - c);
    if (dx <= ra + 1e-6) z = Math.max(z, zc + Math.sqrt(Math.max(0, ra * ra - dx * dx)));
  }
  return z;
}
