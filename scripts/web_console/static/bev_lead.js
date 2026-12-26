// BEV의 실제 영상(bev_camera.js)에서 앞차가 차지하는 자리: 폭, 지붕 높이, 옆으로 벗어난 거리. 모델은 앞차의 거리와 옆 위치만
// 준다. three.js 없이.
//
// 영상마다 모델이 준 자리에 맞춰 앞차 둘레를 잘라(crop) 이동 평균한다. 앞차는 늘 같은 자리에 겹쳐 또렷하게 남고 배경은
// 흘러가며 번지므로, 평균에서 색이 가장 크게 바뀌는 곳이 차의 옆 모서리와 지붕이다. 차가 서 있으면 배경도 멈춰 있어
// 배우지 않는다. 2026-11~12 주행의 앞차 13대(승용차, SUV, 승합차, 어린이 버스)에서 폭 ±4 cm, 지붕 ±9 cm 안으로 안정됐다.

// 자르는 범위(m: 앞차 가운데에서 오른쪽으로, 노면에서 위로)와 그 크기(칸)
export const CROP = {left: -1.6, right: 1.6, top: 3.7, bottom: -0.3, width: 64, height: 80};
const SCALE = CROP.width / (CROP.right - CROP.left);            // 1 m의 칸 수
const TYPICAL = {centre: 0, half: 0.9, roof: 1.5};              // 아직 모르는 앞차: 흔한 승용차
const MEAN_S = 1.2, SMOOTH_S = 0.6, WARM_S = 0.5;               // 영상 평균과 추정의 시상수, 처음 믿기까지
const MOVING = 2.5;                                             // 이보다 느리면(m/s) 배우지 않는다
const SAME = {gap: 0.6, ahead: 3, share: 0.2, aside: 1.2};      // 시각(s), 앞 거리(m나 비율), 옆(m)이 이보다 튀면 다른 차다
const BODY = [0.3, 0.85];                                       // 옆 모서리를 찾는 높이, m
const CENTRES = steps(-0.3, 0.3, 0.05), HALVES = steps(0.75, 1.25, 0.05), ROOFS = [1.25, 3.6];

function steps(from, to, by) {
  return Array.from({length: Math.round((to - from) / by) + 1}, (_, i) => from + i * by);
}

const bell = (x, mean, spread) => Math.exp(-0.5 * ((x - mean) / spread) ** 2);
const column = (right) => (right - CROP.left) * SCALE - 0.5;     // m -> 칸(가운데 기준)
const row = (up) => (CROP.top - up) * SCALE - 0.5;

function sample(values, at) {
  const i = Math.min(values.length - 2, Math.max(0, Math.floor(at))), u = Math.min(1, Math.max(0, at - i));
  return values[i] + u * (values[i + 1] - values[i]);
}

const smooth = (values) => values.map((v, i) => 0.25 * (values[i - 1] ?? v) + 0.5 * v + 0.25 * (values[i + 1] ?? v));

export class LeadShape {
  constructor() { this.restart(); }

  restart() {
    Object.assign(this, TYPICAL);
    this.mean = null;
    this.learned = 0;                     // 평균에 든 시간, s
  }

  // 영상 하나: 캡처 시각 t(s), CROP 크기의 RGBA pixels, 그때 모델의 앞차 {x, y}(m), 차속 speed(m/s).
  next(t, pixels, {x, y}, speed) {
    const dt = t - this.t, n = CROP.width * CROP.height;
    if (!this.mean || !(dt > 0 && dt < SAME.gap) || Math.abs(x - this.x) > Math.max(SAME.ahead, SAME.share * x)
        || Math.abs(y - this.y) > SAME.aside) {
      this.restart();
      this.mean = new Float32Array(3 * n);
      for (let i = 0; i < n; i++) for (let k = 0; k < 3; k++) this.mean[3 * i + k] = pixels[4 * i + k];
      Object.assign(this, {t, x, y});
      return;
    }
    Object.assign(this, {t, x, y});
    if (!(speed > MOVING)) return;
    this.learned += dt;
    const mean = this.mean, share = Math.min(1, Math.max(dt / MEAN_S, dt / this.learned));
    for (let i = 0; i < n; i++) for (let k = 0; k < 3; k++) mean[3 * i + k] += share * (pixels[4 * i + k] - mean[3 * i + k]);
    if (this.learned < WARM_S) return;
    const found = this.fit(), step = Math.min(1, dt / SMOOTH_S);
    for (const key of Object.keys(TYPICAL)) this[key] += step * (found[key] - this[key]);
  }

  // 평균 영상에서 두 옆 모서리(BODY 높이)와 지붕. 흔한 승용차에 가까울수록 조금 더 믿는다.
  fit() {
    const {width, height} = CROP, mean = this.mean;
    const change = (a, b) => Math.abs(mean[3 * a] - mean[3 * b]) + Math.abs(mean[3 * a + 1] - mean[3 * b + 1]) + Math.abs(mean[3 * a + 2] - mean[3 * b + 2]);
    const from = Math.round(row(BODY[1])), to = Math.round(row(BODY[0]));
    let sides = new Array(width - 1).fill(0);
    for (let j = from; j < to; j++) for (let i = 0; i < width - 1; i++) sides[i] += change(j * width + i, j * width + i + 1);
    sides = smooth(sides);
    let best = {score: -1};
    for (const centre of CENTRES) {
      for (const half of HALVES) {
        const a = sample(sides, column(centre - half) - 0.5), b = sample(sides, column(centre + half) - 0.5);
        const score = (Math.min(a, b) + 0.3 * Math.max(a, b)) * bell(centre, 0, 0.2) * bell(half, 0.9, 0.16);
        if (score > best.score) best = {score, centre, half};
      }
    }
    const left = Math.round(column(best.centre - best.half / 2)), right = Math.round(column(best.centre + best.half / 2));
    let tops = new Array(height - 1).fill(0);
    for (let j = 0; j < height - 1; j++) for (let i = left; i <= right; i++) tops[j] += change(j * width + i, (j + 1) * width + i);
    tops = smooth(tops);
    let roof = {score: -1, up: TYPICAL.roof};
    tops.forEach((top, j) => {
      const up = CROP.top - (j + 1) / SCALE, score = top * (0.35 + bell(up, TYPICAL.roof, 0.35));
      if (up > ROOFS[0] && up < ROOFS[1] && score > roof.score) roof = {score, up};
    });
    return {centre: best.centre, half: best.half, roof: roof.up};
  }
}
