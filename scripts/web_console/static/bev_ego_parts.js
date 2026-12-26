// 자차(bev_ego.js)의 차체에 붙는 것: 바퀴, 미러, 문 손잡이, 번호판, 엠블럼, 안테나. 2016년 11월에 나온 하이브리드를 따랐다: 어두운
// 판이 구멍을 메운 17인치 공력 휠(2018년형부터 다른 모양이다), 아래와 다리가 크롬인 미러, 트렁크 오른쪽의 하이브리드 표시. 번호판에는
// 진짜 번호 대신 0만 쓴다.
import {DARK, GLOSS, PAINT, TYRE} from "./bev_ego_body.js";
import {edge, PERIMETER, side, top} from "./bev_ego_shape.js";
import {normalAt} from "./bev_geometry.js";
import {add, boundary, cross, dot, mean, splineAt, sub, times, unit} from "./bev_math.js";

// 겉모습(bev_ego_body.js)은 도장 그림 대신 점에 단다. 테두리가 둥근 크롬(BADGE)은 어디서 보든 하늘이 비친다.
const MATT = {colour: "#151516", rough: 0.4}, INK = {colour: "#151516", rough: 0.6}, FIN = {colour: "#0b0b0c", rough: 0.65};
const WHITE = {colour: "#c6c6c2", rough: 0.35};         // 번호판: 범퍼에 들어앉아 빛을 덜 받는다
const CHROME = {colour: "#e4e6ea", rough: 0.1, metal: 1}, BADGE = {colour: "#c2c4c7", rough: 0.15, metal: 1, up: 1};
const MIRROR = {colour: "#b3b8c1", rough: 0.02, metal: 1}, SIGNAL = {colour: "#acacae", rough: 0.15, turn: 1};
const TEAL = {colour: "#386f72", rough: 0.15, metal: 0.2};
// 바퀴: 고무, 깎아 낸 은색 면과 그 모서리, 회색 판, 그늘진 속, 디스크와 너트
const RUBBER = {colour: "#1e1e1f", rough: 0.85};
const SILVER = {colour: "#d9dadd", rough: 0.38, metal: 0.25}, BEVEL = {colour: "#e6e8ea", rough: 0.3, metal: 0.3};
const PANEL = {colour: "#6c6e71", rough: 0.25, metal: 0.5}, SHADE = {colour: "#444548", rough: 0.45, metal: 0.6};
const STEEL = {colour: "#757679", rough: 0.35, metal: 0.9};

const TURN = 2 * Math.PI;

// -- 면과 선 ------------------------------------------------------------------------------------------
// 점의 격자를 넣는다. 법선은 이웃한 점에서 구해 out(점, 줄)이 가리키는 바깥쪽으로 둔다. look(줄, 칸)은 그 점의 겉모습이다.
function shell(soup, points, look, out) {
  const last = points.length - 1, end = points[0].length - 1;
  soup.grid(points.map((row, i) => row.map((p, j) => {
    const along = sub(points[Math.min(i + 1, last)][j], points[Math.max(i - 1, 0)][j]);
    const across = sub(row[Math.min(j + 1, end)], row[Math.max(j - 1, 0)]);
    const away = out(p, i), normal = cross(along, across), n = unit(Math.hypot(...normal) > 0 ? normal : away);
    return {p, n: dot(n, away) < 0 ? n.map((c) => -c) : n, look: look(i, j)};
  })));
}
const solid = (look) => () => look;

// 평면 위의 볼록한 다각형. place는 {p, u, v}(가운데, 오른쪽, 위)이고 u x v 쪽을 본다. lift m만큼 띄운다.
function plate(soup, outline, {p, u, v}, look, lift = 0) {
  const n = unit(cross(u, v)), origin = add(p, n, lift);
  soup.fan(outline.map(([a, b]) => ({p: add(add(origin, u, a), v, b), n, look})));
}

// 평면 위의 폭 width인 꺾은선, 조각마다 네모 하나.
function stroke(soup, points, width, place, look, lift) {
  for (let i = 1; i < points.length; i++) {
    const [[x0, y0], [x1, y1]] = [points[i - 1], points[i]], k = width / 2 / Math.hypot(x1 - x0, y1 - y0);
    const a = (x1 - x0) * k, b = (y1 - y0) * k;                          // 조각을 따라 폭의 절반
    const corners = [[x0 - a + b, y0 - b - a], [x1 + a + b, y1 + b - a], [x1 + a - b, y1 + b + a], [x0 - a - b, y0 - b + a]];
    plate(soup, corners, place, look, lift);
  }
}

const ellipse = (a, b, n = 40) => times(n, (k) => [a * Math.cos(TURN * k / n), b * Math.sin(TURN * k / n)]);
// 모서리마다 n등분한 둥근 네모
const rounded = (w, h, r, n = 5) => [[1, 1], [-1, 1], [-1, -1], [1, -1]].flatMap(([x, y], q) => times(n + 1, (k) => {
  const angle = (q + k / n) * TURN / 4;
  return [x * (w / 2 - r) + r * Math.cos(angle), y * (h / 2 - r) + r * Math.sin(angle)];
}));
const moved = (outline, x, y) => outline.map(([a, b]) => [a + x, b + y]);

// 옆면의 (s, z)에 lift m 띄워 붙이는 자리. sign이 -1이면 오른쪽 옆면이다. u는 그 면을 볼 때 오른쪽.
function on(s, z, sign, lift) {
  const {p, n} = side(s, z), v = unit(add([0, 0, 1], n, -n[2])), u = cross(v, n), mirrored = ([x, y, h]) => [x, sign * y, h];
  return {p: mirrored(add(p, n, lift)), u: mirrored(u).map((c) => sign * c), v: mirrored(v)};
}

// -- 바퀴: 축이 y(바깥이 +)인 제 좌표에서. 놓고 굴리는 것은 bev_ego.js다 ----------------------------------------------
// 단면 profile [[반지름, y], ...]을 한 바퀴 돌린 면. out이 없으면 단면의 진행 방향 왼쪽이 바깥이다.
function ring(soup, profile, look, out = ([x, , z], i) => {
  const [r, y] = normalAt(profile, i), l = Math.hypot(x, z);
  return [x / l * r, y, z / l * r];
}) {
  const circle = ([radius, y]) => times(65, (k) => [radius * Math.cos(TURN * k / 64), y, radius * Math.sin(TURN * k / 64)]);
  shell(soup, profile.map(circle), look, out);
}
const outward = () => [0, 1, 0];

// 타이어와 림, 허브. 날은 그 사이에 따로 넣는다(wheel, blurredWheel).
function rim(soup) {
  const {radius: R, width, rim: r} = TYRE, h = width / 2;
  // 타이어: 옆벽이 부풀고, 트레드에는 둘레 홈이 넷
  const outer = [[r + 0.012, h - 0.014], [r + 0.022, h - 0.004], [0.262, h + 0.003], [0.29, h + 0.002], [0.312, h - 0.006],
                 [R - 0.012, 0.094], [R - 0.003, 0.083]];
  const grooves = [0.056, 0.019, -0.019, -0.056].flatMap((y) => [[R, y + 0.007], [R - 0.008, y + 0.0045],
                                                                 [R - 0.008, y - 0.0045], [R, y - 0.007]]);
  const inner = [[R - 0.003, -0.083], [R - 0.012, -0.094], [0.3, -h + 0.002], [0.262, -h - 0.002], [r + 0.012, -h + 0.014]];
  ring(soup, [...outer, ...grooves, ...inner], solid(RUBBER));
  // 림의 테두리와 어두운 속, 브레이크 디스크
  const lip = [[r + 0.014, h - 0.012], [r + 0.012, h - 0.008], [r + 0.002, h - 0.012], [r - 0.004, h - 0.02], [r - 0.005, h - 0.022],
               [r - 0.012, -h + 0.02]];
  ring(soup, lip, (i) => (i < 4 ? SILVER : SHADE), ([x, , z], i) => (i < 3 ? [0, 1, 0] : [-x, 0.3, -z]));
  ring(soup, [[r, -0.035], [0.05, -0.035]], solid(DARK), outward);
  ring(soup, [[0.152, 0.004], [0.07, 0.004]], solid(STEEL), outward);
  // 허브: 가운데의 검은 마개와 KIA
  ring(soup, [[0.062, 0.070], [0.056, 0.081], [0.034, 0.085], [0.031, 0.082]], solid(SILVER), outward);
  ring(soup, [[0.031, 0.083], [0.0005, 0.085]], solid(GLOSS), outward);
  kia(soup, {p: [0, 0.0862, 0], u: [-1, 0, 0], v: [0, 0, 1]}, 0.44, 0.0005);
}

// 날은 72도마다 되풀이된다: 가는 살, 뚫린 창, 넓은 살, 어두운 평판. 점은 정면에서 본 자리 [가로, 위]로, 림의 반지름이 1이다. 왼쪽과
// 오른쪽은 같은 바퀴라, 무늬가 도는 방향은 서로 반대다. [윤곽, 겉모습, 들어간 깊이]
const BLADES = [
  [[[0.10, 0.13], [0.15, 0.075], [0.885, 0.43], [0.80, 0.505], [0.42, 0.285]], SILVER, 0],
  [[[0.885, 0.43], [0.80, 0.575], [0.735, 0.655], [0.62, 0.40]], SILVER, 0],
  [[[0.205, 0.29], [0.21, 0.13], [0.315, 0.27], [0.49, 0.85], [0.40, 0.90], [0.30, 0.935]], SILVER, 0],
  [[[-0.115, 0.95], [-0.018, 0.29], [0.10, 0.255], [0.188, 0.30], [0.283, 0.935], [0.16, 0.965], [0.02, 0.978]], PANEL, 0.007],
];
// 살의 옆벽과 판 쪽의 비탈: [선(왼쪽이 바깥), 안쪽 끝의 y, 겉모습]
const WALLS = [
  [[[0.42, 0.285], [0.735, 0.655]], 0.035, SHADE],
  [[[0.49, 0.85], [0.315, 0.27]], 0.035, SILVER],
  [[[0.205, 0.29], [0.30, 0.935]], 0.074, BEVEL],
  [[[-0.13, 0.955], [-0.03, 0.28]], 0.074, BEVEL],
];
export function wheel(soup) {
  rim(soup);
  const R = TYRE.rim - 0.005, face = (x, z) => 0.0815 + 0.010 * Math.hypot(x, z);         // 살의 겉면은 림 쪽으로 볼록하다
  for (let k = 0; k < 5; k++) {
    const c = Math.cos(TURN * k / 5), s = Math.sin(TURN * k / 5);
    const at = ([x, z], y) => [-R * (c * x - s * z), y, R * (s * x + c * z)];
    for (const [outline, look, depth] of BLADES) {
      soup.fan(outline.map((p) => ({p: at(p, face(...p) - depth), n: unit([0.02, 1, 0.02]), look})));
    }
    for (const [line, deep, look] of WALLS) {
      const [x, , z] = at(normalAt(line, 0), 0).map((m) => m / R);
      shell(soup, [line.map((p) => at(p, face(...p))), line.map((p) => at(p, deep))], solid(look), () => [x, 0.35, z]);
    }
    const nut = {p: at([0.115, 0.248], 0.0835), u: [0, 0, 1], v: [1, 0, 0]};
    plate(soup, ellipse(0.0125, 0.0125, 16), nut, INK, 0.0008);          // 볼트 구멍과 그 속의 너트
    plate(soup, ellipse(0.006, 0.006, 6), nut, STEEL, 0.0014);
  }
}

// 빨리 도는 바퀴: 살과 판이 섞여, 허브와 림 쪽이 밝고 가운데가 어두운 원판으로 보인다. [반지름, y, 색]
const BLURRED = [[TYRE.rim - 0.004, 0.086, "#949597"], [0.192, 0.084, "#78797b"], [0.15, 0.08, "#656668"],
                 [0.108, 0.078, "#68696b"], [0.08, 0.078, "#7b7c7e"], [0.06, 0.079, "#949597"]];
export function blurredWheel(soup) {
  rim(soup);
  ring(soup, BLURRED, (i) => ({colour: BLURRED[i][2], rough: 0.45, metal: 0.5}), outward);
}

// -- 글자 --------------------------------------------------------------------------------------------
// 위아래 끝이 수평인 획: (x0, z0)에서 (x1, z1)까지, 가로 폭 w
const bar = (x0, z0, x1, z1, w) => [[x0 - w / 2, z0], [x0 + w / 2, z0], [x1 + w / 2, z1], [x1 - w / 2, z1]];
// 엠블럼의 글자(m, 실물 크기). A에는 가로획이 없다
const KIA = [
  bar(-0.0388, -0.0192, -0.0388, 0.0185, 0.0092), bar(-0.0325, -0.002, -0.019, 0.0185, 0.0108),
  bar(-0.03, 0.0045, -0.019, -0.0192, 0.0114),
  bar(-0.001, -0.0192, -0.001, 0.0185, 0.0115),
  bar(0.016, -0.0192, 0.0252, 0.0185, 0.0114), bar(0.0395, -0.0192, 0.0303, 0.0185, 0.0114),
];
const K7 = [
  [[-0.0294, -0.0141], [-0.0167, -0.0141], [-0.0059, 0.0178], [-0.02, 0.0178]],
  [[-0.0115, 0.0062], [-0.002, 0.0045], [0.0196, 0.0178], [0.0045, 0.0178]],
  [[-0.0135, -0.0045], [-0.0018, -0.0141], [0.0112, -0.0141], [-0.0055, 0.0022], [-0.0115, 0.004]],
  [[0.0069, -0.0028], [0.0262, -0.0028], [0.0372, -0.001], [0.0365, 0.0022], [0.034, 0.0036], [0.0002, 0.0034]],
  [[0.0094, -0.0233], [0.0206, -0.0233], [0.0372, -0.001], [0.0255, -0.0028]],
];
// KIA를 k배로
function kia(soup, place, k, lift) {
  for (const shape of KIA) plate(soup, shape.map(([a, b]) => [a * k, b * k]), place, BADGE, lift);
}

// 번호판(520 x 110 mm)과 그 뒤의 검은 틀. 글자는 두 자리, 한글 한 자, 네 자리.
const DIGITS = [-0.196, -0.146, 0.012, 0.062, 0.112, 0.162], ZERO = rounded(0.030, 0.066, 0.0145, 4);
const GA = [[[-0.022, 0.024], [0.002, 0.024], [-0.004, 0], [-0.020, -0.022]], [[0.014, 0.035], [0.014, -0.035]],
            [[0.014, 0.004], [0.027, 0.004]]];
function licence(soup, place) {
  plate(soup, rounded(0.535, 0.125, 0.008), place, MATT, -0.002);
  plate(soup, rounded(0.52, 0.11, 0.008), place, WHITE, 0.001);
  const write = (x, line) => stroke(soup, moved(line, x, -0.004), 0.0105, place, INK, 0.002);
  for (const x of DIGITS) write(x, [...ZERO, ZERO[0]]);
  for (const line of GA) write(-0.088, line);
}

function badges(soup) {
  // 뒤는 트렁크 가운데, 앞은 그릴과 후드 사이: 검은 바탕에 크롬 테와 글자
  const boot = {p: side(PERIMETER, 0.891).p, u: [0, -1, 0], v: [0, 0, 1]};
  const nose = {p: add(top(0.03, 0).p, [0.012, 0, 0.008]), u: [0, 1, 0], v: unit([-0.75, 0, 0.66])};
  for (const place of [boot, nose]) {
    plate(soup, ellipse(0.068, 0.0315), place, BADGE, 0.004);
    plate(soup, ellipse(0.0622, 0.0258), place, INK, 0.005);
    kia(soup, place, 0.88, 0.006);
  }
  // 왼쪽의 K7, 같은 높이 오른쪽의 하이브리드 표시: 크롬 판의 바깥쪽 절반이 청록색이다
  const model = on(5.368, 0.743, 1, 0.003), hybrid = on(5.393, 0.745, -1, 0.003);
  for (const shape of K7) plate(soup, shape.map(([a, b]) => [1.07 * a, 1.07 * b]), model, BADGE);
  plate(soup, rounded(0.080, 0.027, 0.006, 3), hybrid, BADGE);
  plate(soup, moved(rounded(0.034, 0.022, 0.004, 3), -0.019, 0), hybrid, TEAL, 0.001);
  plate(soup, moved(rounded(0.034, 0.010, 0.002, 3), 0.018, -0.001), hybrid, SHADE, 0.001);
}

// -- 미러, 손잡이, 안테나 ------------------------------------------------------------------------------
// 바깥 미러를 앞에서 본 윤곽 [y, z]: 도장한 갓, 방향지시등을 품은 크롬 받침, 그 다리는 옆에서 본 단면 [x, z]
const COVER = [[0.8605, 1.084], [0.865, 1.1175], [0.882, 1.1293], [0.915, 1.1345], [0.953, 1.1293], [0.991, 1.1175], [1.019, 1.103],
               [1.038, 1.084], [1.048, 1.0605], [1.052, 1.041], [1.049, 1.030], [1.0, 1.0265], [0.94, 1.0245], [0.8816, 1.0225],
               [0.870, 1.046]];
const TRAY = [[1.051, 1.026], [1.0, 1.0235], [0.94, 1.0215], [0.880, 1.0195], [0.874, 1.005], [0.882, 0.990], [0.92, 0.986],
              [0.967, 0.992], [1.015, 1.001], [1.042, 1.012]];
const LEG = [[0.775, 0.984], [0.735, 1.006], [0.655, 1.004], [0.650, 0.972], [0.77, 0.970], [0.775, 0.984]];
const PANE = {x: 0.622, y: 0.955, z: 1.077};          // 거울 유리의 가운데
// sign은 왼쪽이 1
function mirror(soup, sign) {
  const N = 48, M = 10, smooth = (outline) => times(N, (k) => splineAt(outline, k * outline.length / N, true));
  // 윤곽이 거울에서 앞으로 depth m 나가며 pivot 쪽으로 오므라든다
  const pod = (outline, depth, pivot, look) => {
    const points = times(M + 1, (i) => times(N + 1, (k) => {
      const angle = TURN / 4 * i / M, [y, z] = outline[k % N], f = Math.cos(angle) ** 0.85;
      return [PANE.x + depth * Math.sin(angle), sign * (pivot[0] + (y - pivot[0]) * f), pivot[1] + (z - pivot[1]) * f];
    }));
    shell(soup, points, (i, k) => look(outline[k % N], i), ([x, y, z]) => [x - PANE.x, y - sign * pivot[0], z - pivot[1]]);
  };
  const cover = smooth(COVER);
  pod(cover, 0.183, [0.925, 1.036], () => PAINT);
  pod(smooth(TRAY), 0.170, [0.935, 1.008], ([y, z], i) => (z > 1.012 && y > 0.95 && i < 9 ? SIGNAL : CHROME));
  // 거울은 뒤를, 조금 바깥을 본다. 그 둘레는 검은 테
  const face = (k) => cover.map(([y, z]) => [-sign * k * (y - PANE.y), k * (z - PANE.z)]);
  const back = {p: [PANE.x, sign * PANE.y, PANE.z], u: [-0.12 * sign, -1, 0], v: [0, 0, 1]};
  plate(soup, face(1), back, GLOSS);
  plate(soup, face(0.88), back, MIRROR, 0.002);
  // 다리는 창 밑의 크롬 장식에서 나온다
  const leg = [[0.80, -0.004], [0.86, 0.004], [0.93, 0.012]].map(([y, lift]) => LEG.map(([x, z]) => [x, sign * y, z + lift]));
  shell(soup, leg, solid(CHROME), ([x, , z]) => [x - 0.71, 0, 2 * (z - 0.99)]);
}

// 문 손잡이: s0에서 s1까지 휘어 나온 막대. 위와 아래에 크롬이 한 줄씩이고, 뒤쪽 끝은 도장이다.
function handle(soup, s0, s1, z, sign) {
  const N = 18, M = 14;
  const points = times(N + 1, (i) => {
    const f = i / N, {p, n} = side(s0 + (s1 - s0) * f, z);
    const swell = Math.sqrt(Math.min(1, Math.min(f * 1.3, 1 - f) * 7)), tall = 0.0182 * (0.35 + 0.65 * swell);      // 양 끝은 가늘다
    return times(M + 1, (k) => {
      const angle = TURN * k / M, [x, y, h] = add(p, n, 0.024 * swell - 0.006 + 0.0095 * Math.cos(angle));
      return [x, sign * y, h + 0.004 * f + tall * Math.sin(angle)];
    });
  });
  const middle = points.map((row) => mean(row.slice(0, M)));
  const look = (i, k) => (i > 0.84 * N ? PAINT : (k >= 1 && k <= 4) || k === M - 2 ? CHROME : GLOSS);
  shell(soup, points, look, (p, i) => sub(p, middle[i]));
}

// 지붕 뒤의 상어 지느러미 안테나: 물방울꼴 받침에서 얇은 날이 뒤로 갈수록 높게 선다. PEAK은 앞에서 뒤로 고른 간격마다의 높이
const PEAK = [0.008, 0.020, 0.031, 0.040, 0.047, 0.052, 0.056, 0.059, 0.062, 0.064, 0.066, 0.067, 0.067];
function fin(soup) {
  const rows = PEAK.map((peak, i) => {
    const f = i / (PEAK.length - 1), x = -1.05 - 0.155 * f;
    const roof = top(boundary(0, PERIMETER, (s) => edge(s)[0] > x), 0).p[2], floor = roof - 0.004;
    const base = 0.049 * Math.sin(Math.min(1, 0.12 + 1.1 * f) * TURN / 4);         // 받침의 반폭
    const half = 0.0095 * Math.min(1, 0.25 + 2 * f);                               // 날의 반폭
    const flank = [[base, 0], [base * 0.86, 0.10 * peak + 0.003], [base * 0.5 + half * 0.5, 0.24 * peak + 0.004],
                   [half * 1.15, 0.45 * peak + 0.002], [half, 0.7 * peak], [half * 0.85, 0.96 * peak], [0, peak]];
    const outline = [...flank, ...flank.slice(0, -1).reverse().map(([y, h]) => [-y, h])];
    return outline.map(([y, h]) => [x - 0.018 * f * h / peak, y, floor + h]);        // 뒤로 갈수록 뒤로 눕는다
  });
  shell(soup, rows, solid(FIN), ([, y, z], i) => {
    const low = rows[i][0][2], high = rows[i][rows[i].length >> 1][2];
    return [i === 0 ? 1 : 0.2, 3 * y, z - low - 0.4 * (high - low) + 0.01];
  });
  const last = rows.at(-1), centre = [last[0][0], 0, last[0][2] + 0.012];
  shell(soup, [last, last.map(() => centre)], solid(MATT), () => [-1, 0, 0]);
}

export function parts(soup) {
  for (const sign of [1, -1]) {
    mirror(soup, sign);
    handle(soup, 2.763, 3.007, 0.868, sign);
    handle(soup, 3.816, 4.061, 0.896, sign);
  }
  licence(soup, {p: [side(PERIMETER, 0.505).p[0] - 0.006, 0, 0.5055], u: [0, -1, 0], v: [0, 0, 1]});
  licence(soup, {p: [side(0, 0.439).p[0] + 0.006, 0, 0.439], u: [0, 1, 0], v: [0, 0, 1]});
  badges(soup);
  fin(soup);
}
