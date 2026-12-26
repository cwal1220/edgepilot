// BEV 자차의 차체(scripts/web_console/static/bev_ego_shape.js, bev_ego_body.js, bev_ego_parts.js): 제원과 맞는 크기, 틈 없는 이음,
// 바깥을 향하는 매끈한 법선, K7다운 턱과 주름. check_web_console.py가 jsc(macOS)나 node가 있으면 이 파일을 돌린다.

// jsc에는 atob가 없다
globalThis.atob ??= (text) => {
  const letters = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/", out = [];
  let bits = 0, held = 0;
  for (const c of text.replace(/=+$/, "")) {
    bits = (bits << 6) | letters.indexOf(c);
    held += 6;
    if (held >= 8) {
      held -= 8;
      out.push(String.fromCharCode((bits >> held) & 255));
    }
  }
  return out.join("");
};
const {edge, folds, PERIMETER, side, top} = await import("../scripts/web_console/static/bev_ego_shape.js");
const {AXLES, body, COWL, EGO_SIZE, PLAN, Soup, STRIP, TRACK, TYRE} = await import("../scripts/web_console/static/bev_ego_body.js");
const {blurredWheel, parts, wheel} = await import("../scripts/web_console/static/bev_ego_parts.js");
const {add, boundary, clamp, cross, dot, sub, times, unit} = await import("../scripts/web_console/static/bev_math.js");

const say = globalThis.print ?? console.log;
let failures = 0;
const check = (ok, what) => {
  if (!ok) failures++;
  say(`${ok ? "ok  " : "FAIL"} ${what}`);
};
const near = (a, b, eps) => Math.abs(a - b) < eps;
const DEG = Math.PI / 180, between = (a, b) => Math.acos(Math.min(1, dot(a, b))) / DEG;
const steps = (a, b, n) => times(n + 1, (i) => a + (b - a) * i / n);
const points = ({position}) => times(position.length / 3, (i) => position.slice(3 * i, 3 * i + 3));
const largest = (list) => list.reduce((a, b) => Math.max(a, b));

const shell = new Soup(body), rim = steps(0, PERIMETER, 600).map(edge);
{
  const [length, width] = [0, 1].map((axis) => largest(points(shell).map((p) => p[axis])) + largest(points(shell).map((p) => -p[axis])));
  const height = largest(steps(0, PERIMETER, 200).map((s) => top(s, 0).p[2]));
  check(near(length, EGO_SIZE.length, 0.02) && near(width, EGO_SIZE.width, 0.02) && near(height, EGO_SIZE.height, 0.02),
        `the published size (${length.toFixed(3)} x ${width.toFixed(3)} x ${height.toFixed(3)} m)`);
}
{
  // 삼각형 하나만 쓰는 변은 옆면과 윗면이 만나는 모서리에, 그리고 열을 달리 나눈 후드와 앞유리 사이(검은 덮개 밑)에만 있다
  const at = points(shell), first = new Map(), uses = new Map();
  const id = at.map((p, i) => {                       // 같은 자리의 점은 하나로 센다
    const place = p.map((c) => Math.round(1e5 * c)).join();
    if (!first.has(place)) first.set(place, i);
    return first.get(place);
  });
  shell.index.forEach((k, i) => {
    const pair = [id[k], id[shell.index[i % 3 === 2 ? i - 2 : i + 1]]].sort((a, b) => a - b).join();
    uses.set(pair, (uses.get(pair) || 0) + 1);
  });
  const open = new Set([...uses].filter(([, count]) => count === 1).flatMap(([pair]) => pair.split(",").map(Number)));
  const toRim = (p) => rim.slice(1).reduce((least, b, i) => {
    const a = rim[i], along = sub(b, a), t = clamp(dot(sub(p, a), along) / dot(along, along), 0, 1);
    return Math.min(least, Math.hypot(...sub(p, add(a, along, t))));
  }, Infinity);
  const off = largest([...open].map((i) => at[i]).map(([x, y, z]) => (near(x, COWL, 0.02) ? 0 : toRim([x, Math.abs(y), z]))));
  check(off < 0.001, `the body is closed (${open.size} points on its joins, ${(1000 * off).toFixed(2)} mm off them)`);
  const middle = steps(0.3, 1.0, 20).flatMap((z) => [side(0, z).n[1], side(PERIMETER, z).n[1]]);
  check(middle.every((y) => near(y, 0, 1e-9)), "the left half and its mirror image join smoothly at the nose and the tail");
}
{
  // 식으로 구한 법선이 실제 면의 기울기와 맞고, 바깥을 향한다
  const h = 1e-4, measured = (f, u, v) => unit(cross(sub(f(u + h, v).p, f(u - h, v).p), sub(f(u, v + h).p, f(u, v - h).p)));
  let worst = 0, outward = true;
  for (const s of steps(0.1, PERIMETER - 0.1, 60)) {
    for (const f of steps(0.05, 0.95, 12)) {
      const z = 0.35 + (edge(s)[2] - 0.37) * f, {p: [x, y], n} = side(s, z), up = top(s, f).n;
      worst = Math.max(worst, between(n, measured(side, s, z)), between(up, measured(top, s, f).map((c) => -c)));
      outward &&= n[0] * x / 2.5 + n[1] * y / 0.9 >= 0 && up[2] >= 0;
    }
  }
  check(worst < 0.1 && outward, `normals follow the surface and point outwards (${worst.toFixed(3)} degrees off)`);
}
{
  // 검은 도장에는 1 mm의 물결도 비친다: 문의 법선은 5 cm에 1도도 돌지 않는다
  const turn = largest([0.4, 0.55, 0.7].flatMap((z) => steps(2, 4, 40).map((s) => between(side(s, z).n, side(s + 0.05, z).n))));
  check(turn < 1, `no waves in the doors (${turn.toFixed(2)} degrees in 5 cm)`);
}
{
  // K7의 뒤: 트렁크 면은 범퍼의 턱보다 8 cm쯤, 트렁크 끝의 립보다 2 cm쯤 안쪽에 있다
  const back = (z) => side(PERIMETER, z).p[0], ledge = back(0.85) - back(0.62), lip = back(0.98) - back(1.07);
  check(ledge > 0.05 && lip > 0.012, `the ledge under the boot lid (${(100 * ledge).toFixed(1)} cm) and its lip`);
  // 후드(x = 2.12)는 주름을 따라 한 단 꺼진다
  const s = boundary(0.3, 1.5, (q) => edge(q)[0] > 2.12), [a, b] = folds(s), tilt = (t) => Math.asin(top(s, t).n[1]) / DEG;
  const step = tilt((a + b) / 2) - Math.max(tilt(a - 0.05), tilt(b + 0.05));
  check(step > 10, `the crease along the hood (${step.toFixed(0)} degrees)`);
}
{
  const reach = (make) => largest(points(new Soup(make)).map(([x, , z]) => Math.hypot(x, z)));
  check([wheel, blurredWheel].every((make) => near(reach(make), TYRE.radius, 1e-3)), "the tyres stand on the road");
  const flank = (x) => side(boundary(0.6, 5.3, (s) => side(s, 0.75).p[0] > x), 0.75).p[1];
  check(AXLES.every((x) => flank(x) > TRACK + TYRE.width / 2 - 0.01), "the wheels stay inside the wings");
}
{
  const fits = (knots, values) => values.every((v) => v >= knots[0][0] && v <= knots.at(-1)[0]), axis = (k) => rim.map((p) => p[k]);
  check(fits(PLAN.x, axis(0)) && fits(PLAN.y, axis(1)) && fits(STRIP.z, axis(2)) && PLAN.y[0][1] <= STRIP.z.at(-1)[1],
        "the skin has room for the whole body");
  const {index, ...lists} = new Soup(body, parts), triangles = index.length / 3;
  check(Object.values(lists).every((list) => list.every(Number.isFinite)) && triangles < 90000,
        `a mesh the browser can draw every frame (${triangles} triangles)`);
}

if (failures) throw new Error(`${failures} failed`);
say("all passed");
