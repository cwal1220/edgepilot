// 실제 영상 속 앞차의 자리(scripts/web_console/static/bev_lead.js): 겹쳐 평균한 그림에서 폭과 지붕 찾기.
// check_web_console.py가 jsc(macOS)나 node가 있으면 이 파일을 돌린다.
import {CROP, LeadShape} from "../scripts/web_console/static/bev_lead.js";

const say = globalThis.print ?? console.log;
let failures = 0;
const check = (ok, what) => {
  if (!ok) failures++;
  say(`${ok ? "ok  " : "FAIL"} ${what}`);
};
const near = (a, b, eps) => Math.abs(a - b) <= eps;

// 어두운 차(가운데 centre에서 half씩, 지붕 roof m)와, 그림마다 달라지는 배경의 줄무늬
function picture(n, {centre, half, roof}) {
  const pixels = new Uint8ClampedArray(4 * CROP.width * CROP.height);
  for (let j = 0; j < CROP.height; j++) {
    for (let i = 0; i < CROP.width; i++) {
      const right = CROP.left + (i + 0.5) / CROP.width * (CROP.right - CROP.left), up = CROP.top - (j + 0.5) / CROP.height * (CROP.top - CROP.bottom);
      const car = Math.abs(right - centre) < half && up < roof && up > 0;
      const value = car ? 40 : 130 + 60 * Math.sin(7 * right + 5 * up + 2.4 * n);
      pixels.set([value, value, value, 255], 4 * (j * CROP.width + i));
    }
  }
  return pixels;
}

function follow(shape, car, {from = 0, seconds = 4, x = 15, y = 0, speed = 15} = {}) {
  for (let i = 0; i <= seconds * 10; i++) shape.next(from + i * 0.1, picture(i, car), {x, y}, speed);
  return from + seconds;
}

{
  const shape = new LeadShape(), car = {centre: 0.1, half: 1, roof: 1.7};
  check(shape.half === 0.9 && shape.roof === 1.5 && shape.centre === 0, "an ordinary car until known");
  const t = follow(shape, car);
  check(near(shape.centre, 0.1, 0.05) && near(shape.half, 1, 0.05) && near(shape.roof, 1.7, 0.06),
        `found (${shape.centre.toFixed(2)}, ${shape.half.toFixed(2)}, ${shape.roof.toFixed(2)})`);
  follow(shape, {centre: 0, half: 0.8, roof: 1.4}, {from: t + 0.1, seconds: 3, speed: 0});
  check(near(shape.half, 1, 0.05) && near(shape.roof, 1.7, 0.06), "nothing is learned at a standstill");
  shape.next(t + 3.2, picture(0, car), {x: 30, y: 0}, 15);
  check(shape.half === 0.9 && shape.roof === 1.5, "another car starts over");
}

if (failures) throw new Error(`${failures} failed`);
say("all passed");
