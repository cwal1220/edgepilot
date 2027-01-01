// BEV 스트림(scripts/web_console/static/bev_data.js BevStream): 페이지를 연 채 보드가 다시 켜지면 지난 부팅의 모델을 버린다.
// 브라우저의 전역은 흉내 낸다. check_web_console.py가 jsc(macOS)나 node가 있으면 이 파일을 돌린다.
const say = globalThis.print ?? console.log;
let failures = 0;
const check = (ok, what) => {
  if (!ok) failures++;
  say(`${ok ? "ok  " : "FAIL"} ${what}`);
};

const browser = {
  window: {location: {search: ""}, setTimeout: () => 0, clearTimeout: () => {}},
  document: {documentElement: {}},
  navigator: {languages: ["ko"]},
  console: {warn: () => {}},  // 문구 묶음이 비어 있어 t()는 키를 그대로 낸다
  performance: {now: () => 0},
  URLSearchParams: class { get() { return null; } },
  fetch: async () => ({ok: true, json: async () => ({})}),
};
for (const [name, value] of Object.entries(browser)) {
  Object.defineProperty(globalThis, name, {value, configurable: true});
}
const {BevStream, modelRelative} = await import("../scripts/web_console/static/bev_data.js");

const S = 1_000_000_000n, NOTHING = new Uint8Array(0);
let shown = null, said = null;
const stream = new BevStream({onScene: (scene) => { shown = scene; }, onStatus: (status) => { said = status; }});
stream.layout = {model: {size: 1}, control: {size: 1}};
stream.model = {stamp: 1000n * S, valid: false};

stream.frame(NOTHING, NOTHING, 1000n * S + S / 10n);
check(!shown.stale && said.text.startsWith("bev.model_rate"), "a frame without a new model keeps the last one");
stream.frame(NOTHING, NOTHING, 1010n * S);
check(shown.stale && said.text.startsWith("bev.model_stalled"), "until it is old");
stream.frame(NOTHING, NOTHING, 5n * S);
check(stream.model === null && shown.camera === null && said.text.startsWith("bev.no_model"), "a reboot drops the last boot's model");

// 모델은 자차 속도도 짐작한다: 앞차와 자차를 둘 다 10 % 빠르게 보아도 상대 속도는 휠 속도로 -2 m/s다
check(Math.abs(modelRelative(19.8, 22, 20) + 2) < 1e-6, "the model's lead speed is compared with the model's own ego speed");
check(modelRelative(0, 22, 20) === -20, "a standing lead comes at the wheel speed");
check(modelRelative(18, NaN, 20) === -2 && modelRelative(1, 0, 2) === -1, "without a plan speed it is compared with the wheel speed");

if (failures) throw new Error(`${failures} failed`);
say("all passed");
