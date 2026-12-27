// 페이지의 설정 스냅샷(scripts/web_console/static/param_state.js): 값만 바뀌었으면 받아들이고, 페이지를 연 뒤 새 버전이
// 떴으면 그 답을 쓰지 않고 알린다(isOutdated). 브라우저의 전역은 흉내 낸다. check_web_console.py가 jsc(macOS)나 node가
// 있으면 이 파일을 돌린다.
const say = globalThis.print ?? console.log;
let failures = 0;
const check = (ok, what) => {
  if (!ok) failures++;
  say(`${ok ? "ok  " : "FAIL"} ${what}`);
};

// /api/params의 답. params는 조향 설정의 이름과 값이고, 그 이름마다 기본값과 메타데이터가 있다
function answerOf(params, {fallback = 1, max = 5} = {}) {
  const each = make => ({steering: Object.fromEntries(Object.keys(params).map(key => [key, make()]))});
  return {
    groups: {steering: {sections: ["basics"], reader: "controlsd"}}, vehicle_tab: {sections: [], learners: {}},
    params: {steering: params}, defaults: each(() => fallback), metadata: each(() => ({section: "basics", max})),
    paths: {steering: "params/steering.json"},
  };
}

let answer = answerOf({kp: 1, ki: 2});
const browser = {
  window: {location: {search: ""}, setTimeout: () => 0, clearTimeout: () => {}},
  document: {documentElement: {}},
  navigator: {languages: ["ko"]},
  console: {warn: () => {}},  // 문구 묶음이 비어 있어 t()는 키를 그대로 낸다
  URLSearchParams: class { get() { return null; } },
  AbortController: class {},
  fetch: async (url, {method, body} = {}) => ({ok: true, json: async () => {
    if (method === "PATCH") return {params: JSON.parse(body).values, reader_running: true};
    return url === "/api/params" ? structuredClone(answer) : {};
  }}),
};
for (const [name, value] of Object.entries(browser)) {
  Object.defineProperty(globalThis, name, {value, configurable: true});
}
const {isOutdated, loadParams, metaFor, onParamsChanged, params, reloadValues, saveParam, valueOf} =
  await import("../scripts/web_console/static/param_state.js");

await loadParams();
check(!isOutdated() && metaFor("steering", "kp").label === "param.steering.kp.label", "the page opens");

// 같은 버전: 다른 기기에서 바꾼 값. 설치하는 동안에는 옛 프로세스가 새 기본값을 낸다
{
  const heard = [];
  onParamsChanged(group => heard.push(group));
  answer = answerOf({kp: 1.5, ki: 2}, {fallback: 3});
  await reloadValues();
  check(!isOutdated() && valueOf("steering", "kp") === 1.5 && heard.join() === "steering",
        "a value changed elsewhere is taken over");
  await loadParams();
  check(!isOutdated() && valueOf("steering", "kp") === 1.5, "reading everything again on the same version");
}

// 새 버전: 페이지는 닫힐 때까지 제 설정 그대로다(모르는 항목이 섞이면 탭을 만들다 멈춘다)
for (const [what, next] of [["a new setting", answerOf({kp: 1, ki: 2, law: 0})],
                            ["a setting that is gone", answerOf({kp: 1})],
                            ["another range", answerOf({kp: 1, ki: 2}, {max: 9})]]) {
  for (const [when, read] of [["showing a tab", reloadValues], ["the reload button", loadParams]]) {
    answer = next;
    await read();
    const kept = Object.keys(params().params.steering).join() === "kp,ki" && metaFor("steering", "ki").max === 5;
    check(isOutdated() && kept, `${what} is noticed when ${when} reads the settings, and not mixed in`);
    answer = answerOf({kp: 1, ki: 2});
    await read();
    check(!isOutdated(), "  and the old version again");
  }
}

// 저장과 겹친 읽기는 새 버전의 것이어도 버린다
{
  answer = answerOf({kp: 1, ki: 2, law: 0});
  await Promise.all([reloadValues(), saveParam("steering", "kp", 2)]);
  check(!isOutdated() && valueOf("steering", "kp") === 2, "a save in between wins");
}

if (failures) throw new Error(`${failures} failed`);
say("all passed");
