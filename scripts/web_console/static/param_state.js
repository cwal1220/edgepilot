// 파라미터 상태: /api/params 스냅샷(그룹·차량 특성 탭 구성, 현재값, 기본값, 항목 메타데이터, 안내가 보는 런타임
// 사실; 런타임 사실은 폴링 응답으로 갱신한다)과 값 바꾸기. 파라미터 탭과 차량 특성 탭이 같이 쓴다. 서버는 구조(섹션 id, 단위, 범위)만 내고, 이름·안내·설명은
// 읽을 때 고른 언어의 문구로 채운다(group.*, vehicle.*, param.<그룹>.<키>.*, unit.*, caution.*, unused.*, role.*,
// toggle.*).
import {codeText, has, t} from "./i18n.js";
import {api} from "./ui.js";

let snapshot = null;
// 값이 저장될 때마다 부르는 함수들(다른 항목의 값에 따라 바뀌는 안내를 다시 고른다). 화면은 스냅샷을 다시 읽을 때
// 새로 만들어지므로 그때 비운다.
let changeListeners = new Set();
// 저장 요청: 도는 수와, 시작하고 끝날 때마다 하나씩 느는 수(reloadValues가 읽는 사이의 저장을 알아챈다)
let savesRunning = 0;
let saveEvents = 0;

const optional = key => (has(key) ? t(key) : "");

// 단위: 언어마다 다르게 쓰는 것만 문구가 있다(unit.s = 초/s). 나머지는 기호 그대로.
const unitText = unit => (unit ? codeText("unit", unit) : "");

export const sectionName = id => t(`section.${id}`);

// 항목 하나의 글자: 이름, 설명, 줄이거나 끄면·키우거나 켜면, 자동 학습 중의 쓰임(learned), 주의(caution). 이름을
// 붙인 켜고 끄기(labels = [켜면, 끄면], 예: 자동 학습·수동)는 버튼 묶음으로 고르고, choices = [{value, label}]가
// true·false마다 있다(toggle.<이름>).
function describe(group, key, meta) {
  const base = `param.${group}.${key}`;
  return {
    ...meta,
    unit: unitText(meta.unit),
    label: t(`${base}.label`),
    description: t(`${base}.description`),
    increase: t(`${base}.increase`),
    decrease: t(`${base}.decrease`),
    choices: meta.labels ? meta.labels.map((name, index) => ({value: index === 0, label: t(`toggle.${name}`)})) : undefined,
    learned_role: meta.learned ? t(`${base}.learned_role`) : "",
    caution: meta.caution ? t(`caution.${meta.caution}`) : "",
    unused: (meta.unused || []).map(condition => ({...condition, text: t(`unused.${condition.text}`)})),
    role: (meta.role || []).map(condition => ({...condition, text: t(`role.${condition.text}`)})),
  };
}

export async function loadParams() {
  const next = await api.get("/api/params");
  for (const [id, group] of Object.entries(next.groups)) {
    group.label = t(`group.${id}.label`);
    group.note = optional(`group.${id}.note`);
  }
  next.vehicle_tab.label = t("vehicle.label");
  next.vehicle_tab.note = t("vehicle.note");
  for (const [group, items] of Object.entries(next.metadata)) {
    for (const [key, meta] of Object.entries(items)) items[key] = describe(group, key, meta);
  }
  snapshot = next;
  changeListeners = new Set();
  return snapshot;
}

// 파일의 값만 다시 읽는다(구성·메타데이터는 그대로). 이 페이지 밖에서 바뀐 값이 있다: HUD 상태 알약을 길게 눌러
// 바꾼 녹화 켜고 끄기, 다른 기기의 웹 콘솔. 바뀐 그룹마다 listener를 불러 항목 카드가 다시 그린다.
// 읽는 동안 저장이 하나라도 있었으면(시작했거나 끝났으면) 읽은 값을 버린다: 저장보다 먼저 읽힌 응답이 늦게 오면 방금
// 저장한 값을 옛 값으로 덮는다(탭으로 돌아온 폰이 Wi-Fi를 다시 잡는 동안 스위치를 누른 경우).
export async function reloadValues() {
  const before = saveEvents;
  const next = await api.get("/api/params");
  if (savesRunning || saveEvents !== before) return;
  for (const [group, values] of Object.entries(next.params)) {
    if (JSON.stringify(values) === JSON.stringify(snapshot.params[group])) continue;
    snapshot.params[group] = values;
    notifyChanged(group, null);
  }
}

// 저장된 값이 바뀔 때(이 페이지에서 저장했거나 다시 읽은 값이 달랐을 때)와 런타임 사실이 바뀔 때 listener를 부른다.
export function onParamsChanged(listener) {
  changeListeners.add(listener);
}

function notifyChanged(group, key) {
  for (const listener of changeListeners) listener(group, key);
}

// 폴링 응답에 실려 온 런타임 사실(GET /api/learners·/api/lateral_nn의 runtime). 바뀌었으면 안내를 다시 고른다:
// 페이지를 연 뒤에 controlsd가 학습한 토크 모델을 읽거나 내려놓아도 흐림 안내가 따라온다.
export function updateRuntime(runtime) {
  if (JSON.stringify(runtime) === JSON.stringify(snapshot.runtime)) return;
  snapshot.runtime = runtime;
  notifyChanged("runtime", null);
}

// 조건(param_metadata.when)이 참인가: 그 항목의 값(group "runtime"이면 서버가 알린 런타임 사실, 모르면 null)이
// value와 같고, also가 있으면 그것도 참이어야 한다. 조건의 항목은 늘 있다(check_web_console.py가 지킨다).
function holds(condition, group) {
  const value = condition.group === "runtime" ? snapshot.runtime[condition.key]
    : snapshot.params[condition.group || group][condition.key];
  return value === condition.value && (!condition.also || holds(condition.also, group));
}

// 항목 하나에 지금 해당하는 안내: 다른 항목 때문에 쓰이지 않으면 unused, 쓰임이 바뀌면 role(각각 문구 목록).
export function conditionNotes(group, key) {
  const meta = metaFor(group, key);
  return {
    unused: meta.unused.filter(condition => holds(condition, group)).map(condition => condition.text),
    role: meta.role.filter(condition => holds(condition, group)).map(condition => condition.text),
  };
}

export function params() {
  return snapshot;
}

// 항목의 메타데이터. 런타임 파일의 키는 기본값(params.defaults/)에 맞춰지고(ParamStore) 저장소의 기본값은 모두
// 메타데이터가 있다(check_web_console.py).
export function metaFor(group, key) {
  return snapshot.metadata[group][key];
}

export function valueOf(group, key) {
  return snapshot.params[group][key];
}

export function defaultOf(group, key) {
  return snapshot.defaults[group][key];
}

export function isModified(group, key) {
  return JSON.stringify(defaultOf(group, key)) !== JSON.stringify(valueOf(group, key));
}

// step의 소수 자릿수(가장 작은 step은 0.005라 지수 표기가 아니다)
function decimals(step) {
  const text = String(step);
  return text.includes(".") ? text.split(".")[1].length : 0;
}

// 범위 안으로 자르고 step의 자릿수(minDigits가 더 크면 그 자릿수)로 반올림
export function clampToMeta(value, meta, minDigits = 0) {
  return Number(Math.min(meta.max, Math.max(meta.min, value)).toFixed(Math.max(decimals(meta.step), minDigits)));
}

// 값 하나를 저장하고 스냅샷의 그 값을 갱신한다. {applied, readerRunning}을 돌려주고, 실패하면 예외를 던진다. 읽는
// 프로세스는 파일을 스스로 다시 읽는다(controlsd는 1초 안). 응답의 다른 값은 쓰지 않는다: 다른 카드의 저장 응답이 순서가
// 바뀌어 오면 그 카드의 새 값을 옛 값으로 덮는다.
export async function saveParam(group, key, value) {
  savesRunning += 1;
  saveEvents += 1;
  let update;
  try {
    update = await api.patch(`/api/params/${group}`, {values: {[key]: value}});
  } finally {
    savesRunning -= 1;
    saveEvents += 1;
  }
  snapshot.params[group][key] = update.params[key];
  notifyChanged(group, key);
  return {applied: update.params[key], readerRunning: update.reader_running};
}
