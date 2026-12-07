// BEV 탭 옆 열의 두 카드: 정차 중 출발 알림의 판단 근거와 앞차의 거리·상대 속도의 시간 변화. bev.js가 프레임마다
// draw(scene)를 부른다. 카드 머리와 배지는 BEV 화면의 칸처럼 영어 대문자 약어(DEPART, LEAD, TTC, GREEN …)이고 나머지
// 글은 번역한다. 색은 createBev가 넘긴 HUD 색 CSS 변수(--hud-<이름>)다.
import {DEPARTURE_ALERT, GAS_PRESS_HORIZON, HISTORY_S, LEAD_HISTORY_S} from "./bev_data.js";
import {clamp} from "./bev_math.js";
import {t} from "./i18n.js";
import {recall, remember} from "./storage.js";
import {DASH, el, fitRange, sparkline} from "./ui.js";

// departure_alert.cc: 0.1 m/s 이하면 정차로 보고 0.5를 넘어야 움직인 것으로 본다. 2 s 가속 페달 확률은
// 0.3에서 알림을 내고, 10 s 시점의 계획은 ±5 m 안에서 대기(arm)하고 10 m를 넘으면 알림을 낸다
const DEPART = {stopped: 0.1, moving: 0.5, gas: 0.3, open: 10, arm: 5, planMax: 20};
// 앞차 카드: 최근 LEAD_HISTORY_S 동안의 앞차 거리와 상대 속도(bev_data.js가 보관한다). 속도 차트는 적어도
// ±minScale km/h, 거리 차트는 적어도 minSpan m 높이다. 충돌까지 시간은 ttc s 아래에서 보이고, warn 아래는
// 호박색, alarm 아래는 빨간색이다. 비전 크루즈는 앞차 트랙을 쓰고(controls_tick observe_cruise_lead) 출발
// 알림은 모델의 앞차를 그대로 쓴다.
const LEAD_CARD = {minScale: 10, minSpan: 10, ttc: 10, warn: 6, alarm: 3, inset: 2 / 60};  // inset: 차트 위아래 여백
// 차트별 선: 선 이름(CSS 클래스) -> 앞차 카드 행 필드
const LEAD_CHARTS = {distance: {model: "x", trend: "level", fused: "fx"}, speed: {model: "v", flow: "flow", trend: "trend", fused: "fv"}};
// 앞차 카드의 접힘, 이 브라우저에만 기억한다
const LEAD_FOLD_KEY = "edgepilot.bev.leadCardFolded";

function setText(node, text) {
  if (node.textContent !== text) node.textContent = text;
}

function setBadge(badge, text, tone) {
  setText(badge, text);
  const className = `bev-badge ${tone}`.trim();
  if (badge.className !== className) badge.className = className;
}

// 상대 속도(m/s)를 LEAD 칩과 카드가 보여 주는 대로 부호 있는 km/h로.
export function kph(v) {
  const k = Math.round(v * 3.6);
  return `${k > 0 ? "+" : k < 0 ? "−" : ""}${Math.abs(k)} km/h`;
}

// 충돌까지 시간이 LEAD_CARD.ttc s 아래면 {text, tone}, 아니면 null. tone은 배지의 클래스로 LEAD_CARD.alarm s 아래는
// "alarm", LEAD_CARD.warn s 아래는 "warn"이다.
export function ttcLabel(ttc) {
  return ttc < LEAD_CARD.ttc
    ? {text: `TTC ${ttc.toFixed(1)} s`, tone: ttc < LEAD_CARD.alarm ? "alarm" : ttc < LEAD_CARD.warn ? "warn" : ""}
    : null;
}

// -- 정차: 출발 알림의 판단 근거 --------------------------------------------------------------------
// D에서 정차해 있는 동안과 알림이 떠 있는 동안 보이는 카드: 2 s 가속 페달 확률과 알림을 내는 0.3, 최근
// HISTORY_S 동안의 두 입력, 그리고 10 s 시점 계획의 x와 녹색 신호 알림을 대기시키는 구간(1.5 s
// 동안 ±5 m), 알림을 내는 10 m.
export function departureCard(parent) {
  const card = parent.appendChild(el("div.bev-card", {hidden: true}));
  const head = card.appendChild(el("div.bev-card-head"));
  head.appendChild(el("b", {text: "DEPART"}));
  const badge = head.appendChild(el("span.bev-badge"));
  const row = (title, mark, zone = 0) => {
    const line = card.appendChild(el("div.bev-row")), meter = el("div.bev-meter");
    if (zone) meter.appendChild(el("i.zone")).style.width = `${zone}%`;
    const fill = meter.appendChild(el("i.fill"));
    meter.appendChild(el("i.mark")).style.left = `${mark}%`;
    const value = el("em");
    line.append(el("span", {text: title}), meter, value);
    return {fill, value};
  };
  const gasRow = row(t("bev.depart_gas"), DEPART.gas * 100);
  // 두 입력을 제 끝값(확률 1, DEPART.planMax m)에 대한 비율로 한 차트에, 알림을 내는 가속 페달 확률을 기준선으로
  const chart = sparkline({className: "bev-spark", height: 30, series: ["plan", "gas"], levels: ["limit"]});
  card.appendChild(chart.element);
  const planRow = row(t("bev.depart_plan"), DEPART.open / DEPART.planMax * 100, DEPART.arm / DEPART.planMax * 100);
  const foot = card.appendChild(el("div.bev-card-foot"));
  for (const [title, color] of [[t("bev.depart_gas"), "var(--hud-green)"], [t("bev.depart_plan"), "var(--muted)"],
                                [`${HISTORY_S} s`, null]]) {
    const item = foot.appendChild(el("span", {text: title}));
    if (color) item.insertBefore(el("i"), item.firstChild).style.background = color;
  }

  const draw = (scene) => {
    const departure = scene.departure, speed = scene.speedKph / 3.6;
    const standing = departure.drive && Number.isFinite(speed) && speed <= (card.hidden ? DEPART.stopped : DEPART.moving);
    card.hidden = !(standing || departure.alert !== DEPARTURE_ALERT.none);
    if (card.hidden) return;
    setBadge(badge, ...(departure.alert === DEPARTURE_ALERT.greenLight ? ["GREEN", "go"]
      : departure.alert === DEPARTURE_ALERT.leadDeparted ? ["LEAD GO", "go"]
      : departure.armed ? ["ARMED", "armed"] : ["WAIT", ""]));
    const gas = departure.gas.length > GAS_PRESS_HORIZON ? departure.gas[GAS_PRESS_HORIZON] : NaN, plan = departure.plan10;
    meter(gasRow, gas, 1, gas >= DEPART.gas, Number.isFinite(gas) ? gas.toFixed(2) : DASH);
    meter(planRow, plan, DEPART.planMax, plan > DEPART.open, Number.isFinite(plan) ? `${plan.toFixed(1)} m` : DASH);
    // 모델이 값을 못 낸 프레임(NaN)에서는 선을 끊는다(history 행: [시각 s, 2 s 가속 페달 확률, 10 s 계획 거리 m])
    const history = departure.history, end = history.length ? history[history.length - 1][0] : 0;
    chart.draw({x: [end - HISTORY_S, end], y: [0, 1], at: {limit: DEPART.gas}, data: {
      gas: history.map(([time, gas]) => [time, gas]),
      plan: history.map(([time, , plan10]) => [time, plan10 / DEPART.planMax]),
    }});
  };
  return {element: card, draw};
}

// 출발 카드의 미터 행: full 대비 value, 알림을 낼 때 초록으로 채운다.
function meter(row, value, full, go, text) {
  row.fill.style.width = `${(Number.isFinite(value) ? clamp(value / full, 0, 1) : 0) * 100}%`;
  row.fill.classList.toggle("go", go);
  setText(row.value, text);
}

// -- 앞차가 있을 때: 거리와 상대 속도의 시간 변화 --------------------------------------------------------
// 최근 LEAD_HISTORY_S 안에 앞차가 보였던 동안(그리고 앞차 레이어가 켜져 있을 때) 보이는 카드: 앞차 트랙(초록:
// 모델 거리와 광류를 융합), 모델 자체 거리와 상대 속도(회색), 광류 상대 속도(청록)와 모델 거리의 추세(호박색
// 점선: ±2 s에 걸친 직선이라 2 s 전에서 끝난다)를 값과 시간 변화로 보인다. 배지는 충돌까지 시간이다. 머리를
// 누르면 차트를 접고, 그때마다 onFold()를 부른다(펼친 차트는 다시 그려야 한다).
export function leadCard(parent, onFold) {
  const card = parent.appendChild(el("div.bev-card", {hidden: true}));
  const head = card.appendChild(el("div.bev-card-head"));
  const fold = head.appendChild(el("button", {type: "button", text: "LEAD"}));
  const setFolded = (folded) => {
    card.classList.toggle("collapsed", folded);
    fold.setAttribute("aria-expanded", String(!folded));
  };
  setFolded(recall(LEAD_FOLD_KEY) === "1");
  fold.addEventListener("click", () => {
    const folded = !card.classList.contains("collapsed");
    setFolded(folded);
    remember(LEAD_FOLD_KEY, folded ? "1" : "0");
    onFold();
  });
  const ttcBadge = head.appendChild(el("span.bev-badge"));
  const value = (title, color) => {
    const line = card.appendChild(el("div.bev-value"));
    line.appendChild(el("i")).style.background = color;
    line.appendChild(el("span", {text: title}));
    return line.appendChild(el("em"));
  };
  const values = {fused: value(t("bev.lead_track"), "var(--hud-green)"),
                  model: value(t("bev.lead_model"), "var(--hud-gray)"),
                  flow: value(t("bev.lead_flow"), "var(--hud-cyan)"),
                  trend: value(t("bev.lead_trend"), "var(--hud-amber)")};
  // 위의 값들이 색의 이름을 알려 주므로 차트에는 범례가 필요 없다
  const chart = (title, lines, levels) => {
    const box = card.appendChild(el("div.bev-chart"));
    box.appendChild(el("div.bev-chart-title", {text: title}));
    const plot = sparkline({className: "bev-spark tall", height: 60, series: Object.keys(lines), levels, label: title});
    box.appendChild(plot.element);
    return plot;
  };
  const distanceChart = chart(t("bev.distance"), LEAD_CHARTS.distance, []);
  const speedChart = chart(t("bev.relative_speed"), LEAD_CHARTS.speed, ["zero"]);
  const scaleNote = card.appendChild(el("div.bev-card-foot")).appendChild(el("span"));

  // layerShown: 앞차 레이어가 켜져 있는가
  const draw = (scene, layerShown) => {
    const rows = scene.leads, lead = scene.lead;   // rows: 최근 LEAD_HISTORY_S
    card.hidden = !(layerShown && rows.some((row) => row.segment >= 0));
    if (card.hidden) return;
    // 가장 최근에 맞춘 추세(그 행에 앞차가 없으면 NaN)
    let fitted = rows.length - 1;
    while (fitted >= 0 && rows[fitted].trend === undefined) fitted--;
    const show = (em, v) => setText(em, Number.isFinite(v) ? kph(v) : DASH);
    show(values.fused, lead && lead.tracked ? lead.relative : NaN);
    show(values.model, lead ? lead.raw.relative : NaN);
    show(values.flow, lead && lead.flow ? lead.flow.relative : NaN);
    show(values.trend, fitted >= 0 ? rows[fitted].trend : NaN);
    const ttc = lead && ttcLabel(lead.ttc);
    setBadge(ttcBadge, ttc ? ttc.text : `TTC ${DASH}`, ttc ? ttc.tone : "");
    // 접었으면 차트와 눈금 줄이 숨어 있으니 그리지 않는다(펼치면 onFold가 다시 그리게 한다)
    if (card.classList.contains("collapsed")) return;
    // 차트마다 선 이름 -> 행 필드의 [[시각, 값 × unit]]. 값이 없는 행(NaN)에서 선이 끊긴다.
    const end = rows[rows.length - 1].t, x = [end - LEAD_HISTORY_S, end];
    const columns = (fields, unit = 1) => Object.fromEntries(Object.entries(fields).map(([name, key]) =>
      [name, rows.map((row) => [row.t, row[key] * unit])]));
    const flat = (data) => Object.values(data).flat().map(([, v]) => v);
    // 거리: 보이는 값의 최저에서 최고까지, 적어도 LEAD_CARD.minSpan m(위아래로 5%씩 더)
    const distance = columns(LEAD_CHARTS.distance);
    const near = fitRange(flat(distance), {minSpan: LEAD_CARD.minSpan, pad: 0.05});
    distanceChart.draw({x, y: near, data: distance, inset: LEAD_CARD.inset});
    // 상대 속도(km/h): 0이 가운데, 적어도 ±LEAD_CARD.minScale, 10 단위로
    const speed = columns(LEAD_CHARTS.speed, 3.6);
    const scale = fitRange(flat(speed), {symmetric: true, minSpan: 2 * LEAD_CARD.minScale, step: 10});
    speedChart.draw({x, y: scale, data: speed, at: {zero: 0}, inset: LEAD_CARD.inset});
    setText(scaleNote, t("bev.lead_scale", {low: near[0].toFixed(0), high: near[1].toFixed(0), scale: scale[1],
                                            seconds: LEAD_HISTORY_S}));
  };
  return {element: card, draw};
}
