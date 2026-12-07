// 모델 파일 하나를 고르는 카드(조향 탭의 주행 모델과 학습 토크 모델). 파일마다 한 줄 버튼(이름, 작은 설명, 배지)이고,
// 다른 줄을 누르면 묻고 POST {model: 이름}을 보낸 뒤 응답(새 상태)을 그린다. 상태는 2초마다 읽는다. 카드마다 다른 것:
//   url, after          상태를 읽고 고른 것을 보내는 곳, 파라미터 탭에서 놓일 자리(param_view의 extras)
//   section, about      섹션 제목과 카드 아래의 긴 안내
//   noModels            설치된 모델이 없을 때의 안내
//   question(file)      확인 창의 질문, effect는 그 마지막 줄(바꾸면 생기는 일)
//   fileName(name)      줄과 문구에 쓰는 파일 이름
//   models(s)           [{name, meta}] 줄 목록(meta는 이름 옆 작은 글씨, 없으면 "")
//   tags(s, name)       줄의 배지([글자, 톤] 목록, 공용 문구 model_picker.switching·default)
//   using(s)            지금 쓰는 모델 이름(확인 창에 쓴다), 없으면 ""
//   pressable(s, name)  누르면 고르는가(고른 것을 다시 누르는 것은 보통 할 일이 없다)
//   blocked(s)          참이면 줄을 다 막는다(결합 중, 이유는 notes가 쓴다)
//   badges(s), notes(s) 카드 머리의 배지와 목록 아래의 안내
//   onState(s)          상태를 받을 때마다(학습 토크 모델은 런타임 사실을 넘긴다)
import {t} from "./i18n.js";
import {api, badges, el, helpText, note, pollingCard, section, syncRows} from "./ui.js";

const INTERVAL_MS = 2000;

export function modelPickerCard(spec) {
  const list = el("div.nn-models");
  const about = helpText(spec.about, "card-note");  // 한 번 만들어 펼친 상태가 폴링에 접히지 않게
  const rows = new Map();  // 이름 -> {element(버튼), meta, tags}(ui.js syncRows)
  let latest = null;

  const choose = name => {
    if (!spec.pressable(latest, name)) return;
    const using = spec.using(latest);
    card.run({
      confirm: [spec.question(spec.fileName(name)),
                using ? t("model_picker.confirm_now", {model: spec.fileName(using)}) : null, "", spec.effect],
      call: () => api.post(spec.url, {model: name}),
      done: () => t("model_picker.selected", {model: spec.fileName(name)}),
      failed: error => t("model_picker.select_failed", {error}),
    });
  };

  const makeRow = name => {
    const meta = el("small.nn-model-meta");
    const tags = el("span.badge-row");
    return {meta, tags, element: el("button.nn-model", {type: "button", onclick: () => choose(name)},
                                    el("code.nn-model-name", {text: spec.fileName(name)}), meta, tags)};
  };

  const render = (s, busy) => {
    latest = s;
    spec.onState?.(s);
    const models = spec.models(s);
    syncRows(list, rows, models.map(model => model.name), makeRow);
    for (const model of models) {
      const row = rows.get(model.name);
      row.element.setAttribute("aria-pressed", String(s.selected === model.name));
      row.element.disabled = busy || spec.blocked(s);
      row.meta.textContent = model.meta;
      row.meta.hidden = !model.meta;
      row.tags.replaceChildren(...badges(spec.tags(s, model.name)));
    }
    return {badges: spec.badges(s), children: [models.length ? list : note(spec.noModels), spec.notes(s), about]};
  };
  const card = pollingCard(t("model_picker.card"), {url: spec.url, intervalMs: INTERVAL_MS, render});
  return {card, element: section(spec.section, [card.element]), after: spec.after, start: card.start, stop: card.stop};
}
