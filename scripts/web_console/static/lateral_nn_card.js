// 조향 탭의 학습 토크 모델 카드(docs/lateral-nn.md). 모델은 한 차종의 주행으로 학습한 것이라 그 차의 것을 고른다.
// models/lateral_nn/의 파일 이름, 고른 것, controlsd가 실제로 쓰는 것을 2초마다 읽는다. 다른 파일을 누르면 고르기
// 파일을 바꾸고, controlsd가 재시작 없이 1초 안에 읽어 바꾼다. 학습 피드포워드 스위치(nn_feedforward)가 꺼져 있으면
// 모델은 읽혀도 쓰이지 않는다.
import {codeText, t} from "./i18n.js";
import {modelPickerCard} from "./model_picker.js";
import {onParamsChanged, updateRuntime, valueOf} from "./param_state.js";
import {note} from "./ui.js";

const fileName = name => (name ? `${name}.json` : "–");

export function createLateralNnCard() {
  const picker = modelPickerCard({
    url: "/api/lateral_nn",
    after: "torque_controller",
    section: t("lateral_nn.section"),
    about: t("lateral_nn.about"),
    noModels: t("lateral_nn.no_models"),
    question: model => t("lateral_nn.confirm", {model}),
    effect: t("lateral_nn.confirm_car"),
    fileName,
    models: s => s.models.map(name => ({name, meta: ""})),
    // s.controlsd: controlsd가 돌지 않으면 null
    tags: (s, name) => {
      const status = s.controlsd;
      const loaded = status?.loaded === name;
      return [
        loaded ? [t("common.in_use"), "good"] : null,
        s.selected !== name || loaded ? null
          : !status ? [t("lateral_nn.chosen"), "accent"]
          : status.selected === name && status.error ? [t("lateral_nn.refused_badge"), "bad"]
          : [t("model_picker.switching"), "accent"],
        s.default === name ? [t("model_picker.default"), "muted"] : null,
      ];
    },
    using: s => s.controlsd?.loaded || "",
    pressable: (s, name) => name !== s.selected,
    blocked: () => false,
    badges: s => [!s.controlsd ? [t("lateral_nn.no_status"), "bad"]
      : s.controlsd.loaded ? [t("lateral_nn.using", {model: fileName(s.controlsd.loaded)}), "good"]
      : [t("lateral_nn.none_loaded"), "warn"]],
    notes: s => {
      const status = s.controlsd;
      // controlsd의 거부 이유는 "<이름>: <이유>"다. 이름은 앞에서 따로 쓴다.
      const reason = status?.error ? status.error.replace(`${status.selected}: `, "") : "";
      return [
        s.selection_error ? note(codeText("lateral_nn.selection_error", s.selection_error), "warn") : null,
        reason ? note(t("lateral_nn.refused", {model: fileName(status.selected), error: reason,
                                               kept: status.loaded ? fileName(status.loaded) : t("lateral_nn.none")}), "warn")
          : null,
        valueOf("steering", "nn_feedforward") === false ? note(t("lateral_nn.switch_off"), "ignored") : null,
      ];
    },
    onState: s => updateRuntime(s.runtime),
  });
  // 학습 피드포워드 스위치가 바뀌면 안내를 다시 고른다
  onParamsChanged(() => picker.card.refresh());
  return picker;
}
