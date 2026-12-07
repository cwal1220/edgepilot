// 조향 탭의 주행 모델 카드(scripts/web_console/driving_models.py). models/의 axmodel 파일, 고른 것, 매니저가 modeld에
// 준 것을 2초마다 읽는다. 다른 파일을 누르면 고르기 파일을 바꾸고, 매니저가 1초 안에 modeld만 새 모델로 다시 띄운다(몇
// 초 동안 모델 출력이 없다). 결합 중이면 서버가 받지 않고 버튼도 막아 둔다(해제 상태면 주행 중에도 바꾼다).
import {codeText, t} from "./i18n.js";
import {modelPickerCard} from "./model_picker.js";
import {note} from "./ui.js";

const fileName = name => (name ? `${name}.axmodel` : "–");
// 매니저가 modeld에 준 경로(models/<이름>.axmodel)의 이름, 다른 경로(시험용 EDGEPILOT_MODEL)면 경로 그대로
const nameOf = path => {
  const match = /^models\/(.+)\.axmodel$/.exec(path || "");
  return match ? match[1] : path || "";
};
// 지금 modeld가 쓰는 모델 이름(매니저가 돌지 않으면 s.manager가 null), 없으면 ""
const usingOf = s => (s.manager && s.modeld_running ? nameOf(s.manager.model) : "");
const overridden = s => s.manager && (s.manager.source === "env" || s.manager.source === "argument");
const failedOn = (s, name) => s.manager?.error === "failed" && s.manager.selected === name;

export function createDrivingModelCard() {
  return modelPickerCard({
    url: "/api/driving_model",
    after: "path_mode",
    section: t("driving_model.section"),
    about: t("driving_model.about"),
    noModels: t("driving_model.no_models"),
    question: model => t("driving_model.confirm", {model}),
    effect: t("driving_model.confirm_restart"),
    fileName,
    models: s => s.models.map(model => ({name: model.name, meta: t("driving_model.meta", {
      sha: model.sha256.slice(0, 8), mb: (model.bytes / 1e6).toFixed(1)})})),
    tags: (s, name) => {
      const using = usingOf(s);
      return [
        using === name ? [t("common.in_use"), "good"] : null,
        failedOn(s, name) ? [t("driving_model.failed_badge"), "bad"]
          : s.selected === name && using !== name && !overridden(s) ? [t("model_picker.switching"), "accent"] : null,
        s.default === name ? [t("model_picker.default"), "muted"] : null,
      ];
    },
    using: s => (s.manager ? nameOf(s.manager.model) : ""),
    // 고른 모델을 다시 누르는 것은 그 모델이 실패해 기본 모델로 돌아갔을 때뿐이다(고르기 파일을 다시 써서 매니저가 다시
    // 시도한다)
    pressable: (s, name) => name !== s.selected || failedOn(s, name),
    blocked: s => Boolean(s.blocker),
    badges: s => [!s.manager ? [t("driving_model.no_manager"), "bad"]
      : !s.modeld_running ? [t("driving_model.modeld_stopped"), "warn"]
      : [t("driving_model.using", {model: fileName(nameOf(s.manager.model))}), "good"]],
    notes: s => {
      const manager = s.manager;
      return [
        s.blocker ? note(codeText("driving_model.blocked", s.blocker), "warn") : null,
        overridden(s) ? note(t("driving_model.overridden", {model: manager.model}), "warn") : null,
        manager?.error === "missing" ? note(t("driving_model.missing", {model: fileName(manager.selected)}), "warn") : null,
        manager?.error === "failed"
          ? note(t("driving_model.fell_back", {model: fileName(manager.selected), fallback: fileName(s.default)}), "bad")
          : null,
        s.selection_error && s.selection_error !== "none"
          ? note(codeText("driving_model.selection_error", s.selection_error), "warn") : null,
      ];
    },
  });
}
