// 조향 탭의 차선 변경 카드. 깜빡이와 핸들 밀기 없이 왼쪽·오른쪽 차선 변경을 명령한다(방향지시등은 obdd가 켠다).
// 제어 상태를 0.5초마다 읽어 지금 받을 수 있는지와 진행 중인 변경, obdd의 ELM327 링크를 보이고, 받지 않을 때는
// 버튼을 막고 이유를 쓴다. 명령에는 누를 때 본 상태의 보드 시각을 실어 늦게 도착하면 서버가 버리게 한다. 명령을
// 받을지는 controlsd가 다시 정한다(도로 경계 쪽이거나 회전 중이면 시작하지 않는다).
import {codeText, t} from "./i18n.js";
import {actionButton, api, helpText, pollingCard, runAction, section} from "./ui.js";

const SIDES = ["left", "right"];
const BLINKER_TONES = {ready: "good", none: "muted", absent: "muted"};

// obdd의 ELM327 링크, 또는 최근 게이트웨이 거절(0x22면 주행 중이라 거절한 것)
function blinkerBadge(blinker) {
  if (blinker.refused !== null) {
    const code = `0x${blinker.refused.toString(16).toUpperCase().padStart(2, "0")}`;
    return [t("lane_change.blinker.refused", {code}), "bad"];
  }
  return [t(`lane_change.blinker.${blinker.link}`), BLINKER_TONES[blinker.link] || "bad"];
}

export function createLaneChangeCard() {
  const about = helpText(t("lane_change.about"), "card-note");
  const buttons = Object.fromEntries(SIDES.map(side => {
    const button = actionButton({icon: side === "left" ? "←" : "→", onclick: () => request(side)});
    button.setContent(t(`lane_change.${side}`));
    return [side, button];
  }));
  let latest = null;  // 누를 때 본 상태(board_ns를 명령에 싣는다)
  const card = pollingCard(t("lane_change.card"), {
    url: "/api/lane_change", intervalMs: 500, actions: SIDES.map(side => buttons[side]),
    render: s => {
      latest = s;
      const reason = s.blocker ? codeText("lane_change.reason", s.blocker, {min_speed: s.min_speed_kph}) : "";
      for (const side of SIDES) {
        buttons[side].setContent(t(`lane_change.${side}`), reason);
        buttons[side].disabled = Boolean(s.blocker);
      }
      const state = s.state === "none" ? [t("lane_change.idle"), "muted"]
        : [t(`lane_change.${s.state}_${s.side}`), s.state === "changing" ? "accent" : "warn"];
      const badge = s.blocker === "control_stale" ? [t("lane_change.no_control"), "bad"] : state;
      return {badges: [badge, blinkerBadge(s.blinker)], children: [about]};
    },
  });

  const request = async side => {
    if (!latest) return;
    const seen = latest.board_ns;
    const result = await runAction({
      busy: on => {
        if (on) for (const name of SIDES) buttons[name].disabled = true;
      },
      call: () => api.post("/api/lane_change", {side, seen_ns: seen}),
      done: () => t(`lane_change.requested_${side}`),
      failed: error => t("lane_change.request_failed", {error}),
    });
    if (result) card.show(result);
  };
  return {element: section(t("lane_change.section"), [card.element]), after: "", start: card.start, stop: card.stop};
}
