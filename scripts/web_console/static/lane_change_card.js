// 조향 탭의 차선 변경 카드. 깜빡이와 핸들 밀기 없이 왼쪽·오른쪽 차선 변경을 명령한다(방향지시등은 obdd가 켠다).
// 제어 상태를 0.5초마다 읽어 지금 받을 수 있는지와 진행 중인 변경, obdd의 ELM327 링크를 보이고, 받지 않을 때는
// 버튼을 막고 이유를 쓴다. 명령에는 누를 때 본 상태의 보드 시각을 실어 늦게 도착하면 서버가 버리게 한다. 명령을
// 받을지는 controlsd가 다시 정한다(도로 경계 쪽이거나 회전 중이면 시작하지 않는다).
import {codeText, t} from "./i18n.js";
import {actionButton, api, helpText, pollingCard, section} from "./ui.js";

const SIDES = ["left", "right"];
// 쪽마다의 문구 키, 글자 그대로(check_web_console.py가 쓰이는 문구를 찾는다): 버튼, 요청을 보냈을 때, 변경 상태(서버
// lane_change.py status()의 state)
const TEXT = {
  left: {button: "lane_change.left", requested: "lane_change.requested_left", waiting: "lane_change.waiting_left",
         signalling: "lane_change.signalling_left", changing: "lane_change.changing_left"},
  right: {button: "lane_change.right", requested: "lane_change.requested_right", waiting: "lane_change.waiting_right",
          signalling: "lane_change.signalling_right", changing: "lane_change.changing_right"},
};
const BLINKER_TONES = {ready: "good", none: "muted", off: "muted", absent: "muted"};

// obdd의 ELM327 링크, 또는 최근 게이트웨이 거절(0x22면 주행 중이라 거절한 것)
function blinkerBadge(blinker) {
  if (blinker.refused !== null) {
    const code = `0x${blinker.refused.toString(16).toUpperCase().padStart(2, "0")}`;
    return [t("lane_change.blinker.refused", {code}), "bad"];
  }
  return [codeText("lane_change.blinker", blinker.link), BLINKER_TONES[blinker.link] || "bad"];
}

export function createLaneChangeCard() {
  const about = helpText(t("lane_change.about"), "card-note");
  const buttons = Object.fromEntries(SIDES.map(side => {
    const button = actionButton({icon: side === "left" ? "←" : "→", onclick: () => request(side)});
    button.setContent(t(TEXT[side].button));
    return [side, button];
  }));
  let latest = null;  // 누를 때 본 상태(board_ns를 명령에 싣는다)
  const card = pollingCard(t("lane_change.card"), {
    url: "/api/lane_change", intervalMs: 500, actions: SIDES.map(side => buttons[side]),
    render: (s, busy) => {
      latest = s;
      const reason = s.blocker ? codeText("lane_change.reason", s.blocker, {min_speed: s.min_speed_kph}) : "";
      for (const side of SIDES) {
        buttons[side].setContent(t(TEXT[side].button), reason);
        buttons[side].disabled = busy || Boolean(s.blocker);
      }
      const state = s.state === "none" ? [t("lane_change.idle"), "muted"]
        : [t(TEXT[s.side][s.state]), s.state === "changing" ? "accent" : "warn"];
      const badge = s.blocker === "control_stale" ? [t("lane_change.no_control"), "bad"] : state;
      return {badges: [badge, blinkerBadge(s.blinker)], children: [about]};
    },
  });

  const request = side => {
    const seen = latest.board_ns;
    card.run({
      call: () => api.post("/api/lane_change", {side, seen_ns: seen}),
      done: () => t(TEXT[side].requested),
      failed: error => t("lane_change.request_failed", {error}),
    });
  };
  return {element: section(t("lane_change.section"), [card.element]), after: "", start: card.start, stop: card.stop};
}
