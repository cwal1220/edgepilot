"""조향 탭의 차선 변경 카드: 깜빡이와 핸들 밀기 없이 차선 변경을 명령한다. 명령은 파일 하나("left"나 "right")이고
controlsd가 0.1초마다 읽고 지운 뒤 다음 모델 프레임의 플래너에 준다(src/controls/lane_change_request.h). 받을지는
플래너가 정한다(desire_helper.cc): 조향 중이고 최소 속도 위이며 변경·회전 중이 아니고, 그쪽이 도로 경계가 아니고, 반대쪽
깜빡이를 켜지 않았을 때만 받고, 아니면 버린다. 받으면 그쪽 방향지시등을 켜 달라고 내고(obdd가 ELM327로 게이트웨이에
켠다) 켜진 지 1초 뒤에 시작한다. 여기서는 제어 상태로 알 수 있는 조건만 미리 보고 이유를 알리며, obdd의 ELM327 링크와
게이트웨이 거절도 보인다.
페이지는 누를 때 본 상태의 보드 시각을 함께 보내고, 그보다 2초 넘게 늦게 도착한 명령은 받지 않는다: Wi-Fi가 몇 초
멈췄다 풀리면 누른 지 몇 초 뒤에 깜빡이 없이 차선을 바꿨다."""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict

from .files import env_path, write_text_atomic
from .param_store import ParamStore
from .refusal import Refusal
from .shm_channel import IpcReader, age_s, boottime_ns, read_json_status, topic_path
from .state_layout import (CONTROL_STATE_MAX_AGE_S, CONTROL_STATE_SIZE, CONTROL_STATE_TOPIC, HUD_FLAG_BITS,
                           control_value)

# controlsd(lane_change_request.h)와 같은 변수로 바꿀 수 있다
LANE_CHANGE_REQUEST_PATH = "/dev/shm/edgepilot_lane_change_request"
SIDES = ("left", "right")
# 명령을 막는 이유 코드. 페이지가 lane_change.reason.<코드> 문구로 보인다.
REASONS = ("control_stale", "inactive", "fault", "paused", "changing", "signalling", "slow", "late")
# obdd(src/obd/obdd.cc)가 1초마다(바뀌면 곧바로) 쓰는 상태. link는 ELM327 링크로 off(기기 설정에서 끔)·ready·absent·no_answer·lost다
# (check_web_console.py가 obdd와 대조한다). 파일이 없거나 낡으면 none(obdd가 돌지 않는다)으로 보인다. 페이지가
# lane_change.blinker.<link> 문구로 보인다.
OBD_STATUS_PATH = "/dev/shm/edgepilot_obd.json"
OBD_STATUS_MAX_AGE_S = 4.5  # 답하지 않는 ELM327에 ATZ를 보내고 기다리는 3초 동안은 쓰지 못해 4.1초까지 묵는다
OBD_LINKS = ("none", "off", "ready", "absent", "no_answer", "lost")
REFUSAL_SHOWN_S = 30.0  # 게이트웨이 거절을 이만큼 보인다
MAX_COMMAND_AGE_S = 2.0  # 페이지가 본 상태에서 명령이 도착하기까지(상태는 0.5초마다 읽는다)
MIN_SPEED_GROUP, MIN_SPEED_KEY = "steering", "lane_change_min_speed_kph"


def hud_flag(flags: int, name: str) -> bool:
    return bool(flags >> HUD_FLAG_BITS[name] & 1)


class LaneChangeControl:
    def __init__(self, store: ParamStore, control_path: str = topic_path(CONTROL_STATE_TOPIC),
                 request_path: str | None = None, obd_path: str | None = None):
        self.store = store
        self.control = IpcReader(control_path, CONTROL_STATE_SIZE)
        self.request_path = Path(request_path) if request_path else env_path("EDGEPILOT_LANE_CHANGE_REQUEST_PATH",
                                                                             LANE_CHANGE_REQUEST_PATH)
        self.obd_path = Path(obd_path) if obd_path else env_path("EDGEPILOT_OBD_STATUS_PATH", OBD_STATUS_PATH)

    def blinker(self) -> Dict[str, Any]:
        """obdd의 ELM327 링크(OBD_LINKS), 지금 켠 등(left·right·None), 최근 REFUSAL_SHOWN_S 안의 게이트웨이 거절
        코드(정수, 없으면 None)."""
        _, status = read_json_status(self.obd_path, OBD_STATUS_MAX_AGE_S)
        if status is None:
            return {"link": "none", "lamp": None, "refused": None}
        blinker = status.get("blinker", {})
        refused_ns = blinker.get("refused_ns", 0)
        recent = blinker.get("refused_nrc") and refused_ns and age_s(refused_ns) <= REFUSAL_SHOWN_S
        return {"link": status["link"], "lamp": {-1: "left", 1: "right"}.get(blinker.get("lamp")),
                "refused": blinker["refused_nrc"] if recent else None}

    def status(self) -> Dict[str, Any]:
        """state는 none·waiting(깜빡이를 켜고 밀기를 기다림)·signalling(명령을 받아 방향지시등을 켜고 기다림)·changing
        이고, side는 그 방향이다. blocker는 지금 명령을 받지 않는 이유(없으면 빈 문자열)다. 조향이 쉬는 동안(85도 정지,
        MDPS 결함)은 플래너도 명령을 버린다. board_ns는 이 상태를 읽은 보드 시각(CLOCK_BOOTTIME)으로, 페이지가 명령에
        실어 돌려준다. blinker는 blinker()다."""
        min_speed = self.store.read_group(MIN_SPEED_GROUP)[MIN_SPEED_KEY]
        result, payload = self.control.read_status(CONTROL_STATE_MAX_AGE_S)
        result.update(state="none", side=None, min_speed_kph=min_speed, blocker="control_stale", board_ns=boottime_ns(),
                      blinker=self.blinker())
        if payload is None or result["stale"]:
            return result
        flags = control_value(payload, "hud_flags")
        changing, waiting = hud_flag(flags, "LaneChanging"), hud_flag(flags, "LaneChangePending")
        lamp = ("left" if hud_flag(flags, "BlinkerRequestLeft")
                else "right" if hud_flag(flags, "BlinkerRequestRight") else None)
        planned = "right" if hud_flag(flags, "LaneChangeRight") else "left"
        if changing:
            result.update(state="changing", side=planned)
        elif lamp is not None:  # 명령을 받아 방향지시등을 켜고 기다린다
            result.update(state="signalling", side=lamp)
        elif waiting:
            result.update(state="waiting", side=planned)
        speed = control_value(payload, "ego_speed_kph")  # 휠 속도가 낡으면 NaN
        if not control_value(payload, "active"):
            blocker = "inactive"
        elif control_value(payload, "steering_fault"):
            blocker = "fault"
        elif hud_flag(flags, "SteerPaused"):
            blocker = "paused"
        elif result["state"] in ("changing", "signalling"):
            blocker = result["state"]
        else:
            blocker = "" if speed >= min_speed else "slow"
        result["blocker"] = blocker
        return result

    def request(self, side: str, seen_ns: int) -> Dict[str, Any]:
        """seen_ns: 누를 때 페이지가 본 상태의 board_ns. 보드가 다시 켜졌으면 지금보다 커서 역시 받지 않는다."""
        status = self.status()
        age_s = (status["board_ns"] - seen_ns) * 1e-9
        blocker = "late" if not 0.0 <= age_s <= MAX_COMMAND_AGE_S else status["blocker"]
        if blocker:
            raise Refusal(f"lane_change.reason.{blocker}", min_speed=status["min_speed_kph"])
        write_text_atomic(self.request_path, side + "\n")
        return self.status()
