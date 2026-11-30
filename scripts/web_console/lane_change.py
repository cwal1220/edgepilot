"""조향 탭의 차선 변경 카드: 깜빡이와 핸들 밀기 없이 차선 변경을 명령한다. 명령은 파일 하나("left"나 "right")이고
controlsd가 0.1초마다 읽고 지운 뒤 다음 모델 프레임의 플래너에 준다(src/controls/lane_change_request.h). 받을지는
플래너가 정한다(desire_helper.cc): 조향 중이고 최소 속도 위이며 변경·회전 중이 아니고, 그쪽이 도로 경계가 아니고, 반대쪽
깜빡이를 켜지 않았을 때만 시작하고, 아니면 버린다. 여기서는 제어 상태로 알 수 있는 조건만 미리 보고 이유를 알린다."""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict

from .files import env_path, write_text_atomic
from .param_store import ParamStore
from .refusal import Refusal
from .shm_channel import IpcReader, topic_path
from .state_layout import (CONTROL_STATE_MAX_AGE_S, CONTROL_STATE_SIZE, CONTROL_STATE_TOPIC, HUD_FLAG_BITS,
                           control_value)

# controlsd(lane_change_request.h)와 같은 변수로 바꿀 수 있다
LANE_CHANGE_REQUEST_PATH = "/dev/shm/edgepilot_lane_change_request"
SIDES = ("left", "right")
# 명령을 막는 이유 코드. 페이지가 lane_change.reason.<코드> 문구로 보인다.
REASONS = ("control_stale", "inactive", "changing", "slow")
MIN_SPEED_GROUP, MIN_SPEED_KEY = "steering", "lane_change_min_speed_kph"


def hud_flag(flags: int, name: str) -> bool:
    return bool(flags >> HUD_FLAG_BITS[name] & 1)


class LaneChangeControl:
    def __init__(self, store: ParamStore, control_path: str = topic_path(CONTROL_STATE_TOPIC),
                 request_path: str | None = None):
        self.store = store
        self.control = IpcReader(control_path, CONTROL_STATE_SIZE)
        self.request_path = Path(request_path) if request_path else env_path("EDGEPILOT_LANE_CHANGE_REQUEST_PATH",
                                                                             LANE_CHANGE_REQUEST_PATH)

    def status(self) -> Dict[str, Any]:
        """state는 none·waiting(깜빡이를 켜고 밀기를 기다림)·changing이고, side는 그 방향이다. blocker는 지금 명령을
        받지 않는 이유(없으면 빈 문자열)다."""
        min_speed = self.store.read_group(MIN_SPEED_GROUP)[MIN_SPEED_KEY]
        result, payload = self.control.read_status(CONTROL_STATE_MAX_AGE_S)
        result.update(state="none", side=None, speed_kph=None, min_speed_kph=min_speed, blocker="control_stale")
        if payload is None or result["stale"]:
            return result
        flags = control_value(payload, "hud_flags")
        changing, waiting = hud_flag(flags, "LaneChanging"), hud_flag(flags, "LaneChangePending")
        speed = control_value(payload, "ego_speed_kph")  # 휠 속도가 낡으면 NaN
        result.update(
            state="changing" if changing else "waiting" if waiting else "none",
            side=("right" if hud_flag(flags, "LaneChangeRight") else "left") if changing or waiting else None,
            speed_kph=round(speed, 1) if math.isfinite(speed) else None,
            blocker="inactive" if not control_value(payload, "active") else "changing" if changing
            else "slow" if not speed >= min_speed else "")
        return result

    def request(self, side: str) -> Dict[str, Any]:
        status = self.status()
        if status["blocker"]:
            raise Refusal(f"lane_change.reason.{status['blocker']}", min_speed=status["min_speed_kph"])
        write_text_atomic(self.request_path, side + "\n")
        return self.status()
