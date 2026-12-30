"""웹 콘솔 서버(FastAPI): 파라미터 편집, 런타임 상태, 학습 상태·카메라 보정, Panda 펌웨어, 주행 기록, BEV 스트림을
내고 페이지(static/)를 서빙한다. 매니저가 함께 띄운다.

사용: python3 -m web_console [--host 주소] [--port 포트]   (기본 0.0.0.0:8080)

API(받지 않는 요청은 상태 코드와 {"detail": {"code": 문구 키, 자리 값...}}, refusal.py)
  GET   /api/status              매니저의 프로세스 상태와 백라이트(?versions=1이면 실행 파일의 빌드 버전도)
  GET   /api/params              파라미터 그룹·현재값·기본값과 항목 구성(글자는 페이지의 문구 파일에 있다)
  PATCH /api/params/{group}      값 바꾸기 {"values": {...}}
  GET   /api/learners            paramsd·torqued 학습값, 카메라 보정, locationd 조향 지연
  GET   /api/learners/trend      학습값 10분 추이
  POST  /api/calibration/reset   카메라 보정 초기화(해제 상태에서만)
  POST  /api/calibration/source  보정 출처 {"use_flow": ...}(해제 상태에서만)
  GET   /api/lane_change         진행 중인 차선 변경, 명령을 받지 않는 이유, 읽은 보드 시각(board_ns), obdd의 ELM327 링크
  POST  /api/lane_change         깜빡이 없이 차선 변경 {"side": "left"|"right", "seen_ns": 누를 때 본 board_ns}
  GET   /api/driving_model       주행 모델(models/*.axmodel) 목록, 고른 것, 매니저가 modeld에 준 것, 바꾸지 못하는 이유
  POST  /api/driving_model       주행 모델 고르기 {"model": ...}(해제 상태에서만, 매니저가 modeld만 다시 띄운다)
  GET   /api/panda               Panda 펌웨어와 설치된 이미지
  POST  /api/panda/flash         Panda 플래싱 요청 {"version": ...}(주차 중에만)
  GET   /api/recordings          SD의 주행 기록(route)마다 크기·길이, 남은 공간, recordd의 녹화 상태
  POST  /api/recordings/delete   주행 기록 지우기 {"names": [...]}(쓰는 중이거나 옮기는 중인 것은 받지 않는다)
  GET   /api/bev                 BEV가 읽는 필드 위치
  GET   /api/bev/stream          BEV 스트림(ModelState·ControlState 페이로드)
  GET   /api/bev/camera          BEV의 실제 영상 보기에 쓰는 카메라 스트림(JPEG)
  GET   /static/{path}           페이지 파일
"""
from __future__ import annotations

import argparse
import gzip
import socket
from typing import Any, Callable, Dict, List, Literal

# 이 모듈은 서버를 띄울 때(__main__)만 import된다. tests/check_web_console.py는 나머지 모듈만 stdlib으로 쓴다.
# 요청 모델은 이 모듈 전역에 있어야 한다: `from __future__ import annotations` 때문에 FastAPI가 라우트의 문자열
# 애너테이션을 모듈 전역에서 해석하므로, 지역 클래스면 NameError로 죽는다.
import uvicorn
from fastapi import Depends, FastAPI, Header, HTTPException, Query, Request
from fastapi.responses import JSONResponse, Response, StreamingResponse
from pydantic import BaseModel

from .backlight import DisplayBacklight
from .bev_camera import camera_frames
from .bev_stream import bev_frames, bev_layout
from .calibration_control import CalibrationControl
from .driving_models import DrivingModels
from .lane_change import LaneChangeControl
from .learner_monitor import LearnerMonitor, LocalizationReader
from .panda_update import PandaUpdate
from .param_store import ParamStore
from .process_status import ProcessStatus
from .recordings import Recordings
from .refusal import Refusal
from .static_assets import StaticAssets


# 연결마다 커널이 쥐고 있을, 아직 보내지 않은 바이트. 정하지 않으면 Wi-Fi가 느려진 동안 카메라 영상이 1 MB(6장)
# 넘게 쌓여, 건너뛰고 새것을 보내야 할 스트림(bev_camera.py)이 1초 늦은 영상을 차례로 보낸다(보드에서 잼, 12-26).
UNSENT_LIMIT_BYTES = 64 * 1024


class ParamPatch(BaseModel):
    values: Dict[str, Any]


class PandaFlashRequest(BaseModel):
    version: str


class CalibrationSourceRequest(BaseModel):
    use_flow: bool


class DrivingModelRequest(BaseModel):
    model: str


class RecordingDeleteRequest(BaseModel):
    names: List[str]


class LaneChangeRequest(BaseModel):
    side: Literal["left", "right"]
    seen_ns: int  # 누를 때 본 상태의 board_ns(늦게 도착한 명령을 버린다)


def json_only(request: Request) -> None:
    """POST와 PATCH는 application/json만 받는다. 폰의 브라우저에 열린 다른 사이트도 보드로 POST를 보낼 수 있는데(차선 변경,
    보정 초기화), 이 형식은 다른 사이트가 보내려면 브라우저가 먼저 서버의 허락(CORS)을 묻고 이 서버는 허락하지 않는다."""
    if request.method in ("POST", "PATCH") and \
            not request.headers.get("content-type", "").startswith("application/json"):
        raise Refusal("error.not_json", status=415)


# stopping: 서버가 끝나는 중인지(스트림이 그만 보낸다)
def create_app(stopping: Callable[[], bool]) -> FastAPI:
    backlight = DisplayBacklight()
    store = ParamStore()
    processes = ProcessStatus()
    learners = LearnerMonitor()
    learners.start()
    localization = LocalizationReader()
    calibration = CalibrationControl(store)
    lane_change = LaneChangeControl()
    panda = PandaUpdate()
    assets = StaticAssets()
    driving_models = DrivingModels()
    recordings = Recordings()

    application = FastAPI(title="edgepilot web console", docs_url="/docs", dependencies=[Depends(json_only)])

    # 모든 라우트가 같은 꼴로 거부한다: Refusal은 그 상태 코드와 문구 키, 파일 오류는 500과 error.io(이유 글자)
    @application.exception_handler(Refusal)
    async def refused(_request, exc: Refusal):
        return JSONResponse(status_code=exc.status, content={"detail": exc.detail()})

    @application.exception_handler(OSError)
    async def file_failed(_request, exc: OSError):
        refusal = Refusal("error.io", status=500, error=str(exc))
        return JSONResponse(status_code=500, content={"detail": refusal.detail()})

    def static_response(name: str, if_none_match: str | None, accept_encoding: str) -> Response:
        asset = assets.get(name)
        if asset is None:
            raise HTTPException(status_code=404, detail="not found")
        headers = {"ETag": asset.etag, "Cache-Control": "no-cache", "Vary": "Accept-Encoding"}
        if if_none_match == asset.etag:
            return Response(status_code=304, headers=headers)
        body = asset.gzipped
        if "gzip" in accept_encoding:
            headers["Content-Encoding"] = "gzip"
        else:
            body = gzip.decompress(body)
        return Response(body, media_type=asset.media_type, headers=headers)

    @application.get("/")
    def index(if_none_match: str | None = Header(None), accept_encoding: str = Header("")):
        return static_response("index.html", if_none_match, accept_encoding)

    @application.get("/static/{name:path}")
    def static_file(name: str, if_none_match: str | None = Header(None), accept_encoding: str = Header("")):
        return static_response(name, if_none_match, accept_encoding)

    @application.get("/api/status")
    def get_status(versions: bool = Query(False)) -> Dict[str, Any]:
        return {**processes.status(versions=versions), "backlight": backlight.status()}

    @application.get("/api/params")
    def get_params() -> Dict[str, Any]:
        return store.snapshot()

    @application.patch("/api/params/{group}")
    def patch_params(group: str, patch: ParamPatch) -> Dict[str, Any]:
        return store.update(group, patch.values)

    @application.get("/api/learners")
    def get_learners() -> Dict[str, Any]:
        return {**learners.status(), "calibration": calibration.status(), "localization": localization.status()}

    @application.get("/api/learners/trend")
    def get_learner_trend() -> Dict[str, Any]:
        return learners.trend()

    @application.post("/api/calibration/reset")
    def reset_calibration() -> Dict[str, Any]:
        return calibration.request_reset()

    @application.post("/api/calibration/source")
    def set_calibration_source(request: CalibrationSourceRequest) -> Dict[str, Any]:
        return calibration.set_source(request.use_flow)

    # 주행 모델 카드: 매니저가 도는지와 modeld가 떠 있는지는 매니저 상태로 본다
    def driving_model_status() -> Dict[str, Any]:
        manager = processes.status()
        running = not manager["stale"]  # 없는 상태도 stale이다
        modeld = running and any(item["name"] == "modeld" and item["running"] for item in manager["processes"])
        return driving_models.status(manager_running=running, modeld_running=modeld)

    @application.get("/api/driving_model")
    def get_driving_model() -> Dict[str, Any]:
        return driving_model_status()

    @application.post("/api/driving_model")
    def set_driving_model(request: DrivingModelRequest) -> Dict[str, Any]:
        driving_models.select(request.model)
        return driving_model_status()

    @application.get("/api/lane_change")
    def get_lane_change() -> Dict[str, Any]:
        return lane_change.status()

    @application.post("/api/lane_change")
    def request_lane_change(request: LaneChangeRequest) -> Dict[str, Any]:
        return lane_change.request(request.side, request.seen_ns)

    @application.get("/api/panda")
    def get_panda() -> Dict[str, Any]:
        return panda.status()

    @application.post("/api/panda/flash")
    def flash_panda(request: PandaFlashRequest) -> Dict[str, Any]:
        return panda.request_flash(request.version)

    @application.get("/api/recordings")
    def get_recordings() -> Dict[str, Any]:
        return recordings.status()

    @application.post("/api/recordings/delete")
    def delete_recordings(request: RecordingDeleteRequest) -> Dict[str, Any]:
        return recordings.delete(request.names)

    @application.get("/api/bev")
    def get_bev_layout() -> Dict[str, Any]:
        return bev_layout()

    @application.get("/api/bev/stream")
    async def get_bev_stream():
        return StreamingResponse(bev_frames(stopping=stopping), media_type="application/octet-stream",
                                 headers={"Cache-Control": "no-store"})

    @application.get("/api/bev/camera")
    async def get_bev_camera():
        return StreamingResponse(camera_frames(stopping=stopping), media_type="application/octet-stream",
                                 headers={"Cache-Control": "no-store"})

    return application


def main() -> None:
    parser = argparse.ArgumentParser(prog="python3 -m web_console")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()
    server: uvicorn.Server | None = None
    application = create_app(stopping=lambda: server is not None and server.should_exit)
    # 접근 로그는 끈다: 열린 페이지마다 1~2초 폴링 한 번에 한 줄씩 로그(SD의 journal)에 쌓인다.
    config = uvicorn.Config(application, host=args.host, port=args.port, log_level="info", access_log=False)
    server = uvicorn.Server(config)
    listener = config.bind_socket()
    # 받은 연결이 이 값들을 물려받는다. uvicorn은 응답의 머리와 본문을 따로 쓰므로, TCP_NODELAY가 없으면 본문이 머리의
    # 수신 확인을 기다려 왕복 한 번만큼 늦다. asyncio가 켜 주는 것은 직접 연 소켓뿐이다(넘겨준 소켓은 건너뛴다).
    listener.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    listener.setsockopt(socket.IPPROTO_TCP, socket.TCP_NOTSENT_LOWAT, UNSENT_LIMIT_BYTES)
    server.run(sockets=[listener])
