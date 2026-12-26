"""BEV 탭의 실제 영상 보기에 쓰는 카메라 스트림(docs/bev-camera.md). streamd가 공유 메모리에 내는 JPEG와 imud의
자이로 묶음을 그대로 흘려보내고, 보는 페이지가 있는 동안 1초마다 요청 파일에 지금 시각을 써 streamd를 깨워 둔다. 읽는 것은
페이지(static/bev_camera.js)다."""
from __future__ import annotations

import asyncio
import struct
import time
from collections import deque
from pathlib import Path
from typing import Callable

from .files import env_path, write_text_atomic
from .shm_channel import IpcReader, age_s, boottime_ns, topic_path
from .state_layout import CAMERA_JPEG_HEADER_SIZE, CAMERA_JPEG_TOPIC, IMU_BATCH_SIZE, IMU_TOPIC

# 스트림 한 조각: 매직과 뒤따르는 바이트 수. "CAM1"은 영상(CameraJpegHeader + JPEG)이고 "GYR1"은 ImuBatch 하나다. 새 영상이
# 없으면 1초마다 0바이트짜리 영상을 보내 페이지가 끊김과 영상 없음을 구분한다.
CAMERA_CHUNK = struct.Struct("<II")
CAMERA_CHUNK_MAGIC = 0x314D4143
GYRO_CHUNK_MAGIC = 0x31525947
CAMERA_IDLE_S = 1.0
# streamd(camera/stream_request.h)와 같은 변수로 바꿀 수 있다. streamd는 3초 동안 새 시각이 없으면 멈춘다.
CAMERA_REQUEST_PATH = "/dev/shm/edgepilot_camera_stream_request"
CAMERA_REQUEST_PERIOD_S = 1.0
CAMERA_MAX_AGE_S = 1.0  # 이보다 묵은 영상은 전에 보던 것이라 보내지 않는다
# 다음 JPEG가 나올 때(이번 발행 + streamd 주기)까지 자고, 늦으면 CAMERA_RETRY_S마다 다시 본다
CAMERA_PERIOD_S = 0.1
CAMERA_RETRY_S = 0.01
# imud(imud.cc kPublishIntervalNs)가 묶음을 내는 주기. 돌지 않으면(IMU 없는 보드, 리허설) IMU_ABSENT_POLL_S마다만 본다
IMU_PERIOD_S = 0.1
IMU_ABSENT_POLL_S = 0.3
IMU_KEEP = 50  # 연결이 막힌 동안 모아 두는 묶음(5초)


async def _gather_gyro(path: str, batches: deque) -> None:
    """공유 메모리에는 마지막 묶음만 있으므로 새것이 나올 때마다 옮겨 둔다. 영상 하나를 보내는 동안에도 돈다."""
    reader = IpcReader(path, IMU_BATCH_SIZE)
    last_seq = None
    while True:
        latest = reader.read_fresh(IMU_ABSENT_POLL_S)
        if latest is not None and latest[0] != last_seq:
            last_seq = latest[0]
            batches.append(latest[2])
        due = IMU_PERIOD_S - age_s(latest[1]) if latest is not None else IMU_ABSENT_POLL_S
        await asyncio.sleep(max(due, CAMERA_RETRY_S))


async def camera_frames(path: str = topic_path(CAMERA_JPEG_TOPIC), request_path: Path | None = None,
                        idle_s: float = CAMERA_IDLE_S, stopping: Callable[[], bool] = lambda: False,
                        imu_path: str = topic_path(IMU_TOPIC)):
    """카메라 스트림. 보내는 동안(Wi-Fi가 느리면 오래) 나온 영상은 건너뛰고 늘 가장 새것을 보내며, 자이로 묶음은 빠짐없이
    영상보다 먼저 보낸다."""
    request = request_path or env_path("EDGEPILOT_CAMERA_STREAM_REQUEST_PATH", CAMERA_REQUEST_PATH)
    reader = IpcReader(path, CAMERA_JPEG_HEADER_SIZE, whole=True)
    sent_seq = None
    requested_at = float("-inf")
    sent_at = time.monotonic()
    batches: deque = deque(maxlen=IMU_KEEP)
    gathering = asyncio.create_task(_gather_gyro(imu_path, batches))
    try:
        while not stopping():
            now = time.monotonic()
            if now - requested_at >= CAMERA_REQUEST_PERIOD_S:
                write_text_atomic(request, f"{boottime_ns()}\n")
                requested_at = now
            while batches:
                batch = batches.popleft()
                yield CAMERA_CHUNK.pack(GYRO_CHUNK_MAGIC, len(batch)) + batch
            latest = reader.read_payload()
            if latest is not None and latest[0] != sent_seq and age_s(latest[1]) <= CAMERA_MAX_AGE_S:
                sent_seq = latest[0]
                yield CAMERA_CHUNK.pack(CAMERA_CHUNK_MAGIC, len(latest[2])) + latest[2]
                sent_at = time.monotonic()
            elif now - sent_at >= idle_s:
                yield CAMERA_CHUNK.pack(CAMERA_CHUNK_MAGIC, 0)
                sent_at = now
            due = CAMERA_PERIOD_S - age_s(latest[1]) if latest is not None else CAMERA_PERIOD_S
            await asyncio.sleep(max(due, CAMERA_RETRY_S))
    finally:
        gathering.cancel()
