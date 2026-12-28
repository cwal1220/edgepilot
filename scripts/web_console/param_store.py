"""파라미터 파일(params/*.json) 읽기·쓰기. 읽는 프로세스가 파일을 스스로 다시 읽는다(controlsd는 1초마다 보고, 기기
설정의 백라이트도 overlayd가 적용한다). 그래서 웹 콘솔은 쓰기만 하고 알리지 않는다. 기본값은 params/ 옆의
params.defaults/(업로드 스크립트가 저장소의 params/에서 채운다)이고, 런타임 파일의 키 집합을 기본값에 맞춰 둔다.

값은 런타임 로더가 받는 꼴만 쓴다(check_value). 로더는 켜고 끄는 값이 true/false가 아니거나 숫자가 유한하지 않으면
파일 전체를 거부하고, 시작할 때 거부하면 controlsd가 뜨지 못한다(인증 없는 포트라 페이지의 검사만 믿지 않는다).
받지 않는 요청은 문구 키로 알린다(Refusal)."""
from __future__ import annotations

import threading
from pathlib import Path
from typing import Any, Callable, Dict

from .files import defaults_dir, params_dir, read_json_object, write_json_atomic
from .param_metadata import PARAM_GROUPS, PARAM_METADATA, VEHICLE_TAB
from .process_status import process_running
from .refusal import Refusal


def check_value(group: str, key: str, value: Any, current: Any) -> Any:
    """저장할 값. 런타임 로더가 받는 꼴이 아니면 Refusal(400): 켜고 끄는 항목(지금 값이 true/false)은 true/false만,
    나머지는 메타데이터의 범위 안인 숫자만(NaN과 무한대도 범위 밖이다), step이 정수인 항목은 정수만 받는다."""
    meta = PARAM_METADATA[group][key]
    if isinstance(current, bool):
        if isinstance(value, bool):
            return value
    elif isinstance(value, (int, float)) and not isinstance(value, bool) and meta["min"] <= value <= meta["max"]:
        if not float(meta["step"]).is_integer():
            return value
        if float(value).is_integer():
            return int(value)
    raise Refusal("error.param_invalid", status=400, name=key)


def group_paths(directory: Path) -> Dict[str, Path]:
    return {group: directory / spec["file"] for group, spec in PARAM_GROUPS.items()}


def read_document(path: Path) -> Dict[str, Any]:
    """파라미터 파일 하나. 없거나 깨졌거나 객체가 아니면 ValueError."""
    try:
        return read_json_object(path)
    except FileNotFoundError as exc:
        raise ValueError(f"parameter file not found: {path}") from exc
    except ValueError as exc:
        raise ValueError(f"invalid parameter file {path}: {exc}") from exc


class ParamStore:
    def __init__(self, paths: Dict[str, Path] | None = None, default_paths: Dict[str, Path] | None = None,
                 running: Callable[[str], bool] = process_running):
        directory = params_dir()
        self.paths = paths if paths is not None else group_paths(directory)
        if default_paths is None:
            default_paths = group_paths(defaults_dir(directory)) if paths is None else {}
        self.default_paths = default_paths
        self.running = running
        self.lock = threading.Lock()
        self._sync_with_defaults()

    def _sync_with_defaults(self) -> None:
        """런타임 파일의 키 집합을 기본값에 맞춘다. 빠진 키는 기본값으로 채우고, 기본값에서 사라진 키는 지운다.
        살아남은 키의 값은 그대로 둔다. 지우지 않으면 코드가 더 이상 읽지 않는 파라미터가 편집기에 남아 튜닝이
        적용된 것처럼 보인다."""
        for group, defaults in self.defaults().items():
            runtime_path = self.paths[group]
            runtime = read_document(runtime_path) if runtime_path.is_file() else {}
            merged = {key: runtime.get(key, value) for key, value in defaults.items()}
            if merged != runtime:
                write_json_atomic(runtime_path, merged)

    def defaults(self) -> Dict[str, Dict[str, Any]]:
        """그룹별 기본값(업로드 스크립트가 채운 params.defaults/)."""
        return {group: read_document(path) for group, path in self.default_paths.items()}

    def read_group(self, group: str) -> Dict[str, Any]:
        """그룹 파일. 없는 그룹이면 Refusal(404), 파일이 없거나 깨졌으면 Refusal(500, error.param_file)."""
        path = self._path(group)
        try:
            return read_document(path)
        except ValueError as exc:
            raise Refusal("error.param_file", status=500, error=str(exc)) from exc

    def snapshot(self) -> Dict[str, Any]:
        """페이지가 파라미터 탭을 그리는 데 필요한 것 전부: 그룹 구성(섹션 순서, 읽는 프로세스), 차량 특성 탭 구성,
        현재값, 기본값, 항목 메타데이터, 파일 경로. 글자는 페이지가 고른 언어의 문구로 채운다(param_metadata)."""
        with self.lock:
            documents = {group: self.read_group(group) for group in self.paths}
        return {
            "groups": {group: {key: spec[key] for key in ("sections", "reader")}
                       for group, spec in PARAM_GROUPS.items()},
            "vehicle_tab": VEHICLE_TAB,
            "params": documents,
            "defaults": self.defaults(),
            "metadata": PARAM_METADATA,
            "paths": {group: str(path) for group, path in self.paths.items()},
        }

    def update(self, group: str, values: Dict[str, Any]) -> Dict[str, Any]:
        """값을 바꾸고 저장한 파일의 내용과, 그 파일을 읽는 프로세스가 도는지를 돌려준다."""
        with self.lock:
            document = self.read_group(group)
            unknown = sorted(set(values) - set(document))
            if unknown:
                raise Refusal("error.param_unknown", status=404, name=", ".join(unknown))
            document.update({key: check_value(group, key, value, document[key]) for key, value in values.items()})
            write_json_atomic(self._path(group), document)
        # 읽는 프로세스(controlsd)가 돌지 않으면 페이지가 저장만 됐다고 알린다. 다시 뜨면 이 파일을 읽는다.
        reader = PARAM_GROUPS[group]["reader"]
        return {"params": document, "reader_running": not reader or self.running(reader)}

    def _path(self, group: str) -> Path:
        if group not in self.paths:
            raise Refusal("error.param_unknown", status=404, name=group)
        return self.paths[group]
