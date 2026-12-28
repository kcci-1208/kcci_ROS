"""규약 B v0.2 바이너리 `frame` 파싱과 선택형 CPU 사람 검출기(EfficientDet-Lite0, 180° 회전).

- 바이너리 `frame` 형식(interfaces.md §3): 빅엔디안 머리말 12바이트(uint32 frame_id + float64 capture_t) + JPEG.
- 모델 파일과 추론 패키지(ai_edge_litert / tflite_runtime, cv2, numpy)는 선택 사항이며,
  지정하지 않거나 설치되지 않은 PC 단위 테스트 환경에서도 안전하게 동작한다.
"""
from __future__ import annotations

import os
import struct
import threading
from dataclasses import dataclass


HEADER_STRUCT = struct.Struct(">Id")


@dataclass(frozen=True)
class DecodedFrame:
    frame_id: int
    capture_t: float
    jpeg: bytes


def unpack_frame(raw: bytes) -> DecodedFrame | None:
    """규약 B v0.2 바이너리 프레임을 해석한다. 형식이 틀리면 None."""
    if not isinstance(raw, (bytes, bytearray)) or len(raw) <= HEADER_STRUCT.size:
        return None
    frame_id, capture_t = HEADER_STRUCT.unpack_from(raw, 0)
    jpeg = bytes(raw[HEADER_STRUCT.size:])
    if not jpeg:
        return None
    return DecodedFrame(frame_id=frame_id, capture_t=capture_t, jpeg=jpeg)


def pack_frame(frame_id: int, capture_t: float, jpeg: bytes) -> bytes:
    """시험용 규약 B v0.2 바이너리 프레임 패킹."""
    return HEADER_STRUCT.pack(frame_id, capture_t) + jpeg


class CpuPersonDetector:
    """파이2 CPU용 EfficientDet-Lite0 사람 검출기 (기본 180° 회전 적용)."""

    def __init__(self, model_path: str, score_threshold: float = 0.5, rotate_180: bool = True):
        import cv2
        import numpy as np
        try:
            from ai_edge_litert.interpreter import Interpreter
        except ImportError:
            from tflite_runtime.interpreter import Interpreter

        self._cv2 = cv2
        self._np = np
        self._lock = threading.Lock()
        self.score_threshold = float(score_threshold)
        self.rotate_180 = bool(rotate_180)
        self._it = Interpreter(model_path, num_threads=os.cpu_count() or 2)
        self._it.allocate_tensors()
        self._inp = self._it.get_input_details()[0]
        self._out = next(d for d in self._it.get_output_details() if d["shape"][-1] == 90)
        self._h, self._w = (int(n) for n in self._inp["shape"][1:3])

    def detect_jpeg(self, jpeg: bytes) -> tuple[bool | None, float | None]:
        """JPEG 바이트에서 사람 여부와 최고 점수를 돌려준다. 디코딩 실패 시 (None, None)."""
        buf = self._np.frombuffer(jpeg, dtype=self._np.uint8)
        bgr = self._cv2.imdecode(buf, self._cv2.IMREAD_COLOR)
        if bgr is None:
            return None, None
        if self.rotate_180:
            bgr = self._cv2.rotate(bgr, self._cv2.ROTATE_180)
        rgb = self._cv2.cvtColor(self._cv2.resize(bgr, (self._w, self._h)), self._cv2.COLOR_BGR2RGB)
        with self._lock:
            self._it.set_tensor(self._inp["index"], rgb[None])
            self._it.invoke()
            score = float(self._it.get_tensor(self._out["index"])[0][:, 0].max())
        return score >= self.score_threshold, round(score, 4)
