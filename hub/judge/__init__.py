"""판단(파이2) 코어: 라이다 구역 거리 계산과 상태 머신.

ROS·네트워크에 의존하지 않는 순수 Python 코드다. 규약 B(docs/interfaces.md)의
`sensor`·`enable` 메시지를 받아 `cmd`·`state`·`frame_req` 값을 만든다.
"""
from .config import JudgeConfig
from .scan import SectorReading, front_corridor, nearest, read_sectors, scan_diag
from .state_machine import Judge, Output

__all__ = ["JudgeConfig", "SectorReading", "front_corridor", "nearest", "read_sectors",
           "scan_diag", "Judge", "Output"]
