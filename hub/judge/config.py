"""판단 내부 설정값.

규약 B-4에 따라 정지·회전 기준값은 규약이 아니라 판단 쪽 설정이다.
모든 값은 [초안]이며 시험(corridor 3.2, 3.7)으로 확정한다. 초기값은 보수적으로 잡았다.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class JudgeConfig:
    # 거리 기준 (m)
    stop_dist: float = 0.50        # 정면 장애물이 이보다 가까우면 정지
    clear_dist: float = 0.80       # 정면이 이보다 멀어야 다시 전진 (stop_dist보다 크게 두어 떨림 방지)
    free_min: float = 0.80         # 회전할 쪽의 최소 여유
    frame_req_dist: float = 1.00   # 정면 장애물이 이 안에 있으면 영상 요청 (규약 B `frame_req`)

    # 정면은 부채꼴이 아니라 차체 폭 통로(x>0, |y|<=half_width)로 본다 (12/11 Claude·Codex 합의).
    # half_width = 차체 반폭 + 여유. STELLA N2 실측 전 [추정]값이다.
    half_width: float = 0.20
    # 제자리 회전 때 라이다 중심에서 이 거리 안(360°)에 물체가 있으면 돌지 않는다 [추정, 실측 필요]
    rotate_clear: float = 0.30
    # 정면 관측에 쓸 수 있는 최대 빔 간격. 이보다 성긴 스캔은 정면 "모름"으로 본다 [추정, 실제 라이다 해상도로 확인]
    max_angle_step: float = math.radians(1.5)

    # 구역 각도 (rad, 앞 0, 왼쪽 +). 차체 폭·회전 시 모서리 영역은 시험으로 맞춘다.
    side_center_angle: float = math.radians(90)
    side_half_angle: float = math.radians(30)

    # 라이다 유효 범위 (m). 범위 밖이나 null·NaN·inf는 "측정 불가"로 본다.
    range_min: float = 0.05
    range_max: float = 8.0
    # 구역 안 유효 빔 비율이 이보다 낮으면 그 구역은 "모름"이다. 정면 중앙 묶음은 항상 이 기준을 유지한다.
    min_valid_ratio: float = 0.30
    # 좌·우 바깥 묶음의 유효 빔 비율 기준. 기본 0.30(기존과 동일)이며, 원시 스캔·영상으로 열린 공간이
    # 확인된 시험 환경에서만 낮춰 사용한다. 회전(TURN) 중에는 항상 min_valid_ratio를 적용한다.
    outer_min_valid_ratio: float = 0.30
    # 바깥 묶음 완화가 실제로 적용된 프레임의 전진 속도 감속 상한 (m/s)
    outer_low_valid_v_max: float = 0.08
    # 360° 전체 유효 빔 비율 하한 (라이다 생존 보조 확인용. 정면 관측 검사를 대체하지 않는다)
    min_scan_valid_ratio: float = 0.15
    # 직전 스캔에서 정면 하위 구역이 이 거리 이하로 근접했다가 미관측(None)으로 빠지면
    # 해당 구역에서 stop_dist 이상 유효 재관측이 돌아올 때까지 전진을 차단한다 (near_hold).
    near_hold_dist: float = 0.50

    # 속도
    v_forward: float = 0.10        # 전진 속도 (m/s)
    v_max: float = 0.15            # 규약 B 상한 [초안]
    w_turn: float = 0.60           # 회전 속도 (rad/s)
    w_max: float = 1.00            # 규약 B 범위

    # 시간 (s)
    tick: float = 0.10             # cmd·state 주기
    sensor_timeout: float = 0.50   # 이 동안 sensor가 없으면 STOP/link_lost
    sensor_max_age: float = 0.30   # t가 이보다 오래된 sensor는 버림 (규약 B-5)
    clock_skew: float = 0.10       # 보낸 쪽 시계가 이만큼까지 앞서도 받아들임 (두 파이 시계 차이 [추정, 실측 필요])
    turn_timeout: float = 6.0      # TURN 상한
    clear_confirm: float = 0.30    # 정면이 이만큼 연속으로 비어 있어야 전진 재개
    clear_confirm_frames: int = 3  # 재개 전 최소 연속 유효 스캔 수 (시간과 함께 검사)
    clear_confirm_max_gap: float = 0.30  # 연속 확인 중 스캔 간 최대 허용 간격 (초과 시 다시 셈)
    person_max_age: float = 0.50   # 이보다 오래된 사람 판정은 "모름"(null)
    allow_test_turn: bool = False  # 사람이 없는 통제 시험에서만 제자리 회전 허용
    # 사람 인식 연동 시 True: 1.0 m 이내 장애물 감지 이후 촬영된 유효 person=False가 없으면 TURN 금지·중단
    require_person_clear_for_turn: bool = False
    # 통제 시험 전용: 중앙 묶음이 정상이고 장애물이 없을 때 바깥 묶음 단발 미관측 정지에서 자동 재개 허용
    allow_outer_auto_resume: bool = False
    # 60초(monotonic) 안에 자동 재개가 이 횟수를 넘으면 채터링 방지로 영구 잠금
    auto_resume_max_per_min: int = 3
