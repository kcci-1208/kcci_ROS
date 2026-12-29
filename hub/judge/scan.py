"""규약 B `sensor.scan`에서 정면·왼쪽·오른쪽 구역 거리를 구한다."""
from dataclasses import dataclass
import math

from .config import JudgeConfig


@dataclass(frozen=True)
class SectorReading:
    min_m: float | None      # 구역 안 유효 빔의 최솟값. 유효 빔이 없으면 None
    valid_ratio: float       # 구역 안 빔 중 유효 빔 비율 (0~1)
    observed: bool           # valid_ratio가 설정 기준 이상인가
    # 정면 통로 확장 진단 필드 (일반 구역은 기본값 유지)
    stop_observed: bool | None = None
    clear_observed: bool | None = None
    clear_strict_observed: bool | None = None
    center_observed: bool = True
    outer_relaxed_used: bool = False
    scan_alive: bool = True
    stop_sub_ratios: tuple[float, float, float] = (1.0, 1.0, 1.0)
    stop_sub_mins: tuple[float | None, float | None, float | None] = (None, None, None)

    def clear_beyond(self, dist: float, *, mode: str = "strict") -> bool:
        """구역이 관측됐고 가장 가까운 물체가 dist 이상 떨어져 있으면 True.

        mode:
          - "strict": 기존 observed (stop·clear 모두 충족)
          - "stop": 전진 유지용 (stop_dist 구간 관측만 요구)
          - "clear": 정지 후 재개용 (stop·clear 구간 모두 요구)
        """
        if mode == "stop" and self.stop_observed is not None:
            obs = self.stop_observed
        elif mode == "clear" and self.clear_observed is not None:
            obs = self.clear_observed
        else:
            obs = self.observed
        return obs and (self.min_m is None or self.min_m >= dist)


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _valid(r, cfg: JudgeConfig) -> bool:
    return (isinstance(r, (int, float)) and not isinstance(r, bool)
            and math.isfinite(r) and cfg.range_min <= r <= cfg.range_max)


def sector(scan: dict, center: float, half: float, cfg: JudgeConfig) -> SectorReading:
    angle_min = float(scan["angle_min"])
    step = float(scan["angle_step"])
    total = 0
    valid = []
    for i, r in enumerate(scan["ranges"]):
        if abs(_wrap(angle_min + i * step - center)) > half:
            continue
        total += 1
        if _valid(r, cfg):
            valid.append(float(r))
    ratio = len(valid) / total if total else 0.0
    return SectorReading(min(valid) if valid else None, ratio,
                         total > 0 and ratio >= cfg.min_valid_ratio)


def scan_alive(scan: dict, cfg: JudgeConfig) -> bool:
    """360° 전체 유효 빔 비율로 라이다 생존 여부를 보조 확인한다(정면 관측 대체 아님)."""
    ranges = scan["ranges"]
    if not ranges:
        return False
    valid_n = sum(1 for r in ranges if _valid(r, cfg))
    return (valid_n / len(ranges)) >= cfg.min_scan_valid_ratio


def _coverage_split(scan: dict, look: float, cfg: JudgeConfig) -> tuple[
    tuple[float, float, float],
    tuple[float | None, float | None, float | None],
    bool,
    bool,
    bool,
]:
    """정면 |각| <= look을 우(0)·중(1)·좌(2) 3묶음으로 나눠 비율·최소거리·충족 여부를 구한다."""
    angle_min = float(scan["angle_min"])
    raw_step = float(scan["angle_step"])
    step = abs(raw_step)
    if step > cfg.max_angle_step:
        return (0.0, 0.0, 0.0), (None, None, None), False, False, False
    good = [0, 0, 0]
    mins: list[float | None] = [None, None, None]
    lo = hi = None
    for i, r in enumerate(scan["ranges"]):
        ang = _wrap(angle_min + i * raw_step)
        if abs(ang) > look + step:
            continue
        lo = ang if lo is None else min(lo, ang)
        hi = ang if hi is None else max(hi, ang)
        if abs(ang) <= look and _valid(r, cfg):
            idx = 0 if ang < -look / 3 else (2 if ang > look / 3 else 1)
            good[idx] += 1
            rv = float(r)
            mins[idx] = rv if mins[idx] is None else min(mins[idx], rv)
    if lo is None or lo > -look + step or hi < look - step:
        return (0.0, 0.0, 0.0), (None, None, None), False, False, False
    expected = max(1.0, (2 * look / 3) / step)
    ratios = (min(1.0, good[0] / expected),
              min(1.0, good[1] / expected),
              min(1.0, good[2] / expected))
    center_ok = ratios[1] >= cfg.min_valid_ratio
    outer_thr = min(cfg.min_valid_ratio, max(0.0, cfg.outer_min_valid_ratio))
    ok_strict = all(rt >= cfg.min_valid_ratio for rt in ratios)
    ok_relaxed = center_ok and ratios[0] >= outer_thr and ratios[2] >= outer_thr
    return ratios, (mins[0], mins[1], mins[2]), ok_strict, ok_relaxed, center_ok


def _coverage(scan: dict, look: float, cfg: JudgeConfig) -> float:
    """정면 |각| <= look 범위의 최소 관측 비율 (우·중·좌 3묶음 최솟값)."""
    ratios, _, _, _, _ = _coverage_split(scan, look, cfg)
    return min(ratios)


def front_corridor(scan: dict, cfg: JudgeConfig, *, allow_outer_relax: bool = True) -> SectorReading:
    """차체 폭 통로(x>0, |y|<=half_width) 안 물체까지의 앞쪽 거리(x)와 통로 관측 여부.

    - stop_observed: 정지 거리(stop_dist) 범위 관측 여부 (전진 유지 판단용)
    - clear_observed: stop_dist + 재시작 확인 거리(clear_dist) 범위 모두 관측 여부 (정지 후 재개용)
    - 중앙 묶음은 항상 min_valid_ratio 이상을 요구하며, 좌·우 바깥 묶음만 allow_outer_relax와
      outer_min_valid_ratio 설정에 따라 완화할 수 있다.
    """
    stop_ratios, stop_mins, stop_strict, stop_relaxed, stop_center_ok = _coverage_split(
        scan, math.atan2(cfg.half_width, cfg.stop_dist), cfg)
    clear_ratios, _, clear_strict, clear_relaxed, clear_center_ok = _coverage_split(
        scan, math.atan2(cfg.half_width, cfg.clear_dist), cfg)
    alive = scan_alive(scan, cfg)
    use_relax = allow_outer_relax and cfg.outer_min_valid_ratio < cfg.min_valid_ratio
    stop_obs = alive and (stop_relaxed if use_relax else stop_strict)
    clear_obs = alive and stop_obs and (clear_relaxed if use_relax else clear_strict)
    clear_strict_obs = alive and stop_strict and clear_strict
    outer_relaxed_used = use_relax and alive and (
        ((not stop_strict) and stop_relaxed) or ((not clear_strict) and clear_relaxed)
    )
    ratio = min(min(stop_ratios), min(clear_ratios))
    angle_min = float(scan["angle_min"])
    step = float(scan["angle_step"])
    xs = []
    sub_mins = list(stop_mins)
    for i, r in enumerate(scan["ranges"]):
        ang = _wrap(angle_min + i * step)
        if _valid(r, cfg) and abs(ang) < math.pi / 2:
            rv = float(r)
            x, y = rv * math.cos(ang), rv * math.sin(ang)
            if abs(y) <= cfg.half_width:
                xs.append(x)
                # ±21.8° 밖이지만 차체 폭 통로 안 근접 물체도 해당 좌·중·우 near_hold에 반영
                b = 0 if y < -cfg.half_width / 3 else (2 if y > cfg.half_width / 3 else 1)
                sub_mins[b] = rv if sub_mins[b] is None else min(sub_mins[b], rv)
    return SectorReading(
        min(xs) if xs else None,
        ratio,
        clear_obs,
        stop_observed=stop_obs,
        clear_observed=clear_obs,
        clear_strict_observed=clear_strict_obs,
        center_observed=stop_center_ok and clear_center_ok,
        outer_relaxed_used=outer_relaxed_used,
        scan_alive=alive,
        stop_sub_ratios=stop_ratios,
        stop_sub_mins=(sub_mins[0], sub_mins[1], sub_mins[2]),
    )


def nearest(scan: dict, cfg: JudgeConfig) -> SectorReading:
    """360° 전체에서 가장 가까운 유효 물체 (제자리 회전 안전 확인용)."""
    return sector(scan, 0.0, math.pi, cfg)


def read_sectors(scan: dict, cfg: JudgeConfig) -> tuple[SectorReading, SectorReading, SectorReading]:
    """(정면 통로, 왼쪽, 오른쪽) 구역 값을 돌려준다."""
    return (front_corridor(scan, cfg),
            sector(scan, cfg.side_center_angle, cfg.side_half_angle, cfg),
            sector(scan, -cfg.side_center_angle, cfg.side_half_angle, cfg))


def _coverage_detail(scan: dict, look: float, cfg: JudgeConfig, tag: str) -> dict:
    """_coverage와 같은 기준으로 구간별(우·중·좌) 유효 비율과 실패 원인을 반환한다."""
    angle_min = float(scan["angle_min"])
    raw_step = float(scan["angle_step"])
    step = abs(raw_step)
    base = {"look_deg": round(math.degrees(look), 2)}
    if step > cfg.max_angle_step:
        return {**base, "ratios": [0.0, 0.0, 0.0], "good": [0, 0, 0],
                "expected": 0.0, "min_ratio": 0.0, "cause": "too_sparse"}
    good = [0, 0, 0]
    lo = hi = None
    for i, r in enumerate(scan["ranges"]):
        ang = _wrap(angle_min + i * raw_step)
        if abs(ang) > look + step:
            continue
        lo = ang if lo is None else min(lo, ang)
        hi = ang if hi is None else max(hi, ang)
        if abs(ang) <= look and _valid(r, cfg):
            good[0 if ang < -look / 3 else (2 if ang > look / 3 else 1)] += 1
    if lo is None or lo > -look + step or hi < look - step:
        return {**base, "ratios": [0.0, 0.0, 0.0], "good": good,
                "expected": 0.0, "min_ratio": 0.0, "cause": "truncated"}
    expected = max(1.0, (2 * look / 3) / step)
    raw_ratios = [min(1.0, g / expected) for g in good]
    ratios = [round(rt, 4) for rt in raw_ratios]
    outer_thr = min(cfg.min_valid_ratio, max(0.0, cfg.outer_min_valid_ratio))
    thresholds = (outer_thr, cfg.min_valid_ratio, outer_thr)
    # 실제 판단과 동일한 구역별 기준(중앙 min_valid_ratio, 좌·우 outer_thr)으로 미달 원인 판정
    failed = [(raw_ratios[idx] - thresholds[idx], idx) for idx in range(3) if raw_ratios[idx] < thresholds[idx]]
    if failed:
        # 중앙 미달을 우선 보고하고, 좌·우만 미달이면 기준 대비 부족 폭이 큰 쪽을 보고한다.
        center_fail = [f for f in failed if f[1] == 1]
        worst_idx = 1 if center_fail else min(failed)[1]
        side = ("right", "center", "left")[worst_idx]
        cause = f"low_valid:{tag}_{side}"
    else:
        cause = "ok"
    return {**base, "ratios": ratios, "good": good,
            "expected": round(expected, 2), "min_ratio": min(ratios),
            "outer_thr": round(outer_thr, 4), "cause": cause}


def scan_diag(scan: dict, cfg: JudgeConfig) -> dict:
    """판단 로직을 바꾸지 않고 스캔 관측 상태·원인(장애물 vs 미관측)을 진단한다."""
    ranges = scan["ranges"]
    n_beams = len(ranges)
    none_count = sum(1 for r in ranges if r is None)
    valid_count = sum(1 for r in ranges if _valid(r, cfg))
    front, left, right = read_sectors(scan, cfg)
    stop_d = _coverage_detail(scan, math.atan2(cfg.half_width, cfg.stop_dist), cfg, "stop")
    clear_d = _coverage_detail(scan, math.atan2(cfg.half_width, cfg.clear_dist), cfg, "clear")

    causes = []
    if front.min_m is not None and front.min_m < cfg.stop_dist:
        causes.append("obstacle_within_stop")
    elif front.min_m is not None and front.min_m < cfg.clear_dist:
        causes.append("obstacle_within_clear")
    if not front.observed:
        if stop_d["cause"] != "ok":
            causes.append(stop_d["cause"])
        elif clear_d["cause"] != "ok":
            causes.append(clear_d["cause"])
        if not front.scan_alive:
            causes.append("scan_dead")
        elif stop_d["cause"] == "ok" and clear_d["cause"] == "ok":
            causes.append("unobserved")
    cause = "+".join(causes) if causes else "ok"

    return {
        "n_beams": n_beams,
        "angle_min": round(float(scan["angle_min"]), 5),
        "angle_step": round(float(scan["angle_step"]), 5),
        "valid_count": valid_count,
        "none_count": none_count,
        "invalid_other_count": n_beams - valid_count - none_count,
        "front_m": round(front.min_m, 4) if front.min_m is not None else None,
        "observed": front.observed,
        "stop_observed": front.stop_observed,
        "clear_observed": front.clear_observed,
        "center_observed": front.center_observed,
        "outer_relaxed_used": front.outer_relaxed_used,
        "scan_alive": front.scan_alive,
        "stop": stop_d,
        "clear": clear_d,
        "left_m": round(left.min_m, 4) if left.min_m is not None else None,
        "left_valid_ratio": round(left.valid_ratio, 4),
        "right_m": round(right.min_m, 4) if right.min_m is not None else None,
        "right_valid_ratio": round(right.valid_ratio, 4),
        "diag_causes": causes,
        "diag_cause": cause,
    }
