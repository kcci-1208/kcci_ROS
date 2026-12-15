# stella_safety

STELLA N2 로봇의 안전 노드(ROS2 Humble·Foxy, ament_python). **`/cmd_vel`을 발행하는 유일한 노드**다.
토픽·형식은 [docs/interfaces.md](../../docs/interfaces.md) 규약 A가 기준이다.

> 로봇 OS를 20.04(Foxy)로 되돌리기로 했다(12/14). 이 패키지는 Humble·Foxy 양쪽에 있는 API와 Python 3.8 문법만 쓰도록 썼지만 **Foxy에서는 아직 빌드·시험하지 않았다**(미검증). 아래 빌드 절차의 작업 공간 이름(`colcon_ws_v2`)은 22.04에서 쓰던 것이라 재설치 뒤 환경에 맞게 바꾼다.

| 입력 | 동작 |
|---|---|
| `/cmd_vel_auto` (서버 → 로봇) | 0.5초 끊기면 0 속도(`mode: timeout`), 속도 상한(0.2 m/s, 1.5 rad/s)으로 자름 |
| `/estop` (SetBool 서비스) | `true` 발동: 모든 입력 무시하고 0 (`estop`), `false` 해제 |
| `/scan` | 정면 ±30° 최소 거리가 0.25 m 미만이거나 2초 이상 끊기면 **전진만** 막음. 끊김이 시작될 때 `/scan 이 N초 넘게 들어오지 않음`, 돌아올 때 `/scan 복구: N초 끊겼다가…`를 한 줄씩 로그에 남김(라이다 끊김 횟수를 세는 용도, `docs/robot-troubleshooting.md`) |

출력: `/cmd_vel` 20 Hz(정지 중에도 0을 계속), `/safety_state` 10 Hz(JSON: `mode`, `v`, `w`, `last_cmd_age`).
부팅 직후에는 명령이 올 때까지 0을 내보낸다(`boot`).

## 구성
- `stella_safety/core.py`: 판단 로직(ROS 없이 동작). 시간을 밖에서 넣어서 시험하기 쉽다.
- `stella_safety/safety_node.py`: ROS 노드. 메시지를 core에 넘기고 결과를 발행만 한다.
- `config/safety.yaml`: 파라미터. `launch/safety.launch.py`: 실행.
- `test/test_core.py`: 단위 테스트 27개.

## 시험 (ROS 없이, 어느 PC에서나)
```
cd robot/stella_safety
PYTHONPATH=. python -m unittest discover -s test -v      # Windows PowerShell: $env:PYTHONPATH='.'
```

## 로봇에서 빌드·실행
```
cd ~/colcon_ws_v2          # 작업 공간(저장소의 robot/stella_safety 를 src 에 복사하거나 링크)
colcon build --symlink-install --packages-select stella_safety
source ~/stella_env.sh && source install/setup.bash
ros2 launch stella_safety safety.launch.py
```
**바퀴를 띄운 상태에서만** 시험한다. 확인 항목은 PR의 "안전 영향" 칸에 결과를 적는다:
`/cmd_vel_auto` 끊기 → 0.5초 안에 0, `/estop true` → 즉시 0·입력 무시, 속도 상한, 라이다 가리기 → 전진만 막힘,
정지까지 걸린 시간 측정.

> 주의: `stella_md_node`와 `/cmd_vel`을 직접 발행하는 다른 노드(`teleop` 등)를 같이 켜지 않는다.
> 안전 노드가 켜져 있는 동안 `/cmd_vel`은 이 노드만 발행해야 한다.
