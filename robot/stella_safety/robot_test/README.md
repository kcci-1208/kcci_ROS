# robot_test (로봇에서 직접 돌리는 거치대 시험)

`stella_safety`를 로봇에서 시험하는 스크립트다. **바퀴를 띄운 상태에서만** 실행한다. 로봇 안에서 `/cmd_vel_auto`로 명령을 내고 `/cmd_vel`, `/safety_state`의 반응을 잰다.
서버(파이1)가 켜져 있으면 중계기가 `/cmd_vel_auto`에 0 명령을 계속 보내 결과가 섞이므로 **서버를 끄고** 한다(안전 노드는 발행자를 구분하지 않고 마지막 값을 쓴다).

```
source /opt/ros/foxy/setup.bash && source ~/colcon_ws/install/setup.bash
python3 -u bench_basic.py      # 타임아웃(1회)·비상정지·속도 상한
python3 -u bench_timeout.py    # 타임아웃 정지 시간 3회(라이다가 정상인 구간만 유효로 센다)
python3 -u bench_near.py       # 25초 동안 0.1 m/s를 보내며 정면 가까운 물체에 전진이 막히는지 (정면에 손을 가져다 댄다)
```

- 시험은 `/estop`을 쓰고 해제하며, 마지막에 0 속도로 끝난다.
- `bench_*`는 12/15 시험에서 쓴 것을 그대로 옮겼다. 결과: `docs/baseline.md` §7.

## 12/22에 추가한 스크립트

| 스크립트 | 용도 | 조건 |
|---|---|---|
| `bench_near_hold.py` | 가깝다가 측정 불가(`None`)가 된 정면에서 전진이 계속 막히는지 (45초) | 바퀴 공중 |
| `bench_estop_moving.py` | 0.1 m/s로 도는 중 `/estop`을 걸어 정지 시간(서비스, `/cmd_vel`, `/odom`)을 잰다 (5회) | 바퀴 공중, 서버·rosbridge 끔 |
| `bench_timeout_moving.py` | 0.1 m/s로 도는 중 명령을 끊어 타임아웃 정지 시간(`/cmd_vel`, `/odom`)을 잰다 (5회) | 바퀴 공중, 서버·rosbridge 끔 |
| `dds_watch.py` | 움직임 없이 안전 노드가 ROS 그래프에서 사라지는지 감시 (`python3 -u dds_watch.py 600`, `--cmd`를 붙이면 0.1 m/s 명령을 계속 보냄) | `--cmd`는 바퀴 공중 |
| `ground_stop.py` | **지면 시험**: 정면 벽을 향해 0.1 m/s로 전진하다 안전 노드가 막는 위치와 정지 거리를 잰다 | **바퀴가 땅에 닿음. 사람이 옆에서 전원을 바로 끌 수 있어야 한다.** `--check`는 움직이지 않고 시작 조건만 본다 |

- `ground_stop.py`는 정면이 0.9~3.0 m이고 `/scan`, `/odom`, `/safety_state`, `/estop`이 모두 보일 때만 출발하고, 이동 1.0 m, 정면 0.18 m 미만, 네 토픽 중 하나가 0.6초 넘게 끊기면 비상정지한다.
- **`ground_stop.py`는 첫 시도(12/22)에서 정지 거리를 재지 못했다**(`docs/robot-troubleshooting.md` 12/22 저녁). 그 뒤에 `/safety_state`·`/cmd_vel` 끊김 중단을 추가했는데, **추가한 뒤에는 한 번도 실행하지 않았다(미검증).**

