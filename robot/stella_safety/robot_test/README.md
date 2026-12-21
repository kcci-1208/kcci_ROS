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
