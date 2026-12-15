# robot/

이동로봇(ODROID-C4)에 올라가는 코드입니다.

- 영역: **로봇**
- [`stella_safety/`](stella_safety/README.md) (ROS2 패키지) — `/cmd_vel` 유일 발행자, watchdog, 비상정지, 속도 제한, 전방 근접 정지, `/safety_state`. 코드와 단위 테스트는 있고 **로봇에서의 빌드·거치대 시험은 아직 안 했다**
- `stella_safety`의 `scan_relay`: `/scan`을 `RELIABLE` `/scan_reliable`로 재발행(rosbridge가 `/scan`을 못 받는 문제, 12/15)
- 예정: rosbridge 실행·접근 제한(파이1만), 로봇 카메라(`stella_camera`) 영상 송출 설정
- 관련 change: `add-robot-safety`, `verify-robot-baseline`, `add-pi-hub`(rosbridge·영상)
- 인터페이스: [docs/interfaces.md](../docs/interfaces.md) 규약 A (서버와 주고받는 메시지)
- 담당: 미정 (12/10 영역 담당 확정 후 기입)

**로봇이 움직이는 코드는 PR에서 작성자가 아닌 1명 이상 승인하고, 거치대 시험 결과를 적습니다.**
