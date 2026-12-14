# tools/

공통 점검 스크립트와 개발 보조 도구입니다.

- 영역: **공통**
- 예정: **가짜 상대** — `mock_robot/` (서버 개발용 가짜 로봇: 녹화한 `/scan`·`/odom`을 rosbridge처럼 발행, 명령 기록), 가짜 서버 (판단 개발용: 녹화한 `/scan`을 규약 B `sensor`로 재생), `check_link.sh` (구간별 연결 점검)
- 관련 change: `add-pi-hub`, `add-web-remote-control`, `add-corridor-autonomy`
- 녹화 파일(rosbag, 영상)은 저장소에 넣지 않습니다.

## check_link.sh (pi-hub 4.5 연결 점검)

서버(파이1)에서 실행합니다. ping, 로봇 rosbridge 접속, `/odom` 주기, 서버↔판단·서버↔로봇 연결 상태를 차례로 보여 줍니다. 읽기만 하고 주행 명령은 보내지 않습니다.

```
ROBOT_HOST=<로봇 주소> JUDGE_HOST=<파이2 주소> STELLA_WEB_TOKEN=<토큰> bash tools/check_link.sh
```

- 연결 상태는 실행 중인 `stella_web`에서 읽으므로 서버를 먼저 켭니다.
- `/odom`은 10 Hz로 줄여 3초 동안 받고, 8 Hz 이상이면 정상입니다 `[제안]`.
- 모두 정상이면 종료 코드 0, 실패하거나 점검하지 못한 항목이 있으면 1입니다.
- 주소와 토큰은 저장소에 쓰지 않습니다. 다른 설정은 스크립트 첫머리에 있습니다.
