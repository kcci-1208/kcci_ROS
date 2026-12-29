# tools/mock_robot — 가짜 로봇 (web 1.2)

로봇의 rosbridge를 흉내 내는 WebSocket 서버입니다. 서버(파이1)의 중계기·웹 서버를 로봇 없이 개발·시험할 때 씁니다. 나중에 접속 주소만 실제 로봇의 rosbridge로 바꿉니다.

- 기준: [docs/interfaces.md](../../docs/interfaces.md) §2 규약 A (v0.1 초안), [contracts-draft.md](../../docs/contracts-draft.md) 규약 A
- 프로토콜: rosbridge v2 중 `subscribe`, `unsubscribe`, `advertise`, `unadvertise`, `publish`, `call_service` → `service_response`, 오류는 `status`(level `error`)

| 방향 | 이름 | 타입 | 동작 |
|---|---|---|---|
| 가짜 로봇 → 서버 | `/scan_reliable` | `sensor_msgs/LaserScan` | 구독하면 7.6 Hz 발행 (로봇 실측, `throttle_rate` 반영). 실제 로봇은 `scan_relay`가 라이다 `/scan`을 이 이름으로 다시 낸다(12/15) |
| 가짜 로봇 → 서버 | `/odom` | `nav_msgs/Odometry` | 구독하면 10 Hz 발행 |
| 가짜 로봇 → 서버 | `/safety_state` | `std_msgs/String` (JSON) | 구독하면 10 Hz 발행, `{"mode","v","w","last_cmd_age"}` |
| 서버 → 가짜 로봇 | `/cmd_vel_auto` | `geometry_msgs/Twist` | 받은 값과 제한 적용 값을 기록 |
| 서버 → 가짜 로봇 | `/estop` | `std_srvs/SetBool` 서비스 | 기록하고 `{"success","message"}`로 응답 |

## 실행

저장소 루트에서 (Python 3.11 이상, 루트 `requirements.txt` 설치 후):

```
python tools/mock_robot/mock_robot.py                       # 127.0.0.1:9090
python tools/mock_robot/mock_robot.py --host 0.0.0.0        # 다른 장치(파이1 등)에서 접속
python tools/mock_robot/mock_robot.py --log <저장소 밖 경로>/mock_robot.jsonl
python tools/mock_robot/mock_robot.py --no-sim              # 완료 기준 기능만
```

기록은 한 줄에 하나씩 JSON(JSON Lines)으로 화면과 `--log` 파일에 남습니다: `connect`, `subscribe`, `advertise`, `cmd_vel_auto`, `estop`, `mode`, `status`, `disconnect`. 기록 파일과 녹화 파일은 저장소에 넣지 않습니다.

Windows에서 `pip install -r requirements.txt`가 `cp949` 오류로 실패하면 `$env:PYTHONUTF8 = "1"`을 먼저 설정합니다(파일의 한글 주석 때문).

## 시험

```
python -m unittest discover -s tools/mock_robot -v
```

구독 3종의 주기, 스캔 끊김 흉내, 가상 복도 스캔, 측정 안 됨(`0`) 표시, 녹화 재생, `/cmd_vel_auto` 기록·속도 제한, `/estop` 응답, 잘못된 토픽·서비스 오류, (시뮬레이션) mode 변화·비상정지 중 명령 무시·odom 이동을 확인합니다. 시뮬레이션을 끈 경우(`--no-sim`)도 함께 시험합니다.

## [제안] 시뮬레이션 (기본 켜짐)

완료 기준 밖이지만 서버의 끊김·비상정지 처리를 시험하려고 넣었습니다. `--no-sim`으로 끕니다.

- `/safety_state`의 `mode`: 시작 `boot` → 명령을 받으면 `ok` → 명령이 `--cmd-timeout`(0.5초) 동안 없으면 `timeout` → `/estop true`면 `estop`(해제 `false` 전까지 명령 무시, 기록에는 `ignored: true`). 규약 A-5·A-6 기준.
- 받은 속도(제한 적용 후)로 `/odom` 위치를 적분합니다.
- 스캔(`/scan_reliable`)은 가상 복도(앞 벽 `--front-wall` 2.0 m, 양옆 벽 `--half-width` 0.8 m)까지의 거리입니다. 앞으로 가면 앞 거리가 줄어듭니다. 벽을 뚫지 않게 위치만 막고 충돌은 표현하지 않습니다.

## 설정값

| 옵션 | 기본값 | 상태 |
|---|---|---|
| `--port` | 9090 | [제안] rosbridge 기본 포트. 실제 포트는 규약 A `[결정 필요]` |
| `--rate` | 10 Hz | 규약 A 초안 (`/odom`·`/safety_state`) |
| `--scan-rate` | 7.6 Hz | 12/12 로봇 실측([baseline.md](../../docs/baseline.md) §1) |
| `--scan-gap` | 없음 | `주기:길이`(초). `60:7`이면 60초마다 스캔이 7초 끊김. 실측은 몇 분에 한 번 약 7초 |
| `--cmd-timeout` | 0.5 s | 원본 (`stella_safety` `timeout_s`) |
| `--max-linear` | 0.2 m/s | [미정] 제안값 |
| `--max-angular` | 1.5 rad/s | 원본 |
| `--scan-points` | 719 | 12/23 로봇 녹화 실측 |
| `--range-min` / `--range-max` | 0.01 / 16.0 m | 12/23 로봇 녹화의 메시지 값. 0.12 m보다 가까우면 측정 안 됨(`0`)으로 보냄 |
| `--front-wall` / `--half-width` | 2.0 / 0.8 m | [제안] 가상 복도 |
| `--scan-file` / `--odom-file` | 없음 | 녹화한 메시지(JSON Lines, 한 줄에 rosbridge `msg` 하나)를 반복 재생 |

## 아직 실제와 다를 수 있는 것 [미정]

- 가상 복도는 모든 방향이 깨끗하게 측정됩니다. 12/23 로봇 녹화에서는 전체 점의 약 59%가 측정 안 됨(`0`)이었습니다. 실제와 비슷하게 보려면 녹화를 재생합니다.
- `advertise` 없이 `publish`하면 경고만 기록하고 받아들입니다. 실제 rosbridge 동작은 실측해야 합니다.

## 녹화 재생

```
python tools/mock_robot/mock_robot.py --scan-file <저장소 밖 경로>/scan.jsonl --odom-file <저장소 밖 경로>/odom.jsonl
```

- 값은 녹화 그대로 보내고 시각(`header.stamp`)만 지금으로 바꿉니다. 끝나면 처음부터 되풀이합니다.
- 스캔은 `--scan-rate`로 일정하게 나갑니다. 녹화 때의 끊김은 재현하지 않으므로 `--scan-gap`을 씁니다.
- 가짜 로봇이 명령을 받아도 녹화 값은 그에 맞게 변하지 않습니다. 장애물 앞 정지는 가상 복도로 시험합니다.
- 여러 곳에서 동시에 구독하면 녹화를 나눠 받습니다. 한 곳에서만 접속합니다.
- 12/29에 12/23 로봇 녹화(231초, 스캔 1,787개)로 서버와 판단까지 확인했습니다.
