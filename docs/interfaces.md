# 인터페이스 정의 (규약 A·B·C)

장치 사이의 메시지 계약이다. 각 영역(로봇 / 서버 / 판단)이 서로 기다리지 않고 **가짜 상대**로 먼저 개발하기 위한 기준이다. **변경은 PR로만** 하고, 규약 양쪽 영역의 담당이 모두 승인한다.

- 구조(장치 4개, 규약 3개, 판단은 서버를 거쳐 로봇과 통신)는 **2026-12-10 확정**이다 ([plan.md](plan.md) §2, [architecture.md](architecture.md)).
- 메시지의 **세부 값**(주기, 끊김 판정 시간, 속도 상한, 필드 형식 등)은 **v0.1 초안**이다. 단, **규약 C는 2026-12-15에 C-1.0으로 확정**했다(§4). 전체 내용과 예시는 [contracts-draft.md](contracts-draft.md)에 있고, 회의·시험으로 값이 확정되면 이 문서로 옮기고 버전을 올린다.
- 표기: `[사실]` 저장소·공식 패키지에서 확인 / `[초안]` 이 프로젝트에서 정의, 값은 미확정 / `[결정 필요]` 회의·시험으로 정할 값
- 에이전트와 사람 모두 **규약에 없는 메시지 종류나 필드를 만들지 않는다.** 필요하면 규약 변경을 먼저 제안한다.

```mermaid
flowchart LR
    PC["PC 브라우저"] <-->|"규약 C · HTTP"| S["서버 (파이1)"]
    R["로봇 (ODROID · ROS2)"] <-->|"규약 A · rosbridge"| S
    S <-->|"규약 B · WebSocket"| J["판단 (파이2)"]
```

| 규약 | 구간 | 방식 | 승인 | 버전 |
|---|---|---|---|---|
| A | 로봇 ↔ 서버(파이1) | rosbridge v2 (WebSocket, JSON). 영상은 별도 채널 `[결정 필요]` | 로봇 담당 + 서버 담당 | v0.1 초안 |
| B | 서버(파이1) ↔ 판단(파이2) | WebSocket, JSON 텍스트 (영상 `frame`만 바이너리) | 서버 담당 + 판단 담당 | v0.2 초안 (영상 부분 HSJ·JSH 합의 12/11) |
| C | PC(브라우저) ↔ 서버(파이1) | HTTP + JSON, 토큰 인증 | 서버 담당 (+ 화면 사용자) | **C-1.0 확정** (2026-12-15) |

판단(파이2)은 로봇과 직접 통신하지 않는다. 브라우저에는 rosbridge를 노출하지 않는다. 비상정지는 규약 B를 거치지 않고 서버가 로봇에 바로 보낸다(규약 A `/estop`).

## 1. 로봇 안의 토픽 (ROS2, 로봇 내부)

| 토픽 | 타입 | 발행 → 구독 | 비고 |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | `stella_safety` → `stella_md_node` | [사실] 구독 확인. **발행은 `stella_safety`만** |
| `/odom` | `nav_msgs/Odometry` | `stella_md_node` → 전체 | [사실] frame `odom`→`base_footprint` |
| `/scan` | `sensor_msgs/LaserScan` | `ydlidar` → 전체 | [사실] frame `base_scan` |
| `/imu` | `sensor_msgs/Imu` | `stella_ahrs` → 전체 | [사실] frame `imu_link` |
| `/scan_reliable` | `sensor_msgs/LaserScan` | `stella_safety`의 `scan_relay` → 서버(rosbridge) | **확정(12/15, 로봇 담당 제안·서버 담당 승인, PR #51)** `/scan`을 내용 그대로 `RELIABLE`로 재발행. 라이다는 `BEST_EFFORT`로 내는데 Foxy rosbridge(1.1.2)는 `RELIABLE`로 구독해 `/scan`을 받지 못한다(12/15 실측) |
| `/camera` | `sensor_msgs/Image` | 공식 `stella_camera` → 전체 | 320×240, 10 Hz, 압축 없음 [초안: 공식 패키지 값, 실측 필요] |

## 2. 규약 A: 로봇 ↔ 서버(파이1) `v0.1 초안`

서버가 로봇의 rosbridge에 접속해 토픽을 구독·발행한다. rosbridge 포트는 **파이1에서만** 접속을 허용한다. rosbridge가 12/10 게이트에서 안 되면 로봇 쪽 Python 중계 프로그램이 같은 내용을 WebSocket JSON으로 보낸다(대안).

| 이름 | 타입 | 방향 | 주기 [초안] |
|---|---|---|---|
| **`/scan_reliable`** (12/15 `/scan`에서 변경, PR #51) | `sensor_msgs/LaserScan` | 로봇 → 서버 | 10 Hz (`throttle_rate` 100 ms), 줄여 보낼지 `[결정 필요]`. 12/15 실측: 로봇 안 7.2 Hz, rosbridge로 7.2 Hz. 서버(`web/api`)와 가짜 로봇(`tools/mock_robot`)은 이 이름을 쓴다. 로봇에서 `scan_relay`가 꺼지면 서버는 로봇 끊김(`lost`)으로 본다 |
| `/odom` | `nav_msgs/Odometry` | 로봇 → 서버 | 10 Hz로 줄여 구독 |
| `/safety_state` | `std_msgs/String` (JSON) | 로봇 → 서버 | 10 Hz |
| `/cmd_vel_auto` | `geometry_msgs/Twist` | 서버 → 로봇 | 10 Hz, 정지 중에도 0을 계속 보냄 |
| `/estop` | `std_srvs/SetBool` 서비스 | 서버 → 로봇 | 누를 때. `true` 발동, `false` 해제 |
| 영상 | `/camera` 그대로 또는 JPEG 별도 채널 | 로봇 → 서버 | 방식·해상도·fps `[결정 필요]` |

`/safety_state` 형식 [초안]: `{"mode":"ok","v":0.10,"w":0.0,"last_cmd_age":0.08}`, `mode`는 `ok` / `timeout` / `estop` / `boot`.

`stella_safety` 파라미터 [초안]: `timeout_s=0.5`(원본), 우선순위 `estop > auto`, `max_linear=0.2` m/s, `max_angular=1.5` rad/s(원본). 전방 근접 정지를 넣는다. 위 값과 아래 세부는 12/14 로봇 담당이 제안대로 정해 구현했고 **서버 담당 승인 대기**다(`robot/stella_safety/config/safety.yaml`).
- 전방 근접 정지: 정면 ±30° 안 가장 가까운 거리가 `front_stop_m=0.25` m 미만이면 **전진만 0**으로 막고 후진·회전은 허용한다. 값은 거치대·지면 시험으로 확정한다.
- `/scan`이 `scan_timeout_s=2.0`초 안 오면(라이다 끊김, 부팅 직후 포함) 앞을 모르는 것으로 보고 같은 방식으로 전진만 막는다. 명령(`/cmd_vel_auto`)이 살아 있으면 `mode`는 그대로 `ok`이고 `v`만 0이 된다.
- 비상정지 해제 직후에는 새 명령이 오기 전까지 `timeout`일 수 있다(해제가 곧 재출발이 아니다).
- 명령을 한 번도 받지 못한 `boot`에서는 `last_cmd_age`가 `null`이다 `[서버 담당 확인]`.

이상 상황, 시간 기준, 성능 목표, 대안의 세부: [contracts-draft.md 규약 A](contracts-draft.md#규약-a-로봇--서버파이1-v01-초안)

## 3. 규약 B: 서버(파이1) ↔ 판단(파이2) `v0.2 초안`

서버가 기다리고 판단이 접속한다. 모든 메시지에 `type`, `seq`, `t`(보낸 시각, 초)를 넣고, 접속 직후 양쪽이 `hello`로 버전을 확인한다.

| type | 방향 | 언제 [초안] | 내용 |
|---|---|---|---|
| `sensor` | 서버 → 판단 | 0.1초마다 | `scan`(줄일지 `[결정 필요]`), `odom`, `safety`(규약 A `mode`), `robot_ok` |
| `enable` | 서버 → 판단 | 시작·정지를 누를 때 + 접속 직후 1회 | `on: true/false` |
| `frame` | 서버 → 판단 | `frame_req on:true` 1번에 1장 (요청-응답) | 바이너리: 머리말 12바이트(프레임 ID 4 + 촬영 시각 8) + JPEG 1장 |
| `cmd` | 판단 → 서버 | 0.1초마다, 정지 중에도 0 | `v`, `w` (`v` 상한 `[결정 필요: 0.15 m/s 제안]`, 후진 없음) |
| `state` | 판단 → 서버 | 0.1초마다 | `state`, `reason`, `front_m`, `left_m`, `right_m`, `person` |
| `frame_req` | 판단 → 서버 | 라이다가 `[결정 필요: 1.0 m]` 안에서 장애물을 볼 때. 앞 프레임 처리를 마치면 다시 보냄 | `on: true`(최신 1장 요청) / `false`(그만) |
| `hello` | 양쪽 | 접속 직후 1회 | `role`, `version` |

- `state`: `IDLE` / `FORWARD` / `STOP` / `TURN`
- `reason`: `none` / `obstacle_front` / `person` / `no_free_space` / `turn_timeout` / `link_lost` / `robot_lost` / `disabled`
- `person`: `true` / `false` / `null`(모름)
- 정지·회전 기준값(`stop_dist`, `clear_dist`, `free_min`, 회전 속도)은 판단 내부 설정이며 규약에 넣지 않는다.
- 영상(v0.2): 서버는 프레임을 쌓지 않고 **최신 1장만** 보관했다가 요청이 오면 보낸다. 보낸 프레임에 대한 다음 요청이 오기 전에는 더 보내지 않는다. 판단은 촬영 후 **0.5초**가 지난 프레임의 결과를 `person: null`(모름)로 처리한다. 촬영 시각은 로봇 카메라(로봇 시계) 기준이라 시간 동기화(pi-hub 3.3, baseline 0.5)가 전제다. 근거: 12/10 파이 영상 시험(요청-응답 검출 지연 P95 278 ms, 순차 방식 1,738 ms).

메시지 예시, 이상 상황, 시간 규칙, 성능 목표의 세부: [contracts-draft.md 규약 B](contracts-draft.md#규약-b-서버파이1--판단파이2-v01-초안)

## 4. 규약 C: PC(브라우저) ↔ 서버(파이1) `C-1.0 확정 (2026-12-15)`

서버 코드(`web/api/stella_web.py`, `relay.py`, `robot_link.py`)와 화면(`web/ui`)이 이 내용대로 동작한다. 바꿀 때는 §6 변경 절차를 따른다.

### 연결과 인증

- HTTP + JSON. 같은 공유기 안에서만 접속하고 공용 인터넷에 열지 않는다.
- `/api/`로 시작하는 모든 요청에 `Authorization: Bearer <토큰>`이 필요하다. 없거나 틀리면 `401`.
- 화면 파일(`/`, `/ui/…`)은 브라우저가 처음 열 때 헤더를 붙일 수 없으므로 토큰 없이 보낸다. 화면 파일에는 비밀 값을 넣지 않는다.
- 토큰은 파이1에만 둔다(환경 변수 `STELLA_WEB_TOKEN`). 저장소·PR·댓글에 쓰지 않는다.

### API

| 메서드 · 경로 | 요청 | 성공 응답 | 실패 응답 |
|---|---|---|---|
| `GET /api/status` | – | `200`, 아래 예시 | `401` |
| `POST /api/auto` | `{"enable":true}` 켜기 / `false` 끄기 | `200` `{"enabled":true}` / `{"enabled":false}` | `400`, `401`, `409` |
| `POST /api/estop` | `{"engage":true}` 발동 / `false` 해제 | `200` `{"engaged":true}` / `{"engaged":false}` | `400`, `401`, `503` |
| `GET /api/log` (선택) | – | `200` `[{"t":1765780000.0,"msg":"..."}]` | `401` |

```json
{"auto":{"enabled":true,"state":"STOP","reason":"obstacle_front","front_m":0.42,"person":null},
 "odom":{"x":0.52,"y":0.01,"yaw":0.03,"v":0.0,"w":0.0},
 "safety":"ok",
 "links":{"pc_pi1":"ok","pi1_robot":"ok","pi1_pi2":"ok"},
 "sensors":{"scan":"ok","odom":"ok","camera":"none"}}
```

| 필드 | 값 |
|---|---|
| `auto.enabled` | `true` / `false` |
| `auto.state` | `IDLE` / `FORWARD` / `STOP` / `TURN` (규약 B `state`). 판단이 끊겼거나 `state`가 0.5초 없으면 `null` |
| `auto.reason` | `none` / `obstacle_front` / `person` / `no_free_space` / `turn_timeout` / `link_lost` / `robot_lost` / `disabled`, 모르면 `null` |
| `auto.front_m` | 0 이상의 m, 모르면 `null` |
| `auto.person` | `true` / `false`, 모르면 `null` |
| `odom` | `x`, `y`(m), `yaw`(rad), `v`(m/s), `w`(rad/s). 로봇 값을 받은 적이 없으면 `null` |
| `safety` | 규약 A `/safety_state`의 `mode`(`ok` / `timeout` / `estop` / `boot`). 로봇이 끊겼거나 1초 동안 오지 않으면 `unknown` |
| `links.*` | `ok` / `lost` / `none`(한 번도 연결된 적 없음). `pc_pi1`은 서버가 답했다는 뜻이라 항상 `ok`이고, 끊김은 화면이 스스로 판단한다 |
| `sensors.*` | `ok` / `lost` / `none`. `camera`는 영상 작업 전까지 `none` |
| `GET /api/log`의 `t` | 서버(파이1) 벽시계 초. 목록은 오래된 것부터, 서버를 다시 켜면 지워진다 |

### 오류 응답

실패하면 본문은 `{"error":"<이유>"}`이다.

| 코드 | `error` | 언제 |
|---|---|---|
| `400` | `bad_request` | 본문이 JSON이 아니거나 `enable`·`engage`가 참·거짓이 아님 |
| `401` | `unauthorized` | 토큰이 없거나 틀림 |
| `409` | `robot_lost` | 자동 시작 요청 때 로봇이 끊김 |
| `409` | `judge_lost` | 자동 시작 요청 때 판단이 끊김 |
| `409` | `estop` | 비상정지 중이거나, 화면에서 누른 비상정지의 해제가 아직 확인되지 않음 |
| `409` | `safety_unknown` | 로봇의 안전 상태를 모름 |
| `409` | `stopped` | 켜는 사이에 끊김이나 정지가 들어옴 |
| `503` | `estop_not_confirmed` | 로봇이 연결되어 있지 않거나, 1초 안에 답하지 않거나, 실패로 답함 |

### 규칙

- 자동 모드는 **시작 요청 이후에만** `/cmd_vel_auto`가 나가고, 정지·연결 끊김 시 즉시 멈춘다.
- 자동 끄기(`enable:false`)는 판단이 끊겨 있어도 항상 `200`이다.
- 브라우저는 0.5초마다 `GET /api/status`를 부른다. **2초** 동안 요청이 없으면 서버가 자동 모드를 끈다. 로봇의 `stella_safety`도 0.5초 안에 멈춘다(두 겹).
- 서버가 자동 모드를 스스로 끄는 경우: 브라우저 2초, 판단 `cmd` 0.5초(규약 B), 로봇 끊김(규약 A `/scan_reliable` 0.5초), 안전 상태 1초, 비상정지. **다시 켜지지 않으므로** 다시 출발하려면 자동 시작을 다시 누른다.
- 비상정지는 판단을 거치지 않고 서버가 로봇 `/estop`을 바로 부른다. 발동 요청을 받으면 로봇의 답을 기다리지 않고 자동 모드부터 끄고, 해제가 확인될 때까지 자동 시작을 `409 estop`으로 거절한다. 해제해도 자동 모드는 켜지지 않는다.
- 속도 값은 판단에서 한 번, 로봇에서 한 번 더 상한으로 자른다.

### 화면에 꼭 보여야 하는 것

- 비상정지 버튼은 언제나 누를 수 있고 확인을 묻지 않는다. 해제는 실수로 눌리지 않게 한 번 더 확인한다.
- 자동 시작·정지 버튼. 시작할 수 없는 상태(위 `409`와 같은 기준)면 시작 버튼을 비활성화하고 이유를 보인다.
- 구간별 연결 상태. 끊긴 구간은 빨간색이다.
- 판단 상태와 정지 이유, 전방 거리, 사람 여부, 안전 상태.
- 버튼이 실패하거나 답이 없으면 결과를 보인다(비상정지는 "비상정지 확인 안 됨").

### 알려진 한계 (다음 버전에서 다룸)

- 서버는 브라우저를 구분하지 않는다. 관제 화면이 여러 곳에 열려 있으면 하나를 닫아도 다른 곳의 요청 때문에 자동 모드가 유지된다. **관제 화면은 한 곳에서만 연다.**
- 영상 보기는 선택 과제이고 이 버전에는 없다.

## 5. 1단계 파이 간 통신 시험 기록

1단계(12/07~12/09)에 USB 카메라 → 파이1 → 파이2 영상 전송을 시험했다. TCP+JPEG 영상은 12/10에 추가로 시험했고, WebSocket 값 전송은 통합 시험(12/21)의 결과를 함께 적는다 (`add-pi-hub` 3.1, 3.2). 결과는 규약 B의 `frame` 전송과 영상 채널 결정에 쓴다. 모두 파이1 → 파이2, Wi-Fi이고 영상은 640×480이다.

| 방식 | 시험 | 처리 속도 | 지연 | 손실 | CPU (코어 1개 = 100%) |
|---|---|---|---|---|---|
| TCP+JPEG, 순차(계속 보내기) | 12/09 2회 (307초, 181초) | 17.65 FPS | 끝에서 끝까지는 측정 없음 | 계산하지 않음 (프레임 번호 없음) | 파이2 평균 97.2% / 96.2% (사람 검출 포함), 파이1 송출 12.8% (2차만) |
| TCP+JPEG, 순차(계속 보내기) | 12/10 1회 | 19.3 FPS | P95 1,738 ms, 500 ms 초과 99.5% | 0장 (2,171장이 프레임 번호로 1:1 일치) | 기록 없음 |
| TCP+JPEG, 요청-응답(요청 1번에 최신 1장) | 12/10 2회 (각 20초, 528장) | 14.6 / 11.2 FPS | P95 278 ms, 500 ms 초과 2.8% (15장) | 기록 없음 | 기록 없음 |
| WebSocket, 규약 B `sensor` 값 (영상 아님) | 12/21, 가짜 로봇 (11분 32초, 6,919건) | 약 10 Hz | 중앙값 4.9 ms, 최대 505.0 ms | 빠진 번호 0개. 늦어서 버린 것 348건 (5.0%) | 측정 없음 |

- **지연의 뜻:** 영상은 파이1 카메라 읽기 완료 → 파이2 사람 검출 완료다. `sensor`는 전송 지연이라 영상 값과 직접 비교하지 않는다. 촬영 → 주행 판단 0.5초는 이 시험으로 판정하지 않는다.
- **선택: 요청-응답.** 순차 방식은 프레임을 잃지는 않지만 파이2 앞에 약 30장(1.5초)이 쌓여 오래된 영상을 보게 된다. 요청-응답은 쌓이지 않고 처리 속도도 기준(5 FPS)을 넘는다. 규약 B v0.2의 `frame_req`/`frame`이 이 방식이다.
- **한계:** 두 방식은 시험 시각과 미리보기 설정이 달라 지연 감소가 모두 방식 차이 때문이라고 볼 수는 없다. 요청-응답은 회당 20초로 짧고 회차 차이(P95 215 / 430 ms)가 있다. 영상을 WebSocket·RTSP·ZeroMQ로 보낸 시험 기록은 없다.
- **출처:** JSH 시험 보고서(12/09, 12/10, 저장소에는 없음), `add-corridor-autonomy` 3.1 진행 기록(12/21).

## 6. 변경 절차

1. 규약 버전을 올리고(예: A-0.1 → A-0.2) 이 문서와 [contracts-draft.md](contracts-draft.md)(확정 후에는 `contracts/`)를 함께 고친다.
2. PR을 올리고 규약 양쪽 영역의 담당을 리뷰어로 지정한다. 두 사람이 모두 승인해야 병합한다.
3. 구현은 병합된 내용을 기준으로 맞춘다.
