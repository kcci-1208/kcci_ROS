# web/

서버(라즈베리파이 1번, 파이1)에서 실행되는 웹 서버·중계기와 Windows 브라우저 UI입니다. 1단계(12/07~12/09)에는 파이1을 카메라 모듈 시험에 썼습니다.

- 영역: **서버**
- 예정: 중계기(로봇 rosbridge 접속 ↔ 판단에 `sensor`·`frame` 전달, `cmd` 수신, 구간별 끊김 감지·재연결), `api/` (`stella_web`: 웹 API·토큰 인증·브라우저 끊김 판정), `ui/` (상태·구간별 연결·자동 시작·정지·비상정지 화면; 수동 조종은 범위 밖)
- 관련 change: `add-web-remote-control`, `add-pi-hub`(중계기·재연결)
- 인터페이스: [docs/interfaces.md](../docs/interfaces.md) 규약 A(로봇), B(판단), C(브라우저)
- 사용설명서: [docs/web-guide.md](../docs/web-guide.md) (켜는 법, 화면 보는 법, 시험 시나리오)
- 담당: HSJ (서버 영역)

## ui/ (관제 화면, web 1.3·3.1·3.2)

서버를 실행하고 브라우저에서 `http://<서버 주소>:8080/`을 엽니다(같은 공유기 안, 파이1에서는 `--host 0.0.0.0`). 토큰을 한 번 입력하면 0.5초마다 `/api/status`를 읽어 글자로 보여 줍니다.

- 파일: `index.html`, `style.css`, `app.js`. 프레임워크나 인터넷에서 받는 파일이 없어 공유기에 인터넷이 없어도 열립니다 `[제안]`.
- 토큰은 그 탭에만 저장하고(sessionStorage) 주소에는 넣지 않습니다 `[제안]`. 탭을 닫거나 "토큰 지우기"를 누르면 지워집니다.
- 서버가 끊기면 "서버 끊김"을 표시하고 모든 값을 지웁니다. `/odom`이 끊기면 위치·속도를 지웁니다.
- 비상정지는 확인 없이 바로 보내고 항상 누를 수 있습니다. 비상정지 해제는 0.5~3초 사이에 한 번 더 눌러야 보냅니다 `[제안]`(web 3.1).
- 버튼의 결과와 자동 시작이 거절된 이유를 버튼 아래에 보여 줍니다. 답이 없거나 실패하면 "비상정지 확인 안 됨"을 표시합니다.
- 끊긴 구간과 센서는 빨간색입니다. 로봇이나 판단이 끊겼거나, 비상정지 중이거나, 안전 상태를 모르면 시작 버튼을 비활성화하고 이유를 보여 줍니다(web 3.2). 기준은 서버의 `409`와 같습니다.
- 로봇이 끊기면 전방 거리도 지웁니다. 판단이 예전 거리를 계속 보내기 때문입니다.

## 기록 (web 5.1, 선택)

- `api/events.py`: 서버 로그(`stella_web`·`relay`·`robot_link`)의 INFO 이상을 최근 200줄만 모아 규약 C `GET /api/log`로 돌려줍니다. 같은 문구가 연달아 나오면 한 줄로 합치고, 주소는 `(주소)`로 가립니다 `[제안]`.
- 화면 맨 아래 **기록** 칸이 2초마다 읽어 최근 20줄을 보여 줍니다 `[제안]`. 메모리에만 두므로 서버를 다시 켜면 지워집니다.

## deploy/ (파이1 자동 시작, web 4.1)

- `stella-web.service`: systemd 설정. 웹 서버와 중계기는 한 프로그램이라 하나만 있습니다. 꺼지면 2초 뒤 다시 켭니다 `[제안]`.
- `install.sh`: 패키지 설치, 토큰 만들기, 자동 시작 등록. 토큰과 로봇 주소는 `/etc/stella-web.env`(root만 읽음)에만 둡니다 `[제안]`.
- 사용법은 [docs/web-guide.md](../docs/web-guide.md) 3-D. 12/16 파이1에서 설치·재부팅·강제 종료를 확인했습니다(가짜 로봇). 실제 로봇 주소로는 아직 시험하지 않았습니다.

## api/ (웹 API와 중계기)

| 파일 | 내용 |
|---|---|
| `stella_web.py` | 웹 API (규약 C). `GET /api/status`, `POST /api/auto`, `POST /api/estop`, `/api/` 토큰 인증 |
| `robot_link.py` | 로봇 rosbridge 접속 (규약 A). `/scan_reliable`·`/odom`·`/safety_state` 최신 값 보관, 10 Hz로 줄여 구독, 1초마다 재접속, `/cmd_vel_auto` 발행, 서비스 호출(`/estop`) |
| `relay.py` | 중계기 (pi-hub 4.7, 규약 A ↔ B). 판단 접속 대기, `sensor`·`enable` 송신, `cmd`·`state` 수신. `stella_web.py`가 함께 실행 |
| `test_relay.py` | 가짜 로봇과 시험용 판단을 붙여 중계·정지·끊김 확인 |
| `test_stella_web.py` | 가짜 로봇을 띄워 `GET /api/status` 확인 |

웹 라이브러리는 aiohttp를 씁니다 `[제안]` (`requirements.txt`).

### 실행 (로봇 없이, 저장소 루트에서)

```
python tools/mock_robot/mock_robot.py --quiet
export STELLA_WEB_TOKEN=<토큰>          # Windows: $env:STELLA_WEB_TOKEN="<토큰>"
python web/api/stella_web.py --robot-url ws://127.0.0.1:9090
curl -H "Authorization: Bearer <토큰>" http://127.0.0.1:8080/api/status
```

규약 C 형식의 JSON이 나옵니다. 토큰이 없거나 틀리면 `401 {"error":"unauthorized"}`입니다.

토큰 (web 2.2)
- 환경 변수 `STELLA_WEB_TOKEN` `[제안]`에서만 읽습니다. 저장소·로그·응답에 쓰지 않습니다. 토큰 값은 팀 밖에 공유하지 않습니다.
- 환경 변수가 없으면 서버가 시작하지 않습니다 `[제안]`. 이 컴퓨터에서만 시험할 때는 `--no-auth`로 끌 수 있습니다.
- `/api/`로 시작하는 요청에만 적용합니다. 화면 파일(`/`, `/ui/`)은 브라우저가 처음 열 때 헤더를 붙일 수 없어 토큰 없이 보냅니다 `[제안]`. 규약 C의 "모든 요청"과 달라 팀 확인이 필요합니다.

| 옵션 | 기본 | 비고 |
|---|---|---|
| `--host` | `127.0.0.1` | `[제안]` 이 컴퓨터만. 파이1에서 PC가 접속하려면 `0.0.0.0` |
| `--port` | `8080` | `[제안]` |
| `--robot-url` | `ws://127.0.0.1:9090` | `[미정]` 로봇 rosbridge 주소 (규약 A) |
| `--stale` | `1.0` | `[제안]` `/odom` 등이 이 시간(초) 동안 안 오면 `lost`. 스캔(`/scan_reliable`)은 규약 A의 0.5초 |
| `--estop-timeout` | `1.0` | `[제안]` 로봇이 비상정지에 이 시간(초) 안에 답하지 않으면 `503` |
| `--judge-host` | `127.0.0.1` | `[제안]` 이 컴퓨터만. 파이2가 접속하려면 `0.0.0.0` (아래 주의) |
| `--judge-port` | `8765` | `[제안]` 판단을 기다릴 포트. `hub/judge_client.py` 기본값과 같음 |
| `--judge-version` | `B-0.2` | 규약 B 버전. 지금 `hub/`는 `B-0.1`이라 붙여 시험할 때는 `B-0.1`로 맞춤 |
| `--max-v` | `0.15` | `[결정 필요]` 판단 `cmd`의 `v` 상한(m/s). 넘으면 무시 |
| `--browser-timeout` | `2.0` | 규약 C. 브라우저 요청이 이 시간(초) 동안 없으면 자동 모드를 끔 |
| `--no-auth` | 꺼짐 | `[제안]` 토큰 인증 끄기 (시험용) |

자동 시작·정지 (web 2.3)

```
curl -X POST -H "Authorization: Bearer <토큰>" -H "Content-Type: application/json" -d '{"enable":true}' http://127.0.0.1:8080/api/auto
```

- 켜지면 `{"enabled":true}`, 끄면(`false`) `{"enabled":false}`입니다. 끄기는 판단이 끊겨 있어도 성공합니다.
- 켤 수 없으면 `409`이고 이유를 함께 보냅니다 `[제안]`: `robot_lost`, `judge_lost`, `estop`, `safety_unknown`(안전 상태를 모름), `stopped`(켜는 사이에 정지가 들어옴).
- `GET /api/status`가 2초 동안 없으면 자동 모드를 끕니다. **위 명령만 실행하면 2초 뒤에 멈추므로** 관제 화면을 함께 열어 둡니다.
- 지금 규약은 브라우저를 구분하지 않습니다. 시작한 PC가 꺼져도 다른 PC가 화면을 열어 두었으면 계속 달립니다 `[미정]`.
- 로봇이 끊기거나(라이다 0.5초 끊김 포함), 로봇의 안전 상태(`/safety_state`)가 1초 동안 없거나, 비상정지가 걸려도 자동 모드를 끕니다 `[제안]`.
- 화면에서 비상정지를 누르면 **해제가 확인될 때까지** 시작을 거절합니다(`estop`). 로봇이 답하지 않아 `503`이 나온 경우도 같습니다 `[제안]`.
- 꺼진 뒤에는 연결이 돌아오거나 비상정지를 풀어도 저절로 출발하지 않습니다. 시작을 다시 요청해야 합니다.

비상정지 (web 2.5)

```
curl -X POST -H "Authorization: Bearer <토큰>" -H "Content-Type: application/json" -d '{"engage":true}' http://127.0.0.1:8080/api/estop
```

- 판단을 거치지 않고 로봇 `/estop`(`std_srvs/SetBool`)을 바로 호출하고, 로봇이 확인하면 `{"engaged":true}`(해제는 `false`)를 돌려줍니다.
- 로봇이 연결되어 있지 않거나 `--estop-timeout` 안에 답하지 않으면 `503 {"error":"estop_not_confirmed"}`. 로봇이 `success:false`로 답해도 `503` `[제안]`.
- 요청 형식이 틀리면 `400 {"error":"bad_request"}` `[제안]`.

끊김 감지와 재연결 (pi-hub 4.4)

- 로봇: 연결이 끊기거나 스캔(`/scan_reliable`)이 0.5초 없으면 `pi1_robot`이 `lost`입니다. 서버는 라이다 원본 `/scan`이 아니라 로봇의 `scan_relay`가 다시 내는 `/scan_reliable`을 받습니다(Foxy rosbridge가 `/scan`을 받지 못해서, 12/15). 로봇에서 `scan_relay`가 꺼져 있으면 로봇이 멀쩡해도 `lost`입니다. 끊긴 동안 1초마다 접속을 시도합니다(시도 1번은 최대 1초 `[제안]`).
- 전원이나 와이파이가 갑자기 끊겨 종료 신호가 오지 않으면, 1초 동안 조용할 때 ping을 보내고 0.5초 안에 답이 없으면 끊고 다시 접속합니다 `[제안]`.
- 판단: 서버는 기다리고 판단이 1초마다 다시 접속합니다. `cmd`가 0.5초 없거나 연결이 끊기면 `pi1_pi2`가 `lost`입니다.
- 라이다만 끊기면 `pi1_robot`과 `sensors.scan`만 `lost`이고 `odom`과 `safety`는 계속 표시됩니다.

자동 주행 값 (web 2.4)

- `auto.enabled`는 서버 중계기의 자동 모드이고, `state`·`reason`·`front_m`·`person`은 판단이 보낸 `state`의 값입니다.
- 판단이 끊기거나 `state`가 0.5초 동안 없으면 `[제안]` 네 값을 `null`로 보냅니다. 예전 값을 지금 값으로 오해하지 않게 하기 위해서입니다. 끊김은 `links.pi1_pi2`로 확인합니다.
- 규약 B에 없는 값(모르는 `state`, 숫자가 아닌 거리 등)은 그 값만 `null`로 바꿉니다 `[제안]`.

중계기 (pi-hub 4.7)

- 판단에 0.1초마다 `sensor`를 보냅니다. 로봇이 끊겼거나 스캔이 0.5초 동안 없으면 `robot_ok:false`입니다. 스캔은 약 7.6 Hz라 같은 스캔이 다시 나갈 수 있습니다.
- 로봇에는 정지 중에도 0.1초마다 `/cmd_vel_auto`를 보냅니다. 값이 바뀌면 바로 보냅니다 `[제안]`.
- 자동 모드가 꺼져 있거나 `[제안]`, 판단이 끊겼거나, `cmd`가 0.5초 동안 없으면 로봇에 0을 보냅니다. 뒤의 두 경우에는 자동 모드도 끄고, 다시 켜기 전에는 움직이지 않습니다.
- 판단은 1개만 받습니다 `[제안]`. 이미 붙어 있으면 새 접속을 거절합니다.
- `scan`은 줄이지 않고 보내고 `[제안]`, 측정 범위를 벗어난 값은 `null`로 바꿉니다.
- **주의:** 규약 B에는 판단 접속 인증이 없습니다. `--judge-host 0.0.0.0`으로 열면 같은 네트워크의 다른 기기도 판단으로 접속할 수 있습니다 `[미정]`.

시험: `python -m unittest discover -s web/api -v`

Windows에서 `pip install -r requirements.txt`가 cp949 오류를 내면 `$env:PYTHONUTF8="1"`을 먼저 실행합니다.

### 아직 없는 것

- 관제 화면의 시작·정지·비상정지 버튼: web 3.1
- 영상 `frame`과 `frame_req` 처리: pi-hub 4.9
- `sensors.camera`: 영상(pi-hub 4.8·4.9) 이후. 지금은 `none`
- `links.pc_pi1`: 요청이 들어오면 `ok`로 보냄. 끊기면 응답을 받을 브라우저가 없으므로 서버는 자동 모드만 끔
- `safety`: 로봇이 끊기면 `unknown` `[제안]`. 값 목록은 규약 A(safety 1.1)에서 확정
- `odom`: 로봇이 끊겨도 마지막 값을 그대로 보냄 `[제안]`
