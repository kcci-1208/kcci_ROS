# web/

서버(라즈베리파이 1번, 파이1)에서 실행되는 웹 서버·중계기와 Windows 브라우저 UI입니다. 1단계(12/07~12/09)에는 파이1을 카메라 모듈 시험에 썼습니다.

- 영역: **서버**
- 예정: 중계기(로봇 rosbridge 접속 ↔ 판단에 `sensor`·`frame` 전달, `cmd` 수신, 구간별 끊김 감지·재연결), `api/` (`stella_web`: 웹 API·토큰 인증·브라우저 끊김 판정), `ui/` (상태·구간별 연결·자동 시작·정지·비상정지 화면; 수동 조종은 범위 밖)
- 관련 change: `add-web-remote-control`, `add-pi-hub`(중계기·재연결)
- 인터페이스: [docs/interfaces.md](../docs/interfaces.md) 규약 A(로봇), B(판단), C(브라우저)
- 담당: HSJ (서버 영역)

## api/ (web 2.1 골격)

| 파일 | 내용 |
|---|---|
| `stella_web.py` | 웹 API (규약 C). `GET /api/status`, `POST /api/estop`, `/api/` 토큰 인증 |
| `robot_link.py` | 로봇 rosbridge 접속 (규약 A). `/scan`·`/odom`·`/safety_state` 최신 값 보관, 1초마다 재접속, 서비스 호출(`/estop`). 중계기(pi-hub 4.7)도 쓸 예정 |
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
- `/api/`로 시작하는 요청에만 적용합니다. 화면 파일(HTML)은 브라우저가 처음 열 때 헤더를 붙일 수 없어 web 1.3에서 정합니다 `[미정]`.

| 옵션 | 기본 | 비고 |
|---|---|---|
| `--host` | `127.0.0.1` | `[제안]` 이 컴퓨터만. 파이1에서 PC가 접속하려면 `0.0.0.0` |
| `--port` | `8080` | `[제안]` |
| `--robot-url` | `ws://127.0.0.1:9090` | `[미정]` 로봇 rosbridge 주소 (규약 A) |
| `--stale` | `1.0` | `[제안]` 로봇 값이 이 시간(초) 동안 안 오면 `lost` |
| `--estop-timeout` | `1.0` | `[제안]` 로봇이 비상정지에 이 시간(초) 안에 답하지 않으면 `503` |
| `--no-auth` | 꺼짐 | `[제안]` 토큰 인증 끄기 (시험용) |

비상정지 (web 2.5)

```
curl -X POST -H "Authorization: Bearer <토큰>" -H "Content-Type: application/json" -d '{"engage":true}' http://127.0.0.1:8080/api/estop
```

- 판단을 거치지 않고 로봇 `/estop`(`std_srvs/SetBool`)을 바로 호출하고, 로봇이 확인하면 `{"engaged":true}`(해제는 `false`)를 돌려줍니다.
- 로봇이 연결되어 있지 않거나 `--estop-timeout` 안에 답하지 않으면 `503 {"error":"estop_not_confirmed"}`. 로봇이 `success:false`로 답해도 `503` `[제안]`.
- 요청 형식이 틀리면 `400 {"error":"bad_request"}` `[제안]`.

시험: `python -m unittest discover -s web/api -v`

Windows에서 `pip install -r requirements.txt`가 cp949 오류를 내면 `$env:PYTHONUTF8="1"`을 먼저 실행합니다.

### 아직 없는 것

- `POST /api/auto`(2.3). 비상정지 시 자동 모드 끄기도 2.3에서 붙임 `[미정]`
- `auto`(판단 상태)와 `links.pi1_pi2`: 판단 연결(pi-hub 4.7) 이후. 지금은 `enabled:false`, `none`
- `sensors.camera`: 영상(pi-hub 4.8·4.9) 이후. 지금은 `none`
- `links.pc_pi1`: 요청이 들어오면 `ok`로 보냄. 브라우저 끊김 판정은 2.3
- `safety`: 로봇이 끊기면 `unknown` `[제안]`. 값 목록은 규약 A(safety 1.1)에서 확정
- `odom`: 로봇이 끊겨도 마지막 값을 그대로 보냄 `[제안]`
