<p align="center"><img src="docs/assets/logo.svg" width="120" alt="logo"></p>

# kcci_ROS

STELLA N2(ODROID-C4, Ubuntu MATE 20.04 + ROS2 Foxy)가 복도에서 장애물·사람을 감지해 정지하고 방향을 바꿔 돌아가는 자율 주행 시연을 만드는 프로젝트입니다.
구성: **로봇(ODROID) ↔ 서버(라즈베리파이 1번: 웹·중계) ↔ 판단(라즈베리파이 2번)**, PC(브라우저)는 서버에 접속. 판단은 로봇과 직접 연결하지 않고 모든 값과 명령이 서버를 거칩니다(장치 4개, 규약 3개). 기간: 2026-12-07 ~ 12-23.

## 문서
| 문서 | 내용 |
|---|---|
| [docs/project-brief.md](docs/project-brief.md) | **기획서**: 목표, 청사진, 범위, 협업 규칙 (처음 들어왔을 때) |
| [docs/contracts-draft.md](docs/contracts-draft.md) | 기획서 부록: 규약 A·B·C v0.1 초안, 영역별 작업 분류표, 회의 안건 |
| [docs/plan.md](docs/plan.md) | 계획서(기준 문서): 범위, 완료 기준, 목표 시간, 위험, 검증 계획, 결정 목록 |
| [docs/roadmap.md](docs/roadmap.md) | 일정: 진행 단계, 마일스톤, 영역별 계획, 게이트 |
| [docs/schedule.md](docs/schedule.md) | 날짜 × 영역별 할 일과 예상 시간 |
| [docs/architecture.md](docs/architecture.md) | 시스템 구성 (장치 4개, 규약 3개), 네트워크, 안전 계층 |
| [docs/interfaces.md](docs/interfaces.md) | 규약 A·B·C: 장치 사이 메시지와 웹 API |
| [docs/web-guide.md](docs/web-guide.md) | 웹 서버 사용설명서: 켜는 법, 화면 보는 법, 시험 시나리오 |
| [docs/team.md](docs/team.md) | 팀 운영: 영역 할당, 브랜치, PR, Slack |
| [docs/proposal.md](docs/proposal.md) | 제출용 기획서(양식, 12/03) |
| [openspec/project.md](openspec/project.md) | 프로젝트 맥락과 구조 결정 |
| [openspec/changes/](openspec/changes) | 작업 정의 (담당·기한·예상·완료 기준) |

## 디렉터리
`robot/`(로봇 영역), `web/`(서버 영역: 웹 서버·중계기·UI), `hub/`(판단 영역), `tools/`(가짜 상대·점검), `docs/`, `openspec/`

## 작업 단위 (OpenSpec change)
작업은 **영역**(로봇 / 서버 / 판단 / 공통) 단위로 맡습니다. 각 `tasks.md`의 작업 제목 앞에 `[로봇]`·`[서버]`·`[판단]`·`[공통]` 표시가 있습니다.

| change | 주 영역 |
|---|---|
| `verify-robot-baseline`, `add-robot-safety` | 로봇 |
| `add-web-remote-control` | 서버 |
| `add-corridor-autonomy` | 판단 |
| `add-pi-hub` | 장치 연결 (로봇 rosbridge, 서버 중계기, 파이 환경) |
| `setup-team-workflow` | 공통 |

## 브랜치
`main` ← `dev` ← 개인 브랜치(`HSJ`, `JSH`, `CJW`). PR로만 병합합니다.

## 상태
1단계(파이 간 통신 시험, 12/07~12/09)를 진행했고, 12/10에 규약과 영역 담당을 정한 뒤 각 영역을 가짜 상대로 개발합니다. 로봇은 12/10에 Ubuntu 22.04로 다시 설치했다가, 라이다 끊김이 반복되어 12/14에 제조사 지원 버전(20.04, Foxy)으로 되돌리기로 했습니다. 20.04에서 설정과 rosbridge 연결을 다시 확인할 예정입니다. 진행률은 `openspec list`로 확인합니다.
