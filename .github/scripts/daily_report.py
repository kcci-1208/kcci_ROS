#!/usr/bin/env python3
"""평일 아침 Slack #일일보고에 올리는 자동 일일 보고 (기본 보고).

GitHub 저장소의 데이터만 쓴다: 어제 병합된 PR, 열린 PR과 승인 상태, docs/schedule.md의 오늘 행.
위험·확인이 필요한 것 같은 판단 항목은 만들지 않는다(사람이 #pr요청에서 다룬다).

환경 변수
  SLACK_BOT_TOKEN  Slack 봇 토큰 (저장소 Secrets). 값을 출력하지 않는다.
  CHANNEL_ID       기본 C0CNM2B593L (#일일보고)
  GH_TOKEN         gh CLI 인증 (Actions에서는 github.token)
  DRY_RUN=1        Slack에 보내지 않고 본문만 출력
  FORCE=1          주말·공휴일·기간 밖 검사와 08:00 대기를 건너뜀 (시험용)
"""
import json
import os
import re
import subprocess
import sys
import time
import urllib.request
from datetime import datetime, timedelta, timezone

KST = timezone(timedelta(hours=9))
DAYS = "월화수목금토일"
HOLIDAYS = {"2026-12-25", "2027-01-01"}  # 한국 공휴일 (필요하면 추가)
LAST_DAY = "2026-12-23"  # 프로젝트 마감일. 이 날짜 이후는 보고하지 않는다.
POST_HOUR = 8  # 목표 게시 시각 (KST)
MAX_WAIT_S = 45 * 60  # 이보다 일찍 시작하면 기다리지 않고 바로 게시


def esc(text: str) -> str:
    """Slack 특수문자 이스케이프 (제목의 <!channel> 같은 문자가 멘션이 되지 않게)."""
    return text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def is_workday(d: datetime) -> bool:
    return d.weekday() < 5 and d.strftime("%Y-%m-%d") not in HOLIDAYS


def phase(d: datetime) -> str:
    key = d.strftime("%m-%d")
    if key <= "12-09":
        return "1단계: 카메라를 단 파이1에서 파이2로 보내는 통신을 시험하는 중"
    if key <= "12-16":
        return "2단계: 로봇을 연결하고 영역별로 만든 것을 짝지어 시험하는 중"
    if key <= "12-22":
        return "3단계: 웹 서버를 거쳐 전체를 연결하고 지면에서 시험하는 중"
    return "마감일: 최종 시험과 정리"


def clean_title(title: str) -> str:
    t = re.sub(r"^\w+(\([^)]*\))?:\s*", "", title)  # feat(web): 같은 머리말 제거
    t = re.sub(r"^(\d+\.\d+\s*)+", "", t)  # 작업 번호 제거
    t = re.sub(r"\s*\(#\d+\)\s*$", "", t)  # 끝의 (#번호) 제거 (번호는 따로 붙임)
    return esc(t.strip())


def gh_prs() -> list:
    out = subprocess.run(
        ["gh", "pr", "list", "--state", "all", "--limit", "80", "--json",
         "number,title,state,mergedAt,reviewDecision,isDraft"],
        check=True, capture_output=True, text=True, encoding="utf-8",
    ).stdout
    return json.loads(out)


def schedule_lines(today: datetime) -> list:
    """docs/schedule.md에서 오늘 행을 찾아 열 제목과 짝지어 돌려준다."""
    key = today.strftime("%m/%d")
    header = None
    lines = None
    # 개인 PC에서 돌릴 때는 작업 브랜치가 뒤처질 수 있어 origin/dev 의 일정표를 먼저 쓴다.
    try:
        shown = subprocess.run(
            ["git", "show", "origin/dev:docs/schedule.md"],
            capture_output=True, check=True, timeout=30)
        lines = shown.stdout.decode("utf-8").splitlines()
    except (OSError, subprocess.SubprocessError):
        lines = None
    if lines is None:
        try:
            with open("docs/schedule.md", encoding="utf-8") as f:
                lines = f.read().splitlines()
        except OSError:
            return ["일정표를 읽지 못했습니다."]
    for line in lines:
        if line.startswith("| 날짜"):
            header = [c.strip() for c in line.strip().strip("|").split("|")]
            continue
        if line.startswith(f"| **{key} ("):
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            out = []
            for i, cell in enumerate(cells[1:], start=1):
                cell = cell.replace("**", "").strip()
                if not cell or cell == "-":
                    continue
                label = header[i] if header and i < len(header) else f"열{i}"
                if len(cell) > 280:
                    cell = cell[:280].rstrip() + "…"
                out.append(f"• {esc(label)}: {esc(cell)}")
            return out or ["일정표의 오늘 행이 비어 있습니다."]
    return ["일정표에 오늘 행이 없습니다."]


def build(now: datetime) -> str:
    prev = now
    while True:
        prev = prev - timedelta(days=1)
        if is_workday(prev):
            break
    start = prev.replace(hour=0, minute=0, second=0, microsecond=0)
    end = now.replace(hour=0, minute=0, second=0, microsecond=0)

    prs = gh_prs()
    merged = []
    for p in prs:
        if p["state"] != "MERGED" or not p.get("mergedAt"):
            continue
        at = datetime.strptime(p["mergedAt"], "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=timezone.utc)
        if start <= at.astimezone(KST) < end:
            merged.append(p)
    merged.sort(key=lambda p: p["number"])
    opened = sorted((p for p in prs if p["state"] == "OPEN"), key=lambda p: p["number"])

    md = f"{now.month:02d}/{now.day:02d}({DAYS[now.weekday()]})"
    out = [f":sunrise: *{md} 일일 보고* · {phase(now)} (자동 보고)", "", "*어제 한 일*"]
    if merged:
        out.append(f"• 병합된 PR {len(merged)}건:")
        for p in merged:
            out.append(f"   - #{p['number']} {clean_title(p['title'])}")
    else:
        out.append("• 새로 병합된 PR 없음")
    out += ["", "*지금 상태*"]
    if opened:
        for p in opened:
            state = "승인됨" if p.get("reviewDecision") == "APPROVED" else "승인 대기"
            if p.get("isDraft"):
                state = "초안"
            out.append(f"• 열린 PR #{p['number']} {clean_title(p['title'])} — {state}")
    else:
        out.append("• 열린 PR 없음")
    out += ["", "*오늘 할 일* (일정표 원문)"] + schedule_lines(now)
    out += ["", "위험·확인이 필요한 것은 자동 보고에 없습니다. 요청과 결정은 #pr요청에서 해 주세요."]
    return "\n".join(out)


def post(text: str) -> None:
    token = os.environ.get("SLACK_BOT_TOKEN", "")
    if not token:
        sys.exit("SLACK_BOT_TOKEN 이 없습니다.")
    payload = json.dumps(
        {"channel": os.environ.get("CHANNEL_ID", "C0CNM2B593L"), "text": text}
    ).encode("utf-8")
    req = urllib.request.Request(
        "https://slack.com/api/chat.postMessage",
        data=payload,
        headers={"Authorization": f"Bearer {token}",
                 "Content-Type": "application/json; charset=utf-8"},
    )
    with urllib.request.urlopen(req, timeout=30) as resp:
        body = json.loads(resp.read().decode("utf-8"))
    if not body.get("ok"):
        sys.exit(f"Slack 오류: {body.get('error')}")  # 토큰·본문은 출력하지 않음
    print(f"게시 완료 ts={body.get('ts')}")


def main() -> None:
    force = os.environ.get("FORCE") == "1"
    dry = os.environ.get("DRY_RUN") == "1"
    now = datetime.now(KST)
    day = now.strftime("%Y-%m-%d")

    if not force:
        if not is_workday(now):
            print(f"{day} 휴무일이라 생략")
            return
        if day > LAST_DAY:
            print("프로젝트 기간 종료")
            return
        target = now.replace(hour=POST_HOUR, minute=0, second=0, microsecond=0)
        wait = (target - now).total_seconds()
        if 0 < wait <= MAX_WAIT_S and not dry:
            print(f"08:00까지 {int(wait)}초 기다림")
            time.sleep(wait)
            now = datetime.now(KST)

    text = build(now)
    if now.hour > POST_HOUR or (now.hour == POST_HOUR and now.minute >= 5):
        text += f"\n지연 게시(실행 시각 {now:%H:%M})"
    if dry:
        print(text)
        return
    post(text)


if __name__ == "__main__":
    main()
