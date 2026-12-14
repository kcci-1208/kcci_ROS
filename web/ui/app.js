"use strict";
// 관제 화면 골격 (web 1.3). 규약 C: 0.5초마다 GET /api/status를 부른다.
// 버튼 동작은 web 3.1, 끊긴 구간 색 표시와 시작 버튼 비활성은 web 3.2에서 붙인다.

const POLL_MS = 500;
const TIMEOUT_MS = 2000;          // [제안] 이 시간 안에 답이 없으면 서버 끊김으로 표시
const TOKEN_KEY = "stella_token"; // [제안] 이 탭에만 저장(sessionStorage). 탭을 닫으면 지워진다

const $ = (id) => document.getElementById(id);
const fields = [...document.querySelectorAll("[data-field]")];

const LINK = { ok: "정상", lost: "끊김", none: "없음" };
const number = (unit, digits) => (v) => `${v.toFixed(digits)} ${unit}`;

// 값 → 표시할 글자. 목록에 없는 값은 받은 그대로 보여 준다.
const FORMAT = {
  "links.pc_pi1": LINK, "links.pi1_robot": LINK, "links.pi1_pi2": LINK,
  "sensors.scan": LINK, "sensors.odom": LINK, "sensors.camera": LINK,
  "auto.enabled": (v) => (v ? "켜짐" : "꺼짐"),
  "auto.state": { IDLE: "대기", FORWARD: "전진", STOP: "정지", TURN: "회전" },
  "auto.reason": {
    none: "없음", obstacle_front: "앞에 장애물", person: "사람", no_free_space: "빈 공간 없음",
    turn_timeout: "회전 시간 초과", link_lost: "연결 끊김", robot_lost: "로봇 끊김", disabled: "자동 모드 꺼짐",
  },
  "auto.front_m": number("m", 2),
  "auto.person": (v) => (v ? "있음" : "없음"),
  "safety": { ok: "정상", timeout: "명령 끊김", estop: "비상정지", boot: "명령 대기", unknown: "모름" },
  "odom.x": number("m", 2), "odom.y": number("m", 2), "odom.yaw": number("rad", 2),
  "odom.v": number("m/s", 2), "odom.w": number("rad/s", 2),
};

function text(name, value) {
  if (value === null || value === undefined) return "–";
  const f = FORMAT[name];
  if (typeof f === "function") {
    try { return f(value); } catch { return String(value); }
  }
  return Object.hasOwn(f, value) ? f[value] : String(value);
}

/** status가 null이면 모든 값을 지운다. 예전 값을 지금 값으로 오해하지 않게 하기 위해서다. */
function render(status) {
  // 서버는 /odom이 끊겨도 마지막 odom을 보낸다
  if (status && status.sensors?.odom !== "ok") status = { ...status, odom: null };
  for (const el of fields) {
    const name = el.dataset.field;
    el.textContent = text(name, name.split(".").reduce((o, k) => o?.[k], status));
  }
  if (!status) $("panel").querySelector('[data-field="links.pc_pi1"]').textContent = LINK.lost;
}

function notice(message, lost = false) {
  if ($("notice").textContent !== message) $("notice").textContent = message;
  $("notice").classList.toggle("lost", lost);
}

let token = sessionStorage.getItem(TOKEN_KEY);
let timer = null;
let round = 0;      // 토큰을 바꾸면 올린다. 그 전에 보낸 요청의 답은 버린다

function askToken(error = "") {
  round++;
  clearTimeout(timer);
  token = null;
  sessionStorage.removeItem(TOKEN_KEY);
  render(null);
  $("panel").hidden = true;
  $("forget").hidden = true;
  $("login").hidden = false;
  $("login-error").textContent = error;
  notice("접속 토큰을 입력하세요");
  $("token").value = "";
  $("token").focus();
}

async function poll() {
  const mine = round;
  const started = Date.now();
  let status = null;
  let code = null;
  try {
    const r = await fetch("/api/status", {
      headers: token ? { Authorization: `Bearer ${token}` } : {},
      cache: "no-store",
      signal: AbortSignal.timeout(TIMEOUT_MS),
    });
    code = r.status;
    if (r.ok) status = await r.json();
  } catch { /* 연결 실패·시간 초과: status가 null로 남는다 */ }
  if (mine !== round) return;

  if (code === 401) {
    askToken(token ? "토큰이 맞지 않습니다" : "");
    return;
  }
  // 서버가 답한 뒤에만 화면을 연다. 인증을 끈 서버(--no-auth)는 토큰 없이 바로 열린다
  if (status) {
    $("login").hidden = true;
    $("panel").hidden = false;
    $("forget").hidden = !token;
  }
  render(status);
  if (status) notice("서버 연결됨");
  else notice(code === null ? "서버 끊김. 다시 연결하는 중" : `서버 오류 (${code}). 다시 시도하는 중`, true);
  timer = setTimeout(poll, Math.max(0, POLL_MS - (Date.now() - started)));
}

$("login").addEventListener("submit", (e) => {
  e.preventDefault();
  const value = $("token").value.trim();
  if (!/^[\x21-\x7e]+$/.test(value)) {     // HTTP 헤더에 넣을 수 없는 글자
    $("login-error").textContent = "토큰은 공백 없는 영문·숫자·기호여야 합니다";
    return;
  }
  round++;
  clearTimeout(timer);
  token = value;
  sessionStorage.setItem(TOKEN_KEY, value);
  $("token").value = "";
  $("login-error").textContent = "";
  notice("서버에 연결하는 중");
  poll();
});
$("forget").addEventListener("click", () => askToken());

poll();
