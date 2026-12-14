"use strict";
// 관제 화면 (web 1.3, 3.1). 규약 C: 0.5초마다 GET /api/status를 부르고, 버튼은 POST /api/auto·/api/estop을 부른다.
// 끊긴 구간 색 표시와 시작 버튼 비활성은 web 3.2에서 붙인다.

const POLL_MS = 500;
const TIMEOUT_MS = 2000;          // [제안] 이 시간 안에 답이 없으면 서버 끊김으로 표시
const COMMAND_TIMEOUT_MS = 3000;  // [제안] 버튼 요청을 기다리는 시간. 서버의 비상정지 확인(1초)보다 길다
const CONFIRM_MS = 3000;          // [제안] 비상정지 해제는 이 시간 안에 한 번 더 눌러야 보낸다
const CONFIRM_MIN_MS = 500;       // [제안] 실수로 두 번 빠르게 눌러 해제되지 않게 한다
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
  resetControls();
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

// ---- 버튼 (web 3.1) ----
// 자동 시작 거절(409)의 이유. 서버 web/api/stella_web.py의 post_auto와 같은 목록
const REFUSED = {
  robot_lost: "로봇이 끊겨 있습니다",
  judge_lost: "판단이 끊겨 있습니다",
  estop: "비상정지 중입니다. 먼저 해제하세요",
  safety_unknown: "로봇의 안전 상태를 알 수 없습니다",
  stopped: "시작하는 사이에 정지가 들어왔습니다. 다시 시작하세요",
};
const ESTOP_FAILED = "비상정지 확인 안 됨. 로봇 전원을 직접 끄세요";
let confirmTimer = null;
let confirmAt = 0;
let lastPress = 0;      // 버튼을 누를 때마다 올린다. 늦게 온 예전 답이 새 결과를 덮지 않게 한다

/** kind: "" 진행 중, "good" 성공, "bad" 실패 */
function result(message, kind = "") {
  $("result").textContent = message;
  $("result").className = kind;
}

function unconfirmRelease() {
  clearTimeout(confirmTimer);
  confirmTimer = null;
  $("estop-release").textContent = "비상정지 해제";
}

function resetControls() {
  lastPress++;
  unconfirmRelease();
  result("");
  $("auto-start").disabled = false;
}

/** 돌려주는 값: {code, body}. 서버가 답하지 않으면 code가 null. 토큰이 바뀌었으면 null */
async function command(path, body) {
  const mine = round;
  let code = null;
  let answer = {};
  try {
    const r = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json", ...(token ? { Authorization: `Bearer ${token}` } : {}) },
      body: JSON.stringify(body),
      signal: AbortSignal.timeout(COMMAND_TIMEOUT_MS),
    });
    code = r.status;
    answer = await r.json();
  } catch { /* 연결 실패·시간 초과 */ }
  if (mine !== round) return null;
  if (code === 401) {
    askToken("토큰이 맞지 않아 명령을 보내지 못했습니다");
    return null;
  }
  return { code, body: answer ?? {} };
}

/** 버튼 하나의 공통 흐름. done(답)은 [글자, 종류]를 돌려준다 */
async function press(waiting, path, body, done) {
  const mine = ++lastPress;
  unconfirmRelease();
  result(waiting);
  const r = await command(path, body);
  if (r && mine === lastPress) result(...done(r));
}

// 비상정지는 확인을 묻지 않고, 어떤 상태에서도 누를 수 있다 (규약 C-4)
$("estop").addEventListener("click", () => press("비상정지 보내는 중", "/api/estop", { engage: true },
  (r) => (r.code === 200 && r.body.engaged === true ? ["비상정지했습니다", "good"] : [ESTOP_FAILED, "bad"])));

$("estop-release").addEventListener("click", () => {
  if (confirmTimer === null) {
    $("estop-release").textContent = "한 번 더 눌러 해제";
    confirmTimer = setTimeout(unconfirmRelease, CONFIRM_MS);
    confirmAt = Date.now();
    return;
  }
  if (Date.now() - confirmAt < CONFIRM_MIN_MS) return;
  press("비상정지 해제하는 중", "/api/estop", { engage: false },
    (r) => (r.code === 200 && r.body.engaged === false
      ? ["비상정지를 해제했습니다. 출발하려면 자동 시작을 누르세요", "good"]
      : ["비상정지 해제 확인 안 됨. 다시 시도하세요", "bad"]));
});

$("auto-start").addEventListener("click", async () => {
  $("auto-start").disabled = true;
  await press("자동 시작 보내는 중", "/api/auto", { enable: true }, (r) => {
    if (r.code === 200 && r.body.enabled === true) return ["자동 주행을 시작했습니다", "good"];
    if (r.code === 409) return [`시작할 수 없음: ${REFUSED[r.body.error] ?? r.body.error}`, "bad"];
    return ["시작을 확인하지 못했습니다. 화면의 자동 모드를 확인하세요", "bad"];
  });
  $("auto-start").disabled = false;
});

$("auto-stop").addEventListener("click", () => press("자동 정지 보내는 중", "/api/auto", { enable: false },
  (r) => (r.code === 200 && r.body.enabled === false
    ? ["자동 주행을 정지했습니다", "good"]
    : ["정지를 확인하지 못했습니다. 로봇이 움직이면 비상정지를 누르세요", "bad"])));

poll();
