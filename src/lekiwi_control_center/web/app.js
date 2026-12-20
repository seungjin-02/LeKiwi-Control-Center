const $ = (id) => document.getElementById(id);
const names = [
  "어깨 회전",
  "어깨 높이",
  "팔꿈치",
  "손목 굽힘",
  "손목 회전",
  "그리퍼",
];
const sticks = [...document.querySelectorAll(".stick")];
const tabs = [...document.querySelectorAll("[data-tab]")];
let socket,
  state,
  timer,
  pending,
  tab = "drive",
  waiting = false;
const inputs = new Map();
let sentAt,
  lag,
  inspectPending = false;
if (location.hash === "#manage") tab = "manage";

names.forEach((name, i) => {
  const row = document.createElement("div");
  row.className = "row";
  row.innerHTML = "<span>" + name + "</span><output>—</output>";
  const range = document.createElement("input");
  range.type = "range";
  range.step = "0.1";
  range.setAttribute("aria-label", name + " 목표");
  range.onpointerdown = (e) => {
    if (state.mode !== "joint" || pending || state.fault || relaxTimer) return;
    range.setPointerCapture(e.pointerId);
    inputs.set(e.pointerId, { el: range, index: i, vector: Array(6).fill(0) });
  };
  range.oninput = () => {
    if (inputs.size) send();
  };
  range.onpointerup =
    range.onpointercancel =
    range.onlostpointercapture =
      (e) => {
        if (inputs.delete(e.pointerId)) action("stop");
      };
  row.append(range);
  for (const sign of [-1, 1]) {
    const button = document.createElement("button");
    button.dataset.j = i;
    button.dataset.sign = sign;
    button.textContent = sign === 1 ? "+" : "−";
    button.setAttribute("aria-label", name + button.textContent);
    row.append(button);
  }
  $("joints").append(row);
});

const wristSlider = $("wristTarget");
wristSlider.onpointerdown = (e) => {
  if (
    !state ||
    state.mode !== "eef" ||
    state.fault ||
    pending ||
    relaxTimer ||
    inputs.size
  )
    return;
  wristSlider.setPointerCapture(e.pointerId);
  inputs.set(e.pointerId, {
    el: wristSlider,
    index: 4,
    vector: Array(6).fill(0),
    wrist: true,
  });
};
wristSlider.oninput = () => {
  if ([...inputs.values()].some((item) => item.wrist)) send();
};
wristSlider.onpointerup =
  wristSlider.onpointercancel =
  wristSlider.onlostpointercapture =
    (e) => {
      if (inputs.delete(e.pointerId)) action("stop");
    };

const returnButton = $("initialReturn");
returnButton.onclick = () => {
  if (
    !state ||
    !["joint", "eef"].includes(state.mode) ||
    state.mode !== tab ||
    state.fault ||
    !state.initialReady ||
    pending ||
    relaxTimer
  )
    return;
  if (state.returning) action("stop");
  else action("return_pose", { mode: tab, speed: $("speed").valueAsNumber });
};
function clearInputs() {
  inputs.clear();
  sticks.forEach((s) => (s.firstElementChild.style.transform = ""));
  document.querySelectorAll(".held").forEach((b) => b.classList.remove("held"));
}
function send() {
  if (!state || waiting || socket.readyState !== 1) return;
  clearTimeout(timer);
  let msg = pending || { op: "heartbeat" };
  pending = null;
  const liveArm = state.live && (tab === "joint" || tab === "eef");
  const speed = $("speed").valueAsNumber;
  if (liveArm && msg.op === "mode" && msg.mode === tab) msg.speed = speed;
  if (msg.op === "heartbeat" && inputs.size && state.mode === tab) {
    const axes = Array(6).fill(0);
    const targets = Array(6).fill(null);
    for (const entry of inputs.values()) {
      if (entry.index !== undefined) {
        const delta = entry.el.valueAsNumber - state.q[entry.index];
        targets[entry.index] = entry.el.valueAsNumber;
        entry.vector[entry.index] =
          Math.abs(delta) < 0.2 ? 0 : Math.max(-1, Math.min(1, delta / 3));
      }
      entry.vector.forEach((v, i) => (axes[i] += v));
    }
    const factor = liveArm ? 1 : speed / 100;
    msg = {
      op: "move",
      mode: tab,
      axes: axes.map((v) => Math.max(-1, Math.min(1, v)) * factor),
    };
    if (liveArm) msg.speed = speed;
    if (tab === "joint" || tab === "eef") msg.targets = targets;
  }
  if (msg.mode === "eef" && (msg.op === "mode" || msg.op === "move"))
    msg.layout = "joint-pads-locked";
  if (
    msg.op === "heartbeat" &&
    liveArm &&
    state.mode === tab &&
    !state.fault &&
    !state.returning &&
    state.armRaw !== speed * 10
  ) {
    msg = { op: "speed", speed };
  }
  waiting = true;
  sentAt = performance.now();
  socket.send(JSON.stringify({ ...msg, stamp: state.stamp }));
  timer = setTimeout(() => socket.close(), 1800);
}
function action(op, extra = {}) {
  resetRelax();
  clearInputs();

  pending = { op, ...extra };
  send();
}
function render() {
  const s = state;
  const manage = tab === "manage";
  $("management").hidden = !manage;
  $("workspace").hidden = manage;
  if (manage) renderHealth(s);
  $("workspace").dataset.tab = tab;
  $("link").textContent = s.live ? "실기 연결" : "테스트 연결";
  $("info").textContent = s.fault
    ? "장비 오류 · 토크 미확인"
    : (s.mode === "idle" ? "대기" : "조작 중") +
      (s.torque ? " · 팔 토크 ON" : " · 팔 토크 OFF");
  tabs.forEach((b) => {
    b.setAttribute("aria-current", b.dataset.tab === tab ? "page" : "false");
    b.disabled =
      (!!s.stage && !s.fault) ||
      (!s.ready && ["joint", "eef"].includes(b.dataset.tab));
  });
  $("enable").hidden = manage || tab === "cal";
  $("enable").textContent = s.mode === tab ? "조작 종료" : "조작 시작";
  $("enable").disabled =
    s.health.missing || s.fault || (tab !== "drive" && !s.ready);
  $("relax").hidden = !s.torque || s.fault;
  $("pads").hidden = !["drive", "eef"].includes(tab);
  $("initialControl").hidden = !["joint", "eef"].includes(tab);
  returnButton.disabled = s.mode !== tab || s.fault || !s.initialReady;
  returnButton.textContent = s.returning ? "복귀 중지" : "초기 자세 복귀";
  returnButton.classList.toggle("held", s.returning);
  $("initialStatus").textContent = s.returning
    ? "자동 복귀 중"
    : s.atInitial
      ? "중앙 자세 도달"
      : s.initialReady
        ? "보정 중앙 자세"
        : "보정 및 조작 시작 필요";
  $("joints").hidden = tab !== "joint";
  $("calibration").hidden = tab !== "cal";
  $("speedBox").hidden = manage || tab === "cal";
  $("grip").hidden = tab !== "eef";
  $("wristControl").hidden = tab !== "eef";
  $("axisHint").hidden = tab !== "eef";
  wristSlider.disabled = s.mode !== "eef" || s.fault;
  if (s.bounds && ![...inputs.values()].some((item) => item.wrist)) {
    wristSlider.min = s.bounds[0][4];
    wristSlider.max = s.bounds[1][4];
    wristSlider.value = s.q?.[4] ?? s.simulation?.joints[4] ?? 0;
  }
  $("wristValue").textContent = s.q ? s.q[4] + "°" : "—";
  $("left").textContent = tab === "drive" ? "이동" : "어깨";
  $("right").textContent = tab === "drive" ? "회전" : "팔꿈치 · 손목";
  $("leftHint").textContent =
    tab === "drive" ? "앞뒤 · 좌우" : "↔ 어깨 회전 · ↕ 어깨 높이";
  $("hint").textContent =
    tab === "drive" ? "← 좌회전 · 우회전 →" : "↔ 팔꿈치 · ↕ 손목 굽힘";
  $("values").textContent =
    tab === "drive"
      ? ["전진", "좌측", "회전"]
          .map((k, i) => k + " " + Math.round(s.axes[i] * 100) + "%")
          .join("\n")
      : s.q
        ? s.q
            .slice(0, 4)
            .map((x, i) => names[i] + " " + x + "°")
            .join("\n")
        : "관절 각도 대기";
  document.querySelectorAll(".row output").forEach((el, i) => {
    el.textContent = s.q ? s.q[i] + (i === 5 ? "%" : "°") : "—";
    const slider = el.nextElementSibling;
    slider.disabled = s.mode !== "joint" || s.fault;
    if (s.bounds && ![...inputs.values()].some((item) => item.el === slider)) {
      slider.min = s.bounds[0][i];
      slider.max = s.bounds[1][i];
      slider.value = s.q?.[i] ?? s.simulation?.joints[i] ?? 0;
    }
  });
  document
    .querySelectorAll("[data-j]")
    .forEach((b) => (b.disabled = s.mode !== tab || s.fault));
  $("message").textContent =
    s.error ||
    (s.health.missing ? "모의 장애 · 조작 잠김" : "") ||
    (manage ? "정지 상태에서만 모터를 점검합니다" : "") ||
    (!s.ready && !s.stage
      ? "팔 조작 전 캘리브레이션을 완료하세요"
      : s.mode === "idle"
        ? "정지 상태"
        : "누르는 동안 이동");
  updateSpeed();
  renderCalibration(s);
  if (s.health.missing) $("step").disabled = true;
}
let retryTimer;
let disconnected = false;
function connect() {
  if (
    document.hidden ||
    disconnected ||
    (socket && socket.readyState !== WebSocket.CLOSED)
  )
    return;
  clearTimeout(retryTimer);
  $("retry").hidden = true;
  $("link").textContent = "연결 중";
  $("reason").textContent = "제어센터에 연결하고 있습니다.";
  const ws = new WebSocket("ws://" + location.host + "/control");
  socket = ws;
  let reason = "";
  ws.onmessage = (e) => {
    clearTimeout(timer);
    const data = JSON.parse(e.data);
    if (data.denied) {
      reason = data.denied;
      ws.close();
      return;
    }
    if (waiting) lag = Math.round(performance.now() - sentAt);
    if (!state && tab === "manage") inspectPending = true;
    if (!state && data.live) $("speed").value = 10;
    state = data;
    waiting = false;
    if (data.error || data.fault || data.mode === "idle") clearInputs();
    $("panel").hidden = false;
    $("offline").hidden = true;
    $("stop").disabled = false;
    render();
    if (
      inspectPending &&
      tab === "manage" &&
      state.mode === "idle" &&
      !state.stage &&
      !pending &&
      !state.fault
    ) {
      inspectPending = false;
      pending = { op: "inspect" };
    }
    timer = setTimeout(
      send,
      pending ? 0 : inputs.size && !state.live ? 24 : 55,
    );
  };
  ws.onclose = () => {
    clearTimeout(timer);
    clearInputs();

    pending = state = null;
    $("panel").hidden = true;
    $("offline").hidden = false;
    $("stop").disabled = true;
    $("retry").hidden = false;
    waiting = false;
    tab = "drive";
    resetRelax();
    $("link").textContent = reason ? "사용 중" : "연결 종료";
    $("reason").textContent =
      reason ||
      (disconnected
        ? "연결을 종료했습니다."
        : "연결이 끊겨 다시 연결하고 있습니다.");
    if (!reason && !disconnected && !document.hidden)
      retryTimer = setTimeout(connect, 1500);
  };
}
$("retry").onclick = () => {
  disconnected = false;
  connect();
};
tabs.forEach(
  (b) =>
    (b.onclick = () => {
      tab = b.dataset.tab;
      inspectPending = tab === "manage";
      action("mode", { mode: "idle" });
      render();
    }),
);
$("enable").onclick = () =>
  action("mode", { mode: state.mode === tab ? "idle" : tab });
$("stop").onpointerdown = () => action("mode", { mode: "idle" });
$("stop").onclick = (e) => {
  if (!e.detail) action("mode", { mode: "idle" });
};
let relaxTimer;
function resetRelax() {
  clearTimeout(relaxTimer);
  relaxTimer = null;
  $("relax").textContent = "토크 해제";
  $("relax").classList.remove("confirm");
  $("support").hidden = true;
}
$("relax").onclick = () => {
  if (relaxTimer) {
    action("relax");
    return;
  }
  action("stop");
  $("relax").textContent = "해제 확인";
  $("relax").classList.add("confirm");
  $("support").hidden = false;
  relaxTimer = setTimeout(resetRelax, 4000);
};
$("step").onclick = () => action($("step").dataset.op);
$("cancel").onclick = () => action("cancel");
$("exit").onclick = () => {
  disconnected = true;
  socket.close();
};
function updateSpeed() {
  const percent = $("speed").valueAsNumber;
  $("percent").value = percent + "%";
  const scale = (percent / 100) * (state?.gains?.[tab] ?? 1);
  const rate = (value) => Number((value * scale).toFixed(1));
  const labels = {
    drive: "이동 " + rate(120) + " mm/s · 회전 " + rate(25) + "°/s",
    joint: "관절 " + rate(18) + "°/s · 손목 회전 " + rate(22) + "°/s",
    eef: "관절 " + rate(18) + "°/s · 손목 회전 " + rate(22) + "°/s",
  };
  const applied =
    state?.live && state.mode === tab && tab !== "drive" && !state.fault
      ? state.returning
        ? " · 복귀 " + state.armRaw + " u"
        : " · 모터 설정 " +
          (state.armRaw === percent * 10 ? state.armRaw + " u" : "확인 중")
      : "";
  const displayedArmRaw =
    state?.returning && state.armRaw != null ? state.armRaw : percent * 10;
  $("rate").textContent =
    tab === "cal"
      ? ""
      : state?.live && tab !== "drive"
        ? "모터 속도 " +
          Number(((displayedArmRaw * 360) / 4096).toFixed(1)) +
          "°/s 환산" +
          applied
        : "목표 " + labels[tab] + applied;
}
$("speed").oninput = () => {
  updateSpeed();
  if (inputs.size) send();
};

function update(e, el) {
  const entry = inputs.get(e.pointerId);
  if (!entry || el !== entry.el) return;
  const a = entry.vector;
  if (el.dataset.j !== undefined) {
    a[Number(el.dataset.j)] = Number(el.dataset.sign);
    el.classList.add("held");
  } else {
    const r = el.getBoundingClientRect();
    const dx = (e.clientX - r.left - r.width / 2) / (r.width * 0.34);
    const dy = (e.clientY - r.top - r.height / 2) / (r.height * 0.34);
    const scale = Math.max(1, Math.hypot(dx, dy));
    let x = Math.abs(dx) < 0.1 ? 0 : dx / scale;
    let y = Math.abs(dy) < 0.1 ? 0 : dy / scale;
    if (tab === "eef") {
      // Lock once per outward gesture. Returning both axes to the dead zone
      // stops the joint and allows a new axis to be chosen.
      if (Math.max(Math.abs(dx), Math.abs(dy)) < 0.1) entry.axisLock = null;
      else if (!entry.axisLock)
        entry.axisLock = Math.abs(dx) >= Math.abs(dy) ? "x" : "y";
      if (entry.axisLock === "x") {
        x = Math.abs(dx) < 0.1 ? 0 : Math.max(-1, Math.min(1, dx));
        y = 0;
      } else if (entry.axisLock === "y") {
        x = 0;
        y = Math.abs(dy) < 0.1 ? 0 : Math.max(-1, Math.min(1, dy));
      } else {
        x = 0;
        y = 0;
      }
    }
    if (tab === "drive") {
      if (el === sticks[0]) {
        a[0] = -y;
        a[1] = -x;
      } else a[2] = -x;
    } else if (el === sticks[0]) {
      a[0] = -x;
      a[1] = y;
    } else {
      a[2] = x;
      a[3] = -y;
    }
    el.firstElementChild.style.transform =
      "translate(" +
      x * 94 +
      "%," +
      (tab === "drive" && el === sticks[1] ? 0 : y * 94) +
      "%)";
  }
}
for (const el of [...sticks, ...document.querySelectorAll("[data-j]")]) {
  el.oncontextmenu = (e) => e.preventDefault();
  el.onpointerdown = (e) => {
    if (
      state.mode !== tab ||
      state.fault ||
      pending ||
      relaxTimer ||
      [...inputs.values()].some((i) => i.el === el || i.wrist)
    )
      return;
    el.setPointerCapture(e.pointerId);
    inputs.set(e.pointerId, { el, vector: Array(6).fill(0), axisLock: null });
    update(e, el);
    send();
  };
  el.onpointermove = (e) => update(e, el);
  el.onpointerup =
    el.onpointercancel =
    el.onlostpointercapture =
      (e) => {
        if (!inputs.delete(e.pointerId)) return;
        el.classList.remove("held");
        if (el.firstElementChild) el.firstElementChild.style.transform = "";
        if (!inputs.size) action("stop");
        else send();
      };
}
window.onblur = () => {
  resetRelax();
  if (state && ["drive", "joint", "eef"].includes(state.mode)) action("stop");
};
window.onpagehide = () => socket?.close();
document.onvisibilitychange = () => {
  if (document.hidden) socket?.close();
  else connect();
};
const labels = [...names, "왼쪽 바퀴", "뒤 바퀴", "오른쪽 바퀴"];
let healthKey = "";
$("scan").onclick = () => action("inspect");
function renderHealth(s) {
  const h = s.health,
    d = h.sample;
  const key = JSON.stringify([h, s.ready, s.fault, s.mode]);
  if (healthKey === key) return;
  healthKey = key;
  $("machine").textContent = s.live
    ? h.robot + " · " + h.port
    : "LeKiwi · 모의 장비";
  $("endpoint").textContent =
    location.host + (s.live ? "" : " · 센서 수치는 예시입니다");
  $("scan").disabled = s.mode !== "idle" || s.fault || (s.live && h.age === 0);
  const value = (n, u) => (n == null ? "—" : n + u);
  const metrics = [
    ["CPU 온도", value(d?.cpu, " °C")],
    ["모터 최저 전압", value(d?.voltage, " V")],
    ["모터 최고 온도", value(d?.hottest, " °C")],
    ["웹 응답 시간", value(lag, " ms")],
  ];
  $("stats").replaceChildren(
    ...metrics.map(([name, v]) => {
      const cell = document.createElement("div");
      cell.innerHTML = "<small></small><strong></strong>";
      cell.firstChild.textContent = name;
      cell.lastChild.textContent = v;
      return cell;
    }),
  );
  const count = d?.torque.filter((t) => t != null).length;
  $("count").textContent = d ? count + " / 9" : "— / 9";
  $("count").className = count === 9 ? "good" : "warn";
  $("age").textContent = d ? h.age + "초 전 점검" : "미확인";
  $("motors").replaceChildren(
    ...labels.map((label, i) => {
      const t = d?.torque[i],
        el = document.createElement("div");
      el.className = t == null ? "unknown" : "";
      el.innerHTML =
        "<b>0" +
        (i + 1) +
        "</b>" +
        label +
        "<small>" +
        (t == null ? (d ? "무응답" : "미확인") : "토크 " + (t ? "ON" : "OFF")) +
        "</small>";
      return el;
    }),
  );
  $("condition").textContent = s.fault
    ? "장비 오류 · 전원과 연결 점검 후 현장에서 재시작"
    : h.missing
      ? "8번 무응답 · 모의 장애 복구 전까지 조작 잠김"
      : h.restore
        ? "중단된 캘리브레이션 복구 필요"
        : s.ready
          ? "캘리브레이션 완료"
          : "팔 조작 전 캘리브레이션 필요";
  $("events").textContent = h.events.slice(0, 4).join("\n");
  $("uptime").textContent =
    "가동 " + Math.floor(h.uptime / 60) + "분 " + (h.uptime % 60) + "초";
}
initCalibration();
window.onpageshow = connect;
connect();
