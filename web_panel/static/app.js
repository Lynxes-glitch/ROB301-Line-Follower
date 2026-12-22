/* STM32 Line Follower Web Control Cockpit Client */

let ws = null;
let reconnectTimer = null;
let currentBleId = "RZ14";
let bleStatus = "disconnected";
let currentSpeed = 70;
let currentDriveMode = "AUTO";
let recording = false;
let recordedTelemetry = [];

let gridSelection = "goal";
let gridPath = [];
let gridRobot = null;

function setGridSelection(which) {
  gridSelection = which;
  document.getElementById("selectStart").classList.toggle("active", which === "start");
  document.getElementById("selectGoal").classList.toggle("active", which === "goal");
}

function selectGridPoint(point) {
  document.getElementById(gridSelection === "start" ? "gridStart" : "gridGoal").value = point;
  if (gridSelection === "start") setGridSelection("goal");
  planGridRoute();
}

function drawGrid() {
  const map = document.getElementById("gridMap");
  const start = document.getElementById("gridStart").value;
  const goal = document.getElementById("gridGoal").value;
  document.getElementById("selectStart").textContent = `Start: ${start}`;
  document.getElementById("selectGoal").textContent = `Destination: ${goal}`;
  map.replaceChildren();
  for (let row = 8; row >= 1; row--) {
    for (const column of "ABCD") {
      const point = `${column}${row}`;
      const button = document.createElement("button");
      button.type = "button";
      button.className = "grid-point";
      if (gridPath.includes(point)) button.classList.add("on-route");
      if (point === start) button.classList.add("is-start");
      if (point === goal) button.classList.add("is-goal");
      if (point === gridRobot) button.classList.add("is-robot");
      button.textContent = point;
      button.setAttribute("aria-label", `Intersection ${point}${point === gridRobot ? ", robot last reported here" : ""}`);
      button.onclick = () => selectGridPoint(point);
      map.appendChild(button);
    }
  }
}

function navigateGrid() {
  const target = document.getElementById("gridGoal").value;
  const start = document.getElementById("gridStart").value;
  const heading = document.getElementById("gridHeading").value;
  const status = document.getElementById("gridNavStatus");
  if (ws?.readyState !== WebSocket.OPEN || bleStatus !== "connected") {
    status.textContent = "Connect to the robot before starting navigation.";
    return;
  }
  gridRobot = null;
  drawGrid();
  status.textContent = `Sending ${start} to ${target}; waiting for robot.`;
  sendWs({ type: "navigate", start, target, heading });
}

function planGridRoute() {
  const start = document.getElementById("gridStart").value;
  const goal = document.getElementById("gridGoal").value;
  const queue = [[start]];
  const seen = new Set([start]);
  while (queue.length) {
    const path = queue.shift();
    const point = path[path.length - 1];
    if (point === goal) { gridPath = path; break; }
    const x = point.charCodeAt(0) - 65, y = Number(point[1]) - 1;
    // BFS visits vertical edges first, matching the robot's route choice.
    for (const [dx, dy] of [[0, 1], [0, -1], [1, 0], [-1, 0]]) {
      const nx = x + dx, ny = y + dy;
      if (nx < 0 || nx > 3 || ny < 0 || ny > 7) continue;
      const next = `${String.fromCharCode(65 + nx)}${ny + 1}`;
      if (!seen.has(next)) { seen.add(next); queue.push([...path, next]); }
    }
  }
  const first = gridPath[1];
  const heading = document.getElementById("gridHeading").value;
  const opposite = first && ((heading === "N" && first[1] < start[1]) || (heading === "S" && first[1] > start[1]) || (heading === "E" && first[0] < start[0]) || (heading === "W" && first[0] > start[0]));
  document.getElementById("gridRouteResult").textContent = `${gridPath.join(" → ")} · ${(gridPath.length - 1) * 57} cm${opposite ? " · Reorient robot: 180° turn is not calibrated." : ""}`;
  drawGrid();
}

// Chart Data Buffers
const MAX_CHART_POINTS = 100;
const historyError = new Array(MAX_CHART_POINTS).fill(0);
const historyLeftPwm = new Array(MAX_CHART_POINTS).fill(70);
const historyRightPwm = new Array(MAX_CHART_POINTS).fill(70);

// Canvas
let canvas, ctx;

document.addEventListener("DOMContentLoaded", () => {
  initCanvas();
  planGridRoute();
  connectWebSocket();
  initKeyboardShortcuts();
});

function getWsUrl() {
  const host = window.location.hostname || "localhost";
  return `ws://${host}:8765`;
}

function connectWebSocket() {
  const wsUrl = getWsUrl();
  console.log(`[WS] Connecting to ${wsUrl}...`);

  try {
    ws = new WebSocket(wsUrl);
  } catch (err) {
    console.error("[WS] Connection failed:", err);
    scheduleReconnect();
    return;
  }

  ws.onopen = () => {
    console.log("[WS] Connected to backend!");
    clearTimeout(reconnectTimer);
    addLogLine(">> WebSocket Connected to Cockpit Server", "highlight");
  };

  ws.onmessage = (event) => {
    try {
      const msg = JSON.parse(event.data);
      handleServerMessage(msg);
    } catch (e) {
      console.error("[WS] Message parse error:", e);
    }
  };

  ws.onclose = () => {
    console.warn("[WS] Disconnected from backend.");
    setBleStatus("disconnected", currentBleId);
    scheduleReconnect();
  };

  ws.onerror = (err) => {
    console.error("[WS] Socket error:", err);
    ws.close();
  };
}

function scheduleReconnect() {
  clearTimeout(reconnectTimer);
  reconnectTimer = setTimeout(() => {
    connectWebSocket();
  }, 2000);
}

function sendWs(payload) {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify(payload));
  } else {
    console.warn("[WS] Not connected, cannot send:", payload);
  }
}

function sendCommand(char) {
  sendWs({ type: "cmd", cmd: char });
}

function selectAndConnectBot(id) {
  if (ws?.readyState !== WebSocket.OPEN) return;
  setBleStatus("connecting", id);
  sendWs({ type: "connect_ble", id });
}

function toggleBleConnection() {
  const id = document.getElementById("bleIdInput").value.trim().toUpperCase();
  if (["connected", "connecting"].includes(bleStatus) && id === currentBleId) {
    sendWs({ type: "disconnect_ble" });
  } else if (id) {
    selectAndConnectBot(id);
  }
}

function sendPresetSpeed(key) {
  sendWs({ type: "preset_speed", preset: key });
}

function setDriveMode(mode) {
  const normalizedMode = mode === "manual" ? "MANUAL" : "AUTO";
  currentDriveMode = normalizedMode;
  updateDriveMode(normalizedMode);
  sendWs({ type: "set_mode", mode: normalizedMode.toLowerCase() });
}

function onManualSpeedChange(side, value) {
  const speed = Math.max(0, Math.min(100, Number.parseInt(value, 10) || 0));
  document.getElementById(`manual${side}Value`).textContent = `${speed}%`;
  sendWs({ type: "motor_speed", side: side.toLowerCase(), speed });
}

function updateManualSpeedDisplays(speeds) {
  if (!speeds) return;
  [["Left", "left"], ["Right", "right"]].forEach(([label, side]) => {
    const speed = Math.max(0, Math.min(100, Number(speeds[side]) || 0));
    document.getElementById(`manual${label}Speed`).value = speed;
    document.getElementById(`manual${label}Value`).textContent = `${speed}%`;
  });
}

function updateDriveMode(mode) {
  currentDriveMode = mode === "MANUAL" ? "MANUAL" : "AUTO";
  document.querySelectorAll(".mode-select-btn").forEach((button) => {
    button.classList.toggle("active", button.dataset.mode === currentDriveMode);
  });
  document.getElementById("startModeLabel").textContent = currentDriveMode === "MANUAL"
    ? "Manual Drive (Enter)"
    : "Follow Line (Enter)";
}

function nudgeSpeed(delta) {
  if (delta > 0) {
    sendCommand("+");
  } else {
    sendCommand("-");
  }
}

function onSliderSpeed(val) {
  const speed = parseInt(val);
  // Find nearest preset key
  const presets = [30, 35, 40, 45, 50, 55, 60, 70, 80];
  let closestIdx = 0;
  let minDiff = 999;
  for (let i = 0; i < presets.length; i++) {
    const diff = Math.abs(presets[i] - speed);
    if (diff < minDiff) {
      minDiff = diff;
      closestIdx = i;
    }
  }
  sendPresetSpeed(String(closestIdx + 1));
}

function queryPidGains() {
  sendWs({ type: "query_pid" });
}

function handleServerMessage(msg) {
  switch (msg.type) {
    case "navigation":
      if (msg.point && !["REJECTED", "STOP_FIRST", "AUTO_REQUIRED", "NO_LINE", "APPROACH"].includes(msg.status)) { gridRobot = msg.point; drawGrid(); }
      const navMessages = { STOP_FIRST: "Stop the robot before starting a route.", AUTO_REQUIRED: "Select LINE FOLLOW mode before starting a route.", NO_LINE: "Place the IR sensors over the line before starting.", NOT_CONNECTED: "Robot connection unavailable.", LINE_LOST: "Line not found; robot stopped.", TIMEOUT: "Navigation timed out; robot stopped.", REORIENT: "Turn the robot around manually; 180° turns are not calibrated." };
      document.getElementById("gridNavStatus").textContent = navMessages[msg.status] || `Navigation: ${msg.status}${msg.point ? ` at ${msg.point}` : ""}`;
      break;
    case "init":
      setBleStatus(msg.ble_status, msg.ble_id);
      if (msg.pid) updatePidDisplay(msg.pid);
      if (msg.speed) updateSpeedDisplay(msg.speed);
      if (msg.mode) updateDriveMode(msg.mode);
      if (msg.manual_speeds) updateManualSpeedDisplays(msg.manual_speeds);
      if (msg.state) updateRobotState(msg.state);
      break;

    case "ble_status":
      setBleStatus(msg.status, msg.id);
      break;

    case "telemetry":
      updateTelemetry(msg);
      break;

    case "pid":
      if (msg.data) updatePidDisplay(msg.data);
      if (msg.raw) addLogLine(msg.raw, "highlight");
      break;

    case "speed":
      if (msg.speed) updateSpeedDisplay(msg.speed);
      if (msg.raw) addLogLine(msg.raw, "highlight");
      break;

    case "mode":
      updateDriveMode(msg.mode);
      if (msg.raw) addLogLine(msg.raw, "highlight");
      break;

    case "manual_speeds":
      updateManualSpeedDisplays(msg.speeds);
      if (msg.raw) addLogLine(msg.raw, "highlight");
      break;

    case "log":
    case "bridge_log":
      addLogLine(msg.text);
      break;
  }
}

function setBleStatus(status, id) {
  const dot = document.getElementById("bleStatusDot");
  const txt = document.getElementById("bleStatusText");
  const btnTxt = document.getElementById("txtConnectBtn");
  const input = document.getElementById("bleIdInput");

  if (id) {
    currentBleId = id;
    input.value = id;
  }

  bleStatus = status;
  dot.className = "status-dot";
  txt.title = "";
  document.querySelectorAll(".chip-bot").forEach(chip => {
    chip.classList.toggle("active-bot", chip.id === `chip${currentBleId}`);
  });
  if (status !== "connected") updateEncoderReadings();

  if (status === "connected") {
    dot.classList.add("connected");
    txt.textContent = `CONNECTED (${currentBleId})`;
    btnTxt.textContent = "DISCONNECT";
  } else if (status === "connecting") {
    dot.classList.add("connecting");
    txt.textContent = `CONNECTING (${currentBleId})...`;
    btnTxt.textContent = "ABORT";
  } else if (status === "permission_denied") {
    txt.textContent = "BLUETOOTH PERMISSION DENIED";
    txt.title = "Allow the launcher in macOS Privacy & Security → Bluetooth, then retry.";
    btnTxt.textContent = "RETRY";
  } else {
    txt.textContent = "DISCONNECTED";
    btnTxt.textContent = "CONNECT";
  }
}

function updateRobotState(state) {
  const badge = document.getElementById("robotStateBadge");
  badge.textContent = state;
  badge.className = "badge";

  if (state === "FOLLOW") {
    badge.classList.add("state-follow");
  } else if (state === "MANUAL") {
    badge.classList.add("state-manual");
  } else if (state === "REVERSE") {
    badge.classList.add("state-reverse");
  } else {
    badge.classList.add("state-stopped");
  }
}

function updateSpeedDisplay(speed) {
  currentSpeed = speed;
  document.getElementById("speedValue").textContent = speed;
  document.getElementById("speedSlider").value = speed;

  // Highlight matching pill
  document.querySelectorAll(".preset-pill").forEach(p => p.classList.remove("active"));
  const pillMap = { 30: "1", 40: "3", 50: "5", 60: "7", 70: "8", 80: "9" };
  const targetText = `${speed}%`;
  document.querySelectorAll(".preset-pill").forEach(p => {
    if (p.textContent === targetText) {
      p.classList.add("active");
    }
  });
}

function updatePidDisplay(pid) {
  if (pid.kp !== undefined) document.getElementById("valKp").textContent = pid.kp.toFixed(1);
  if (pid.kd !== undefined) document.getElementById("valKd").textContent = pid.kd.toFixed(1);
  if (pid.ki !== undefined) document.getElementById("valKi").textContent = pid.ki.toFixed(2);
}

function updateEncoderReadings(data = {}) {
  for (const side of ["Left", "Right"]) {
    const key = side.toLowerCase();
    const pps = data[`${key}_pps`];
    const count = data[`${key}_count`];
    const ppr = Number(document.getElementById(`ppr${side}`).value);
    const calibrated = Number.isFinite(ppr) && ppr > 0;
    document.getElementById(`val${side}Pps`).textContent = pps ?? "—";
    document.getElementById(`val${side}Count`).textContent = count ?? "—";
    const level = data[`${key}_level`];
    document.getElementById(`val${side}Level`).textContent = level === 0 ? "LOW" : level === 1 ? "HIGH" : "—";
    document.getElementById(`val${side}Turns`).textContent =
      calibrated && Number.isInteger(count) ? (count / ppr).toFixed(2) : "—";
    document.getElementById(`val${side}Distance`).textContent =
      calibrated && Number.isInteger(count) ? (count / ppr * Math.PI * 6).toFixed(1) : "—";
    document.getElementById(`val${side}Rpm`).textContent =
      calibrated && Number.isInteger(count) && Number.isInteger(pps) ? (60 * pps / ppr).toFixed(1) : "—";
  }
}

function toggleRecording() {
  recording = !recording;
  if (recording) recordedTelemetry = [];
  document.getElementById("recordButton").textContent = recording ? "STOP RECORDING" : "START RECORDING";
}

function downloadRecording() {
  if (!recordedTelemetry.length) {
    addLogLine("No recorded telemetry yet.");
    return;
  }
  const columns = ["time", "state", "valid", "error", "correction", "left_pwm",
    "right_pwm", "left_pps", "right_pps", "left_count", "right_count",
    "ir_mask", "adaptive_kp", "adaptive_trim"];
  const csv = [columns.join(","), ...recordedTelemetry.map(row =>
    columns.map(column => row[column] ?? "").join(","))].join("\n");
  const url = URL.createObjectURL(new Blob([csv], { type: "text/csv" }));
  const link = document.createElement("a");
  link.href = url;
  link.download = "rz14-telemetry.csv";
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function updateTelemetry(data) {
  if (recording) recordedTelemetry.push({ ...data, time: new Date().toISOString() });
  document.getElementById("valAdaptiveKp").textContent = data.adaptive_kp?.toFixed(2) ?? "—";
  document.getElementById("valAdaptiveTrim").textContent = data.adaptive_trim?.toFixed(2) ?? "—";
  updateEncoderReadings(data);
  updateRobotState(data.state);

  // Line Validity Badge
  const valBadge = document.getElementById("lineValidityBadge");
  if (data.valid) {
    valBadge.textContent = "VALID";
    valBadge.style.background = "var(--emerald-glow)";
    valBadge.style.color = "var(--emerald)";
    valBadge.style.borderColor = "var(--emerald)";
  } else {
    valBadge.textContent = "INVALID";
    valBadge.style.background = "var(--crimson-glow)";
    valBadge.style.color = "var(--crimson)";
    valBadge.style.borderColor = "var(--crimson)";
  }

  // Position, Error, Correction
  const p = data.position !== null ? data.position : 3.5;
  const e = data.error !== null ? data.error : 0.0;
  const c = data.correction || 0;

  document.getElementById("valPosition").textContent = data.valid && data.position !== null ? p.toFixed(2) : "--";
  document.getElementById("valError").textContent = data.valid && data.error !== null ? (e >= 0 ? `+${e.toFixed(2)}` : e.toFixed(2)) : "--";
  document.getElementById("valCorrection").textContent = c >= 0 ? `+${c}` : c;

  // Analog needle position: P maps from 0.0 to 7.0 (0% to 100%)
  const needlePct = Math.max(0, Math.min(100, (p / 7.0) * 100));
  const needle = document.getElementById("trackNeedle");
  needle.style.left = `${needlePct}%`;
  if (Math.abs(e) <= 0.55) {
    needle.style.background = "var(--emerald)";
    needle.style.boxShadow = "0 0 10px var(--emerald)";
  } else if (Math.abs(e) <= 1.5) {
    needle.style.background = "var(--cyan)";
    needle.style.boxShadow = "0 0 10px var(--cyan)";
  } else {
    needle.style.background = "var(--amber)";
    needle.style.boxShadow = "0 0 10px var(--amber)";
  }

  // Update 8 IR sensor LEDs
  updateSensorLeds(p, data.valid, data.ir_mask);

  // Motor PWM Gauges
  const l = data.left_pwm || 0;
  const r = data.right_pwm || 0;
  document.getElementById("valLeftPwm").textContent = `${l}%`;
  document.getElementById("valRightPwm").textContent = `${r}%`;

  document.getElementById("barLeftPwm").style.width = `${Math.max(0, Math.min(100, Math.abs(l)))}%`;
  document.getElementById("barRightPwm").style.width = `${Math.max(0, Math.min(100, Math.abs(r)))}%`;

  // Push to chart buffers
  historyError.shift();
  historyError.push(e);

  historyLeftPwm.shift();
  historyLeftPwm.push(l);

  historyRightPwm.shift();
  historyRightPwm.push(r);

  // Log raw line
  if (data.raw) {
    addLogLine(data.raw);
  }
}

function updateSensorLeds(pos, isValid, mask) {
  for (let i = 0; i < 8; i++) {
    const el = document.getElementById(`sens${i}`);
    if (Number.isInteger(mask)) {
      el.classList.toggle("active", (mask & (1 << i)) !== 0);
      continue;
    }
    if (!isValid) {
      el.classList.remove("active");
      continue;
    }
    // Sensor is active if line position is close to its index
    const dist = Math.abs(pos - i);
    if (dist <= 0.8) {
      el.classList.add("active");
    } else {
      el.classList.remove("active");
    }
  }
}

function addLogLine(text, className = "") {
  const container = document.getElementById("termLogs");
  const line = document.createElement("div");
  line.className = `term-line ${className}`;
  
  const d = new Date();
  const ts = d.toTimeString().split(" ")[0] + "." + String(d.getMilliseconds()).padStart(3, "0");
  line.textContent = `[${ts}] ${text}`;

  container.appendChild(line);

  // Keep max 200 lines
  if (container.children.length > 200) {
    container.removeChild(container.firstChild);
  }

  const autoscroll = document.getElementById("chkAutoscroll").checked;
  if (autoscroll) {
    container.scrollTop = container.scrollHeight;
  }
}

function clearConsole() {
  document.getElementById("termLogs").innerHTML = "";
}

// ── Chart Rendering (Canvas) ────────────────────────────────────────────────
function initCanvas() {
  canvas = document.getElementById("telemetryChart");
  ctx = canvas.getContext("2d");

  function resize() {
    canvas.width = canvas.parentElement.clientWidth * window.devicePixelRatio;
    canvas.height = canvas.parentElement.clientHeight * window.devicePixelRatio;
    ctx.scale(window.devicePixelRatio, window.devicePixelRatio);
  }

  window.addEventListener("resize", resize);
  resize();

  function render() {
    drawChart();
    requestAnimationFrame(render);
  }
  requestAnimationFrame(render);
}

function drawChart() {
  if (!canvas || !ctx) return;
  const w = canvas.parentElement.clientWidth;
  const h = canvas.parentElement.clientHeight;

  ctx.clearRect(0, 0, w, h);

  // Grid lines
  ctx.strokeStyle = "#1b2533";
  ctx.lineWidth = 1;

  // Center zero line
  const midY = h / 2;
  ctx.beginPath();
  ctx.setLineDash([4, 4]);
  ctx.moveTo(0, midY);
  ctx.lineTo(w, midY);
  ctx.stroke();
  ctx.setLineDash([]);

  // Plot Error Curve (amber)
  // Error range: -3.5 to +3.5 -> mapped to h to 0
  ctx.strokeStyle = "#f59e0b";
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  for (let i = 0; i < MAX_CHART_POINTS; i++) {
    const x = (i / (MAX_CHART_POINTS - 1)) * w;
    const e = historyError[i];
    // Map -3.5 to +3.5 to h - 10 to 10
    const y = midY - (e / 3.5) * (midY - 14);
    if (i === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  }
  ctx.stroke();

  // Plot Left Motor (cyan)
  ctx.strokeStyle = "#06b6d4";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  for (let i = 0; i < MAX_CHART_POINTS; i++) {
    const x = (i / (MAX_CHART_POINTS - 1)) * w;
    const pwm = historyLeftPwm[i]; // 0 to 100
    const y = h - (pwm / 100) * (h - 20) - 10;
    if (i === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  }
  ctx.stroke();

  // Plot Right Motor (pink)
  ctx.strokeStyle = "#ec4899";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  for (let i = 0; i < MAX_CHART_POINTS; i++) {
    const x = (i / (MAX_CHART_POINTS - 1)) * w;
    const pwm = historyRightPwm[i];
    const y = h - (pwm / 100) * (h - 20) - 10;
    if (i === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  }
  ctx.stroke();
}

// ── Keyboard Shortcuts ──────────────────────────────────────────────────────
function initKeyboardShortcuts() {
  window.addEventListener("keydown", (e) => {
    // Ignore keystrokes when typing in an input
    if (e.target.tagName === "INPUT") return;

    if (e.code === "Space") {
      e.preventDefault();
      sendCommand("x");
      addLogLine("[KEY] Space -> STOP", "highlight");
    } else if (e.code === "Enter") {
      e.preventDefault();
      sendCommand("s");
      addLogLine("[KEY] Enter -> START", "highlight");
    } else if (e.key === "r" || e.key === "R") {
      sendCommand("r");
      addLogLine("[KEY] R -> REVERSE", "highlight");
    } else if (e.key === "+" || e.key === "=") {
      nudgeSpeed(+5);
    } else if (e.key === "-" || e.key === "_") {
      nudgeSpeed(-5);
    } else if (e.key >= "1" && e.key <= "9") {
      sendPresetSpeed(e.key);
    }
  });
}

