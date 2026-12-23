// MiniPC Vision UI. Talks to the vision service's HTTP API (default port 5800).
"use strict";

// ---------- settings schema (what the forms show) ----------
// [path, label, type, options/help]
const TAG_FAMILIES = ["tag36h11", "tag16h5", "tag25h9", "tagCircle21h7", "tagStandard41h12"];

const CAMERA_GROUPS = [
  ["Camera", [
    ["name", "Name", "text", { help: "Letters, digits, - and _. Becomes the NT sub-table." }],
    ["enabled", "Enabled", "bool"],
    ["device", "Device", "device", { help: "Prefer /dev/v4l/by-id/... so cameras keep their identity after re-plugging." }],
    ["width", "Width (px)", "int"],
    ["height", "Height (px)", "int"],
    ["fps", "Frame rate", "int"],
    ["fourcc", "Pixel format", "select", { options: ["MJPG", "YUYV", "GREY", ""] }],
    ["rotation", "Rotate image (° clockwise)", "select", { options: [0, 90, 180, 270], number: true }],
  ]],
  ["Exposure", [
    ["autoExposure", "Auto exposure", "bool", { help: "Off for tags: short manual exposure kills motion blur." }],
    ["exposure", "Exposure", "range", { min: 1, max: 1000, step: 1, help: "Raw camera units (often 100 µs). Lower = less blur, darker." }],
    ["gain", "Gain", "range", { min: 0, max: 255, step: 1 }],
    ["brightness", "Brightness (-1 = default)", "range", { min: -1, max: 255, step: 1 }],
  ]],
  ["Mounting (robot → camera)", [
    ["robotToCamera.x", "X forward (m)", "float"],
    ["robotToCamera.y", "Y left (m)", "float"],
    ["robotToCamera.z", "Z up (m)", "float"],
    ["robotToCamera.roll", "Roll (°)", "float"],
    ["robotToCamera.pitch", "Pitch (°)", "float", { help: "Positive = tilted DOWN. Tilted up 20° → -20." }],
    ["robotToCamera.yaw", "Yaw (°)", "float", { help: "Positive = turned left (counter-clockwise from above)." }],
  ]],
  ["Lens calibration", [
    ["intrinsics.fx", "fx (px)", "float", { help: "0 = not calibrated (uses the FOV guess below). Use the Calibration tab." }],
    ["intrinsics.fy", "fy (px)", "float"],
    ["intrinsics.cx", "cx (px)", "float"],
    ["intrinsics.cy", "cy (px)", "float"],
    ["intrinsics.dist", "Distortion (k1,k2,p1,p2,k3…)", "floatlist"],
    ["intrinsics.width", "Calibrated width", "int"],
    ["intrinsics.height", "Calibrated height", "int"],
    ["intrinsics.rms", "Calibration RMS (px)", "float"],
    ["fallbackFovDeg", "Fallback horizontal FOV (°)", "float"],
  ]],
  ["Debug stream", [
    ["streamScale", "Scale", "range", { min: 0.1, max: 1, step: 0.05 }],
    ["streamQuality", "JPEG quality", "range", { min: 10, max: 95, step: 1 }],
    ["streamMaxFps", "Max FPS", "range", { min: 1, max: 30, step: 1 }],
  ]],
];

const DETECTOR_GROUPS = [
  ["AprilTag detector", [
    ["detector.family", "Tag family", "select", { options: TAG_FAMILIES, help: "FRC uses tag36h11." }],
    ["detector.numThreads", "Threads", "int", { help: "Per camera. Up to the number of CPU cores / cameras." }],
    ["detector.quadDecimate", "Decimate", "float", { help: "Detect on a downscaled image. 2 = fast; 1 = see tags farther away, slower." }],
    ["detector.quadSigma", "Blur (sigma)", "float", { help: "0 = off. ~0.8 helps noisy images." }],
    ["detector.refineEdges", "Refine edges", "bool"],
    ["detector.decodeSharpening", "Decode sharpening", "float"],
  ]],
  ["Filtering", [
    ["detector.maxHamming", "Max bit errors", "int", { help: "0 is safest; 1 finds more tags with more false positives." }],
    ["detector.minDecisionMargin", "Min decision margin", "float", { help: "Raise if you see phantom tags." }],
    ["detector.allowedTagIds", "Only these tag IDs", "intlist", { help: "Empty = all tags." }],
  ]],
  ["Quad thresholds (advanced)", [
    ["detector.minClusterPixels", "Min cluster pixels", "int"],
    ["detector.criticalAngleDeg", "Critical angle (°)", "float"],
    ["detector.maxLineFitMSE", "Max line fit MSE", "float"],
    ["detector.minWhiteBlackDiff", "Min white/black diff", "int"],
  ]],
];

const POSE_GROUPS = [
  ["Pose estimation", [
    ["pose.multiTag", "Multi-tag solve", "bool", { help: "Uses every visible field tag at once. Much more accurate." }],
    ["pose.maxAmbiguity", "Max single-tag ambiguity", "float", { help: "0–1. Single-tag poses above this are dropped." }],
    ["pose.maxSingleTagDistance", "Max single-tag distance (m)", "float"],
    ["pose.maxMultiTagDistance", "Max multi-tag distance (m)", "float"],
    ["pose.fieldMargin", "Field margin (m)", "float", { help: "Drop poses this far outside the field." }],
    ["pose.maxHeightError", "Max robot height error (m)", "float", { help: "Drop poses whose robot Z is off the floor by more." }],
  ]],
];

const FIELD_GROUPS = [
  ["Field", [
    ["field.layout", "Field layout", "field", {}],
    ["field.customLayoutPath", "Custom layout JSON (path on mini PC)", "text", { help: "Used when layout is 'custom'." }],
    ["field.tagSize", "Tag size (m)", "float", { help: "Black square edge. FRC 2024+: 0.1651 (6.5 in)." }],
  ]],
];

const NT_GROUPS = [
  ["NetworkTables (robot)", [
    ["networktables.mode", "Connect by", "select", { options: ["team", "address"] }],
    ["networktables.team", "Team number", "int", { help: "Connects to 10.TE.AM.2 (SystemCore / roboRIO)." }],
    ["networktables.address", "Robot address", "text", { help: "Used when 'Connect by' is address (e.g. sim: your laptop IP)." }],
    ["networktables.port", "NT4 port", "int"],
    ["networktables.clientName", "Client name", "text"],
    ["networktables.rootTable", "Root table", "text", { help: "Robot code subscribes to /<root>/<camera>/..." }],
  ]],
  ["Service API", [
    ["server.port", "API port", "int", { help: "Takes effect after a service restart." }],
  ]],
];

const NT_TOPICS = `/<root>/status/heartbeat      int      +1 every 0.5 s
/<root>/status/cameras        string[]
/<root>/<cam>/connected       boolean
/<root>/<cam>/calibrated      boolean
/<root>/<cam>/heartbeat       int      +1 every frame
/<root>/<cam>/fps             double
/<root>/<cam>/latencyMs       double   capture -> publish
/<root>/<cam>/hasTarget       boolean
/<root>/<cam>/tagIds          int[]
/<root>/<cam>/targets         double[] 10 per tag:
    id, yawDeg, pitchDeg, areaPct, ambiguity, decisionMargin,
    camToTagX, camToTagY, camToTagZ, distance
/<root>/<cam>/botpose         double[] empty = no pose, else:
    x, y, z, roll, pitch, yaw (m / rad), tagCount, avgTagDistance,
    ambiguity, latencyMs, multiTag (0/1), reprojErrorPx
/<root>/<cam>/robotPose       Pose3d struct (AdvantageScope)`;

// ---------- state ----------
const S = {
  base: "",
  config: null,   // last saved config from the service
  draft: null,    // what the forms edit
  status: null,
  field: null,
  devices: [],
  camIndex: 0,
  tab: "dashboard",
  online: false,
};

const $ = (sel) => document.querySelector(sel);
const clone = (o) => JSON.parse(JSON.stringify(o));
const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));

function getPath(obj, path) {
  return path.split(".").reduce((o, k) => (o == null ? undefined : o[k]), obj);
}
function setPath(obj, path, value) {
  const keys = path.split(".");
  const last = keys.pop();
  const target = keys.reduce((o, k) => (o[k] ??= {}), obj);
  target[last] = value;
}

// ---------- API ----------
async function api(path, opts = {}) {
  const res = await fetch(S.base + path, {
    ...opts,
    headers: opts.body ? { "Content-Type": "application/json" } : undefined,
  });
  const data = await res.json().catch(() => ({}));
  if (!res.ok) throw new Error(data.error || `${res.status} ${res.statusText}`);
  return data;
}
const post = (path, body) => api(path, { method: "POST", body: JSON.stringify(body || {}) });

// ---------- saved devices (Mini PC, Jetson, ...) ----------
const DEFAULT_DEVICES = [
  { addr: "10.95.20.11:5800", label: "Mini PC" },
  { addr: "10.95.20.12:5800", label: "Jetson" },
];
function devices() {
  try { return JSON.parse(localStorage.getItem("vision-devices")) || DEFAULT_DEVICES; } catch { return DEFAULT_DEVICES; }
}
function rememberDevice(addr, label) {
  const list = devices().filter((d) => d.addr !== addr);
  list.unshift({ addr, label });
  localStorage.setItem("vision-devices", JSON.stringify(list.slice(0, 8)));
  renderDevicePresets();
}
function renderDevicePresets() {
  $("#device-preset").innerHTML = `<option value="">devices…</option>` +
    devices().map((d) => `<option value="${esc(d.addr)}">${esc(d.label)} · ${esc(d.addr)}</option>`).join("");
}

// ---------- connection ----------
function normalizeAddress(a) {
  a = a.trim().replace(/\/+$/, "");
  if (!/^https?:\/\//.test(a)) a = "http://" + a;
  if (!/:\d+$/.test(a.replace(/^https?:\/\//, ""))) a += ":5800";
  return a;
}

async function connect() {
  if (S.connecting) return;
  S.connecting = true;
  try { await doConnect(); } finally { S.connecting = false; }
}

async function doConnect() {
  const addr = $("#address").value || "10.95.20.11:5800";
  S.base = normalizeAddress(addr);
  localStorage.setItem("minipc-address", addr);
  try {
    const [cfg, info, field, devices] = await Promise.all([
      api("/api/config"), api("/api/info"), api("/api/field"), api("/api/devices"),
    ]);
    S.config = cfg;
    S.draft = clone(cfg);
    S.field = field;
    S.devices = devices;
    S.camIndex = Math.min(S.camIndex, Math.max(0, cfg.cameras.length - 1));
    S.kind = info.kind || "minipc";
    document.body.classList.toggle("jetson", S.kind === "jetson");
    if (S.kind !== "jetson" && ["depth", "pieces", "obstacles"].includes(S.tab)) showTab("dashboard");
    rememberDevice(addr, `${S.kind === "jetson" ? "Jetson" : "Mini PC"} (${info.hostname})`);
    $("#pill-info").textContent = `${S.kind === "jetson" ? "Jetson" : "Mini PC"} · ${info.hostname} · v${info.version}`;
    $("#sys-info").textContent = JSON.stringify(info, null, 2);
    setDirty(false);
    renderAll();
  } catch (e) {
    setOnline(false, e.message);
  }
}

function setOnline(ok, msg) {
  S.online = ok;
  const p = $("#pill-api");
  p.className = "pill " + (ok ? "good" : "bad");
  p.textContent = ok ? "API: connected" : `API: offline${msg ? " (" + msg + ")" : ""}`;
}

async function pollStatus() {
  if (S.base) {
    try {
      S.status = await api("/api/status");
      setOnline(true);
      if (!S.config) connect();
      renderStatus();
    } catch (e) {
      setOnline(false);
      $("#pill-nt").className = "pill bad";
      $("#pill-nt").textContent = "Robot NT: —";
    }
  }
  setTimeout(pollStatus, 500);
}

// ---------- saving ----------
let liveTimer = null;
function setDirty(d) {
  S.dirty = d;
  $("#savebar").hidden = !d;
  if (!d) $("#save-error").textContent = "";
}
function changed() {
  setDirty(JSON.stringify(S.draft) !== JSON.stringify(S.config));
  if ($("#live-apply")?.checked && S.dirty) {
    clearTimeout(liveTimer);
    liveTimer = setTimeout(save, 350);
  }
}
async function save() {
  try {
    const sent = clone(S.draft);
    const cfg = await api("/api/config", { method: "PUT", body: JSON.stringify(sent) });
    const names = (c) => JSON.stringify(c?.cameras.map((x) => x.name));
    const camerasChanged = names(cfg) !== names(S.config);
    S.config = cfg;
    if (camerasChanged) { renderDashboardShell(); renderCalibrationSelect(); updateStreams(); }
    // Keep edits made while the request was in flight; re-render only if the service changed something.
    if (JSON.stringify(S.draft) === JSON.stringify(sent)) {
      const differs = JSON.stringify(cfg) !== JSON.stringify(sent);
      S.draft = clone(cfg);
      if (differs) renderForms();
    }
    changed();
    S.field = await api("/api/field");
    renderFieldOptions();
  } catch (e) {
    $("#savebar").hidden = false;
    $("#save-error").textContent = e.message;
  }
}

// ---------- form rendering ----------
function renderGroups(container, groups, prefix = "", title = "") {
  container.innerHTML = title ? `<h2>${esc(title)}</h2>` : "";
  for (const [name, fields] of groups) {
    const fs = document.createElement("fieldset");
    fs.innerHTML = `<legend>${esc(name)}</legend>`;
    for (const [key, label, type, opt = {}] of fields) fs.appendChild(fieldEl(prefix + key, label, type, opt));
    container.appendChild(fs);
  }
}

function fieldEl(path, label, type, opt) {
  const wrap = document.createElement("label");
  wrap.className = "field";
  const value = getPath(S.draft, path);
  const set = (v) => { setPath(S.draft, path, v); changed(); };
  let input;
  const num = (v) => (v === "" || isNaN(Number(v)) ? 0 : Number(v));

  switch (type) {
    case "bool":
      input = document.createElement("input");
      input.type = "checkbox";
      input.checked = !!value;
      input.onchange = () => set(input.checked);
      wrap.classList.add("check");
      break;
    case "int":
    case "float":
      input = document.createElement("input");
      input.type = "number";
      input.step = type === "int" ? "1" : "any";
      input.value = value ?? 0;
      input.oninput = () => set(type === "int" ? Math.round(num(input.value)) : num(input.value));
      break;
    case "range": {
      input = document.createElement("span");
      input.className = "range";
      const r = Object.assign(document.createElement("input"), { type: "range", min: opt.min, max: opt.max, step: opt.step, value });
      const n = Object.assign(document.createElement("input"), { type: "number", min: opt.min, max: opt.max, step: opt.step, value });
      r.oninput = () => { n.value = r.value; set(num(r.value)); };
      n.oninput = () => { r.value = n.value; set(num(n.value)); };
      input.append(r, n);
      break;
    }
    case "select":
    case "field": {
      input = document.createElement("select");
      const options = type === "field" ? [...(S.field?.layouts || []), "custom"] : opt.options;
      if (!options.map(String).includes(String(value))) options.unshift(value);
      input.innerHTML = options.map((o) => `<option value="${esc(o)}">${esc(o === "" ? "(camera default)" : o)}</option>`).join("");
      input.value = String(value);
      input.onchange = () => set(opt.number ? Number(input.value) : input.value);
      if (type === "field") input.id = "field-layout-select";
      break;
    }
    case "device": {
      input = document.createElement("span");
      input.className = "device";
      const t = Object.assign(document.createElement("input"), { value: value ?? "", spellcheck: false });
      const s = document.createElement("select");
      s.innerHTML = `<option value="">pick…</option>` +
        S.devices.map((d) => `<option value="${esc(d.device)}">${esc(d.label)}</option>`).join("");
      t.oninput = () => set(t.value);
      s.onchange = () => { if (s.value) { t.value = s.value; set(s.value); } s.value = ""; };
      input.append(t, s);
      break;
    }
    case "intlist":
    case "floatlist":
      input = document.createElement("input");
      input.value = (value || []).join(", ");
      input.placeholder = type === "intlist" ? "e.g. 1, 2, 3" : "";
      input.onchange = () => {
        const parts = input.value.split(/[,\s]+/).filter(Boolean).map(Number).filter((x) => !isNaN(x));
        set(type === "intlist" ? parts.map(Math.round) : parts);
      };
      break;
    case "strlist":
      input = document.createElement("input");
      input.value = (value || []).join(", ");
      input.placeholder = opt.placeholder || "";
      input.onchange = () => set(input.value.split(",").map((x) => x.trim()).filter(Boolean));
      break;
    default:
      input = document.createElement("input");
      input.value = value ?? "";
      input.spellcheck = false;
      input.oninput = () => set(input.value);
  }
  const span = document.createElement("span");
  span.className = "label";
  span.textContent = label;
  wrap.append(span, input);
  if (opt.help) {
    const h = document.createElement("small");
    h.textContent = opt.help;
    wrap.appendChild(h);
  }
  return wrap;
}

function renderFieldOptions() {
  const sel = $("#field-layout-select");
  if (sel && S.field && !document.activeElement?.isSameNode(sel)) {
    const v = getPath(S.draft, "field.layout");
    const opts = [...S.field.layouts, "custom"];
    sel.innerHTML = opts.map((o) => `<option>${esc(o)}</option>`).join("");
    sel.value = v;
  }
}

function renderForms() {
  if (!S.draft) return;
  renderCameraList();
  const cam = S.draft.cameras[S.camIndex];
  if (cam) renderGroups($("#cam-form"), CAMERA_GROUPS, `cameras.${S.camIndex}.`, cam.name);
  else $("#cam-form").innerHTML = "<p>No cameras. Add one.</p>";
  renderGroups($("#detector-form"), DETECTOR_GROUPS);
  renderGroups($("#pose-form"), POSE_GROUPS);
  renderGroups($("#field-form"), FIELD_GROUPS);
  if (S.field?.error) $("#field-form").insertAdjacentHTML("beforeend", `<p class="error">${esc(S.field.error)}</p>`);
  renderGroups($("#nt-form"), NT_GROUPS);
  $("#nt-topics").textContent = NT_TOPICS.replaceAll("<root>", S.draft.networktables.rootTable);
  $("#raw-json").value = JSON.stringify(S.draft, null, 2);
  renderCalibrationSelect();
  if (S.draft.depth && typeof renderDepthForms === "function") renderDepthForms();
  updateStreams();
}

function renderCameraList() {
  $("#cam-list").innerHTML = S.draft.cameras.map((c, i) =>
    `<li class="${i === S.camIndex ? "active" : ""}" data-i="${i}">${esc(c.name)}${c.enabled ? "" : " <i>(off)</i>"}</li>`).join("");
}

function renderAll() {
  renderForms();
  renderDashboardShell();
}

// ---------- streams (only while visible, so the mini PC doesn't encode for nobody) ----------
const camStream = (name) => (name ? `/api/cameras/${encodeURIComponent(name)}/stream.mjpg` : "");
// path: an API stream path, or "" to stop. Streams only run while visible, so the
// coprocessor doesn't spend CPU encoding video nobody is watching.
function setStream(img, path) {
  if (!img) return;
  const want = path ? S.base + path : "";
  if (img.dataset.stream === want) return;
  img.dataset.stream = want;
  img.src = want ? `${want}${want.includes("?") ? "&" : "?"}t=${Date.now()}` : "";
}
function savedName(i) {
  return S.config?.cameras[i]?.name;  // streams exist only for saved cameras
}
function updateStreams() {
  const on = (tab) => S.tab === tab && S.online;
  document.querySelectorAll("#dash-cams img").forEach((img) => setStream(img, on("dashboard") ? camStream(img.dataset.cam) : ""));
  setStream($("#cam-preview"), on("cameras") ? camStream(savedName(S.camIndex)) : "");
  setStream($("#cal-preview"), on("calibration") ? camStream($("#cal-cam").value) : "");
  if (typeof depthStreams === "function") depthStreams(on);
}

// ---------- dashboard ----------
function renderDashboardShell() {
  const cams = S.config?.cameras || [];
  $("#dash-cams").innerHTML = cams.map((c) => `
    <div class="card cam" id="dash-${esc(c.name)}">
      <h2>${esc(c.name)} <span class="pill muted" data-k="state"></span></h2>
      <img data-cam="${esc(c.name)}" alt="${esc(c.name)} stream">
      <div class="stats" data-k="stats"></div>
      <div class="pose" data-k="pose"></div>
      <table data-k="tags"></table>
    </div>`).join("") || `<div class="card"><p>No AprilTag USB cameras configured${S.kind === "jetson" ? " (optional on the Jetson)" : ""}.</p></div>`;
  updateStreams();
}

function camStatus(name) {
  return S.status?.cameras.find((c) => c.name === name);
}

function statsLine(c) {
  if (!c) return "";
  const res = c.actual?.width ? `${c.actual.width}×${c.actual.height}` : "";
  return `${c.fps} fps · ${c.latencyMs} ms latency · ${c.processMs} ms detect ${res ? "· " + res : ""}`;
}

function renderStatus() {
  const st = S.status;
  const nt = $("#pill-nt");
  nt.className = "pill " + (st.nt.connected ? "good" : "bad");
  nt.textContent = st.nt.connected
    ? `Robot NT: ${st.nt.connections.map((c) => c.remote).join(", ")}`
    : "Robot NT: not connected";
  $("#nt-status").textContent = JSON.stringify(st.nt, null, 2) + `\nuptime ${st.uptime} s`;

  for (const c of st.cameras) {
    const card = document.getElementById(`dash-${c.name}`);
    if (!card) continue;
    const state = card.querySelector('[data-k="state"]');
    state.className = "pill " + (!c.enabled ? "muted" : c.connected ? (c.calibrated ? "good" : "warn") : "bad");
    state.textContent = !c.enabled ? "disabled" : c.connected ? (c.calibrated ? "running" : "uncalibrated") : "no camera";
    card.querySelector('[data-k="stats"]').textContent = statsLine(c) + (c.error ? ` · ⚠ ${c.error}` : "");
    const p = c.result.pose;
    card.querySelector('[data-k="pose"]').innerHTML = p
      ? `<b>Robot</b> x ${p.robot[0].toFixed(2)} y ${p.robot[1].toFixed(2)} z ${p.robot[2].toFixed(2)} m · yaw ${(p.robot[5] * 180 / Math.PI).toFixed(1)}° · ${p.multiTag ? "multi-tag" : "single-tag"} [${p.tagIds}] · ${p.avgDistance} m · reproj ${p.reprojError}px`
      : c.result.rejected ? `<span class="warn-text">No pose: ${esc(c.result.rejected)}</span>` : "No tags";
    const tags = c.result.tags;
    card.querySelector('[data-k="tags"]').innerHTML = tags.length
      ? "<tr><th>ID</th><th>yaw°</th><th>pitch°</th><th>dist m</th><th>ambig</th><th>margin</th></tr>" +
        tags.map((t) => `<tr><td>${t.id}</td><td>${t.yaw}</td><td>${t.pitch}</td><td>${t.distance}</td><td>${t.ambiguity}</td><td>${t.margin}</td></tr>`).join("")
      : "";
  }
  const sel = camStatus(savedName(S.camIndex));
  $("#cam-preview-stats").textContent = sel ? statsLine(sel) + (sel.error ? ` · ⚠ ${sel.error}` : "") : "";
  const cal = camStatus($("#cal-cam").value);
  if (cal) setCalButtons(cal.calibration.active);
  if (st.depth && typeof renderDepthStatus === "function") renderDepthStatus(st.depth);
  drawField();
}

// ---------- field map ----------
const COLORS = ["#ff7a00", "#e535ab", "#00b3a4", "#ffd400", "#8a5cff"];
function drawField() {
  const cv = $("#field");
  if (!S.field || S.tab !== "dashboard") return;
  const ctx = cv.getContext("2d");
  const L = S.field.length, W = S.field.width;
  const pad = 20;
  const sx = (cv.width - 2 * pad) / L, sy = (cv.height - 2 * pad) / W;
  const s = Math.min(sx, sy);
  const X = (x) => pad + x * s, Y = (y) => cv.height - pad - y * s;
  ctx.clearRect(0, 0, cv.width, cv.height);
  ctx.strokeStyle = "#556"; ctx.lineWidth = 2;
  ctx.strokeRect(X(0), Y(W), L * s, W * s);
  ctx.beginPath(); ctx.moveTo(X(L / 2), Y(0)); ctx.lineTo(X(L / 2), Y(W)); ctx.stroke();
  const used = new Set();
  (S.status?.cameras || []).forEach((c) => c.result.pose?.tagIds.forEach((id) => used.add(id)));
  ctx.font = "10px sans-serif";
  for (const t of S.field.tags) {
    ctx.fillStyle = used.has(t.id) ? "#2ecc71" : "#3d8bfd";
    ctx.fillRect(X(t.pose[0]) - 3, Y(t.pose[1]) - 3, 6, 6);
    ctx.fillText(t.id, X(t.pose[0]) + 4, Y(t.pose[1]) - 4);
  }
  (S.status?.cameras || []).forEach((c, i) => {
    const p = c.result.pose;
    if (!p) return;
    const [x, y] = p.robot, yaw = p.robot[5];
    ctx.save();
    ctx.translate(X(x), Y(y)); ctx.rotate(-yaw);
    ctx.strokeStyle = ctx.fillStyle = COLORS[i % COLORS.length];
    ctx.lineWidth = 2;
    const r = 0.45 * s;
    ctx.strokeRect(-r, -r, 2 * r, 2 * r);
    ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(r * 1.6, 0); ctx.stroke();
    ctx.restore();
    ctx.fillText(c.name, X(x) + r + 2, Y(y) + r + 10);
  });
}

// ---------- calibration ----------
function renderCalibrationSelect() {
  const sel = $("#cal-cam");
  const prev = sel.value;
  const names = (S.config?.cameras || []).map((c) => c.name);
  sel.innerHTML = names.map((n) => `<option>${esc(n)}</option>`).join("");
  if (names.includes(prev)) sel.value = prev;
}
function setCalButtons(active) {
  $("#cal-start").disabled = active;
  for (const id of ["#cal-snap", "#cal-compute", "#cal-cancel"]) $(id).disabled = !active;
}
const calPath = (action) => `/api/cameras/${encodeURIComponent($("#cal-cam").value)}/calibration/${action}`;
async function calAction(action, body) {
  const out = $("#cal-status");
  try {
    const r = await post(calPath(action), body);
    if (action === "start") { out.textContent = "Started. Hold the board still and press Snapshot."; setCalButtons(true); $("#cal-result").textContent = ""; $("#cal-save").disabled = true; }
    if (action === "snapshot") out.textContent = r.found ? `✓ Board found. ${r.snapshots} snapshots.` : `✗ Board not found (${r.snapshots} snapshots). Check the corner counts and lighting.`;
    if (action === "compute") { $("#cal-result").textContent = JSON.stringify(r, null, 2); out.textContent = `RMS ${r.rms.toFixed(3)} px from ${r.snapshots} snapshots.`; $("#cal-save").disabled = false; }
    if (action === "save") { out.textContent = "Saved to camera settings."; setCalButtons(false); $("#cal-save").disabled = true; await connect(); }
    if (action === "cancel") { out.textContent = "Cancelled."; setCalButtons(false); $("#cal-save").disabled = true; }
  } catch (e) {
    out.textContent = "Error: " + e.message;
  }
}

// ---------- wiring ----------
function showTab(tab) {
  S.tab = tab;
  history.replaceState(null, "", `${location.search}#${tab}`);
  document.querySelectorAll("#tabs button[data-tab]").forEach((b) => b.classList.toggle("active", b.dataset.tab === tab));
  document.querySelectorAll(".tab").forEach((t) => t.classList.toggle("active", t.id === `tab-${tab}`));
  if (tab === "system" && S.draft) $("#raw-json").value = JSON.stringify(S.draft, null, 2);
  updateStreams();
  drawField();
}

function newCamera(base) {
  const names = new Set(S.draft.cameras.map((c) => c.name));
  let n = 1;
  while (names.has(`cam${n}`)) n++;
  const cam = base ? clone(base) : clone(S.draft.cameras[0] || {});
  cam.name = `cam${n}`;
  if (!base) cam.device = String(S.draft.cameras.length);
  return cam;
}

function init() {
  const params = new URLSearchParams(location.search);
  $("#address").value = params.get("host") || localStorage.getItem("minipc-address") || "10.95.20.11:5800";
  $("#connect-form").onsubmit = (e) => { e.preventDefault(); S.config = null; connect(); };
  renderDevicePresets();
  $("#device-preset").onchange = (e) => {
    if (!e.target.value) return;
    if (S.dirty && !confirm("Discard unsaved changes?")) { e.target.value = ""; return; }
    $("#address").value = e.target.value;
    e.target.value = "";
    S.config = null; S.status = null;
    connect();
  };

  const nav = $("#tabs");
  nav.addEventListener("click", (e) => { if (e.target.dataset.tab) showTab(e.target.dataset.tab); });
  nav.insertAdjacentHTML("beforeend",
    `<label class="live"><input type="checkbox" id="live-apply"> Apply changes instantly</label>`);

  $("#btn-save").onclick = save;
  $("#btn-revert").onclick = () => { S.draft = clone(S.config); setDirty(false); renderForms(); };

  $("#cam-list").onclick = (e) => {
    const li = e.target.closest("li");
    if (!li) return;
    S.camIndex = Number(li.dataset.i);
    renderForms();
  };
  $("#btn-add-cam").onclick = () => { S.draft.cameras.push(newCamera()); S.camIndex = S.draft.cameras.length - 1; changed(); renderForms(); };
  $("#btn-dup-cam").onclick = () => {
    const cur = S.draft.cameras[S.camIndex];
    if (!cur) return;
    S.draft.cameras.push(newCamera(cur)); S.camIndex = S.draft.cameras.length - 1; changed(); renderForms();
  };
  $("#btn-del-cam").onclick = () => {
    const cur = S.draft.cameras[S.camIndex];
    if (!cur || !confirm(`Delete camera '${cur.name}' (and its calibration)?`)) return;
    S.draft.cameras.splice(S.camIndex, 1); S.camIndex = Math.max(0, S.camIndex - 1); changed(); renderForms();
  };

  $("#cal-cam").onchange = updateStreams;
  $("#cal-start").onclick = () => calAction("start", {
    cols: Number($("#cal-cols").value), rows: Number($("#cal-rows").value), square: Number($("#cal-square").value),
  });
  $("#cal-snap").onclick = () => calAction("snapshot");
  $("#cal-compute").onclick = () => calAction("compute");
  $("#cal-save").onclick = () => calAction("save");
  $("#cal-cancel").onclick = () => calAction("cancel");

  $("#btn-export").onclick = () => {
    const blob = new Blob([JSON.stringify(S.config, null, 2)], { type: "application/json" });
    const a = Object.assign(document.createElement("a"), { href: URL.createObjectURL(blob), download: "settings.json" });
    a.click();
    URL.revokeObjectURL(a.href);
  };
  $("#file-import").onchange = async (e) => {
    const f = e.target.files[0];
    if (!f) return;
    try { S.draft = JSON.parse(await f.text()); changed(); renderForms(); }
    catch (err) { alert("Not valid JSON: " + err.message); }
    e.target.value = "";
  };
  $("#btn-raw-apply").onclick = async () => {
    try { S.draft = JSON.parse($("#raw-json").value); } catch (err) { alert("Not valid JSON: " + err.message); return; }
    changed(); await save(); renderForms();
  };
  $("#btn-restart").onclick = async () => {
    if (!confirm("Restart the vision service? Vision stops for a few seconds.")) return;
    try { await post("/api/system/restart"); } catch (e) { alert(e.message); }
    S.config = null;
  };
  window.addEventListener("beforeunload", (e) => { if (S.dirty) e.preventDefault(); });

  const tab = location.hash.slice(1);
  if (tab && document.getElementById(`tab-${tab}`)) showTab(tab);
  connect();
  pollStatus();
}

init();
