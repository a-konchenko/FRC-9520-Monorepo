// Jetson-only parts of the UI: depth camera, YOLO game pieces, obstacles, depth calibration.
// Loaded before app.js; uses its helpers (S, $, esc, renderGroups, post, api, setStream...) at run time.
"use strict";

const DEPTH_GROUPS = [
  ["Depth camera", [
    ["depth.enabled", "Enabled", "bool"],
    ["depth.name", "Name (NT sub-table)", "text"],
    ["depth.backend", "Camera type", "select", { options: ["zed", "orbbec", "realsense", "mock"],
      help: "zed = ZED X Mini (ZED SDK). orbbec = Orbbec SDK cameras. realsense = Intel. mock = simulated scene for testing." }],
    ["depth.serial", "Serial number", "text", { help: "Only needed with more than one depth camera." }],
    ["depth.zedResolution", "ZED resolution", "select", { options: ["SVGA", "HD1080", "HD1200", "HD720", "VGA"],
      help: "ZED X Mini: SVGA (960×600) is fastest and plenty for obstacles." }],
    ["depth.zedDepthMode", "ZED depth mode", "select", { options: ["NEURAL_LIGHT", "NEURAL", "NEURAL_PLUS", "PERFORMANCE", "QUALITY", "ULTRA"],
      help: "NEURAL_LIGHT: good depth with little GPU. PERFORMANCE: least GPU, leaves the most for YOLO." }],
    ["depth.width", "Width (non-ZED)", "int"],
    ["depth.height", "Height (non-ZED)", "int"],
    ["depth.fps", "Frame rate", "int"],
    ["depth.minDepth", "Min depth (m)", "float"],
    ["depth.maxDepth", "Max depth (m)", "float"],
    ["depth.apriltags", "AprilTags on depth camera", "bool", { help: "Uses the depth camera's color image as another AprilTag camera (robot pose)." }],
  ]],
  ["Mounting (robot → camera)", [
    ["depth.robotToCamera.x", "X forward (m)", "float"],
    ["depth.robotToCamera.y", "Y left (m)", "float"],
    ["depth.robotToCamera.z", "Z up (m)", "float", { help: "Measure with Calibration → Floor." }],
    ["depth.robotToCamera.roll", "Roll (°)", "float"],
    ["depth.robotToCamera.pitch", "Pitch (°)", "float", { help: "Positive = tilted DOWN." }],
    ["depth.robotToCamera.yaw", "Yaw (°)", "float"],
  ]],
  ["Intrinsics override (normally off)", [
    ["depth.overrideIntrinsics", "Override factory intrinsics", "bool"],
    ["depth.intrinsics.fx", "fx", "float"],
    ["depth.intrinsics.fy", "fy", "float"],
    ["depth.intrinsics.cx", "cx", "float"],
    ["depth.intrinsics.cy", "cy", "float"],
    ["depth.intrinsics.dist", "Distortion", "floatlist"],
  ]],
  ["Debug stream", [
    ["depth.streamScale", "Scale", "range", { min: 0.1, max: 1, step: 0.05 }],
    ["depth.streamQuality", "JPEG quality", "range", { min: 10, max: 95, step: 1 }],
    ["depth.streamMaxFps", "Max FPS", "range", { min: 1, max: 30, step: 1 }],
  ]],
];

const PIECE_GROUPS = [
  ["YOLO model", [
    ["depth.gamePieces.enabled", "Detect game pieces", "bool"],
    ["depth.gamePieces.model", "Model file", "text", { help: "On the Jetson, relative to Jetson_Component/. Use a TensorRT FP16 .engine built on the Jetson (least VRAM). \"mock\" = test mode." }],
    ["depth.gamePieces.imgsz", "Input size", "select", { options: [320, 416, 480, 512, 640], number: true, help: "Must match the size the engine was exported at." }],
    ["depth.gamePieces.half", "FP16", "bool"],
    ["depth.gamePieces.everyNFrames", "Run on every Nth frame", "int", { help: "2 = half the GPU load; obstacles still update every frame." }],
  ]],
  ["Filtering", [
    ["depth.gamePieces.confidence", "Min confidence", "range", { min: 0.05, max: 0.95, step: 0.01 }],
    ["depth.gamePieces.iou", "NMS IoU", "range", { min: 0.1, max: 0.9, step: 0.01 }],
    ["depth.gamePieces.maxDetections", "Max detections", "int"],
    ["depth.gamePieces.targetClasses", "Only these class IDs", "intlist", { help: "Empty = all classes." }],
    ["depth.gamePieces.classNames", "Class names", "strlist", { placeholder: "from the model", help: "Leave empty to use the model's names." }],
    ["depth.gamePieces.maxDistance", "Max distance (m)", "float"],
  ]],
  ["3D position", [
    ["depth.gamePieces.depthSampleFraction", "Depth sample area", "range", { min: 0.1, max: 1, step: 0.05, help: "Fraction of the box (around its center) used for the depth median." }],
    ["depth.gamePieces.centerOffset", "Center offset (m)", "float", { help: "Depth sees the front of the piece. Half its size reports the center." }],
    ["depth.gamePieces.captureDir", "Training image folder", "text"],
  ]],
];

const OBSTACLE_GROUPS = [
  ["Obstacles", [
    ["depth.obstacles.enabled", "Detect obstacles", "bool"],
    ["depth.obstacles.minHeight", "Ignore below (m)", "float", { help: "Floor noise, cables and bumps. Raise if the floor shows up as obstacles." }],
    ["depth.obstacles.maxHeight", "Ignore above (m)", "float", { help: "Things the robot fits under." }],
    ["depth.obstacles.maxRange", "Range (m)", "float"],
    ["depth.obstacles.ignoreGamePieces", "Game pieces aren't obstacles", "bool"],
  ]],
  ["Grid", [
    ["depth.obstacles.cellSize", "Cell size (m)", "float"],
    ["depth.obstacles.minPointsPerCell", "Min points per cell", "int", { help: "Raise to ignore noise; lower to see thin things." }],
    ["depth.obstacles.minBoxCells", "Min obstacle size (cells)", "int"],
    ["depth.obstacles.pixelStride", "Pixel stride", "int", { help: "Use every Nth depth pixel. Higher = faster." }],
    ["depth.obstacles.sectors", "Direction slices", "int"],
  ]],
  ["Our robot (never an obstacle)", [
    ["depth.obstacles.robotLength", "Length with bumpers (m)", "float"],
    ["depth.obstacles.robotWidth", "Width with bumpers (m)", "float"],
  ]],
];

const D = { views: { "dp-preview": "color" }, floor: null, tags: null };

function renderDepthForms() {
  renderGroups($("#depth-form"), DEPTH_GROUPS, "", "Depth camera");
  renderGroups($("#pieces-form"), PIECE_GROUPS, "", "Game pieces (YOLO)");
  renderGroups($("#obstacles-form"), OBSTACLE_GROUPS, "", "Obstacle avoidance");
}

const depthPath = (view) => `/api/depth/stream.mjpg?view=${view}`;
function depthStreams(on) {
  if (S.kind !== "jetson") return;
  setStream($("#dd-color"), on("dashboard") ? depthPath("color") : "");
  setStream($("#dd-map"), on("dashboard") ? depthPath("map") : "");
  setStream($("#dp-preview"), on("depth") ? depthPath(D.views["dp-preview"]) : "");
  setStream($("#gp-preview"), on("pieces") ? depthPath("color") : "");
  setStream($("#ob-preview"), on("obstacles") ? depthPath("map") : "");
  setStream($("#dc-preview"), on("calibration") ? depthPath("color") : "");
}

function depthLine(d) {
  const t = Object.entries(d.timing || {}).map(([k, v]) => `${k.replace("Ms", "")} ${v} ms`).join(" · ");
  const res = d.resolution ? ` · ${d.resolution[0]}×${d.resolution[1]}` : "";
  return `${d.fps} fps · ${d.latencyMs} ms latency${res}${t ? " · " + t : ""}`;
}

function renderDepthStatus(d) {
  const state = $("#dd-state");
  const ok = d.enabled && d.connected;
  state.className = "pill " + (!d.enabled ? "muted" : ok ? (d.modelError ? "warn" : "good") : "bad");
  state.textContent = !d.enabled ? "disabled" : ok ? `${d.backend} running` : `${d.backend}: no camera`;
  const errs = [d.error && d.error !== "disabled" ? `⚠ ${d.error}` : "", d.modelError ? `⚠ model: ${d.modelError}` : ""].filter(Boolean).join(" · ");
  const line = depthLine(d) + (errs ? " · " + errs : "");
  $("#dd-stats").textContent = line;
  $("#dp-stats").textContent = line;
  $("#gp-stats").textContent = line;
  $("#dp-info").textContent = JSON.stringify({ camera: d.info, factoryIntrinsics: d.factoryIntrinsics }, null, 2);

  const near = d.nearest == null ? "none in range" : `${d.nearest} m`;
  const p0 = d.pieces[0];
  $("#dd-summary").innerHTML =
    `<b>Game pieces</b> ${d.pieces.length}${p0 ? ` · nearest ${esc(p0.name)} ${p0.distance} m at ${p0.angle}°` : ""}` +
    ` · <b>Nearest obstacle</b> ${near} · <b>Tags</b> ${d.tags.tags.map((t) => t.id).join(", ") || "none"}`;

  $("#gp-table").innerHTML = d.pieces.length
    ? "<tr><th>class</th><th>conf</th><th>x</th><th>y</th><th>z</th><th>dist</th><th>angle°</th></tr>" +
      d.pieces.map((g) => `<tr><td>${esc(g.name)}</td><td>${g.conf}</td><td>${g.x}</td><td>${g.y}</td><td>${g.z}</td><td>${g.distance}</td><td>${g.angle}</td></tr>`).join("")
    : `<tr><td class="hint">No game pieces${d.classes.length ? ` (classes: ${esc(d.classes.join(", "))})` : ""}</td></tr>`;
  $("#ob-table").innerHTML = d.obstacles.length
    ? "<tr><th>x (m)</th><th>y (m)</th><th>height</th><th>distance</th></tr>" +
      d.obstacles.map((o) => `<tr><td>${o.minX}…${o.maxX}</td><td>${o.minY}…${o.maxY}</td><td>${o.height}</td><td>${o.distance}</td></tr>`).join("")
    : `<tr><td class="hint">No obstacles</td></tr>`;
  $("#dc-intr").textContent = d.factoryIntrinsics
    ? JSON.stringify({ resolution: d.resolution, ...d.factoryIntrinsics }, null, 2)
    : "camera not running";
}

function mountDiff(now, measured, keys) {
  return keys.map((k) => `${k.padEnd(6)} ${Number(now[k]).toFixed(3).padStart(9)} → ${Number(measured[k]).toFixed(3).padStart(9)}`).join("\n");
}

async function depthAction(fn, outSel) {
  try { await fn(); } catch (e) { $(outSel).textContent = "Error: " + e.message; }
}

function initDepth() {
  document.querySelectorAll(".views").forEach((group) => {
    group.addEventListener("click", (e) => {
      const view = e.target.dataset.view;
      if (!view) return;
      D.views[group.dataset.target] = view;
      group.querySelectorAll("button").forEach((b) => b.classList.toggle("active", b === e.target));
      updateStreams();
    });
  });

  $("#dc-floor").onclick = () => depthAction(async () => {
    const r = await post("/api/depth/calibration/floor");
    D.floor = r;
    $("#dc-floor-out").textContent = "current → measured\n" + mountDiff(S.config.depth.robotToCamera, r, ["z", "pitch", "roll"]) +
      `\nfloor points ${r.points}, on plane ${(r.inlierFraction * 100).toFixed(0)}%, plane rms ${(r.rmsError * 1000).toFixed(1)} mm` +
      (r.inlierFraction < 0.6 ? "\n⚠ under 60% of points are floor; clear the view and measure again" : "");
    $("#dc-floor-save").disabled = false;
  }, "#dc-floor-out");
  $("#dc-floor-save").onclick = () => depthAction(async () => {
    await post("/api/depth/calibration/floor/save", D.floor);
    $("#dc-floor-out").textContent += "\n✓ saved";
    $("#dc-floor-save").disabled = true;
    await connect();
  }, "#dc-floor-out");

  $("#dc-tags").onclick = () => depthAction(async () => {
    const r = await post("/api/depth/calibration/tags", { x: +$("#dc-x").value, y: +$("#dc-y").value, heading: +$("#dc-h").value });
    D.tags = r;
    $("#dc-tags-out").textContent = "current → measured\n" +
      mountDiff(S.config.depth.robotToCamera, r, ["x", "y", "z", "roll", "pitch", "yaw"]) +
      `\ntags ${r.tagIds.join(", ")}, reprojection ${r.reprojError.toFixed(2)} px`;
    $("#dc-tags-save").disabled = false;
  }, "#dc-tags-out");
  $("#dc-tags-save").onclick = () => depthAction(async () => {
    await post("/api/depth/calibration/tags/save", D.tags);
    $("#dc-tags-out").textContent += "\n✓ saved";
    $("#dc-tags-save").disabled = true;
    await connect();
  }, "#dc-tags-out");

  $("#dc-intr-copy").onclick = () => depthAction(async () => {
    await post("/api/depth/calibration/intrinsics/copy");
    await connect();
  }, "#dc-intr");

  $("#gp-capture").onclick = () => depthAction(async () => {
    const r = await post("/api/depth/capture");
    $("#gp-capture-out").textContent = `Saved ${r.path}`;
  }, "#gp-capture-out");
}

document.addEventListener("DOMContentLoaded", initDepth);
