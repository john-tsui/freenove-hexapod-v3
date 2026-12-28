import {
  HexapodSimulator,
  RobotState,
  RobotMode,
  GaitGroup,
  RAD2DEG,
} from "./kinematics.js";
import { HexapodRenderer3D } from "./renderer3d.js";

const STATE_NAMES = {
  [RobotState.Install]: "Install",
  [RobotState.Calibrate]: "Calibrate",
  [RobotState.Boot]: "Boot",
  [RobotState.Action]: "Action",
};

const canvas = document.getElementById("viewport");
const sim = new HexapodSimulator();
let renderer = null;
try {
  renderer = new HexapodRenderer3D(canvas);
} catch (err) {
  const warn = document.getElementById("ik-warning");
  if (warn) {
    warn.textContent = `3D Renderer Error: ${err.message}`;
    warn.classList.remove("hidden");
  }
  throw err;
}

// Start in Active standing mode so the robot is immediately ready to walk!
sim.enqueueCommand("activeMode");

// Simulation loop state
let paused = false;
let timeScale = 1.0;
let tickAccumulator = 0;
const TICK_MS = 20; // 50 Hz FlexiTimer2

// Continuous drive state (keyboard / dpad / joystick)
const heldKeys = new Set();
let heldPadAction = null;
let joystickVec = { x: 0, y: 0, active: false };

// ---- UI Elements ----
const elStatusDot = document.getElementById("status-dot");
const elBridgeBadge = document.getElementById("bridge-badge");
const elWarning = document.getElementById("ik-warning");
const elTelState = document.getElementById("tel-state");
const elTelMode = document.getElementById("tel-mode");
const elTelLift = document.getElementById("tel-lift");
const elTelGrounded = document.getElementById("tel-grounded");
const elTelXY = document.getElementById("tel-xy");
const elTelYaw = document.getElementById("tel-yaw");
const elTelImu = document.getElementById("tel-imu");
const elTelTof = document.getElementById("tel-tof");
const elLegTbody = document.getElementById("leg-tbody");

// Build 6 leg telemetry rows
const legRows = [];
for (let i = 1; i <= 6; i++) {
  const tr = document.createElement("tr");
  tr.innerHTML = `<td>L${i}</td><td></td><td></td><td></td>`;
  elLegTbody.appendChild(tr);
  legRows.push(tr.children);
}

// ---- Camera & Visual Toggles ----
for (const btn of document.querySelectorAll("[data-cam]")) {
  btn.addEventListener("click", () => {
    renderer.setCameraPreset(btn.dataset.cam, sim.world);
  });
}

const btnFollow = document.getElementById("btn-follow");
btnFollow.addEventListener("click", () => {
  renderer.camera.followRobot = !renderer.camera.followRobot;
  btnFollow.classList.toggle("active", renderer.camera.followRobot);
});

const btnTrails = document.getElementById("btn-trails");
btnTrails.addEventListener("click", () => {
  renderer.showTrails = !renderer.showTrails;
  btnTrails.classList.toggle("active", renderer.showTrails);
});

const btnContacts = document.getElementById("btn-contacts");
btnContacts.addEventListener("click", () => {
  renderer.showContacts = !renderer.showContacts;
  btnContacts.classList.toggle("active", renderer.showContacts);
});

document.getElementById("btn-reset-world").addEventListener("click", () => {
  sim.resetWorldPose();
  if (renderer.camera.followRobot) {
    renderer.camera.target = [0, 0, 22];
  }
});

// ---- Mode, Gait & State Buttons ----
document.getElementById("btn-switch-mode").addEventListener("click", () => {
  sim.enqueueCommand("switchMode");
});

document.getElementById("btn-reset-sleep").addEventListener("click", () => {
  sim.enqueueCommand("resetAndSleep");
  sliderHeight.value = "0";
  valHeight.textContent = "+0 mm (25 mm)";
});

document.getElementById("btn-center").addEventListener("click", () => {
  sim.enqueueCommand("centerLegs");
});

document.getElementById("btn-dpad-stop").addEventListener("click", () => {
  sim.enqueueCommand("centerLegs");
});

document.getElementById("btn-state-boot").addEventListener("click", () => {
  sim.enqueueCommand("bootState");
});

document.getElementById("btn-state-cal").addEventListener("click", () => {
  sim.enqueueCommand("calibrateState");
});

document.getElementById("btn-state-install").addEventListener("click", () => {
  sim.enqueueCommand("installState");
});

const gaitButtons = [...document.querySelectorAll("#gait-selector .seg")];
function setGaitUI(group) {
  sim.setActionGroup(group);
  for (const b of gaitButtons) {
    b.classList.toggle("active", Number(b.dataset.gait) === group);
  }
}
for (const b of gaitButtons) {
  b.addEventListener("click", () => setGaitUI(Number(b.dataset.gait)));
}

// ---- D-Pad Drive Buttons (holdable) ----
// Maps visual screen direction to world-consistent crawl vectors:
// +Y forward, -X left, +X right, +angle CCW (turn left), -angle CW (turn right)
const PAD_VECTORS = {
  crawlForward: { x: 0, y: 60, angle: 0 },
  crawlBackward: { x: 0, y: -60, angle: 0 },
  crawlLeft: { x: -60, y: 0, angle: 0 },
  crawlRight: { x: 60, y: 0, angle: 0 },
  turnLeft: { x: 0, y: 0, angle: 18 },
  turnRight: { x: 0, y: 0, angle: -18 },
};

for (const btn of document.querySelectorAll("[data-drive]")) {
  const action = btn.dataset.drive;
  const start = (e) => {
    e.preventDefault();
    heldPadAction = action;
    btn.classList.add("pressed");
  };
  const stop = () => {
    if (heldPadAction === action) heldPadAction = null;
    btn.classList.remove("pressed");
  };
  btn.addEventListener("pointerdown", start);
  btn.addEventListener("pointerup", stop);
  btn.addEventListener("pointerleave", stop);
  btn.addEventListener("pointercancel", stop);
}

// ---- Analog Virtual Joystick ----
const joyBase = document.getElementById("joystick-base");
const joyKnob = document.getElementById("joystick-knob");
const joyReadout = document.getElementById("joystick-readout");

function updateJoystickFromPointer(e) {
  const rect = joyBase.getBoundingClientRect();
  const cx = rect.left + rect.width / 2;
  const cy = rect.top + rect.height / 2;
  const maxR = rect.width * 0.38;
  let dx = e.clientX - cx;
  let dy = e.clientY - cy;
  const dist = Math.hypot(dx, dy);
  if (dist > maxR) {
    dx = (dx / dist) * maxR;
    dy = (dy / dist) * maxR;
  }
  joyKnob.style.left = `${50 + (dx / rect.width) * 100}%`;
  joyKnob.style.top = `${50 + (dy / rect.height) * 100}%`;

  const nx = Math.round((dx / maxR) * sim.crawlLength);
  const ny = Math.round((-dy / maxR) * sim.crawlLength);
  joystickVec = { x: nx, y: ny, active: true };
  joyReadout.textContent = `X: ${nx >= 0 ? "+" : ""}${nx}  Y: ${ny >= 0 ? "+" : ""}${ny}`;
}

function resetJoystick() {
  joystickVec = { x: 0, y: 0, active: false };
  joyKnob.style.left = "50%";
  joyKnob.style.top = "50%";
  joyReadout.textContent = "X: 0  Y: 0";
}

joyBase.addEventListener("pointerdown", (e) => {
  e.preventDefault();
  joyBase.setPointerCapture(e.pointerId);
  updateJoystickFromPointer(e);
});
joyBase.addEventListener("pointermove", (e) => {
  if (!joystickVec.active) return;
  updateJoystickFromPointer(e);
});
joyBase.addEventListener("pointerup", resetJoystick);
joyBase.addEventListener("pointercancel", resetJoystick);

// ---- Sliders & Time Controls ----
const sliderHeight = document.getElementById("slider-height");
const valHeight = document.getElementById("val-height");
sliderHeight.addEventListener("input", () => {
  const h = Number(sliderHeight.value);
  valHeight.textContent = `+${h} mm (${25 + h} mm)`;
});
sliderHeight.addEventListener("change", () => {
  sim.enqueueCommand("changeBodyHeight", { height: Number(sliderHeight.value) });
});

const sliderSpeed = document.getElementById("slider-speed");
const valSpeed = document.getElementById("val-speed");
sliderSpeed.addEventListener("input", () => {
  const v = Number(sliderSpeed.value);
  valSpeed.textContent = `${v.toFixed(2)}x`;
  sim.setSpeedMultiple(v);
});

const btnPause = document.getElementById("btn-pause");
const btnStep = document.getElementById("btn-step");
btnPause.addEventListener("click", () => {
  paused = !paused;
  btnPause.textContent = paused ? "Resume" : "Pause";
  btnPause.classList.toggle("active", paused);
  btnStep.disabled = !paused;
});
btnStep.addEventListener("click", () => {
  if (paused) sim.stepTick();
});

const tsButtons = [...document.querySelectorAll("#timescale-bar [data-ts]")];
for (const b of tsButtons) {
  b.addEventListener("click", () => {
    timeScale = Number(b.dataset.ts);
    for (const o of tsButtons) o.classList.toggle("active", o === b);
  });
}

// ---- Obstacles & Steps Controls ----
let activeObsPreset = "none";
const obsButtons = [...document.querySelectorAll("#obstacle-selector .seg")];
const sliderObsH = document.getElementById("slider-obs-h");
const valObsH = document.getElementById("val-obs-h");
const sliderObsD = document.getElementById("slider-obs-d");
const valObsD = document.getElementById("val-obs-d");
const elClearance = document.getElementById("tel-clearance");

function applySelectedObstacle() {
  for (const b of obsButtons) {
    b.classList.toggle("active", b.dataset.obs === activeObsPreset);
  }
  if (activeObsPreset === "none") {
    sim.clearObstacles();
  } else {
    sim.applyObstaclePreset(activeObsPreset, {
      height: Number(sliderObsH.value),
      distance: Number(sliderObsD.value),
    });
  }
}

for (const b of obsButtons) {
  b.addEventListener("click", () => {
    activeObsPreset = b.dataset.obs;
    applySelectedObstacle();
  });
}

sliderObsH.addEventListener("input", () => {
  valObsH.textContent = `${sliderObsH.value} mm`;
  if (activeObsPreset !== "none") applySelectedObstacle();
});

sliderObsD.addEventListener("input", () => {
  valObsD.textContent = `${sliderObsD.value} mm`;
  if (activeObsPreset !== "none") applySelectedObstacle();
});

document.getElementById("btn-obs-place").addEventListener("click", () => {
  if (activeObsPreset === "none") activeObsPreset = "step";
  applySelectedObstacle();
});

document.getElementById("btn-obs-clear").addEventListener("click", () => {
  activeObsPreset = "none";
  sim.climbPhase = "Idle";
  applySelectedObstacle();
});

document.getElementById("btn-test-10cm").addEventListener("click", () => {
  activeObsPreset = "step";
  sliderObsH.value = "100";
  valObsH.textContent = "100 mm";
  sliderObsD.value = "150";
  valObsD.textContent = "150 mm";
  sim.resetWorldPose();
  applySelectedObstacle();
  sim.enqueueCommand("climbStep", { targetHeight: 100 });
});

// ---- Twist Body Controls ----
const twistIds = [
  ["twist-mx", "val-mx", " mm"],
  ["twist-my", "val-my", " mm"],
  ["twist-mz", "val-mz", " mm"],
  ["twist-rx", "val-rx", "°"],
  ["twist-ry", "val-ry", "°"],
  ["twist-rz", "val-rz", "°"],
];
for (const [id, valId, unit] of twistIds) {
  const el = document.getElementById(id);
  const out = document.getElementById(valId);
  el.addEventListener("input", () => {
    out.textContent = `${el.value}${unit}`;
  });
}

document.getElementById("btn-apply-twist").addEventListener("click", () => {
  sim.enqueueCommand("twistBody", {
    xMove: Number(document.getElementById("twist-mx").value),
    yMove: Number(document.getElementById("twist-my").value),
    zMove: Number(document.getElementById("twist-mz").value),
    xRotate: Number(document.getElementById("twist-rx").value),
    yRotate: Number(document.getElementById("twist-ry").value),
    zRotate: Number(document.getElementById("twist-rz").value),
  });
});

document.getElementById("btn-reset-twist").addEventListener("click", () => {
  for (const [id, valId, unit] of twistIds) {
    document.getElementById(id).value = "0";
    document.getElementById(valId).textContent = `0${unit}`;
  }
  sim.enqueueCommand("twistBody", {
    xMove: 0, yMove: 0, zMove: 0, xRotate: 0, yRotate: 0, zRotate: 0,
  });
});

// ---- Single Leg Jog ----
for (const btn of document.querySelectorAll("[data-jog]")) {
  btn.addEventListener("click", () => {
    const leg = Number(document.getElementById("jog-leg").value);
    const [dx, dy, dz] = btn.dataset.jog.split(",").map(Number);
    sim.enqueueCommand("moveLeg", { leg, dx, dy, dz });
  });
}

// ---- Keyboard Controls ----
window.addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
  const k = e.key.toLowerCase();
  if (["w", "a", "s", "d", "q", "e", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(k)) {
    e.preventDefault();
    heldKeys.add(k);
  } else if (k === " ") {
    e.preventDefault();
    sim.enqueueCommand("switchMode");
  } else if (k === "r") {
    sim.enqueueCommand("resetAndSleep");
    sliderHeight.value = "0";
    valHeight.textContent = "+0 mm (25 mm)";
  } else if (k === "1") {
    setGaitUI(GaitGroup.Tripod);
  } else if (k === "2") {
    setGaitUI(GaitGroup.Ripple);
  } else if (k === "3") {
    setGaitUI(GaitGroup.Wave);
  }
});

window.addEventListener("keyup", (e) => {
  heldKeys.delete(e.key.toLowerCase());
});

window.addEventListener("blur", () => {
  heldKeys.clear();
  heldPadAction = null;
  resetJoystick();
});

function pollContinuousDrive() {
  if (sim.isBusy) return;

  // 1. Joystick priority
  if (joystickVec.active && Math.hypot(joystickVec.x, joystickVec.y) >= 8) {
    sim.enqueueCommand("crawl", { x: joystickVec.x, y: joystickVec.y, angle: 0 });
    return;
  }

  // 2. D-pad button held
  if (heldPadAction && PAD_VECTORS[heldPadAction]) {
    sim.enqueueCommand("crawl", PAD_VECTORS[heldPadAction]);
    return;
  }

  // 3. Keyboard held
  let x = 0, y = 0, angle = 0;
  if (heldKeys.has("w") || heldKeys.has("arrowup")) y += sim.crawlLength;
  if (heldKeys.has("s") || heldKeys.has("arrowdown")) y -= sim.crawlLength;
  if (heldKeys.has("a")) x -= sim.crawlLength;
  if (heldKeys.has("d")) x += sim.crawlLength;
  if (heldKeys.has("q") || heldKeys.has("arrowleft")) angle += sim.turnAngle;
  if (heldKeys.has("e") || heldKeys.has("arrowright")) angle -= sim.turnAngle;

  if (x !== 0 || y !== 0 || angle !== 0) {
    sim.enqueueCommand("crawl", { x, y, angle });
  }
}

// ---- Optional Python TCP Protocol Bridge (/api/commands & /api/state) ----
let bridgeEnabled = false;
let bridgeBusy = false;

async function initBridge() {
  if (window.location.protocol === "file:") return;
  try {
    const res = await fetch("/api/info", { cache: "no-store" });
    if (!res.ok) return;
    const info = await res.json();
    bridgeEnabled = true;
    elBridgeBadge.textContent = info.tcpPort
      ? `TCP Bridge :${info.tcpPort}`
      : "HTTP Server";
    elBridgeBadge.classList.add("connected");
    setInterval(pollBridge, 120);
  } catch {
    // Standalone static file mode — ignore silently
  }
}

async function pollBridge() {
  if (!bridgeEnabled || bridgeBusy) return;
  bridgeBusy = true;
  try {
    const snap = sim.getSnapshot();
    const res = await fetch("/api/sync", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        state: snap.state,
        activeMode: snap.mode === RobotMode.Active ? 1 : 0,
        bodyLift: Math.round(snap.bodyLift),
        legZ: snap.legZ,
        voltage: snap.power.voltage,
        u3: snap.power.railLeftVoltage,
        u4: snap.power.railRightVoltage,
        railFault: snap.power.railFault,
        powerOn: snap.power.powerGroupState ? 1 : 0,
        busy: snap.busy,
      }),
    });
    if (res.ok) {
      const data = await res.json();
      if (Array.isArray(data.commands)) {
        for (const cmd of data.commands) {
          if (cmd.type === "setActionGroup") {
            setGaitUI(cmd.params.group);
          } else {
            if (cmd.type === "changeBodyHeight") {
              const h = Math.max(0, Math.min(35, Math.round(cmd.params?.height ?? 0)));
              sliderHeight.value = String(h);
              valHeight.textContent = `+${h} mm (${25 + h} mm)`;
            } else if (cmd.type === "resetAndSleep") {
              sliderHeight.value = "0";
              valHeight.textContent = "+0 mm (25 mm)";
            }
            sim.enqueueCommand(cmd.type, cmd.params || {}, () => {
              if (cmd.id) {
                fetch("/api/done", {
                  method: "POST",
                  headers: { "Content-Type": "application/json" },
                  body: JSON.stringify({ id: cmd.id }),
                }).catch(() => {});
              }
            });
          }
        }
      }
    }
  } catch {
    // Server temporarily unreachable
  } finally {
    bridgeBusy = false;
  }
}

initBridge();

// ---- Telemetry HUD Refresh ----
function updateTelemetryUI(snap) {
  elStatusDot.classList.toggle("active", snap.mode === RobotMode.Active);
  elTelState.textContent = STATE_NAMES[snap.state] ?? `State(${snap.state})`;
  elTelMode.textContent = snap.mode === RobotMode.Active ? "Active" : "Sleep";
  elTelLift.textContent = `${Math.round(snap.bodyLift)} mm`;
  elTelGrounded.textContent = `${snap.groundedCount} / 6`;
  elTelXY.textContent = `${Math.round(snap.world.x)}, ${Math.round(snap.world.y)} mm`;
  const yawDeg = (((snap.world.yaw * RAD2DEG) % 360) + 540) % 360 - 180;
  elTelYaw.textContent = `${Math.round(yawDeg)}°`;
  if (snap.sensors) {
    if (elTelImu) {
      elTelImu.textContent = `${Math.round(snap.sensors.imuPitchDeg)}° / ${Math.round(snap.sensors.imuRollDeg)}°`;
    }
    if (elTelTof) {
      elTelTof.textContent = snap.sensors.tofDistanceMm !== null
        ? `${snap.sensors.tofDistanceMm}mm (H:${Math.round(snap.sensors.tofStepHeightMm)}mm)`
        : "Clear";
    }
  }

  if (snap.warning) {
    elWarning.textContent = snap.warning;
    elWarning.classList.remove("hidden");
  } else {
    elWarning.classList.add("hidden");
  }

  if (elClearance) {
    if (snap.climbPhase && snap.climbPhase !== "Idle") {
      elClearance.textContent = snap.climbPhase;
      elClearance.className = "clearance-bar clearance-ok";
    } else if (!snap.obstacles || snap.obstacles.length === 0) {
      elClearance.textContent = "No Obstacles";
      elClearance.className = "clearance-bar clearance-ok";
    } else {
      const st = snap.obstacleStats;
      const hits = [];
      for (let i = 0; i < 6; i++) {
        if (st.clippedLegs[i]) hits.push(`L${i + 1}`);
      }
      if (st.bellyClipped) hits.push("BELLY");
      if (hits.length > 0) {
        elClearance.textContent = `CLIP: ${hits.join(", ")} (hits: ${st.totalClips})`;
        elClearance.className = "clearance-bar clearance-hit";
      } else {
        elClearance.textContent = `CLEAR | Step Z: ${Math.round(st.maxTerrainZ)} mm (hits: ${st.totalClips})`;
        elClearance.className = "clearance-bar clearance-ok";
      }
    }
  }

  for (let i = 0; i < 6; i++) {
    const l = snap.legs[i];
    const cells = legRows[i];
    cells[1].textContent = `${Math.round(l.point.x)},${Math.round(l.point.y)},${Math.round(l.point.z)}`;
    cells[2].textContent = `${Math.round(l.joints.alpha)}/${Math.round(l.joints.beta)}/${Math.round(l.joints.gamma)}`;
    if (l.clipped) {
      cells[3].textContent = "CLIP";
      cells[3].className = "badge-clip";
    } else {
      cells[3].textContent = l.grounded ? "GND" : "AIR";
      cells[3].className = l.grounded ? "badge-gnd" : "badge-air";
    }
  }
}

// ---- Main Animation Loop ----
let lastFrameMs = performance.now();
let uiTimer = 0;

function frame(nowMs) {
  const dtMs = Math.min(nowMs - lastFrameMs, 100);
  lastFrameMs = nowMs;

  if (!paused) {
    pollContinuousDrive();
    tickAccumulator += dtMs * timeScale;
    let steps = 0;
    while (tickAccumulator >= TICK_MS && steps < 8) {
      sim.stepTick();
      tickAccumulator -= TICK_MS;
      steps++;
    }
  }

  const snap = sim.getSnapshot();
  renderer.render(snap, sim.trails, nowMs / 1000);

  uiTimer += dtMs;
  if (uiTimer >= 80) {
    uiTimer = 0;
    updateTelemetryUI(snap);
  }

  requestAnimationFrame(frame);
}

requestAnimationFrame(frame);
