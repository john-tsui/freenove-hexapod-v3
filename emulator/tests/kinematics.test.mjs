import test from "node:test";
import assert from "node:assert/strict";
import {
  HexapodSimulator,
  Point,
  Robot,
  RobotState,
  RobotMode,
  GaitGroup,
  V3_ROBOT_SHAPE,
} from "../kinematics.js";

test("V3 RobotShape and leg origins match FNHRBasic.cpp", () => {
  const robot = new Robot();
  robot.start();
  assert.deepEqual(robot.robotShape, V3_ROBOT_SHAPE);
  assert.equal(robot.leg1.xOrigin, -35);
  assert.equal(robot.leg1.yOrigin, 50);
  assert.equal(robot.leg2.xOrigin, -49);
  assert.equal(robot.leg2.yOrigin, 0);
  assert.equal(robot.leg3.xOrigin, -35);
  assert.equal(robot.leg3.yOrigin, -50);
  assert.equal(robot.leg4.xOrigin, 35);
  assert.equal(robot.leg4.yOrigin, 50);
  assert.equal(robot.leg5.xOrigin, 49);
  assert.equal(robot.leg5.yOrigin, 0);
  assert.equal(robot.leg6.xOrigin, 35);
  assert.equal(robot.leg6.yOrigin, -50);
});

test("Forward and inverse kinematics round-trip accurately on all 6 legs", () => {
  const robot = new Robot();
  robot.start();

  const testSets = [robot.bootPoints, robot.calibratePoints, robot.calibrateStatePoints];
  for (const pts of testSets) {
    assert.equal(robot.checkPoints(pts), true, "All preset poses must pass CheckPoints");
    const arr = pts.asArray();
    for (let i = 0; i < 6; i++) {
      const leg = robot.legs[i];
      const target = arr[i];
      const { alpha, beta, gamma } = leg.calculateAngle(target.x, target.y, target.z);
      assert.ok(Number.isFinite(alpha) && Number.isFinite(beta) && Number.isFinite(gamma));
      const fk = leg.calculatePoint(alpha, beta, gamma);
      const err = Point.getDistance(target, fk);
      assert.ok(err < 1e-4, `Leg ${i + 1} FK/IK round-trip error ${err} mm too large`);
    }
  }
});

test("Joint geometry segment lengths match V3 d=22.75, c=15.75, e=55, f=70", () => {
  const sim = new HexapodSimulator();
  sim.enqueueCommand("activeMode");
  sim.runUntilIdle();

  for (const leg of sim.robot.legs) {
    const j = leg.getJointPositions();
    const coxaHoriz = Math.hypot(j.p1.x - j.p0.x, j.p1.y - j.p0.y);
    const femurLen = Point.getDistance(j.p1, j.p2);
    const tibiaLen = Point.getDistance(j.p2, j.p3);
    const tipErr = Point.getDistance(j.p3, leg.pointNow);

    assert.ok(Math.abs(coxaHoriz - 22.75) < 1e-4, `Coxa horiz ${coxaHoriz}`);
    assert.ok(Math.abs(j.p1.z - 15.75) < 1e-4, `Coxa z ${j.p1.z}`);
    assert.ok(Math.abs(femurLen - 55) < 1e-4, `Femur ${femurLen}`);
    assert.ok(Math.abs(tibiaLen - 70) < 1e-4, `Tibia ${tibiaLen}`);
    assert.ok(tipErr < 1e-4, `Tip error ${tipErr}`);
  }
});

test("GetWalkBasePoints applies 14 mm radial extension and 14 mm dynamic crab strafe", () => {
  const sim = new HexapodSimulator();

  const neutral = sim.getWalkBasePoints(0);
  // Leg 2 boot is (-115, 0), origin is (-49, 0), dist = 66 -> +14 = 80 -> x = -129
  assert.ok(Math.abs(neutral.leg2.x - -129) < 1e-4);
  assert.ok(Math.abs(neutral.leg5.x - 129) < 1e-4);

  // Full +X strafe (xCmd = +60): right legs (4,5,6) get +14 mm crab extension
  const strafePos = sim.getWalkBasePoints(60);
  assert.ok(Math.abs(strafePos.leg5.x - 143) < 1e-4);
  assert.ok(Math.abs(strafePos.leg2.x - -129) < 1e-4);

  // Full -X strafe (xCmd = -60): left legs (1,2,3) get -14 mm crab extension
  const strafeNeg = sim.getWalkBasePoints(-60);
  assert.ok(Math.abs(strafeNeg.leg2.x - -143) < 1e-4);
  assert.ok(Math.abs(strafeNeg.leg5.x - 129) < 1e-4);
});

test("ActiveMode lifts body to defaultBodyLift=25mm, SleepMode and ResetAndSleep return cleanly", () => {
  const sim = new HexapodSimulator();
  assert.equal(sim.robot.state, RobotState.Boot);
  assert.equal(sim.mode, RobotMode.Sleep);

  sim.enqueueCommand("activeMode");
  sim.runUntilIdle();
  assert.equal(sim.robot.state, RobotState.Action);
  assert.equal(sim.mode, RobotMode.Active);
  assert.ok(Math.abs(sim.world.z - 25) < 0.2, `Expected world.z ~ 25, got ${sim.world.z}`);

  // Raise body height by +20mm -> bodyLift = 45mm
  sim.enqueueCommand("changeBodyHeight", { height: 20 });
  sim.runUntilIdle();
  assert.equal(sim.bodyLift, 45);
  assert.ok(Math.abs(sim.world.z - 45) < 0.2);

  // ResetAndSleep resets bodyLift to 25 and returns to Boot state
  sim.enqueueCommand("resetAndSleep");
  sim.runUntilIdle();
  assert.equal(sim.bodyLift, 25);
  assert.equal(sim.robot.state, RobotState.Boot);
  assert.equal(sim.mode, RobotMode.Sleep);
  assert.ok(Math.abs(sim.world.z) < 0.2);
});

test("Tripod, Ripple, and Wave gaits advance forward with valid IK and ground support", () => {
  for (const [name, group, minGrounded, steps] of [
    ["Tripod", GaitGroup.Tripod, 3, 4],
    ["Ripple", GaitGroup.Ripple, 4, 4],
    ["Wave", GaitGroup.Wave, 5, 6],
  ]) {
    const sim = new HexapodSimulator();
    sim.setActionGroup(group);
    sim.enqueueCommand("activeMode");
    sim.runUntilIdle();

    const startY = sim.world.y;
    let maxFootZ = -999;
    let minGroundedObserved = 6;

    for (let s = 0; s < steps; s++) {
      sim.enqueueCommand("crawlForward");
      let guard = 0;
      while ((sim.isBusy || sim._commandQueue.length > 0) && guard++ < 1000) {
        sim.stepTick();
        const snap = sim.getSnapshot();
        minGroundedObserved = Math.min(minGroundedObserved, snap.groundedCount);
        for (const leg of snap.legs) {
          maxFootZ = Math.max(maxFootZ, leg.point.z);
          assert.ok(
            Number.isFinite(leg.point.x) &&
              Number.isFinite(leg.point.y) &&
              Number.isFinite(leg.point.z),
            `${name}: NaN foot coordinate`
          );
        }
      }
      assert.ok(guard < 1000, `${name}: step did not complete`);
    }

    assert.ok(
      sim.world.y > startY + 20,
      `${name}: expected forward progress > 20 mm, got ${sim.world.y - startY}`
    );
    assert.ok(
      maxFootZ >= 5,
      `${name}: expected swing foot to reach near +10 mm (-25 + 35), got ${maxFootZ}`
    );
    assert.ok(
      minGroundedObserved >= minGrounded,
      `${name}: expected >= ${minGrounded} grounded feet, saw ${minGroundedObserved}`
    );
  }
});

test("Edge cases: Crawl(0,0,0) centers legs, oversized vector clamps, unreachable leg move rejected", () => {
  const sim = new HexapodSimulator();
  sim.enqueueCommand("crawlForward");
  sim.runUntilIdle();

  // Crawl(0,0,0) triggers CenterLegs
  sim.enqueueCommand("crawl", { x: 0, y: 0, angle: 0 });
  sim.runUntilIdle();
  const base = sim.getWalkBasePoints(0).asArray();
  for (let i = 0; i < 6; i++) {
    const leg = sim.robot.legs[i].pointNow;
    const distXY = Math.hypot(leg.x - base[i].x, leg.y - base[i].y);
    assert.ok(distXY < 2.5, `Leg ${i + 1} not centered (err ${distXY} mm)`);
  }

  // Oversized crawl vector should clamp to crawlLength=60 and succeed without NaN
  sim.enqueueCommand("crawl", { x: 500, y: 500, angle: 90 });
  sim.runUntilIdle();
  for (const leg of sim.robot.legs) {
    assert.ok(Number.isFinite(leg.pointNow.x));
  }

  // Enter LegMoveState with a small valid nudge, then verify unreachable moveLeg is rejected
  sim.enqueueCommand("moveLeg", { leg: 1, dx: 0, dy: 0, dz: 5 });
  sim.runUntilIdle();
  const before = sim.robot.leg1.pointNow.clone();
  sim.enqueueCommand("moveLeg", { leg: 1, dx: -500, dy: 500, dz: 500 });
  sim.runUntilIdle();
  assert.ok(sim.lastIkWarning !== null, "Expected IK warning on unreachable moveLeg");
  assert.ok(Point.getDistance(before, sim.robot.leg1.pointNow) < 1e-3);
});

test("TwistBody tilts chassis while keeping grounded feet valid", () => {
  const sim = new HexapodSimulator();
  sim.enqueueCommand("twistBody", {
    xMove: 10,
    yMove: -10,
    zMove: 15,
    xRotate: 10,
    yRotate: 0,
    zRotate: 0,
  });
  sim.runUntilIdle();
  assert.ok(Math.abs(sim.world.pitch) > 0.05, `Expected nonzero pitch, got ${sim.world.pitch}`);
  assert.equal(sim.getSnapshot().groundedCount, 6);
});

test("InstallState and CalibrateState execute cleanly", () => {
  const sim = new HexapodSimulator();
  sim.enqueueCommand("installState");
  sim.runUntilIdle();
  assert.equal(sim.robot.state, RobotState.Install);

  sim.enqueueCommand("calibrateState");
  sim.runUntilIdle();
  assert.equal(sim.robot.state, RobotState.Calibrate);
  assert.equal(sim.mode, RobotMode.Sleep);
});

test("TwistBody combined pitch and roll keeps all 6 feet coplanar on ground Z=0", () => {
  for (const [rx, ry] of [
    [12, 0],
    [0, 12],
    [10, 10],
    [-10, 8],
  ]) {
    const sim = new HexapodSimulator();
    sim.enqueueCommand("twistBody", {
      xMove: 0,
      yMove: 0,
      zMove: 5,
      xRotate: rx,
      yRotate: ry,
      zRotate: 0,
    });
    sim.runUntilIdle();
    for (let i = 0; i < 6; i++) {
      const wz = sim.bodyToWorld(sim.robot.legs[i].pointNow).z;
      assert.ok(
        Math.abs(wz) < 0.05,
        `rot=(${rx},${ry}) leg ${i + 1} world.z=${wz.toFixed(4)} expected 0`
      );
    }
  }
});

test("Mode transitions: switchMode from TwistBody/LegMove, bootState resets mode, calibrate moveLeg stays in Calibrate", () => {
  const sim = new HexapodSimulator();

  // TwistBody -> switchMode must un-twist cleanly to Sleep
  sim.enqueueCommand("twistBody", {
    xMove: 10,
    yMove: -10,
    zMove: 20,
    xRotate: 12,
    yRotate: -8,
    zRotate: 0,
  });
  sim.runUntilIdle();
  sim.enqueueCommand("switchMode");
  sim.runUntilIdle();
  assert.equal(sim.mode, RobotMode.Sleep);
  for (const leg of sim.robot.legs) {
    assert.ok(Math.abs(leg.pointNow.z) < 0.2);
  }

  // Active -> bootState resets mode to Sleep
  sim.enqueueCommand("activeMode");
  sim.runUntilIdle();
  assert.equal(sim.mode, RobotMode.Active);
  sim.enqueueCommand("bootState");
  sim.runUntilIdle();
  assert.equal(sim.robot.state, RobotState.Boot);
  assert.equal(sim.mode, RobotMode.Sleep);

  // CalibrateState -> moveLeg jogs directly without leaving CalibrateState
  sim.enqueueCommand("calibrateState");
  sim.runUntilIdle();
  const xBefore = sim.robot.leg1.pointNow.x;
  sim.enqueueCommand("moveLeg", { leg: 1, dx: 5, dy: 0, dz: 0 });
  sim.runUntilIdle();
  assert.equal(sim.robot.state, RobotState.Calibrate);
  assert.ok(Math.abs(sim.robot.leg1.pointNow.x - (xBefore + 5)) < 0.2);
});

test("Obstacles & steps: presets, terrain elevation, pitch climb, and clip detection", () => {
  const sim = new HexapodSimulator();
  sim.enqueueCommand("activeMode");
  sim.runUntilIdle();

  // Apply a 20 mm step directly under all 6 feet -> body Z rises by +20 mm
  sim.setObstacles([{ id: "plat", label: "Platform", xMin: -250, xMax: 250, yMin: -250, yMax: 250, height: 20 }]);
  let snap = sim.getSnapshot();
  assert.ok(Math.abs(snap.world.z - 45) < 1.0, `Expected world.z ~45 mm (25+20), got ${snap.world.z}`);
  assert.equal(snap.obstacleStats.bellyClipped, false);
  assert.ok(snap.obstacleStats.clippedLegs.every((c) => !c));

  // Place a 25 mm step only under the front legs (y >= 60) -> nose pitches up cleanly
  sim.setObstacles([{ id: "front-step", label: "Step", xMin: -250, xMax: 250, yMin: 60, yMax: 400, height: 25 }]);
  snap = sim.getSnapshot();
  assert.ok(snap.world.pitch > 0.05, `Expected positive pitch climbing front step, got ${snap.world.pitch}`);
  assert.equal(snap.obstacleStats.maxTerrainZ, 25);

  // Presets populate expected counts and clear cleanly
  assert.equal(sim.applyObstaclePreset("stairs", { height: 20, distance: 150 }).length, 3);
  assert.equal(sim.applyObstaclePreset("bump", { height: 25, distance: 150 }).length, 1);
  assert.equal(sim.applyObstaclePreset("block", { height: 50, distance: 150 }).length, 1);
  sim.clearObstacles();
  assert.equal(sim.obstacles.length, 0);
});

test("Solid collision resolution prevents legs and chassis from passing through obstacles", () => {
  const sim = new HexapodSimulator();
  sim.enqueueCommand("activeMode");
  sim.runUntilIdle();

  // 1. Verify bodyToWorld <-> worldToBody exact round-trip under full 3D pose
  sim.world = { x: 42, y: -17, z: 31, yaw: 0.45, pitch: 0.14, roll: -0.11 };
  const sample = new Point(-88, 92, -24);
  const rt = sim.worldToBody(sim.bodyToWorld(sample));
  assert.ok(Math.abs(rt.x - sample.x) < 1e-4 && Math.abs(rt.y - sample.y) < 1e-4 && Math.abs(rt.z - sample.z) < 1e-4);

  // 2. Place a tall 60 mm solid wall directly ahead of front legs (y = 115..250) and walk into it
  sim.resetWorldPose();
  const wall = { id: "wall", label: "Tall Wall", xMin: -250, xMax: 250, yMin: 115, yMax: 250, height: 60 };
  sim.setObstacles([wall]);

  for (let step = 0; step < 6; step++) {
    sim.enqueueCommand("crawlForward");
    while (sim.isBusy) {
      sim.stepTick();
      // Every foot must stay outside the interior of the solid 60 mm wall
      for (let i = 0; i < 6; i++) {
        const wp = sim.bodyToWorld(sim.robot.legs[i].pointNow);
        const insideXY = wp.x > wall.xMin + 1 && wp.x < wall.xMax - 1 && wp.y > wall.yMin + 1 && wp.y < wall.yMax - 1;
        assert.ok(!(insideXY && wp.z < wall.height - 2), `Leg ${i + 1} penetrated wall at (${wp.x.toFixed(1)}, ${wp.y.toFixed(1)}, ${wp.z.toFixed(1)})`);
      }
    }
  }
  // Chassis must not have walked through the wall
  assert.ok(sim.world.y < wall.yMin, `Chassis passed through wall: world.y=${sim.world.y}`);
});

test("10cm (100mm) rear-back step climb with virtual IMU, ToF, and foot-switch sensors", () => {
  const sim = new HexapodSimulator();
  sim.enqueueCommand("activeMode");
  sim.runUntilIdle();

  // Place a 100 mm (10 cm) step 150 mm ahead
  sim.applyObstaclePreset("step", { height: 100, distance: 150 });
  const before = sim.getSnapshot();
  assert.equal(before.sensors.tofStepHeightMm, 100);
  assert.ok(before.sensors.tofDistanceMm !== null && before.sensors.tofDistanceMm > 0);

  // Run full 6-phase 10 cm climb maneuver
  sim.enqueueCommand("climbStep", { targetHeight: 100 });
  let peakPitchDeg = 0;
  let ticks = 0;
  let phase3FrontYStart = null;
  let phase3MaxFrontSlide = 0;
  let sawBothMiddleAirborne = false;
  let sawL2SoloLift = false;
  let sawL5SoloLift = false;

  while (sim.isBusy && ticks < 2000) {
    sim.stepTick();
    ticks++;
    const snap = sim.getSnapshot();
    const pDeg = snap.sensors.imuPitchDeg;
    if (pDeg > peakPitchDeg) peakPitchDeg = pDeg;

    // Verify planted front feet do not slide horizontally during Phase 3 haul-up
    if (snap.climbPhase.startsWith("3/6:")) {
      const f1 = sim.bodyToWorld(sim.robot.legs[0].pointNow);
      if (phase3FrontYStart === null) phase3FrontYStart = f1.y;
      phase3MaxFrontSlide = Math.max(phase3MaxFrontSlide, Math.abs(f1.y - phase3FrontYStart));
    }

    // Verify sequential Wave-style middle leg lifts (L2 and L5 never both airborne in Phase 4/5)
    if (snap.climbPhase.startsWith("4/6:") || snap.climbPhase.startsWith("5/6:")) {
      const l2Grounded = snap.sensors.footSwitches[1];
      const l5Grounded = snap.sensors.footSwitches[4];
      if (!l2Grounded && !l5Grounded) sawBothMiddleAirborne = true;
      if (!l2Grounded && l5Grounded) sawL2SoloLift = true;
      if (l2Grounded && !l5Grounded) sawL5SoloLift = true;
    }
  }

  const after = sim.getSnapshot();
  assert.ok(peakPitchDeg >= 30, `Expected rear-back nose pitch >= 30 deg, got ${peakPitchDeg.toFixed(1)}`);
  assert.ok(phase3MaxFrontSlide < 1.0, `Planted front foot slid ${phase3MaxFrontSlide.toFixed(2)} mm during Phase 3 haul-up`);
  assert.ok(!sawBothMiddleAirborne, "L2 and L5 must lift sequentially, not simultaneously");
  assert.ok(sawL2SoloLift && sawL5SoloLift, "Expected sequential solo lifts for both L2 and L5");
  assert.ok(after.world.z >= 120, `Expected robot standing on top of 100mm step (z >= 120mm), got ${after.world.z.toFixed(1)}`);
  assert.ok(Math.abs(after.sensors.imuPitchDeg) < 2, `Expected robot leveled at pitch ~0 deg on top, got ${after.sensors.imuPitchDeg.toFixed(1)}`);
  assert.ok(after.sensors.footSwitches.every(Boolean), "Expected all 6 virtual foot switches grounded on top of 10cm step");
  assert.equal(after.climbPhase, "Climbed 100mm!");
});
