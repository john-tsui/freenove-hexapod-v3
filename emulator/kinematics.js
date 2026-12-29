/**
 * Freenove Hexapod Robot Kit V3 — Firmware Kinematics & Gait Engine
 *
 * Faithful 1:1 port of ArduinoLibraries/FNHR/src/FNHRBasic.h & FNHRBasic.cpp
 * (V3 geometry, 50 Hz FlexiTimer2 interpolation, wider stance + dynamic crab
 * strafe, 35 mm step lift, 60 mm stride, 25 mm default body lift, Tripod /
 * Ripple / Wave gaits, CenterLegs, TwistBody, ResetAndSleep).
 *
 * Coordinate convention (body frame, millimeters):
 *   +X = Right (L4, L5, L6), -X = Left (L1, L2, L3)
 *   +Y = Forward (L1, L4),   -Y = Rear (L3, L6)
 *   +Z = Up
 */

export const DEG2RAD = Math.PI / 180;
export const RAD2DEG = 180 / Math.PI;

export function constrain(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

export const V3_ROBOT_SHAPE = Object.freeze({
  a: 35,
  b: 50,
  g: 49,
  c: 15.75,
  d: 22.75,
  e: 55,
  f: 70,
});

export const RobotState = Object.freeze({
  Install: 0,
  Calibrate: 1,
  Boot: 2,
  Action: 3,
});

export const RobotMode = Object.freeze({
  Sleep: 0,
  Active: 1,
});

export const LegsState = Object.freeze({
  CrawlState: 0,
  TwistBodyState: 1,
  LegMoveState: 2,
});

export const GaitGroup = Object.freeze({
  Tripod: 1, // 2-step
  Ripple: 2, // 4-step
  Wave: 3,   // 6-step
});

export class Point {
  constructor(x = 0, y = 0, z = 0) {
    this.x = x;
    this.y = y;
    this.z = z;
  }

  clone() {
    return new Point(this.x, this.y, this.z);
  }

  static getDistance(p1, p2) {
    const dx = p1.x - p2.x;
    const dy = p1.y - p2.y;
    const dz = p1.z - p2.z;
    return Math.sqrt(dx * dx + dy * dy + dz * dz);
  }
}

export class RobotLegsPoints {
  constructor(leg1, leg2, leg3, leg4, leg5, leg6) {
    this.leg1 = leg1 ? leg1.clone() : new Point();
    this.leg2 = leg2 ? leg2.clone() : new Point();
    this.leg3 = leg3 ? leg3.clone() : new Point();
    this.leg4 = leg4 ? leg4.clone() : new Point();
    this.leg5 = leg5 ? leg5.clone() : new Point();
    this.leg6 = leg6 ? leg6.clone() : new Point();
  }

  clone() {
    return new RobotLegsPoints(
      this.leg1,
      this.leg2,
      this.leg3,
      this.leg4,
      this.leg5,
      this.leg6
    );
  }

  asArray() {
    return [this.leg1, this.leg2, this.leg3, this.leg4, this.leg5, this.leg6];
  }
}

export class RobotJoint {
  constructor() {
    this.servoPin = 0;
    this.jointZero = 0;
    this.jointDir = true;
    this.jointMinAngle = 0;
    this.jointMaxAngle = 180;
    this.offset = 0;
    this.isOffsetEnable = true;
    this.jointAngleNow = 0;
    this.servoAngleNow = 90;
  }

  set(servoPin, jointZero, jointDir, jointMinAngle, jointMaxAngle) {
    this.servoPin = servoPin;
    this.jointZero = jointZero;
    this.jointDir = jointDir;
    this.jointMinAngle = jointMinAngle;
    this.jointMaxAngle = jointMaxAngle;
  }

  setOffset(offset) {
    while (offset > 180) offset -= 360;
    while (offset < -180) offset += 360;
    this.offset = offset;
  }

  setOffsetEnableState(state) {
    this.isOffsetEnable = state;
  }

  getJointAngle(servoAngle) {
    return (this.jointDir ? 1 : -1) * (servoAngle - this.jointZero);
  }

  checkJointAngle(jointAngle) {
    if (!Number.isFinite(jointAngle)) return false;
    while (jointAngle > this.jointMaxAngle) jointAngle -= 360;
    while (jointAngle < this.jointMinAngle) jointAngle += 360;
    return jointAngle >= this.jointMinAngle && jointAngle <= this.jointMaxAngle;
  }

  rotateToDirectly(jointAngle) {
    if (!this.checkJointAngle(jointAngle)) return false;

    let servoAngle;
    if (this.isOffsetEnable) {
      servoAngle = this.jointZero + (this.jointDir ? 1 : -1) * (jointAngle + this.offset);
    } else {
      servoAngle = this.jointZero + (this.jointDir ? 1 : -1) * jointAngle;
    }

    while (servoAngle > 360) servoAngle -= 360;
    while (servoAngle < 0) servoAngle += 360;
    if (servoAngle > 180) return false;

    this.jointAngleNow = jointAngle;
    this.servoAngleNow = servoAngle;
    return true;
  }
}

export class RobotLeg {
  static negligibleDistance = 0.1;
  static defaultStepDistance = 2;

  constructor(index) {
    this.index = index; // 1..6
    this.xOrigin = 0;
    this.yOrigin = 0;
    this.robotShape = { ...V3_ROBOT_SHAPE };
    this.jointA = new RobotJoint();
    this.jointB = new RobotJoint();
    this.jointC = new RobotJoint();
    this.pointNow = new Point();
    this.pointGoal = new Point();
    this.isBusy = false;
    this.isFirstMove = true;
    this.stepDistance = RobotLeg.defaultStepDistance;
  }

  set(xOrigin, yOrigin, robotShape) {
    this.xOrigin = xOrigin;
    this.yOrigin = yOrigin;
    this.robotShape = { ...robotShape };
  }

  setOffsetEnableState(state) {
    this.jointA.setOffsetEnableState(state);
    this.jointB.setOffsetEnableState(state);
    this.jointC.setOffsetEnableState(state);
  }

  calculatePoint(alphaDeg, betaDeg, gammaDeg) {
    const alpha = alphaDeg * DEG2RAD;
    const beta = betaDeg * DEG2RAD;
    const gamma = gammaDeg * DEG2RAD;
    const { c, d, e, f } = this.robotShape;
    const u = d + e * Math.sin(beta) + f * Math.sin(gamma - beta);
    const v = c + e * Math.cos(beta) - f * Math.cos(gamma - beta);
    return new Point(
      this.xOrigin + u * Math.cos(alpha),
      this.yOrigin + u * Math.sin(alpha),
      v
    );
  }

  calculateAngle(x, y, z) {
    const { c, d, e, f } = this.robotShape;
    const u = Math.sqrt((x - this.xOrigin) ** 2 + (y - this.yOrigin) ** 2);
    const v = z;
    const du = u - d;
    const dv = v - c;
    const r2 = du * du + dv * dv;
    const r = Math.sqrt(r2);

    const cosBetaTerm = (e * e + r2 - f * f) / (2 * e * r);
    const cosGammaTerm = (e * e + f * f - r2) / (2 * e * f);

    const beta = Math.PI / 2 - Math.acos(cosBetaTerm) - Math.atan2(dv, du);
    const gamma = Math.acos(cosGammaTerm);
    let alpha = Math.atan2(y - this.yOrigin, x - this.xOrigin);
    if (this.xOrigin < 0 && this.yOrigin < 0) {
      alpha += 2 * Math.PI;
    }

    return {
      alpha: alpha * RAD2DEG,
      beta: beta * RAD2DEG,
      gamma: gamma * RAD2DEG,
    };
  }

  checkAngle(alpha, beta, gamma) {
    return (
      this.jointA.checkJointAngle(alpha) &&
      this.jointB.checkJointAngle(beta) &&
      this.jointC.checkJointAngle(gamma)
    );
  }

  checkPoint(point) {
    const { alpha, beta, gamma } = this.calculateAngle(point.x, point.y, point.z);
    if (this.checkAngle(alpha, beta, gamma)) {
      const pointNew = this.calculatePoint(alpha, beta, gamma);
      if (Point.getDistance(point, pointNew) < RobotLeg.negligibleDistance) {
        return true;
      }
    }
    return false;
  }

  moveTo(point) {
    this.pointGoal = point.clone();
    this.isBusy = true;
  }

  servosRotateTo(angleA, angleB, angleC) {
    const alpha = this.jointA.getJointAngle(angleA);
    const beta = this.jointB.getJointAngle(angleB);
    const gamma = this.jointC.getJointAngle(angleC);
    const point = this.calculatePoint(alpha, beta, gamma);
    this.moveTo(point);
  }

  moveToDirectly(point) {
    const { alpha, beta, gamma } = this.calculateAngle(point.x, point.y, point.z);
    this.rotateToDirectly(alpha, beta, gamma);
  }

  rotateToDirectly(alpha, beta, gamma) {
    this.jointC.rotateToDirectly(gamma);
    this.jointB.rotateToDirectly(beta);
    this.jointA.rotateToDirectly(alpha);

    const point = this.calculatePoint(alpha, beta, gamma);
    if (this.isFirstMove) {
      this.isFirstMove = false;
      this.pointGoal = point.clone();
    }
    this.pointNow = point;
  }

  /**
   * Returns 3D joint positions in body frame for rendering:
   * p0 (coxa pivot), p1 (femur pivot), p2 (tibia/knee pivot), p3 (foot tip).
   */
  getJointPositions() {
    const alpha = this.jointA.jointAngleNow * DEG2RAD;
    const beta = this.jointB.jointAngleNow * DEG2RAD;
    const gamma = this.jointC.jointAngleNow * DEG2RAD;
    const { c, d, e, f } = this.robotShape;
    const ca = Math.cos(alpha);
    const sa = Math.sin(alpha);

    const u1 = d;
    const v1 = c;
    const u2 = u1 + e * Math.sin(beta);
    const v2 = v1 + e * Math.cos(beta);
    const u3 = u2 + f * Math.sin(gamma - beta);
    const v3 = v2 - f * Math.cos(gamma - beta);

    return {
      p0: new Point(this.xOrigin, this.yOrigin, 0),
      p1: new Point(this.xOrigin + u1 * ca, this.yOrigin + u1 * sa, v1),
      p2: new Point(this.xOrigin + u2 * ca, this.yOrigin + u2 * sa, v2),
      p3: new Point(this.xOrigin + u3 * ca, this.yOrigin + u3 * sa, v3),
      alpha: this.jointA.jointAngleNow,
      beta: this.jointB.jointAngleNow,
      gamma: this.jointC.jointAngleNow,
      servoA: this.jointA.servoAngleNow,
      servoB: this.jointB.servoAngleNow,
      servoC: this.jointC.servoAngleNow,
    };
  }
}

export class Robot {
  constructor() {
    this.state = RobotState.Boot;
    this.productVersion = 3;
    this.robotShape = { ...V3_ROBOT_SHAPE };
    this.speedMultiple = 1.0;

    this.leg1 = new RobotLeg(1);
    this.leg2 = new RobotLeg(2);
    this.leg3 = new RobotLeg(3);
    this.leg4 = new RobotLeg(4);
    this.leg5 = new RobotLeg(5);
    this.leg6 = new RobotLeg(6);
    this.legs = [this.leg1, this.leg2, this.leg3, this.leg4, this.leg5, this.leg6];

    this.calibrateStatePoints = new RobotLegsPoints(
      new Point(-133, 100, 25),
      new Point(-155, 0, 25),
      new Point(-133, -100, 25),
      new Point(133, 100, 25),
      new Point(155, 0, 25),
      new Point(133, -100, 25)
    );
    this.calibratePoints = new RobotLegsPoints(
      new Point(-103, 85, 0),
      new Point(-125, 0, 0),
      new Point(-103, -85, 0),
      new Point(103, 85, 0),
      new Point(125, 0, 0),
      new Point(103, -85, 0)
    );
    this.bootPoints = new RobotLegsPoints(
      new Point(-81, 99, 0),
      new Point(-115, 0, 0),
      new Point(-81, -99, 0),
      new Point(81, 99, 0),
      new Point(115, 0, 0),
      new Point(81, -99, 0)
    );

    // Simulated V3 power rails
    this.power = {
      voltage: 7.95,
      railLeftVoltage: 5.05,
      railRightVoltage: 5.04,
      railFault: 0,
      powerGroupState: true,
    };
  }

  start() {
    const s = this.robotShape;
    this.leg1.set(-s.a, s.b, s);
    this.leg2.set(-s.g, 0, s);
    this.leg3.set(-s.a, -s.b, s);
    this.leg4.set(s.a, s.b, s);
    this.leg5.set(s.g, 0, s);
    this.leg6.set(s.a, -s.b, s);

    this.leg1.jointA.set(22, -45, true, 90, 200);
    this.leg1.jointB.set(23, 0, true, 0, 180);
    this.leg1.jointC.set(24, 0, true, 0, 180);
    this.leg2.jointA.set(25, -90, true, 135, 225);
    this.leg2.jointB.set(26, 0, true, 0, 180);
    this.leg2.jointC.set(27, 0, true, 0, 180);
    this.leg3.jointA.set(28, -135, true, -200, -90);
    this.leg3.jointB.set(29, 0, true, 0, 180);
    this.leg3.jointC.set(30, 0, true, 0, 180);
    this.leg4.jointA.set(39, 45, true, -20, 90);
    this.leg4.jointB.set(38, 180, false, 0, 180);
    this.leg4.jointC.set(37, 180, false, 0, 180);
    this.leg5.jointA.set(36, 90, true, -45, 45);
    this.leg5.jointB.set(35, 180, false, 0, 180);
    this.leg5.jointC.set(34, 180, false, 0, 180);
    this.leg6.jointA.set(33, 135, true, -90, 20);
    this.leg6.jointB.set(32, 180, false, 0, 180);
    this.leg6.jointC.set(31, 180, false, 0, 180);

    this.moveToDirectly(this.bootPoints);
  }

  isBusy() {
    return this.legs.some((leg) => leg.isBusy);
  }

  setSpeed(s1, s2, s3, s4, s5, s6) {
    if (arguments.length === 1) {
      for (const leg of this.legs) leg.stepDistance = s1;
    } else {
      this.leg1.stepDistance = s1;
      this.leg2.stepDistance = s2;
      this.leg3.stepDistance = s3;
      this.leg4.stepDistance = s4;
      this.leg5.stepDistance = s5;
      this.leg6.stepDistance = s6;
    }
  }

  setSpeedMultiple(multiple) {
    this.speedMultiple = constrain(multiple, 0.01, 1.0);
  }

  setOffsetEnableState(state) {
    for (const leg of this.legs) leg.setOffsetEnableState(state);
  }

  checkPoints(points) {
    return (
      this.leg1.checkPoint(points.leg1) &&
      this.leg2.checkPoint(points.leg2) &&
      this.leg3.checkPoint(points.leg3) &&
      this.leg4.checkPoint(points.leg4) &&
      this.leg5.checkPoint(points.leg5) &&
      this.leg6.checkPoint(points.leg6)
    );
  }

  getPointsNow() {
    return new RobotLegsPoints(
      this.leg1.pointNow,
      this.leg2.pointNow,
      this.leg3.pointNow,
      this.leg4.pointNow,
      this.leg5.pointNow,
      this.leg6.pointNow
    );
  }

  moveTo(points) {
    this.leg1.moveTo(points.leg1);
    this.leg2.moveTo(points.leg2);
    this.leg3.moveTo(points.leg3);
    this.leg4.moveTo(points.leg4);
    this.leg5.moveTo(points.leg5);
    this.leg6.moveTo(points.leg6);
  }

  moveToDirectly(points) {
    this.leg1.moveToDirectly(points.leg1);
    this.leg2.moveToDirectly(points.leg2);
    this.leg3.moveToDirectly(points.leg3);
    this.leg4.moveToDirectly(points.leg4);
    this.leg5.moveToDirectly(points.leg5);
    this.leg6.moveToDirectly(points.leg6);
  }

  update() {
    for (const leg of this.legs) {
      this._updateLegAction(leg);
    }
  }

  _updateLegAction(leg) {
    const distance = Point.getDistance(leg.pointNow, leg.pointGoal);
    const step = leg.stepDistance * this.speedMultiple;

    if (distance >= step && distance >= RobotLeg.negligibleDistance) {
      const dx = leg.pointGoal.x - leg.pointNow.x;
      const dy = leg.pointGoal.y - leg.pointNow.y;
      const dz = leg.pointGoal.z - leg.pointNow.z;
      const next = new Point(
        leg.pointNow.x + (dx / distance) * step,
        leg.pointNow.y + (dy / distance) * step,
        leg.pointNow.z + (dz / distance) * step
      );
      leg.isBusy = true;
      leg.moveToDirectly(next);
    } else if (leg.isBusy) {
      leg.moveToDirectly(leg.pointGoal);
      leg.isBusy = false;
    }
  }
}

/**
 * Non-blocking simulator wrapper around RobotAction.
 *
 * Firmware RobotAction methods block inside WaitUntilFree() while FlexiTimer2
 * ticks Robot::Update() every 20 ms (50 Hz). Here, each RobotAction command
 * enqueues discrete micro-phases that execute in exact firmware order, advancing
 * one 20 ms tick per stepTick() call.
 */
export class HexapodSimulator {
  constructor() {
    this.robot = new Robot();
    this.robot.start();

    // Firmware V3 constants from FNHRBasic.h
    this.crawlLength = 60;
    this.turnAngle = 18;
    this.legLift = 35;
    this.legLiftSpeed = 7.5;
    this.defaultBodyLift = 25;
    this.bodyLift = this.defaultBodyLift;
    this.bodyLiftSpeed = 1;
    this.speedTwistBody = 1.25;
    this.minAlphaInterval = 0;

    this.mode = RobotMode.Sleep;
    this.legsState = LegsState.CrawlState;
    this.crawlSteps = 2; // 2=Tripod, 4=Ripple, 6=Wave
    this.gaitGroup = GaitGroup.Tripod;
    this.legMoveIndex = 1;

    this.initialPoints = this.robot.bootPoints.clone();
    this._getCrawlPoints(this.initialPoints, new Point(0, 0, -this.bodyLift));
    this.lastChangeLegsStatePoints = this.initialPoints.clone();

    // Action micro-step queue
    this._phaseQueue = [];
    this._commandQueue = [];
    this._activeCommand = null;
    this.lastIkWarning = null;
    this.tickCount = 0;

    // World pose & odometry
    this.world = {
      x: 0,
      y: 0,
      z: 0,
      yaw: 0,   // radians
      pitch: 0, // radians
      roll: 0,  // radians
    };
    this._prevFootBody = this.robot.legs.map((l) => l.pointNow.clone());
    this._prevFootWorld = this._prevFootBody.map((p) => p.clone());
    this._prevGrounded = this._computeGroundedFlags();
    this.trails = Array.from({ length: 6 }, () => []);
    this.maxTrailLength = 120;
    this.obstacles = [];
    this._legTerrainZ = [0, 0, 0, 0, 0, 0];
    this.climbPhase = "Idle";
    this._climbStepActive = false;
    this.obstacleStats = {
      clippedLegs: [false, false, false, false, false, false],
      clippedIds: [],
      bellyClipped: false,
      totalClips: 0,
      maxTerrainZ: 0,
    };
    this._prevClippedLegs = [false, false, false, false, false, false];
    this._updateWorldPose(true);
  }

  get isBusy() {
    return this.robot.isBusy() || this._phaseQueue.length > 0 || this._activeCommand !== null;
  }

  resetWorldPose() {
    this.world = { x: 0, y: 0, z: 0, yaw: 0, pitch: 0, roll: 0 };
    this.trails = Array.from({ length: 6 }, () => []);
    this._prevFootBody = this.robot.legs.map((l) => l.pointNow.clone());
    this._prevFootWorld = this._prevFootBody.map((p) => p.clone());
    this._prevGrounded = this._computeGroundedFlags();
    this.obstacleStats.totalClips = 0;
    this._prevClippedLegs = [false, false, false, false, false, false];
    this._updateWorldPose(true);
  }

  setObstacles(obstacles) {
    this.obstacles = Array.isArray(obstacles) ? obstacles.map((o) => ({ ...o })) : [];
    this.obstacleStats.totalClips = 0;
    this._prevClippedLegs = [false, false, false, false, false, false];
    this._updateWorldPose(true);
  }

  clearObstacles() {
    this.setObstacles([]);
  }

  /**
   * Places a preset obstacle course relative to the robot's current XY position
   * along its current heading (+Y in body frame).
   */
  applyObstaclePreset(preset, { height = 25, distance = 160 } = {}) {
    const h = constrain(Number(height) || 25, 5, 110);
    const d = constrain(Number(distance) || 160, 80, 350);
    const cx = Math.round(this.world.x);
    const cy = Math.round(this.world.y);
    const list = [];

    if (preset === "step") {
      list.push({
        id: "step-1",
        label: `Step (${h} mm)`,
        xMin: cx - 240,
        xMax: cx + 240,
        yMin: cy + d,
        yMax: cy + d + 360,
        height: h,
      });
    } else if (preset === "stairs") {
      const h1 = h;
      const h2 = Math.min(75, Math.round(h * 1.65));
      const h3 = Math.min(95, Math.round(h * 2.3));
      list.push(
        { id: "stair-1", label: `Step 1 (${h1} mm)`, xMin: cx - 240, xMax: cx + 240, yMin: cy + d, yMax: cy + d + 140, height: h1 },
        { id: "stair-2", label: `Step 2 (${h2} mm)`, xMin: cx - 240, xMax: cx + 240, yMin: cy + d + 140, yMax: cy + d + 280, height: h2 },
        { id: "stair-3", label: `Step 3 (${h3} mm)`, xMin: cx - 240, xMax: cx + 240, yMin: cy + d + 280, yMax: cy + d + 460, height: h3 }
      );
    } else if (preset === "bump") {
      list.push({
        id: "bump-1",
        label: `Threshold (${h} mm)`,
        xMin: cx - 240,
        xMax: cx + 240,
        yMin: cy + d,
        yMax: cy + d + 65,
        height: h,
      });
    } else if (preset === "block") {
      const bh = Math.max(45, h);
      list.push({
        id: "block-1",
        label: `Block (${bh} mm)`,
        xMin: cx - 45,
        xMax: cx + 45,
        yMin: cy + d,
        yMax: cy + d + 90,
        height: bh,
      });
    }
    this.setObstacles(list);
    return this.obstacles;
  }

  getTerrainHeightAt(wx, wy) {
    let maxH = 0;
    for (const obs of this.obstacles) {
      if (wx >= obs.xMin && wx <= obs.xMax && wy >= obs.yMin && wy <= obs.yMax) {
        if (obs.height > maxH) maxH = obs.height;
      }
    }
    return maxH;
  }

  setSpeedMultiple(multiple) {
    this.robot.setSpeedMultiple(multiple);
  }

  setActionGroup(group) {
    if (group === 2) {
      this.crawlSteps = 4;
      this.gaitGroup = GaitGroup.Ripple;
    } else if (group === 3) {
      this.crawlSteps = 6;
      this.gaitGroup = GaitGroup.Wave;
    } else {
      this.crawlSteps = 2;
      this.gaitGroup = GaitGroup.Tripod;
    }
  }

  /**
   * Enqueues a high-level robot command (e.g. from UI or TCP bridge).
   * Commands execute sequentially just like Communication::UpdateBlockedOrder().
   */
  enqueueCommand(type, params = {}, onDone = null) {
    this._commandQueue.push({ type, params, onDone });
    if (!this._activeCommand && this._phaseQueue.length === 0 && !this.robot.isBusy()) {
      this._startNextCommand();
    }
  }

  /**
   * Advances simulation by one 20 ms firmware tick (50 Hz).
   */
  stepTick() {
    this.tickCount++;

    if (this.robot.isBusy()) {
      this.robot.update();
    }

    // Drain ready instant phases / start next motion phase when robot is free
    let guard = 0;
    while (!this.robot.isBusy() && guard++ < 32) {
      if (this._phaseQueue.length > 0) {
        const fn = this._phaseQueue.shift();
        fn();
        if (this._climbStepActive) break;
      } else {
        if (this._activeCommand) {
          const doneCb = this._activeCommand.onDone;
          this._activeCommand = null;
          if (doneCb) doneCb();
        }
        if (this._commandQueue.length > 0) {
          this._startNextCommand();
        } else {
          break;
        }
      }
    }

    this._updateWorldPose(false);
    this._recordTrails();
  }

  /**
   * Helper for deterministic tests: steps until all queued commands complete.
   */
  runUntilIdle(maxTicks = 4000) {
    let ticks = 0;
    while (
      (this.isBusy || this._commandQueue.length > 0) &&
      ticks < maxTicks
    ) {
      this.stepTick();
      ticks++;
    }
    return ticks;
  }

  _startNextCommand() {
    if (this._commandQueue.length === 0) return;
    const cmd = this._commandQueue.shift();
    this._activeCommand = cmd;
    this.lastIkWarning = null;

    switch (cmd.type) {
      case "activeMode":
        this._queueActiveMode();
        break;
      case "sleepMode":
        this._queueSleepMode();
        break;
      case "switchMode":
        this._queueSwitchMode();
        break;
      case "resetAndSleep":
        this._queueResetAndSleep();
        break;
      case "bootState":
        this._queueBootState();
        break;
      case "installState":
        this._queueInstallState();
        break;
      case "calibrateState":
        this._queueCalibrateState();
        break;
      case "crawlForward":
        this._queueCrawl(0, this.crawlLength, 0);
        break;
      case "crawlBackward":
        this._queueCrawl(0, -this.crawlLength, 0);
        break;
      case "crawlLeft":
        this._queueCrawl(this.crawlLength, 0, 0);
        break;
      case "crawlRight":
        this._queueCrawl(-this.crawlLength, 0, 0);
        break;
      case "turnLeft":
        this._queueCrawl(0, 0, -this.turnAngle);
        break;
      case "turnRight":
        this._queueCrawl(0, 0, this.turnAngle);
        break;
      case "crawl":
        this._queueCrawl(cmd.params.x ?? 0, cmd.params.y ?? 0, cmd.params.angle ?? 0);
        break;
      case "changeBodyHeight":
        this._queueChangeBodyHeight(cmd.params.height ?? 0);
        break;
      case "moveBody":
        this._queueTwistBody(
          new Point(cmd.params.x ?? 0, cmd.params.y ?? 0, cmd.params.z ?? 0),
          new Point(0, 0, 0)
        );
        break;
      case "rotateBody":
        this._queueTwistBody(
          new Point(0, 0, 0),
          new Point(cmd.params.x ?? 0, cmd.params.y ?? 0, cmd.params.z ?? 0)
        );
        break;
      case "twistBody":
        this._queueTwistBody(
          new Point(cmd.params.xMove ?? 0, cmd.params.yMove ?? 0, cmd.params.zMove ?? 0),
          new Point(cmd.params.xRotate ?? 0, cmd.params.yRotate ?? 0, cmd.params.zRotate ?? 0)
        );
        break;
      case "moveLeg":
        this._queueMoveLeg(
          cmd.params.leg ?? 1,
          new Point(cmd.params.dx ?? 0, cmd.params.dy ?? 0, cmd.params.dz ?? 0)
        );
        break;
      case "centerLegs":
        this._queueActionState();
        this._phaseQueue.push(() => {
          if (this.mode === RobotMode.Active) {
            this._queueCenterLegsImmediate();
          }
        });
        break;
      case "climbStep":
        this._queueClimbStep(cmd.params.targetHeight ?? null);
        break;
      default:
        break;
    }
  }

  // ---- Firmware State & Action Phase Builders ----

  _pushMove(points, speed) {
    this._phaseQueue.push(() => {
      if (!this.robot.checkPoints(points)) {
        this.lastIkWarning = "Target pose outside IK/joint limits";
        return;
      }
      this.robot.setSpeed(speed);
      this.robot.moveTo(points);
    });
  }

  _pushMoveSynced(points, leadLeg, legSpeed) {
    this._phaseQueue.push(() => {
      if (!this.robot.checkPoints(points)) {
        this.lastIkWarning = "Target pose outside IK/joint limits";
        return;
      }
      const pArr = points.asArray();
      const dists = this.robot.legs.map((leg, i) => Point.getDistance(leg.pointNow, pArr[i]));
      const leadDist = dists[leadLeg - 1];
      if (leadDist <= RobotLeg.negligibleDistance) {
        this.robot.setSpeed(legSpeed);
      } else {
        this.robot.setSpeed(
          (dists[0] / leadDist) * legSpeed,
          (dists[1] / leadDist) * legSpeed,
          (dists[2] / leadDist) * legSpeed,
          (dists[3] / leadDist) * legSpeed,
          (dists[4] / leadDist) * legSpeed,
          (dists[5] / leadDist) * legSpeed
        );
      }
      this.robot.moveTo(points);
    });
  }

  _queueBootState() {
    this._phaseQueue.push(() => {
      this.robot.setOffsetEnableState(true);
      this.robot.setSpeed(RobotLeg.defaultStepDistance);
      this.robot.moveTo(this.robot.bootPoints);
    });
    this._phaseQueue.push(() => {
      this.robot.state = RobotState.Boot;
      this.mode = RobotMode.Sleep;
      this.legsState = LegsState.CrawlState;
    });
  }

  _queueInstallState() {
    this._phaseQueue.push(() => {
      this.robot.state = RobotState.Install;
      this.mode = RobotMode.Sleep;
      this.legsState = LegsState.CrawlState;
      this.robot.setOffsetEnableState(false);
      this.robot.setSpeed(RobotLeg.defaultStepDistance);
      for (const leg of this.robot.legs) {
        leg.servosRotateTo(90, 90, 90);
      }
    });
  }

  _queueCalibrateState() {
    this._phaseQueue.push(() => {
      this.robot.state = RobotState.Calibrate;
      this.mode = RobotMode.Sleep;
      this.legsState = LegsState.CrawlState;
      this.robot.setOffsetEnableState(false);
      this.robot.setSpeed(RobotLeg.defaultStepDistance);
      this.robot.moveTo(this.robot.calibrateStatePoints);
    });
  }

  _queueActionState() {
    this._phaseQueue.push(() => {
      if (this.robot.state !== RobotState.Action) {
        const sub = [];
        sub.push(() => {
          this.robot.setOffsetEnableState(true);
          this.robot.setSpeed(RobotLeg.defaultStepDistance);
          this.robot.moveTo(this.robot.bootPoints);
        });
        sub.push(() => {
          this.robot.state = RobotState.Action;
          this.mode = RobotMode.Sleep;
          this.legsState = LegsState.CrawlState;
          this.lastChangeLegsStatePoints = this.initialPoints.clone();
        });
        this._phaseQueue.unshift(...sub);
      }
    });
  }

  _queueInitialState() {
    this._queueActionState();
    this._phaseQueue.push(() => {
      const sub = [];
      if (this.legsState === LegsState.CrawlState) {
        if (this.mode !== RobotMode.Active) {
          sub.push(() => {
            const pts = this.robot.getPointsNow();
            this._getCrawlPoints(pts, new Point(0, 0, -this.bodyLift));
            if (this.robot.checkPoints(pts)) {
              this.robot.setSpeed(this.bodyLiftSpeed);
              this.robot.moveTo(pts);
            }
          });
          sub.push(() => {
            this.mode = RobotMode.Active;
            this.legsState = LegsState.CrawlState;
          });
        }
        sub.push(() => this._prependCenterLegsPhases());
      } else if (this.legsState === LegsState.TwistBodyState) {
        sub.push(() => {
          const pts = this.lastChangeLegsStatePoints.clone();
          for (const p of pts.asArray()) p.z = -this.defaultBodyLift;
          this._getMoveBodyPoints(pts, new Point(0, 0, this.bodyLift - this.defaultBodyLift));
          if (this.robot.checkPoints(pts)) {
            this.robot.setSpeed(this.speedTwistBody);
            this.robot.moveTo(pts);
          }
        });
      } else if (this.legsState === LegsState.LegMoveState) {
        sub.push(() => {
          const pts = this.robot.getPointsNow();
          for (const p of pts.asArray()) p.z = -this.bodyLift;
          if (this.robot.checkPoints(pts)) {
            this.robot.setSpeed(this.bodyLiftSpeed);
            this.robot.moveTo(pts);
          }
        });
      }
      sub.push(() => {
        this.lastChangeLegsStatePoints = this.robot.getPointsNow();
        this.mode = RobotMode.Active;
        this.legsState = LegsState.CrawlState;
      });
      this._phaseQueue.unshift(...sub);
    });
  }

  _queueActiveMode() {
    this._queueActionState();
    this._phaseQueue.push(() => {
      if (this.legsState !== LegsState.CrawlState) {
        const sub = [];
        // Run initial state first, then re-enter active check
        this._phaseQueue.unshift(() => this._queueActiveModeBody());
        this._queueInitialStateImmediate();
        return;
      }
      this._queueActiveModeBody();
    });
  }

  _queueInitialStateImmediate() {
    const saved = this._phaseQueue.splice(0);
    this._queueInitialState();
    this._phaseQueue.push(...saved);
  }

  _queueActiveModeBody() {
    if (this.mode === RobotMode.Active) return;
    const pts = this.robot.getPointsNow();
    this._getCrawlPoints(pts, new Point(0, 0, -this.bodyLift));
    this._phaseQueue.unshift(
      () => {
        if (this.robot.checkPoints(pts)) {
          this.robot.setSpeed(this.bodyLiftSpeed);
          this.robot.moveTo(pts);
        }
      },
      () => {
        this.legsState = LegsState.CrawlState;
        this.mode = RobotMode.Active;
      }
    );
  }

  _queueSleepMode() {
    this._queueActionState();
    this._phaseQueue.push(() => {
      if (this.legsState !== LegsState.CrawlState) {
        this._phaseQueue.unshift(() => this._queueSleepModeBody());
        this._queueInitialStateImmediate();
        return;
      }
      this._queueSleepModeBody();
    });
  }

  _queueSleepModeBody() {
    if (this.mode === RobotMode.Sleep) return;
    this._phaseQueue.unshift(
      () => this._prependCenterLegsPhases(),
      () => {
        const pts = this.robot.getPointsNow();
        this._getCrawlPoints(pts, new Point(0, 0, this.bodyLift));
        if (this.robot.checkPoints(pts)) {
          this.robot.setSpeed(this.bodyLiftSpeed);
          this.robot.moveTo(pts);
        }
      },
      () => {
        this.legsState = LegsState.CrawlState;
        this.mode = RobotMode.Sleep;
      }
    );
  }

  _queueSwitchMode() {
    this._queueActionState();
    this._phaseQueue.push(() => {
      if (this.legsState !== LegsState.CrawlState) {
        this._phaseQueue.unshift(() => {
          if (this.mode === RobotMode.Active) {
            this._queueSleepModeBody();
          } else {
            this._queueActiveModeBody();
          }
        });
        this._queueInitialStateImmediate();
        return;
      }
      if (this.mode === RobotMode.Active) {
        this._queueSleepModeBody();
      } else {
        this._queueActiveModeBody();
      }
    });
  }

  _queueResetAndSleep() {
    this._phaseQueue.push(() => {
      const sub = [];
      if (this.robot.state === RobotState.Action && this.mode === RobotMode.Active) {
        sub.push(() => this._prependCenterLegsPhases());
      }
      sub.push(() => {
        this.bodyLift = this.defaultBodyLift;
        this.robot.setOffsetEnableState(true);
        this.robot.setSpeed(RobotLeg.defaultStepDistance);
        this.robot.moveTo(this.robot.bootPoints);
      });
      sub.push(() => {
        this.robot.state = RobotState.Boot;
        this.mode = RobotMode.Sleep;
        this.legsState = LegsState.CrawlState;
        this.legMoveIndex = 1;
        this.lastChangeLegsStatePoints = this.initialPoints.clone();
      });
      this._phaseQueue.unshift(...sub);
    });
  }

  _queueCenterLegsImmediate() {
    this._prependCenterLegsPhases();
  }

  _prependCenterLegsPhases() {
    const target = this.getWalkBasePoints(0);
    this._getCrawlPoints(target, new Point(0, 0, -this.bodyLift));
    const threshold = 2.0;

    const sub = [
      // Phase 1: Tripod A (legs 1, 3, 5)
      () => {
        const current = this.robot.getPointsNow();
        if (
          Point.getDistance(current.leg1, target.leg1) > threshold ||
          Point.getDistance(current.leg3, target.leg3) > threshold ||
          Point.getDistance(current.leg5, target.leg5) > threshold
        ) {
          const lift = current.clone();
          for (const k of ["leg1", "leg3", "leg5"]) {
            lift[k].x = (current[k].x + target[k].x) / 2;
            lift[k].y = (current[k].y + target[k].y) / 2;
            lift[k].z = -this.bodyLift + this.legLift;
            current[k] = target[k].clone();
          }
          if (this.robot.checkPoints(lift) && this.robot.checkPoints(current)) {
            this._phaseQueue.unshift(
              () => this._execMoveSynced(lift, 1, this.legLiftSpeed),
              () => this._execMoveSynced(current, 1, this.legLiftSpeed)
            );
          } else {
            this._phaseQueue.unshift(() => this._execMoveSynced(current, 1, this.legLiftSpeed));
          }
        }
      },
      // Phase 2: Tripod B (legs 2, 4, 6)
      () => {
        const current = this.robot.getPointsNow();
        if (
          Point.getDistance(current.leg2, target.leg2) > threshold ||
          Point.getDistance(current.leg4, target.leg4) > threshold ||
          Point.getDistance(current.leg6, target.leg6) > threshold
        ) {
          const lift = current.clone();
          for (const k of ["leg2", "leg4", "leg6"]) {
            lift[k].x = (current[k].x + target[k].x) / 2;
            lift[k].y = (current[k].y + target[k].y) / 2;
            lift[k].z = -this.bodyLift + this.legLift;
            current[k] = target[k].clone();
          }
          if (this.robot.checkPoints(lift) && this.robot.checkPoints(current)) {
            this._phaseQueue.unshift(
              () => this._execMoveSynced(lift, 2, this.legLiftSpeed),
              () => this._execMoveSynced(current, 2, this.legLiftSpeed)
            );
          } else {
            this._phaseQueue.unshift(() => this._execMoveSynced(current, 2, this.legLiftSpeed));
          }
        }
      },
    ];
    this._phaseQueue.unshift(...sub);
  }

  _execMoveSynced(points, leadLeg, legSpeed) {
    if (!this.robot.checkPoints(points)) {
      this.lastIkWarning = "Target pose outside IK/joint limits";
      return;
    }
    const pArr = points.asArray();
    const dists = this.robot.legs.map((leg, i) => Point.getDistance(leg.pointNow, pArr[i]));
    const leadDist = dists[leadLeg - 1];
    if (leadDist <= RobotLeg.negligibleDistance) {
      this.robot.setSpeed(legSpeed);
    } else {
      this.robot.setSpeed(
        (dists[0] / leadDist) * legSpeed,
        (dists[1] / leadDist) * legSpeed,
        (dists[2] / leadDist) * legSpeed,
        (dists[3] / leadDist) * legSpeed,
        (dists[4] / leadDist) * legSpeed,
        (dists[5] / leadDist) * legSpeed
      );
    }
    this.robot.moveTo(points);
  }

  _queueCrawl(xIn, yIn, angleIn) {
    this._queueActionState();
    this._phaseQueue.push(() => {
      if (this.legsState !== LegsState.CrawlState) {
        this._phaseQueue.unshift(() => this._execCrawlAfterReady(xIn, yIn, angleIn));
        this._queueInitialStateImmediate();
        return;
      }
      if (this.mode !== RobotMode.Active) {
        this._phaseQueue.unshift(() => this._execCrawlAfterReady(xIn, yIn, angleIn));
        this._queueActiveModeBody();
        return;
      }
      this._execCrawlAfterReady(xIn, yIn, angleIn);
    });
  }

  _execCrawlAfterReady(xIn, yIn, angleIn) {
    if (xIn === 0 && yIn === 0 && angleIn === 0) {
      this._prependCenterLegsPhases();
      this.legsState = LegsState.CrawlState;
      return;
    }

    let x = xIn;
    let y = yIn;
    let angle = angleIn;

    const length = Math.sqrt(x * x + y * y);
    if (length > this.crawlLength) {
      x = (x * this.crawlLength) / length;
      y = (y * this.crawlLength) / length;
    }
    angle = constrain(angle, -this.turnAngle, this.turnAngle);

    const xCmd = x;

    x /= this.crawlSteps;
    y /= this.crawlSteps;
    angle /= this.crawlSteps;

    const basePoints = this.getWalkBasePoints(xCmd);

    const points1 = this.robot.getPointsNow();
    for (const p of points1.asArray()) p.z = -this.bodyLift;

    const points2 = points1.clone();
    this._getCrawlPoints(points2, new Point(-x / 2, -y / 2, 0));
    this._getTurnPoints(points2, -angle / 2);

    const points3 = points1.clone();
    this._getCrawlPoints(points3, new Point(-x, -y, 0));
    this._getTurnPoints(points3, -angle);

    const halfSwing = (this.crawlSteps - 1) / 2;
    const points4 = basePoints.clone();
    this._getCrawlPoints(
      points4,
      new Point((x * halfSwing) / 2, (y * halfSwing) / 2, -this.bodyLift + this.legLift)
    );
    this._getTurnPoints(points4, (angle * halfSwing) / 2);

    const points5 = basePoints.clone();
    this._getCrawlPoints(
      points5,
      new Point(x * halfSwing, y * halfSwing, -this.bodyLift)
    );
    this._getTurnPoints(points5, angle * halfSwing);

    this.legMoveIndex = this.legMoveIndex < this.crawlSteps ? this.legMoveIndex + 1 : 1;

    const applySwing = (legKeys, leadLeg, requireRobotCheck) => {
      for (const k of legKeys) {
        points2[k] = points4[k].clone();
        points3[k] = points5[k].clone();
      }
      const p2Ok =
        this.checkCrawlPoints(points2) &&
        (!requireRobotCheck || this.robot.checkPoints(points2));
      if (p2Ok) {
        let p3 = points3;
        const p3Ok =
          this.checkCrawlPoints(points3) &&
          (!requireRobotCheck || this.robot.checkPoints(points3));
        if (!p3Ok) {
          p3 = points2.clone();
          for (const k of legKeys) {
            p3[k].z = requireRobotCheck ? -this.bodyLift : points1[k].z;
          }
        }
        this._phaseQueue.unshift(
          () => this._execMoveSynced(points2, leadLeg, this.legLiftSpeed),
          () => this._execMoveSynced(p3, leadLeg, this.legLiftSpeed)
        );
      } else {
        this.lastIkWarning = "Crawl step rejected by workspace check";
      }
    };

    if (this.crawlSteps === 2) {
      if (this.legMoveIndex === 1) applySwing(["leg1", "leg3", "leg5"], 1, true);
      else applySwing(["leg2", "leg4", "leg6"], 2, true);
    } else if (this.crawlSteps === 4) {
      if (this.legMoveIndex === 1) applySwing(["leg1", "leg6"], 1, false);
      else if (this.legMoveIndex === 2) applySwing(["leg5"], 5, false);
      else if (this.legMoveIndex === 3) applySwing(["leg3", "leg4"], 3, false);
      else applySwing(["leg2"], 2, false);
    } else if (this.crawlSteps === 6) {
      const waveMap = [
        null,
        { keys: ["leg1"], lead: 1 },
        { keys: ["leg5"], lead: 5 },
        { keys: ["leg3"], lead: 3 },
        { keys: ["leg4"], lead: 4 },
        { keys: ["leg2"], lead: 2 },
        { keys: ["leg6"], lead: 6 },
      ];
      const entry = waveMap[this.legMoveIndex];
      applySwing(entry.keys, entry.lead, true);
    }

    this.legsState = LegsState.CrawlState;
  }

  _queueChangeBodyHeight(height) {
    this._queueActionState();
    this._phaseQueue.push(() => {
      if (this.legsState !== LegsState.CrawlState) {
        this._phaseQueue.unshift(() => this._execChangeBodyHeight(height));
        this._queueInitialStateImmediate();
        return;
      }
      if (this.mode !== RobotMode.Active) {
        this._phaseQueue.unshift(() => this._execChangeBodyHeight(height));
        this._queueActiveModeBody();
        return;
      }
      this._execChangeBodyHeight(height);
    });
  }

  _execChangeBodyHeight(height) {
    const clamped = constrain(height, 0, 35);
    this.bodyLift = this.defaultBodyLift + clamped;
    const pts = this.robot.getPointsNow();
    for (const p of pts.asArray()) p.z = -this.bodyLift;
    this._phaseQueue.unshift(() => {
      if (this.robot.checkPoints(pts)) {
        this.robot.setSpeed(this.bodyLiftSpeed);
        this.robot.moveTo(pts);
      }
      this.legsState = LegsState.CrawlState;
    });
  }

  _queueTwistBody(move, rotate) {
    const angle = Math.sqrt(rotate.x ** 2 + rotate.y ** 2 + rotate.z ** 2);
    this._queueActionState();
    this._phaseQueue.push(() => {
      if (this.legsState !== LegsState.TwistBodyState) {
        this._phaseQueue.unshift(() => this._execTwistBody(move, rotate, angle));
        this._queueInitialStateImmediate();
        return;
      }
      this._execTwistBody(move, rotate, angle);
    });
  }

  _execTwistBody(moveIn, rotateAxisIn, rotateAngleIn) {
    const pts = this.lastChangeLegsStatePoints.clone();
    for (const p of pts.asArray()) p.z = -this.defaultBodyLift;

    const move = new Point(
      constrain(moveIn.x, -30, 30),
      constrain(moveIn.y, -30, 30),
      constrain(moveIn.z, 0, 45)
    );
    this._getMoveBodyPoints(pts, move);

    const rotateAngle = constrain(rotateAngleIn, -15, 15);
    this._getRotateBodyPoints(pts, rotateAxisIn.clone(), rotateAngle);

    this._phaseQueue.unshift(() => {
      if (this.robot.checkPoints(pts)) {
        this.robot.setSpeed(this.speedTwistBody);
        this.robot.moveTo(pts);
      } else {
        this.lastIkWarning = "TwistBody pose outside IK limits";
      }
      this.legsState = LegsState.TwistBodyState;
    });
  }

  _queueMoveLeg(legNum, delta) {
    this._phaseQueue.push(() => {
      // Match FNHRComm.cpp requestMoveLeg: allow direct jogging during CalibrateState
      if (this.robot.state === RobotState.Calibrate) {
        this._execMoveLeg(legNum, delta, false);
        return;
      }
      this._phaseQueue.unshift(() => {
        if (this.legsState !== LegsState.LegMoveState) {
          this._phaseQueue.unshift(() => this._execMoveLeg(legNum, delta, true));
          this._queueInitialStateImmediate();
          return;
        }
        this._execMoveLeg(legNum, delta, true);
      });
      const saved = this._phaseQueue.splice(0);
      this._queueActionState();
      this._phaseQueue.push(...saved);
    });
  }

  _execMoveLeg(legNum, delta, setLegMoveState = true) {
    const pts = this.robot.getPointsNow();
    const arr = pts.asArray();
    if (legNum >= 1 && legNum <= 6) {
      arr[legNum - 1].x += delta.x;
      arr[legNum - 1].y += delta.y;
      arr[legNum - 1].z += delta.z;
    }
    this._phaseQueue.unshift(() => {
      if (this.robot.checkPoints(pts)) {
        this.robot.setSpeed(this.legLiftSpeed);
        this.robot.moveTo(pts);
      } else {
        this.lastIkWarning = `Leg ${legNum} target outside IK limits`;
      }
      if (setLegMoveState) {
        this.legsState = LegsState.LegMoveState;
      }
    });
  }

  // ---- Pure Geometry Helpers (1:1 from FNHRBasic.cpp) ----

  checkCrawlPoints(points) {
    const a1 = this.robot.leg1.calculateAngle(points.leg1.x, points.leg1.y, points.leg1.z).alpha;
    const a2 = this.robot.leg2.calculateAngle(points.leg2.x, points.leg2.y, points.leg2.z).alpha;
    const a3 = this.robot.leg3.calculateAngle(points.leg3.x, points.leg3.y, points.leg3.z).alpha;
    const a4 = this.robot.leg4.calculateAngle(points.leg4.x, points.leg4.y, points.leg4.z).alpha;
    const a5 = this.robot.leg5.calculateAngle(points.leg5.x, points.leg5.y, points.leg5.z).alpha;
    const a6 = this.robot.leg6.calculateAngle(points.leg6.x, points.leg6.y, points.leg6.z).alpha;

    const alpha1 = a1 < 0 ? a1 + 360 : a1;
    const alpha2 = a2 < 0 ? a2 + 360 : a2;
    const alpha3 = a3 < 0 ? a3 + 360 : a3;
    const alpha4 = a4 < -180 ? a4 + 360 : a4 > 180 ? a4 - 360 : a4;
    const alpha5 = a5 < -180 ? a5 + 360 : a5 > 180 ? a5 - 360 : a5;
    const alpha6 = a6 < -180 ? a6 + 360 : a6 > 180 ? a6 - 360 : a6;

    if (
      alpha1 < 90 || alpha1 > 180 ||
      alpha3 < 180 || alpha3 > 270 ||
      alpha4 < 0 || alpha4 > 90 ||
      alpha6 < -90 || alpha6 > 0 ||
      alpha2 - alpha1 < this.minAlphaInterval ||
      alpha3 - alpha2 < this.minAlphaInterval ||
      alpha4 - alpha5 < this.minAlphaInterval ||
      alpha5 - alpha6 < this.minAlphaInterval
    ) {
      return false;
    }
    return true;
  }

  getWalkBasePoints(xCmd) {
    const baseRadialExt = 14.0;
    const crabStrafeExt = 14.0;

    const pts = this.robot.bootPoints.clone();
    const legs = pts.asArray();
    const xOrg = [-35.0, -49.0, -35.0, 35.0, 49.0, 35.0];
    const yOrg = [50.0, 0.0, -50.0, 50.0, 0.0, -50.0];

    const crabRatio = constrain(Math.abs(xCmd) / this.crawlLength, 0.0, 1.0);

    for (let i = 0; i < 6; i++) {
      const dx = legs[i].x - xOrg[i];
      const dy = legs[i].y - yOrg[i];
      const dist = Math.sqrt(dx * dx + dy * dy);
      if (dist > 0.1) {
        legs[i].x = xOrg[i] + (dx * (dist + baseRadialExt)) / dist;
        legs[i].y = yOrg[i] + (dy * (dist + baseRadialExt)) / dist;
      }
      if (xCmd > 0 && i >= 3) {
        legs[i].x += crabStrafeExt * crabRatio;
      } else if (xCmd < 0 && i < 3) {
        legs[i].x -= crabStrafeExt * crabRatio;
      }
    }
    return pts;
  }

  _getCrawlPoints(points, dir) {
    for (const p of points.asArray()) {
      p.x += dir.x;
      p.y += dir.y;
      p.z += dir.z;
    }
  }

  _getTurnPoints(points, angleDeg) {
    const rad = angleDeg * DEG2RAD;
    for (const p of points.asArray()) {
      const radius = Math.sqrt(p.x * p.x + p.y * p.y);
      const a = Math.atan2(p.y, p.x) + rad;
      p.x = radius * Math.cos(a);
      p.y = radius * Math.sin(a);
    }
  }

  _getMoveBodyPoints(points, dir) {
    for (const p of points.asArray()) {
      p.x -= dir.x;
      p.y -= dir.y;
      p.z -= dir.z;
    }
  }

  _getRotateBodyPoints(points, axis, angleDeg) {
    const len = Math.sqrt(axis.x ** 2 + axis.y ** 2 + axis.z ** 2);
    if (len === 0) {
      axis.x = 0;
      axis.y = 0;
      axis.z = 1;
    } else {
      axis.x /= len;
      axis.y /= len;
      axis.z /= len;
    }
    const rad = angleDeg * DEG2RAD;
    const c = Math.cos(rad);
    const s = Math.sin(rad);
    const t = 1 - c;

    for (const p of points.asArray()) {
      const ox = p.x;
      const oy = p.y;
      const oz = p.z;
      p.x =
        (axis.x * axis.x * t + c) * ox +
        (axis.x * axis.y * t - axis.z * s) * oy +
        (axis.x * axis.z * t + axis.y * s) * oz;
      p.y =
        (axis.y * axis.x * t + axis.z * s) * ox +
        (axis.y * axis.y * t + c) * oy +
        (axis.y * axis.z * t - axis.x * s) * oz;
      p.z =
        (axis.x * axis.z * t - axis.y * s) * ox +
        (axis.y * axis.z * t + axis.x * s) * oy +
        (axis.z * axis.z * t + c) * oz;
    }
  }

  // ---- World-Space Odometry & Ground Contact ----

  _computeGroundedFlags() {
    const zs = this.robot.legs.map((l) => l.pointNow.z);
    const minZ = Math.min(...zs);
    // In TwistBodyState all 6 feet remain planted on the ground plane
    if (this.legsState === LegsState.TwistBodyState) {
      return [true, true, true, true, true, true];
    }
    return zs.map((z) => z <= minZ + 3.0);
  }

  /**
   * Simulates front nose ToF sensor (VL53L5CX) raycasting along body +Y to detect
   * distance to step riser and step height ahead.
   */
  getVirtualSensors() {
    const noseWorld = this.bodyToWorld(new Point(0, 62, 15));
    const dirX = -Math.sin(this.world.yaw);
    const dirY = Math.cos(this.world.yaw);

    let tofDist = null;
    let tofHeight = 0;
    if (this.obstacles.length > 0) {
      for (let d = 5; d <= 400; d += 5) {
        const sx = noseWorld.x + dirX * d;
        const sy = noseWorld.y + dirY * d;
        const h = this.getTerrainHeightAt(sx, sy);
        if (h > 2) {
          tofDist = d;
          tofHeight = h;
          break;
        }
      }
    }

    const footSwitches = this.robot.legs.map((leg, i) => {
      const wp = this.bodyToWorld(leg.pointNow);
      const tz = this._legTerrainZ[i] || 0;
      return Math.abs(wp.z - tz) <= 5.0 || this._prevGrounded[i];
    });

    return {
      imuPitchDeg: this.world.pitch * RAD2DEG,
      imuRollDeg: this.world.roll * RAD2DEG,
      tofDistanceMm: tofDist,
      tofStepHeightMm: tofHeight,
      footSwitches,
    };
  }

  /**
   * 5-phase rear-back & pull-up step climbing maneuver (up to 100 mm / 10 cm step).
   * Uses virtual ToF distance/height, virtual IMU pitch/roll, and virtual foot switches.
   */
  _queueClimbStep(explicitHeight = null) {
    this._queueActionState();
    this._phaseQueue.push(() => {
      if (this.mode !== RobotMode.Active) {
        this._queueActiveModeBody();
      }
    });

    this._phaseQueue.push(() => {
      const sensors = this.getVirtualSensors();
      const stepH = constrain(
        explicitHeight ?? (sensors.tofStepHeightMm > 0 ? sensors.tofStepHeightMm : 100),
        15,
        105
      );
      const stepObs = this.obstacles.find((o) => o.height >= stepH - 5) || this.obstacles[0] || null;
      const targetEdgeY = stepObs ? stepObs.yMin : this.world.y + 135;

      // Helper: move body smoothly over `steps` ticks to a target world pose + foot world targets
      const pushClimbPhase = (label, targetWorld, footWorldTargets, durationTicks = 28) => {
        let initialized = false;
        let startWorld = null;
        let startFeetWorld = null;
        let tick = 0;

        const runStep = () => {
          if (!initialized) {
            initialized = true;
            this.climbPhase = label;
            this._climbStepActive = true;
            startWorld = { ...this.world };
            startFeetWorld = this.robot.legs.map((l) => this.bodyToWorld(l.pointNow));
          }
          tick++;
          const u = Math.min(1, tick / durationTicks);
          // Smoothstep easing
          const s = u * u * (3 - 2 * u);

          this.world.x = startWorld.x + (targetWorld.x - startWorld.x) * s;
          this.world.y = startWorld.y + (targetWorld.y - startWorld.y) * s;
          this.world.z = startWorld.z + (targetWorld.z - startWorld.z) * s;
          this.world.pitch = startWorld.pitch + (targetWorld.pitch - startWorld.pitch) * s;
          this.world.roll = startWorld.roll + (targetWorld.roll - startWorld.roll) * s;

          for (let i = 0; i < 6; i++) {
            const sf = startFeetWorld[i];
            const tf = footWorldTargets[i];
            const liftArc = tf.arc ? Math.sin(u * Math.PI) * tf.arc : 0;
            const wf = new Point(
              sf.x + (tf.x - sf.x) * s,
              sf.y + (tf.y - sf.y) * s,
              sf.z + (tf.z - sf.z) * s + liftArc
            );
            const bf = this.worldToBody(wf);
            if (this.robot.legs[i].checkPoint(bf)) {
              this.robot.legs[i].moveToDirectly(bf);
            }
          }

          if (tick < durationTicks) {
            this._phaseQueue.unshift(runStep);
          }
        };
        return runStep;
      };

      const cx = this.world.x;
      const eY = targetEdgeY;
      const pitchRad = Math.min(40, Math.max(18, stepH * 0.38)) * DEG2RAD;
      const hMid = stepH * 0.52;
      const phases = [];

      // Phase 1: Approach right up to step riser (nose ~25 mm from edge)
      const p1Y = eY - 95;
      phases.push(
        pushClimbPhase(
          `1/6: Approach (${Math.round(stepH)}mm step)`,
          { x: cx, y: p1Y, z: 32, pitch: 0, roll: 0 },
          [
            { x: cx - 90, y: p1Y + 90, z: 0, arc: 22 },
            { x: cx - 122, y: p1Y, z: 0, arc: 0 },
            { x: cx - 90, y: p1Y - 90, z: 0, arc: 22 },
            { x: cx + 90, y: p1Y + 90, z: 0, arc: 22 },
            { x: cx + 122, y: p1Y, z: 0, arc: 0 },
            { x: cx + 90, y: p1Y - 90, z: 0, arc: 22 },
          ],
          24
        )
      );

      // Phase 2: Rear back (pitch nose UP ~38 deg) & hook Front legs (L1, L4) onto top of 10cm ledge
      const p2Y = eY - 72;
      const p2Z = Math.max(46, stepH * 0.62);
      const frontLandY = eY + 34;
      const midAnchorY = p2Y - 5;
      const rearAnchorY = p2Y - 82;
      phases.push(
        pushClimbPhase(
          `2/6: Rear Back (${Math.round(pitchRad * RAD2DEG)}°) & Hook L1/L4`,
          { x: cx, y: p2Y, z: p2Z, pitch: pitchRad, roll: 0 },
          [
            { x: cx - 86, y: frontLandY, z: stepH, arc: 30 }, // L1 reaches over lip & lands on step
            { x: cx - 128, y: midAnchorY, z: 0, arc: 0 },     // L2 stabilizes laterally
            { x: cx - 86, y: rearAnchorY, z: 0, arc: 0 },     // L3 squats/anchors rear
            { x: cx + 86, y: frontLandY, z: stepH, arc: 30 }, // L4 reaches over lip & lands on step
            { x: cx + 128, y: midAnchorY, z: 0, arc: 0 },     // L5 stabilizes laterally
            { x: cx + 86, y: rearAnchorY, z: 0, arc: 0 },     // L6 squats/anchors rear
          ],
          36
        )
      );

      // Phase 3: Rear legs (L3, L6) push & Front legs (L1, L4) haul chassis up & over the edge
      // All 6 planted feet stay anchored at their Phase 2 world coordinates (no planted-foot sliding).
      const p3Y = eY - 34;
      const p3Z = Math.min(stepH - 22, 76);
      phases.push(
        pushClimbPhase(
          "3/6: Push Rear (L3/L6) & Haul Up",
          { x: cx, y: p3Y, z: p3Z, pitch: pitchRad * 0.72, roll: 0 },
          [
            { x: cx - 86, y: frontLandY, z: stepH, arc: 0 },
            { x: cx - 128, y: midAnchorY, z: 0, arc: 0 },
            { x: cx - 86, y: rearAnchorY, z: 0, arc: 0 },
            { x: cx + 86, y: frontLandY, z: stepH, arc: 0 },
            { x: cx + 128, y: midAnchorY, z: 0, arc: 0 },
            { x: cx + 86, y: rearAnchorY, z: 0, arc: 0 },
          ],
          32
        )
      );

      // Phase 4a: Sequential Wave-style middle-leg lift — L2 alone onto ledge while L5 stays planted
      const p4aY = eY - 18;
      const p4aZ = Math.min(stepH - 20, 78);
      const midLandY = eY + 26;
      phases.push(
        pushClimbPhase(
          "4/6: Step Middle L2 onto Ledge",
          { x: cx, y: p4aY, z: p4aZ, pitch: pitchRad * 0.52, roll: 0 },
          [
            { x: cx - 86, y: frontLandY, z: stepH, arc: 0 },
            { x: cx - 124, y: midLandY, z: stepH, arc: 34 },  // L2 lifts alone onto ledge
            { x: cx - 86, y: rearAnchorY, z: 0, arc: 0 },
            { x: cx + 86, y: frontLandY, z: stepH, arc: 0 },
            { x: cx + 128, y: midAnchorY, z: 0, arc: 0 },     // L5 remains planted on floor
            { x: cx + 86, y: rearAnchorY, z: 0, arc: 0 },
          ],
          24
        )
      );

      // Phase 4b: Sequential Wave-style middle-leg lift — L5 alone onto ledge while L2 is planted
      const p4bY = eY + 26;
      const p4bZ = stepH + 18;
      phases.push(
        pushClimbPhase(
          "5/6: Step Middle L5 onto Ledge",
          { x: cx, y: p4bY, z: p4bZ, pitch: pitchRad * 0.28, roll: 0 },
          [
            { x: cx - 86, y: frontLandY, z: stepH, arc: 0 },
            { x: cx - 124, y: midLandY, z: stepH, arc: 0 },   // L2 stays planted on ledge
            { x: cx - 86, y: rearAnchorY, z: 0, arc: 0 },
            { x: cx + 86, y: frontLandY, z: stepH, arc: 0 },
            { x: cx + 124, y: midLandY, z: stepH, arc: 34 },  // L5 lifts alone onto ledge
            { x: cx + 86, y: rearAnchorY, z: 0, arc: 0 },
          ],
          24
        )
      );

      // Phase 6: Advance front legs cleanly with lift arc & pull rear legs (L3, L6) onto the 10cm step
      const p5Y = eY + 125;
      const p5Z = stepH + this.bodyLift;
      phases.push(
        pushClimbPhase(
          "6/6: Pull Rear (L3/L6) & Level Out",
          { x: cx, y: p5Y, z: p5Z, pitch: 0, roll: 0 },
          [
            { x: cx - 92, y: p5Y + 106, z: stepH, arc: 22 },  // L1 steps forward cleanly
            { x: cx - 129, y: p5Y, z: stepH, arc: 20 },       // L2 steps forward cleanly
            { x: cx - 92, y: p5Y - 106, z: stepH, arc: 36 },  // L3 climbs onto step
            { x: cx + 92, y: p5Y + 106, z: stepH, arc: 22 },  // L4 steps forward cleanly
            { x: cx + 129, y: p5Y, z: stepH, arc: 20 },       // L5 steps forward cleanly
            { x: cx + 92, y: p5Y - 106, z: stepH, arc: 36 },  // L6 climbs onto step
          ],
          36
        )
      );

      // Finalize cleanly on top of the step
      phases.push(() => {
        this._climbStepActive = false;
        this.climbPhase = `Climbed ${Math.round(stepH)}mm!`;
        this.mode = RobotMode.Active;
        this.legsState = LegsState.CrawlState;
        this.robot.state = RobotState.Action;
        this._prevFootBody = this.robot.legs.map((l) => l.pointNow.clone());
        this._prevFootWorld = this._prevFootBody.map((p) => this.bodyToWorld(p));
      });

      this._phaseQueue.unshift(...phases);
    });
  }

  _updateWorldPose(isInit) {
    if (this._climbStepActive) {
      // During explicit world-coordinated climbStep phases, keep the commanded world pose
      // while still running real obstacle collision & belly-clearance checks (no blind zeroing).
      const currBody = this.robot.legs.map((l) => l.pointNow.clone());
      const clippedLegs = [false, false, false, false, false, false];
      const clippedIdSet = new Set();
      let bellyClipped = false;
      let maxT = 0;
      const grounded = [];

      for (let i = 0; i < 6; i++) {
        const leg = this.robot.legs[i];
        const wp = this.bodyToWorld(currBody[i]);
        const tz = this.getTerrainHeightAt(wp.x, wp.y);
        this._legTerrainZ[i] = tz;
        if (tz > maxT) maxT = tz;
        grounded.push(Math.abs(wp.z - tz) <= 6.0);

        if (this.obstacles.length > 0) {
          const geom = leg.getJointPositions();
          const wpKnee = this.bodyToWorld(geom.p2);
          const check = this._resolveLegSegmentAgainstObstacles(
            wpKnee,
            wp,
            this._prevFootWorld[i],
            4.0
          );
          if (check.hit && !check.topOnly) {
            clippedLegs[i] = true;
            for (const id of check.obsIds) clippedIdSet.add(id);
          }
        }
      }

      if (this.obstacles.length > 0) {
        const bellyOffsets = [
          new Point(0, 0, -10),
          new Point(0, 48, -10),
          new Point(0, -48, -10),
          new Point(32, 0, -10),
          new Point(-32, 0, -10),
        ];
        for (const bp of bellyOffsets) {
          const wb = this.bodyToWorld(bp);
          for (const obs of this.obstacles) {
            if (
              wb.x > obs.xMin &&
              wb.x < obs.xMax &&
              wb.y > obs.yMin &&
              wb.y < obs.yMax &&
              wb.z < obs.height - 1.0
            ) {
              bellyClipped = true;
              clippedIdSet.add(obs.id);
            }
          }
        }
      }

      this._prevClippedLegs = clippedLegs;
      this.obstacleStats.clippedLegs = clippedLegs;
      this.obstacleStats.clippedIds = [...clippedIdSet];
      this.obstacleStats.bellyClipped = bellyClipped;
      this.obstacleStats.maxTerrainZ = maxT;
      this._prevFootBody = currBody;
      this._prevFootWorld = currBody.map((p) => this.bodyToWorld(p));
      this._prevGrounded = grounded;
      return;
    }

    const currBody = this.robot.legs.map((l) => l.pointNow.clone());
    const currGrounded = this._computeGroundedFlags();
    const prevWorld = { ...this.world };

    if (!isInit) {
      // Find feet grounded on both previous and current tick
      const indices = [];
      for (let i = 0; i < 6; i++) {
        if (this._prevGrounded[i] && currGrounded[i]) {
          indices.push(i);
        }
      }

      if (indices.length >= 2) {
        // 2D rigid Kabsch fit: find (dYaw, dx, dy) mapping currBody -> prevBody
        // Because grounded feet stay fixed in world space, body moves by the inverse!
        let pCx = 0, pCy = 0, cCx = 0, cCy = 0;
        for (const i of indices) {
          pCx += this._prevFootBody[i].x;
          pCy += this._prevFootBody[i].y;
          cCx += currBody[i].x;
          cCy += currBody[i].y;
        }
        pCx /= indices.length;
        pCy /= indices.length;
        cCx /= indices.length;
        cCy /= indices.length;

        let num = 0, den = 0;
        for (const i of indices) {
          const px = this._prevFootBody[i].x - pCx;
          const py = this._prevFootBody[i].y - pCy;
          const cx = currBody[i].x - cCx;
          const cy = currBody[i].y - cCy;
          num += cx * py - cy * px;
          den += cx * px + cy * py;
        }
        const dYaw = Math.atan2(num, den);
        const cd = Math.cos(dYaw);
        const sd = Math.sin(dYaw);

        // Local body displacement in previous body frame
        const localDx = pCx - (cCx * cd - cCy * sd);
        const localDy = pCy - (cCx * sd + cCy * cd);

        // Rotate local displacement into world frame
        const cy = Math.cos(this.world.yaw);
        const sy = Math.sin(this.world.yaw);
        this.world.x += localDx * cy - localDy * sy;
        this.world.y += localDx * sy + localDy * cy;
        this.world.yaw += dYaw;
      }
    }

    // Sample terrain height under each foot's world XY projection
    const cosY = Math.cos(this.world.yaw);
    const sinY = Math.sin(this.world.yaw);
    const terrainZ = [0, 0, 0, 0, 0, 0];
    let maxTerrain = 0;
    if (this.obstacles.length > 0) {
      for (let i = 0; i < 6; i++) {
        const p = currBody[i];
        const wx = this.world.x + (p.x * cosY - p.y * sinY);
        const wy = this.world.y + (p.x * sinY + p.y * cosY);
        const tz = this.getTerrainHeightAt(wx, wy);
        terrainZ[i] = tz;
        if (tz > maxTerrain) maxTerrain = tz;
      }
    }
    this._legTerrainZ = terrainZ;

    // Fit ground plane z_eff = a*x + b*y + d0 where z_eff = foot.z - terrainZ[i]
    // so grounded feet rest on their actual terrain heights (steps/stairs) while pitching the body.
    const groundedPts = [];
    for (let i = 0; i < 6; i++) {
      if (currGrounded[i]) {
        groundedPts.push({ x: currBody[i].x, y: currBody[i].y, z: currBody[i].z - terrainZ[i] });
      }
    }
    if (groundedPts.length >= 3) {
      // Solve least squares for plane z = ax + by + d0 in body frame
      let sXX = 0, sXY = 0, sX = 0, sYY = 0, sY = 0, sXZ = 0, sYZ = 0, sZ = 0;
      const n = groundedPts.length;
      for (const p of groundedPts) {
        sXX += p.x * p.x;
        sXY += p.x * p.y;
        sX += p.x;
        sYY += p.y * p.y;
        sY += p.y;
        sXZ += p.x * p.z;
        sYZ += p.y * p.z;
        sZ += p.z;
      }
      // 3x3 Gaussian elimination / Cramer's rule
      const det =
        sXX * (sYY * n - sY * sY) -
        sXY * (sXY * n - sY * sX) +
        sX * (sXY * sY - sYY * sX);
      if (Math.abs(det) > 1e-4) {
        const a =
          (sXZ * (sYY * n - sY * sY) -
            sXY * (sYZ * n - sY * sZ) +
            sX * (sYZ * sY - sYY * sZ)) /
          det;
        const b =
          (sXX * (sYZ * n - sY * sZ) -
            sXZ * (sXY * n - sY * sX) +
            sX * (sXY * sZ - sYZ * sX)) /
          det;
        const d0 =
          (sXX * (sYY * sZ - sYZ * sY) -
            sXY * (sXY * sZ - sYZ * sX) +
            sXZ * (sXY * sY - sYY * sX)) /
          det;
        // Normal of foot plane in body frame is (-a, -b, 1).
        // Under Rx(pitch) * Ry(roll), exact alignment with world +Z requires:
        //   roll  = atan(a)
        //   pitch = -atan(b / sqrt(1 + a^2))
        //   z     = -d0 / sqrt(1 + a^2 + b^2)
        this.world.roll = Math.atan(a);
        this.world.pitch = -Math.atan(b / Math.hypot(1, a));
        this.world.z = Math.max(0, -d0 / Math.hypot(1, a, b));
      } else {
        const minZ = Math.min(...currBody.map((p, i) => p.z - terrainZ[i]));
        this.world.z = Math.max(0, -minZ);
        this.world.roll = 0;
        this.world.pitch = 0;
      }
    } else {
      const minZ = Math.min(...currBody.map((p, i) => p.z - terrainZ[i]));
      this.world.z = Math.max(0, -minZ);
      this.world.roll = 0;
      this.world.pitch = 0;
    }

    // Solid obstacle collision resolution: prevent chassis & legs from passing through boxes
    const clippedLegs = [false, false, false, false, false, false];
    const clippedIdSet = new Set();
    let bellyClipped = false;

    if (this.obstacles.length > 0) {
      // 1. Check bottom acrylic plate (z = 0 in body frame) — block horizontal body advance on hit
      const bellySamples = [
        new Point(0, 0, 0),
        new Point(-35, 50, 0),
        new Point(35, 50, 0),
        new Point(-35, -50, 0),
        new Point(35, -50, 0),
      ];
      const checkBellyHit = () => {
        const hitIds = [];
        for (const bp of bellySamples) {
          const wp = this.bodyToWorld(bp);
          for (const obs of this.obstacles) {
            if (wp.x >= obs.xMin - 2 && wp.x <= obs.xMax + 2 && wp.y >= obs.yMin - 2 && wp.y <= obs.yMax + 2) {
              if (wp.z < obs.height - 1.5) {
                hitIds.push(obs.id);
              }
            }
          }
        }
        return hitIds;
      };

      const bellyHits = checkBellyHit();
      if (bellyHits.length > 0) {
        bellyClipped = true;
        for (const id of bellyHits) clippedIdSet.add(id);
        if (!isInit) {
          // Revert horizontal translation so chassis cannot walk through a solid wall/block
          this.world.x = prevWorld.x;
          this.world.y = prevWorld.y;
          this.world.yaw = prevWorld.yaw;
        }
      }

      // 2. Resolve foot & lower-tibia link penetration against solid obstacle boxes
      const footRadius = 4.0;
      for (let i = 0; i < 6; i++) {
        const leg = this.robot.legs[i];
        const prevWp = this._prevFootWorld[i] || this.bodyToWorld(this._prevFootBody[i]);
        const joints = leg.getJointPositions();
        const wpFoot = this.bodyToWorld(currBody[i]);
        const wpKnee = this.bodyToWorld(joints.p2);

        const res = this._resolveLegSegmentAgainstObstacles(wpKnee, wpFoot, prevWp, footRadius);
        if (res.hit) {
          for (const id of res.obsIds) clippedIdSet.add(id);
          if (!res.topOnly) {
            clippedLegs[i] = true;
            if (!this._prevClippedLegs[i]) {
              this.obstacleStats.totalClips++;
            }
          }
          // Project resolved world foot position back into body frame and enforce via IK
          const resolvedBody = this.worldToBody(res.resolvedFoot);
          if (leg.checkPoint(resolvedBody)) {
            leg.moveToDirectly(resolvedBody);
            currBody[i] = leg.pointNow.clone();
            if (!res.topOnly && leg.isBusy) {
              leg.pointGoal = leg.pointNow.clone();
              leg.isBusy = false;
            }
          } else if (!isInit && leg.checkPoint(this._prevFootBody[i])) {
            leg.moveToDirectly(this._prevFootBody[i]);
            currBody[i] = leg.pointNow.clone();
            leg.pointGoal = leg.pointNow.clone();
            leg.isBusy = false;
          }
        }
      }
    }

    this._prevClippedLegs = clippedLegs;
    this.obstacleStats.clippedLegs = clippedLegs;
    this.obstacleStats.clippedIds = [...clippedIdSet];
    this.obstacleStats.bellyClipped = bellyClipped;
    this.obstacleStats.maxTerrainZ = maxTerrain;

    this._prevFootBody = currBody;
    this._prevFootWorld = currBody.map((p) => this.bodyToWorld(p));
    this._prevGrounded = currGrounded;
  }

  /**
   * Resolves a leg's foot + lower-tibia segment (wpKnee -> wpFoot) against all solid AABB obstacles.
   * Pushes penetrating points out to the nearest solid face (top if landing from above, else side wall).
   */
  _resolveLegSegmentAgainstObstacles(wpKnee, wpFoot, prevWp, radius) {
    const resolved = new Point(wpFoot.x, wpFoot.y, wpFoot.z);
    const obsIds = new Set();
    let hit = false;
    let sideHit = false;

    // Sample points along lower tibia (knee -> foot) including the foot tip (t = 1.0)
    const sampleTs = [1.0, 0.75, 0.5];
    for (let pass = 0; pass < 2; pass++) {
      for (const obs of this.obstacles) {
        const xMin = obs.xMin - radius;
        const xMax = obs.xMax + radius;
        const yMin = obs.yMin - radius;
        const yMax = obs.yMax + radius;
        const zTop = obs.height;

        for (const t of sampleTs) {
          const sx = wpKnee.x + (resolved.x - wpKnee.x) * t;
          const sy = wpKnee.y + (resolved.y - wpKnee.y) * t;
          const sz = wpKnee.z + (resolved.z - wpKnee.z) * t;

          if (sx > xMin && sx < xMax && sy > yMin && sy < yMax && sz < zTop - 0.5) {
            hit = true;
            obsIds.add(obs.id);

            const dTop = zTop - sz;
            const dXMin = sx - xMin;
            const dXMax = xMax - sx;
            const dYMin = sy - yMin;
            const dYMax = yMax - sy;
            const minSide = Math.min(dXMin, dXMax, dYMin, dYMax);

            // Land on top if approaching from above or barely grazing top edge
            const fromAbove = prevWp && prevWp.z >= zTop - 3.5;
            if (fromAbove || (dTop <= 4.0 && dTop <= minSide)) {
              resolved.z += dTop / t;
            } else {
              sideHit = true;
              if (minSide === dXMin) resolved.x -= dXMin / t;
              else if (minSide === dXMax) resolved.x += dXMax / t;
              else if (minSide === dYMin) resolved.y -= dYMin / t;
              else resolved.y += dYMax / t;
            }
          }
        }
      }
    }

    return {
      hit,
      topOnly: hit && !sideHit,
      obsIds: [...obsIds],
      resolvedFoot: resolved,
    };
  }

  /**
   * Inverse of bodyToWorld(p): transforms a world-frame point (mm) into body frame (mm).
   */
  worldToBody(wp) {
    const dx = wp.x - this.world.x;
    const dy = wp.y - this.world.y;
    const dz = wp.z - this.world.z;

    const cy = Math.cos(-this.world.yaw);
    const sy = Math.sin(-this.world.yaw);
    const x1 = dx * cy - dy * sy;
    const y1 = dx * sy + dy * cy;
    const z1 = dz;

    const cp = Math.cos(-this.world.pitch);
    const sp = Math.sin(-this.world.pitch);
    const x2 = x1;
    const y2 = y1 * cp - z1 * sp;
    const z2 = y1 * sp + z1 * cp;

    const cr = Math.cos(-this.world.roll);
    const sr = Math.sin(-this.world.roll);
    return new Point(
      x2 * cr + z2 * sr,
      y2,
      -x2 * sr + z2 * cr
    );
  }

  /**
   * Transforms a point from body frame (mm) to world frame (mm).
   */
  bodyToWorld(p) {
    // Apply pitch (around X), roll (around Y), then yaw (around Z), then translate
    const cp = Math.cos(this.world.pitch);
    const sp = Math.sin(this.world.pitch);
    const cr = Math.cos(this.world.roll);
    const sr = Math.sin(this.world.roll);
    const cy = Math.cos(this.world.yaw);
    const sy = Math.sin(this.world.yaw);

    // Roll around Y
    const x1 = p.x * cr + p.z * sr;
    const y1 = p.y;
    const z1 = -p.x * sr + p.z * cr;

    // Pitch around X
    const x2 = x1;
    const y2 = y1 * cp - z1 * sp;
    const z2 = y1 * sp + z1 * cp;

    // Yaw around Z + translate
    return new Point(
      this.world.x + (x2 * cy - y2 * sy),
      this.world.y + (x2 * sy + y2 * cy),
      this.world.z + z2
    );
  }

  _recordTrails() {
    for (let i = 0; i < 6; i++) {
      const wp = this.bodyToWorld(this.robot.legs[i].pointNow);
      const trail = this.trails[i];
      const last = trail[trail.length - 1];
      if (!last || Point.getDistance(last, wp) > 1.5) {
        trail.push({
          x: wp.x,
          y: wp.y,
          z: wp.z,
          grounded: this._prevGrounded[i],
        });
        if (trail.length > this.maxTrailLength) trail.shift();
      }
    }
  }

  getSnapshot() {
    const legs = this.robot.legs.map((leg, i) => {
      const joints = leg.getJointPositions();
      const grounded = this._prevGrounded[i];
      return {
        index: i + 1,
        point: { x: leg.pointNow.x, y: leg.pointNow.y, z: leg.pointNow.z },
        joints,
        grounded,
        busy: leg.isBusy,
        terrainZ: this._legTerrainZ[i],
        clipped: this.obstacleStats.clippedLegs[i],
      };
    });

    return {
      state: this.robot.state,
      mode: this.mode,
      legsState: this.legsState,
      gaitGroup: this.gaitGroup,
      crawlSteps: this.crawlSteps,
      bodyLift: this.bodyLift,
      speedMultiple: this.robot.speedMultiple,
      busy: this.isBusy,
      warning: this.lastIkWarning,
      world: { ...this.world },
      groundedCount: this._prevGrounded.filter(Boolean).length,
      power: { ...this.robot.power },
      obstacles: this.obstacles,
      climbPhase: this.climbPhase,
      sensors: this.getVirtualSensors(),
      obstacleStats: {
        ...this.obstacleStats,
        clippedLegs: [...this.obstacleStats.clippedLegs],
        clippedIds: [...this.obstacleStats.clippedIds],
      },
      legs,
      legZ: this.robot.legs.map((l) => Math.round(l.pointNow.z)),
    };
  }
}
