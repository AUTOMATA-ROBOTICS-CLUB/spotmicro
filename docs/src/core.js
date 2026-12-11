// Ophelia's firmware math, ported from firmware/include/*.h and src/robot.cpp
// (the same code the simulator's firmware/robot_firmware.py ports). Millimetres
// and degrees; ground frame forward, left, up; leg frame forward, outward, up.
const OPH = (() => {
  const COXA = 60.9, COXA_OFFSET = 10.0, FEMUR = 111.0, TIBIA = 118.0;
  const FOOT_RADIUS = 19.9, BODY_L = 205.9, BODY_W = 78.0;
  const DEG = 180 / Math.PI;
  const LEGS = [
    { name: "FL", front: 1, side: 1 },
    { name: "FR", front: 1, side: -1 },
    { name: "RL", front: -1, side: 1 },
    { name: "RR", front: -1, side: -1 },
  ];
  const STANCE_FRACTION = 0.75;
  const LEG_PHASE_OFFSET = [0.5, 0.0, 0.0, 0.5];
  const SWING_ALONG = [-1, -1.4, -1.5, -1.5, -1.5, 0, 0, 0, 1.5, 1.5, 1.4, 1];
  const SWING_UP = [0, 0, 0.9, 0.9, 0.9, 0.9, 0.9, 1.1, 1.1, 1.1, 0, 0];
  const REF_ANGLE = [0, 0, 90];
  // DEFAULT_CAL: channel, centre, direction, ticks per degree (FL, FR, RL, RR x hip, femur, knee)
  const CAL = [
    [3, 472, -1, 2.2], [4, 322, -1, 2.2], [5, 205, -1, 2.2],
    [0, 306, 1, 2.2], [1, 300, 1, 2.2], [2, 390, 1, 2.2],
    [9, 345, 1, 2.2], [10, 328, -1, 2.2], [11, 225, -1, 2.2],
    [6, 332, -1, 2.2], [7, 287, 1, 2.2], [8, 390, 1, 2.2],
  ];
  const JOINTS = ["hip", "femur", "knee"];
  const LIMITS = {
    PWM_MIN: 70, PWM_MAX: 600, MAX_HEIGHT: 190, MAX_SHIFT: 50, MAX_TILT: 20,
    MAX_STRIDE: 60, MAX_SIDE_STRIDE: 30, MAX_TURN: 15,
    STEP_HEIGHT: [5, 40], STEP_RATE: [0.5, 2.5],
    STRIDE_CHANGE_MM_S: 40, TURN_CHANGE_DEG_S: 10, SHIFT_SPEED_MM_S: 40, TURN_SPEED_DEG_S: 20,
    STEP_DEPTH: 2, UPDATE_S: 0.02,
  };
  const STAND_ANGLE = [0, -58, 107], REST_ANGLE = [0, -76, 136];

  // ---- leg_kinematics.h ----
  function legInverse(foot) {
    const side = foot.outward + COXA;
    const hipToFootSq = side * side + foot.up * foot.up;
    if (hipToFootSq <= COXA * COXA) return null;
    const legLength = Math.sqrt(hipToFootSq - COXA * COXA);
    const hip = Math.atan2(side, -foot.up) - Math.atan2(COXA, legLength);
    const down = legLength - COXA_OFFSET;
    const reach = Math.hypot(foot.forward, down);
    if (reach > FEMUR + TIBIA || reach < Math.abs(FEMUR - TIBIA)) return null;
    const cosKnee = (reach * reach - FEMUR * FEMUR - TIBIA * TIBIA) / (2 * FEMUR * TIBIA);
    const knee = Math.acos(Math.min(1, Math.max(-1, cosKnee)));
    const kneeOffset = Math.atan2(TIBIA * Math.sin(knee), FEMUR + TIBIA * Math.cos(knee));
    const femur = Math.atan2(foot.forward, down) - kneeOffset;
    return { hip: hip * DEG, femur: femur * DEG, knee: knee * DEG,
             legLength, down, reach, cosKnee, kneeOffset: kneeOffset * DEG,
             footAngle: Math.atan2(foot.forward, down) * DEG };
  }

  // The points of a leg in its leg frame: hip axis, femur axis, knee, foot.
  function legPoints(a) {
    const h = a.hip / DEG, f = a.femur / DEG, k = a.knee / DEG;
    const plane = [
      [0, 0], [0, COXA_OFFSET],
      [FEMUR * Math.sin(f), COXA_OFFSET + FEMUR * Math.cos(f)],
      [FEMUR * Math.sin(f) + TIBIA * Math.sin(f + k), COXA_OFFSET + FEMUR * Math.cos(f) + TIBIA * Math.cos(f + k)],
    ];
    // plane point (forward, down) at COXA out -> leg frame; the hip axis itself is COXA inward
    const pts = plane.map(([fwd, down], i) => {
      const side = (i === 0 ? 0 : COXA * Math.cos(h)) + down * Math.sin(h);
      const up = (i === 0 ? 0 : COXA * Math.sin(h)) - down * Math.cos(h);
      return { forward: fwd, outward: side - COXA, up };
    });
    return pts;
  }

  function legForward(a) { return legPoints(a)[3]; }

  // ---- body_kinematics.h ----
  const legOrigin = (leg) => ({ forward: LEGS[leg].front * BODY_L / 2, left: LEGS[leg].side * (BODY_W / 2 + COXA), up: 0 });
  const groundFoot = (leg, footForward) => { const o = legOrigin(leg); return { forward: o.forward + footForward, left: o.left, up: 0 }; };

  function groundToBody(v, pose) {
    const y = pose.yaw / DEG, p = -pose.pitch / DEG, r = pose.roll / DEG;
    const f1 = Math.cos(y) * v.forward + Math.sin(y) * v.left, l1 = -Math.sin(y) * v.forward + Math.cos(y) * v.left, u1 = v.up;
    const f2 = Math.cos(p) * f1 - Math.sin(p) * u1, u2 = Math.sin(p) * f1 + Math.cos(p) * u1;
    const l3 = Math.cos(r) * l1 + Math.sin(r) * u2, u3 = -Math.sin(r) * l1 + Math.cos(r) * u2;
    return { forward: f2, left: l3, up: u3 };
  }
  // The reverse: a body-frame point in the ground frame.
  function bodyToGround(v, pose) {
    const y = pose.yaw / DEG, p = -pose.pitch / DEG, r = pose.roll / DEG;
    const l2 = Math.cos(r) * v.left - Math.sin(r) * v.up, u2 = Math.sin(r) * v.left + Math.cos(r) * v.up;
    const f1 = Math.cos(p) * v.forward + Math.sin(p) * u2, u1 = -Math.sin(p) * v.forward + Math.cos(p) * u2;
    const f = Math.cos(y) * f1 - Math.sin(y) * l2, l = Math.sin(y) * f1 + Math.cos(y) * l2;
    return { forward: f + pose.forward, left: l + pose.left, up: u1 + pose.height };
  }
  function footInLegFrame(leg, pose, foot) {
    const d = { forward: foot.forward - pose.forward, left: foot.left - pose.left, up: foot.up - pose.height };
    const b = groundToBody(d, pose), o = legOrigin(leg);
    return { forward: b.forward - o.forward, outward: LEGS[leg].side * (b.left - o.left), up: b.up - o.up };
  }
  function legFrameToBody(leg, p) {
    const o = legOrigin(leg);
    return { forward: o.forward + p.forward, left: o.left + LEGS[leg].side * p.outward, up: p.up };
  }

  // ---- gait.h ----
  function swingCurve(points, t) {
    const n = points.length - 1;
    let sum = 0, binom = 1;
    for (let i = 0; i <= n; i++) {
      sum += binom * Math.pow(t, i) * Math.pow(1 - t, n - i) * points[i];
      binom = binom * (n - i) / (i + 1);
    }
    return sum;
  }
  const legPhase = (leg, phase) => (phase + LEG_PHASE_OFFSET[leg]) % 1;
  const inStance = (leg, phase) => legPhase(leg, phase) <= STANCE_FRACTION;
  const allFeetDown = (phase) => [0, 1, 2, 3].every((l) => inStance(l, phase));
  function footStride(leg, stride, footForward) {
    const foot = groundFoot(leg, footForward);
    const chord = 2 * Math.sin(stride.turn / DEG / 2);
    return { forward: stride.forward - chord * foot.left, left: stride.left + chord * foot.forward };
  }
  function footOffset(leg, phase, stride, footForward, stepHeight, stepDepth) {
    const s = footStride(leg, stride, footForward);
    const c = legPhase(leg, phase);
    let along, up;
    if (c <= STANCE_FRACTION) {
      const t = c / STANCE_FRACTION;
      along = 0.5 - t;
      up = (s.forward !== 0 || s.left !== 0) ? -stepDepth * Math.sin(Math.PI * t) : 0;
    } else {
      const t = (c - STANCE_FRACTION) / (1 - STANCE_FRACTION);
      along = 0.5 * swingCurve(SWING_ALONG, t);
      up = stepHeight * swingCurve(SWING_UP, t);
    }
    return { forward: along * s.forward, left: along * s.left, up };
  }

  // ---- servo_cal.h ----
  const angleToTicks = (joint, deg) => CAL[joint][1] + CAL[joint][2] * CAL[joint][3] * (deg - REF_ANGLE[joint % 3]);
  const ticksToMicros = (t) => t * 20000 / 4096;

  const standFoot = legForward({ hip: STAND_ANGLE[0], femur: STAND_ANGLE[1], knee: STAND_ANGLE[2] });
  const restFoot = legForward({ hip: REST_ANGLE[0], femur: REST_ANGLE[1], knee: REST_ANGLE[2] });
  const FOOT_FORWARD = standFoot.forward, STAND_HEIGHT = -standFoot.up, REST_HEIGHT = -restFoot.up;

  // All four legs for a pose and gait moment: angles, pulses and the first problem.
  function feet(pose, walking, phase, stride, stepHeight) {
    const legs = [];
    for (let leg = 0; leg < 4; leg++) {
      let foot = groundFoot(leg, FOOT_FORWARD);
      if (walking) {
        const o = footOffset(leg, phase, stride, FOOT_FORWARD, stepHeight, LIMITS.STEP_DEPTH);
        foot = { forward: foot.forward + o.forward, left: foot.left + o.left, up: foot.up + o.up };
      }
      const inLeg = footInLegFrame(leg, pose, foot);
      const a = legInverse(inLeg);
      if (!a) return { legs, problem: { leg, why: "can't reach its foot" } };
      const pulses = [a.hip, a.femur, a.knee].map((deg, i) => Math.round(angleToTicks(leg * 3 + i, deg)));
      if (pulses.some((p) => p < LIMITS.PWM_MIN || p > LIMITS.PWM_MAX))
        return { legs, problem: { leg, why: "would go past a servo's safe range" } };
      legs.push({ foot, inLeg, angles: a, pulses });
    }
    return { legs, problem: null };
  }

  // ---- robot.cpp: commands and the 20 ms update ----
  const still = (s) => s.forward === 0 && s.left === 0 && s.turn === 0;
  const stepTowards = (v, t, m) => v + Math.max(-m, Math.min(m, t - v));
  const along = (a, b, t) => { const o = {}; for (const k in a) o[k] = a[k] + (b[k] - a[k]) * t; return o; };
  function moveTime(a, b) {
    const shift = Math.hypot(b.forward - a.forward, b.left - a.left, b.height - a.height);
    const turn = Math.max(Math.abs(b.roll - a.roll), Math.abs(b.pitch - a.pitch), Math.abs(b.yaw - a.yaw));
    return Math.max(shift / LIMITS.SHIFT_SPEED_MM_S, turn / LIMITS.TURN_SPEED_DEG_S);
  }
  const standPose = () => ({ forward: 0, left: 0, height: STAND_HEIGHT, roll: 0, pitch: 0, yaw: 0 });

  class Firmware {
    constructor() {
      this.pose = standPose(); this.moveStart = standPose(); this.moveTarget = standPose();
      this.moveSeconds = 0; this.moveElapsed = 0;
      this.strideTarget = { forward: 0, left: 0, turn: 0 }; this.stride = { forward: 0, left: 0, turn: 0 };
      this.phase = 0; this.stepping = false; this.stepHeight = 20; this.stepRate = 1;
      this.state = feet(this.pose, false, 0, this.stride, this.stepHeight);
    }
    pathOk(from, to, out) {
      const steps = Math.max(1, Math.ceil(moveTime(from, to) / LIMITS.UPDATE_S));
      for (let i = 1; i <= steps; i++) {
        const r = feet(along(from, to, i / steps), false, 0, this.stride, this.stepHeight);
        if (r.problem) { out.push(`not moving: on the way there, ${LEGS[r.problem.leg].name.toLowerCase()} ${r.problem.why}`); return false; }
      }
      return true;
    }
    strideOk(pose, stride, out) {
      for (let i = 0; i < 100; i++) {
        const r = feet(pose, true, i / 100, stride, this.stepHeight);
        if (r.problem) { out.push(`not walking: during the step, ${LEGS[r.problem.leg].name.toLowerCase()} ${r.problem.why}`); return false; }
      }
      return true;
    }
    moveBody(target, out) {
      const L = LIMITS;
      if (target.height < REST_HEIGHT - 0.5 || target.height > L.MAX_HEIGHT) { out.push(`not moving: height must be ${REST_HEIGHT.toFixed(0)}..${L.MAX_HEIGHT} mm`); return; }
      if (Math.abs(target.forward) > L.MAX_SHIFT || Math.abs(target.left) > L.MAX_SHIFT) { out.push(`not moving: shift must be within +-${L.MAX_SHIFT} mm`); return; }
      if (Math.max(Math.abs(target.roll), Math.abs(target.pitch), Math.abs(target.yaw)) > L.MAX_TILT) { out.push(`not moving: tilt must be within +-${L.MAX_TILT} deg`); return; }
      if (!this.pathOk(this.pose, target, out)) return;
      this.moveStart = { ...this.pose }; this.moveTarget = target;
      this.moveSeconds = moveTime(this.pose, target); this.moveElapsed = 0;
      out.push("ok");
    }
    walk(target, out) {
      const L = LIMITS;
      if (Math.abs(target.forward) > L.MAX_STRIDE || Math.abs(target.left) > L.MAX_SIDE_STRIDE || Math.abs(target.turn) > L.MAX_TURN) {
        out.push(`not walking: stride must be within +-${L.MAX_STRIDE} mm forward, +-${L.MAX_SIDE_STRIDE} mm sideways, +-${L.MAX_TURN} deg turn`); return false;
      }
      if (!this.strideOk(this.moveTarget, target, out)) return false;
      this.strideTarget = target; out.push("ok"); return true;
    }
    command(line) {
      const out = []; line = line.trim();
      if (!line) return out;
      const c = line[0], args = line.slice(1).trim().split(/\s+/).filter(Boolean).map(Number);
      const need = (n, usage) => { if (args.length < n || args.slice(0, n).some(isNaN)) { out.push("usage: " + usage); return false; } return true; };
      const t = { ...this.moveTarget };
      if (line === "h") { this.strideTarget = { forward: 0, left: 0, turn: 0 }; this.moveBody(standPose(), out); }
      else if (line === "z") { this.strideTarget = { forward: 0, left: 0, turn: 0 }; this.moveBody({ ...standPose(), height: REST_HEIGHT }, out); }
      else if (c === "b") { if (need(1, "b <height mm>")) { t.height = args[0]; this.moveBody(t, out); } }
      else if (c === "s") { if (need(2, "s <forward> <left> (mm)")) { t.forward = args[0]; t.left = args[1]; this.moveBody(t, out); } }
      else if (c === "t") { if (need(3, "t <roll> <pitch> <yaw> (deg)")) { t.roll = args[0]; t.pitch = args[1]; t.yaw = args[2]; this.moveBody(t, out); } }
      else if (line === "c") { this.moveBody({ ...standPose(), height: t.height }, out); }
      else if (c === "w") {
        if (!args.length) this.walk({ forward: 0, left: 0, turn: 0 }, out);
        else if (need(3, "w <forward> <left> <turn>, or w to stop")) this.walk({ forward: args[0], left: args[1], turn: args[2] }, out);
      } else if (c === "g") {
        if (need(2, "g <step height mm> <steps per s>")) {
          const [h, r] = args, L = LIMITS;
          if (h < L.STEP_HEIGHT[0] || h > L.STEP_HEIGHT[1] || r < L.STEP_RATE[0] || r > L.STEP_RATE[1])
            out.push(`not changed: step height must be ${L.STEP_HEIGHT[0]}..${L.STEP_HEIGHT[1]} mm, ${L.STEP_RATE[0].toFixed(1)}..${L.STEP_RATE[1].toFixed(1)} steps per s`);
          else { this.stepHeight = h; this.stepRate = r; out.push("ok"); }
        }
      } else out.push("unknown command (h z b s t c w g)");
      return out;
    }
    // One 20 ms update. Returns a message if the robot printed one.
    update() {
      const dt = LIMITS.UPDATE_S;
      if (this.moveElapsed < this.moveSeconds) {
        this.moveElapsed = Math.min(this.moveSeconds, this.moveElapsed + dt);
        this.pose = along(this.moveStart, this.moveTarget, this.moveElapsed / this.moveSeconds);
      }
      const m = LIMITS.STRIDE_CHANGE_MM_S * dt;
      this.stride = {
        forward: stepTowards(this.stride.forward, this.strideTarget.forward, m),
        left: stepTowards(this.stride.left, this.strideTarget.left, m),
        turn: stepTowards(this.stride.turn, this.strideTarget.turn, LIMITS.TURN_CHANGE_DEG_S * dt),
      };
      const wants = !still(this.stride) || !still(this.strideTarget);
      if (this.stepping || wants) {
        this.stepping = true;
        this.phase = (this.phase + this.stepRate * dt) % 1;
        if (!wants && allFeetDown(this.phase)) this.stepping = false;
      }
      const r = feet(this.pose, this.stepping, this.phase, this.stride, this.stepHeight);
      if (r.problem) {
        const msg = still(this.strideTarget) ? null : `slowing to a stop: ${LEGS[r.problem.leg].name.toLowerCase()} ${r.problem.why}`;
        this.strideTarget = { forward: 0, left: 0, turn: 0 };
        return msg;
      }
      this.state = r;
      return null;
    }
  }

  return { COXA, COXA_OFFSET, FEMUR, TIBIA, FOOT_RADIUS, BODY_L, BODY_W, DEG, LEGS, JOINTS, CAL, REF_ANGLE, LIMITS,
           STANCE_FRACTION, LEG_PHASE_OFFSET, SWING_ALONG, SWING_UP, STAND_ANGLE, REST_ANGLE,
           FOOT_FORWARD, STAND_HEIGHT, REST_HEIGHT, legInverse, legPoints, legForward, legOrigin, groundFoot,
           groundToBody, bodyToGround, footInLegFrame, legFrameToBody, swingCurve, legPhase, inStance,
           footStride, footOffset, angleToTicks, ticksToMicros, feet, standPose, Firmware };
})();
if (typeof module !== "undefined") module.exports = OPH;
