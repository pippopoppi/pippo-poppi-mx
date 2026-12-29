import { BIKE as B, RIDER, PHYS, SURFACES, ASSISTS, STEERING } from '../config.js';
import { V, set, copy, dot, cross, addS, normalize, quatToMat, mulMV, clamp, smooth } from './math.js';
import { integrateQuat, solveSPD } from './integrator.js';
import { strutForce, damping } from './suspension.js';
import { tireForce } from './tire.js';
import { wheelContact } from './contact.js';
import { Engine, RPM } from './engine.js';
import { Transmission } from './transmission.js';
import { Rider } from './rider.js';
import { SteeringController } from './steering.js';
import { ENGINE } from '../config.js';

const N = 9;                       // v(3) w(3) fork swingarm steer
const cr = Math.cos(B.rake), sr = Math.sin(B.rake);
const loc = (p) => [p[0] - B.chassisCoM[0], p[1] - B.chassisCoM[1], p[2] || 0];

// --- geometry derived once from the design frame ---------------------------------------------
export const GEO = (() => {
  const s = [-sr, cr, 0], f0 = [cr, sr, 0];         // steering axis (up) and its forward normal
  const pivot = loc([...B.swingPivot, 0]);
  const L = Math.hypot(B.swingPivot[0], B.swingPivot[1] - B.rear.radius);
  const sinD = (B.rear.radius - B.swingPivot[1]) / L;
  const sinExt = sinD - B.designSagR / L;
  // point on the steering axis such that the axle sits at design position with design sag
  const ax = loc([B.wheelbase, B.front.radius, 0]);
  const axis0 = [0, 1, 2].map((i) => ax[i] - B.forkOffset * f0[i] - B.designSagF * s[i]); // axis point at x=0
  return { s, f0, pivot, L, sinExt, thetaDesign: Math.asin(sinD), thetaExt: Math.asin(sinExt), axis0 };
})();

const mkWheel = () => ({
  spin: 0, contact: false, N: 0, pen: 0, Fx: 0, Fy: 0, kappa: 0, alpha: 0, rho: 0, ux: 0, uy: 0, surf: 0,
  vx: 0, slipV: 0, n: V(), rhoV: V(), t: V(), sv: V(), F: V(), point: V(), axle: V(), axleVel: V(), axleR: V(), camber: 0, tb: 0,
});

export class Motorcycle {
  constructor(terrain) {
    this.terrain = terrain;
    this.pos = V(); this.vel = V(); this.q = new Float64Array([0, 0, 0, 1]); this.w = V(); this.R = new Float64Array(9);
    this.fork = B.designSagF; this.forkV = 0; this.theta = GEO.thetaDesign; this.thetaV = 0;
    this.steer = 0; this.steerRate = 0;
    this.front = mkWheel(); this.rear = mkWheel();
    this.crank = 0;                      // absolute crank speed about the lateral axis
    this.rider = new Rider(); this.engine = new Engine(); this.gearbox = new Transmission();
    this.controller = new SteeringController();
    this.assist = { ...ASSISTS.simulation };
    this.options = { drag: true, rolling: true, engine: true, controller: true, gravity: true };
    this.M = new Float64Array(N * N); this.b = new Float64Array(N);
    this.com = V(); this.comVel = V();
    this.crashed = false; this.airTime = 0; this.hardForce = 0; this.sideContact = false; this.riderContact = 0;
    this.skidForce = 0; this.landing = 0; this.shapes = B.hardPoints.map((h) => ({ l: loc(h.p), r: h.r, side: !!h.side, w: V(), f: 0 }));
    this.riderShapes = RIDER.spheres.map((s) => ({ l: s.p, r: s.r, w: V() }));
    this.input = { steer: 0, throttle: 0, brake: 0, frontBrake: 0, rearBrake: 0, clutch: 0, riderX: 0, riderZ: 0 };
    this.throttleOut = 0; this.brakeF = 0; this.brakeR = 0;
    this.derive();
  }

  // ---------------------------------------------------------------- set-up
  /** Place the bike upright on the terrain, wheels at their static height, with a given speed. */
  spawn(x, z, heading, speed = 0, lift = 0) {
    const tr = this.terrain;
    const fx = Math.cos(heading), fz = -Math.sin(heading);
    const yr = tr.height(x, z) - 0.006, yf = tr.height(x + fx * B.wheelbase, z + fz * B.wheelbase) - 0.006;
    const pitch = Math.atan2(yf - yr, B.wheelbase);
    const cy = Math.cos(heading / 2), sy = Math.sin(heading / 2), cp = Math.cos(pitch / 2), sp = Math.sin(pitch / 2);
    set(this.q, sy * sp, sy * cp, cy * sp); this.q[3] = cy * cp;   // yaw * pitch
    quatToMat(this.R, this.q);
    const d = [B.chassisCoM[0], B.chassisCoM[1], 0], o = V();
    mulMV(o, this.R, d);
    this.pos[0] = x + o[0]; this.pos[1] = yr + o[1] + lift; this.pos[2] = z + o[2];
    for (let i = 0; i < 3; i++) this.vel[i] = this.R[i * 3] * speed;
    this.w.fill(0); this.fork = B.designSagF; this.forkV = 0; this.theta = GEO.thetaDesign; this.thetaV = 0;
    this.steer = this.steerRate = 0;
    for (const [wh, c] of [[this.front, B.front], [this.rear, B.rear]]) {
      wh.spin = speed / c.radius; wh.ux = wh.uy = wh.N = wh.Fx = wh.Fy = wh.kappa = wh.alpha = 0; wh.contact = false;
    }
    this.engine.reset(); this.gearbox.reset(1);
    while (this.gearbox.gear < 5 && speed / B.rear.radius * this.gearbox.ratio() * RPM > 8500) this.gearbox.gear++;
    this.crank = Math.max(ENGINE.idle / RPM, speed / B.rear.radius * this.gearbox.ratio());
    this.controller.reset(); this.crashed = false; this.airTime = 0; this.riderContact = 0;
    this.rider.standing = false; this.rider.place(this);
    copy(this.rider.vel, this.vel);
    this.derive();
  }

  /** Values used by the controller, the HUD, the crash logic and telemetry. */
  derive() {
    const R = quatToMat(this.R, this.q);
    const hx = R[0], hz = R[6], hl = Math.hypot(hx, hz) || 1e-9;
    const fx = hx / hl, fz = hz / hl;                    // horizontal heading; its right = (-fz, 0, fx)
    this.upY = R[4];
    const upR = -R[1] * fz + R[7] * fx;
    const upV = R[4] * hl - (R[1] * fx + R[7] * fz) * R[3];  // up component in the plane normal to forward
    this.lean = Math.atan2(upR, upV);
    this.pitch = Math.atan2(R[3], hl);
    this.heading = Math.atan2(-fz, fx);
    this.leanRate = this.w[0] * R[0] + this.w[1] * R[3] + this.w[2] * R[6];
    this.pitchRate = this.w[0] * R[2] + this.w[1] * R[5] + this.w[2] * R[8];
    this.yawRate = this.w[1];
    this.forwardSpeed = this.vel[0] * fx + this.vel[2] * fz;
    this.speed = Math.hypot(this.vel[0], this.vel[1], this.vel[2]);
    const rd = this.rider, m = rd.attached ? RIDER.mass : 0, M = B.mChassis + B.mFront + B.mRear + m;
    this.mass = M;
    for (let i = 0; i < 3; i++) {
      this.com[i] = (B.mChassis * this.pos[i] + B.mFront * this.front.axle[i] + B.mRear * this.rear.axle[i] + m * rd.pos[i]) / M;
      this.comVel[i] = (B.mChassis * this.vel[i] + B.mFront * this.front.axleVel[i] + B.mRear * this.rear.axleVel[i] + m * rd.vel[i]) / M;
    }
    this.comLocalZ = m * rd.rel[2] / M;
    this.comHeight = 0.86;
    this.compF = this.fork; this.compR = GEO.L * (Math.sin(this.theta) - GEO.sinExt);
    const nf = this.front.N, nr = this.rear.N, nt = nf + nr;
    if (nt > 1) {
      this.groundMu = (SURFACES[this.front.surf].mu * nf + SURFACES[this.rear.surf].mu * nr) / nt;
      const nx = this.front.n[0] * nf + this.rear.n[0] * nr, nz = this.front.n[2] * nf + this.rear.n[2] * nr;
      const ny = this.front.n[1] * nf + this.rear.n[1] * nr;
      const bank = Math.atan2(-nx * fz + nz * fx, ny);  // > 0: ground tilted so its normal leans right
      this.groundBank = this.groundBank === undefined ? bank : this.groundBank + (bank - this.groundBank) * 0.05;
    } else if (this.groundMu === undefined) { this.groundMu = 0.9; this.groundBank = 0; }
    this.rearSlipAngle = this.rear.contact && this.rear.vx > 3 ? this.rear.alpha : 0;
  }

  get grounded() { return this.front.contact || this.rear.contact; }
  get rpm() { return Math.max(0, (this.crank + this.pitchRateRight()) * RPM); }
  // spin about -right: chassis component of the lateral axis
  pitchRateRight() { return this.w[0] * this.R[2] + this.w[1] * this.R[5] + this.w[2] * this.R[8]; }

  // ---------------------------------------------------------------- driver aids + slow logic, 120 Hz
  control(dt) {
    const inp = this.input, A = this.assist;
    let thr = this.crashed ? 0 : clamp(inp.throttle, 0, 1);
    // bounded driver aids: they only close the throttle or release a brake, never touch the chassis
    if (A.wheelie > 0 && this.rear.contact && !this.front.contact) {
      const danger = this.pitch - this.groundPitch() + this.pitchRate * 0.30;
      // body back = the rider wants the front up, so the aid steps in later; body forward = earlier
      const from = A.wheelieFrom - 0.20 * clamp(inp.riderX, -1, 1);
      thr *= 1 - A.wheelie * smooth(from, from + 0.34, danger);
    }
    if (A.traction > 0 && this.rear.contact) {    // slip normalised by the tyre's peak, forward or sideways
      const kn = Math.max(this.rear.kappa, 0) / SURFACES[this.rear.surf].kp * Math.min(1, Math.abs(this.rear.vx) / 4);
      const an = Math.abs(this.rear.alpha) / SURFACES[this.rear.surf].ap;
      thr *= 1 - A.traction * smooth(1.2, 3, Math.hypot(kn, an));
    }
    this.throttleOut = thr;
    const comb = this.crashed ? 0 : clamp(inp.brake, 0, 1);
    let bf = clamp(comb * B.combinedF + inp.frontBrake, 0, 1), br = clamp(comb * B.combinedR + inp.rearBrake, 0, 1);
    if (this.crashed) { bf = 0; br = 0.3; }
    if (A.leanBrake > 0) {                        // share of the friction circle already used for cornering
      const use = clamp(Math.abs(Math.tan(clamp(this.lean - this.groundBank, -1.2, 1.2))) / this.groundMu, 0, 1);
      const k = 1 - A.leanBrake * (1 - Math.sqrt(1 - use * use)); bf *= k; br *= k;
    }
    if (A.abs > 0 || A.absRear > 0) {
      if (this.front.contact && this.front.vx > 2) bf *= 1 - A.abs * smooth(0.12, 0.28, -this.front.kappa);
      if (this.rear.contact && this.rear.vx > 2) br *= 1 - A.absRear * smooth(0.15, 0.35, -this.rear.kappa);
      if (this.front.contact && !this.rear.contact) bf *= 1 - A.abs * smooth(0.10, 0.45, -(this.pitch - this.groundPitch()));
    }
    this.brakeF = bf * B.brakeF; this.brakeR = br * B.brakeR;
    if (this.rider.attached) this.rider.updateCommand(clamp(inp.riderX, -1, 1), clamp(inp.riderZ, -1, 1), dt);
    const wheelRpm = Math.max(this.rear.contact ? Math.max(this.rear.vx, 0) / B.rear.radius : this.rear.spin, 0) * RPM;
    this.gearbox.logic(this.rpm, wheelRpm, this.crashed ? 0 : clamp(inp.throttle, 0, 1), this.rear.contact && this.airTime === 0, inp.clutch, dt);
    this.airTime = this.grounded ? 0 : this.airTime + dt;
  }
  groundPitch() {
    const w = this.rear.contact ? this.rear : this.front, n = w.n, R = this.R;
    const hl = Math.hypot(R[0], R[6]) || 1;
    return w.contact ? Math.atan2(-(n[0] * R[0] + n[2] * R[6]) / hl, n[1]) : 0;
  }

  // ---------------------------------------------------------------- one inner step
  substep(dt) {
    const { R, w, M, b, front: F, rear: Q, options: O } = this;
    const g = O.gravity ? PHYS.g : 0;
    quatToMat(R, this.q);
    // --- kinematics ---------------------------------------------------------------------
    const cs = Math.cos(this.steer), sn = Math.sin(this.steer), f0 = GEO.f0, sL = GEO.s, o = B.forkOffset;
    set(_l, f0[0] * cs, f0[1] * cs, sn); mulMV(_fs, R, _l);               // steered forward normal
    set(_l, -f0[0] * sn, -f0[1] * sn, cs); mulMV(F.axleR, R, _l);         // front axle, right side
    mulMV(_s, R, sL);                                                     // steering axis (up)
    for (let i = 0; i < 3; i++) _l[i] = GEO.axis0[i] + sL[i] * this.fork;
    mulMV(_rf, R, _l); addS(_rf, _fs, o);
    const ct = Math.cos(this.theta), st = Math.sin(this.theta), L = GEO.L, P = GEO.pivot;
    set(_l, P[0] - L * ct, P[1] + L * st, 0); mulMV(_rr, R, _l);
    set(_l, L * st, L * ct, 0); mulMV(_d, R, _l);                         // d(axle)/d(theta)
    set(_l, L * ct, -L * st, 0); mulMV(_d2, R, _l);
    set(Q.axleR, R[2], R[5], R[8]);
    for (let i = 0; i < 3; i++) { F.axle[i] = this.pos[i] + _rf[i]; Q.axle[i] = this.pos[i] + _rr[i]; }
    // relative and absolute axle velocities
    for (let i = 0; i < 3; i++) { _uf[i] = _s[i] * this.forkV + F.axleR[i] * o * this.steerRate; _ur[i] = _d[i] * this.thetaV; }
    cross(_t, w, _rf); for (let i = 0; i < 3; i++) F.axleVel[i] = this.vel[i] + _t[i] + _uf[i];
    cross(_t, w, _rr); for (let i = 0; i < 3; i++) Q.axleVel[i] = this.vel[i] + _t[i] + _ur[i];
    // angular velocity of the steered assembly
    for (let i = 0; i < 3; i++) _wf[i] = w[i] - _s[i] * this.steerRate;

    // --- generalised forces ----------------------------------------------------------------
    b.fill(0);
    const wa = -dot(w, Q.axleR);                                          // chassis spin about the wheel axis
    const Text_f = this.wheelForces(F, B.front, _wf, _rf, dt), Text_r = this.wheelForces(Q, B.rear, w, _rr, dt);
    // steer DOF receives the tyre moment about the steering axis (mechanical trail, camber moment)
    if (F.contact) b[8] += -dot(_s, _mPerp(F)) + dot(F.F, F.axleR) * o;
    if (F.contact) b[6] += dot(F.F, _s);
    if (Q.contact) b[7] += dot(Q.F, _d);

    // suspension
    const Ff = strutForce(B.suspF, this.fork, this.forkV);
    const xr = L * (st - GEO.sinExt), dx = L * ct;
    const Fr = strutForce(B.suspR, xr, dx * this.thetaV);
    b[6] -= Ff; b[7] -= Fr * dx;
    this.Fsf = Ff; this.Fsr = Fr;

    // --- drivetrain and brakes (internal torques) ------------------------------------------
    const iF = B.front.spinInertia, iR = B.rear.spinInertia;
    const wfa = -dot(_wf, F.axleR);
    let Tbf = clamp(-((F.spin - wfa) * iF / dt + Text_f), -this.brakeF, this.brakeF);
    let Tbr = clamp(-((Q.spin - wa - this.thetaV) * iR / dt + Text_r), -this.brakeR, this.brakeR);
    // chain leverage on the swingarm. The upper run passes chainLineY above the pivot, so the arm of
    // the chain force moved to the axle is r_sprocket - chainLineY at every swingarm angle.
    const kc = (B.chainSprocketR - B.chainLineY) / B.chainSprocketR;
    const ratio = this.gearbox.ratio(), wCrankRel = this.crank - wa;
    let Te = 0, Tc = 0, Tw = 0;
    if (O.engine) {
      // ignition cut while a gear change is synchronising
      Te = this.engine.update(wCrankRel, this.gearbox.cutting ? 0 : this.throttleOut, dt, this.gearbox.cutting);
      this.gearbox.updateClutch(wCrankRel, this.engine.throttle, this.crashed ? 1 : this.input.clutch, dt);
      const slip = wCrankRel - ratio * (Q.spin - wa - kc * this.thetaV);
      this.gearbox.sync(slip);
      Tc = this.gearbox.clutchTorque(slip, Te, Text_r + Tbr, ENGINE.inertia, iR, dt);
      Tw = Tc * ratio * (Tc * wCrankRel > 0 ? 0.92 : 1 / 0.92);
      this.crank += (Te - Tc) / ENGINE.inertia * dt;
    }
    F.spin += (Text_f + Tbf) / iF * dt; Q.spin += (Text_r + Tbr + Tw) / iR * dt;
    F.tb = Tbf; Q.tb = Tbr; this.Tw = Tw;
    b[7] -= Tw * kc; b[7] -= Tbr;                                         // chain pull, caliper on the swingarm
    // reaction on the chassis: minus every internal torque that acted on a spinning part.
    // spin axis a = -axleR, so the reaction is +T * axleR
    for (let i = 0; i < 3; i++) b[3 + i] += Tbf * F.axleR[i] + (Tbr + Tw + (Te - Tc)) * Q.axleR[i];

    // --- gyroscopic torques of the spinning parts: -I spin (w x a) ---------------------------
    cross(_t, _wf, F.axleR);                                              // = -(w x a)
    const hf = iF * F.spin;
    for (let i = 0; i < 3; i++) b[3 + i] += hf * _t[i];
    b[8] -= hf * dot(_s, _t);
    cross(_t, w, Q.axleR);
    const hr = iR * Q.spin + (O.engine ? ENGINE.inertia * this.crank : 0);
    for (let i = 0; i < 3; i++) b[3 + i] += hr * _t[i];

    // --- steering actuator -------------------------------------------------------------------
    let Ts = O.controller ? this.controller.update(this, this.input, this.assist) : 0;
    if (!this.rider.attached) Ts = 0;
    b[8] += Ts - B.steerDamping * this.steerRate;
    const lim = B.steerLimit;
    if (Math.abs(this.steer) > lim) b[8] += -4000 * (this.steer - Math.sign(this.steer) * lim) - 25 * this.steerRate;
    if (this.controller.assist && O.controller) {                         // external, bounded (feet / balance)
      const hl = Math.hypot(R[0], R[6]) || 1;
      b[3] += this.controller.assist * R[0] / hl; b[5] += this.controller.assist * R[6] / hl;
    }

    // --- rider ---------------------------------------------------------------------------------
    const rd = this.rider, rf = rd.computeForce(this);
    if (rd.attached) {
      for (let i = 0; i < 3; i++) { _p[i] = rd.pos[i] - this.pos[i]; b[i] -= rf[i]; }
      cross(_t, _p, rf); b[3] -= _t[0]; b[4] -= _t[1]; b[5] -= _t[2];
    }

    // --- aerodynamics ----------------------------------------------------------------------------
    if (O.drag) {
      const sp = Math.hypot(this.vel[0], this.vel[1], this.vel[2]);
      const c = -0.5 * B.airDensity * B.CdA * sp;
      set(_t, c * this.vel[0], c * this.vel[1], c * this.vel[2]);
      set(_l, B.aeroPoint[0] - B.chassisCoM[0], B.aeroPoint[1] - B.chassisCoM[1], 0); mulMV(_p, R, _l);
      this.addForce(_p, _t);
    }
    this.hardContacts();

    // --- gravity and velocity-dependent terms -----------------------------------------------------
    const mc = B.mChassis, mf = B.mFront, mr = B.mRear;
    b[1] -= g * (mc + mf + mr);
    // bias accelerations: w x (w x r) + 2 w x u + relative centripetal part
    cross(_t, w, _rf); cross(_af, w, _t); cross(_t, w, _uf); addS(_af, _t, 2);
    addS(_af, _fs, -o * this.steerRate * this.steerRate);
    cross(_t, w, _rr); cross(_ar, w, _t); cross(_t, w, _ur); addS(_ar, _t, 2);
    addS(_ar, _d2, this.thetaV * this.thetaV);
    for (let i = 0; i < 3; i++) { _ff[i] = -mf * _af[i]; _fr[i] = -mr * _ar[i]; b[i] += _ff[i] + _fr[i]; }
    _ff[1] -= mf * g; _fr[1] -= mr * g;
    cross(_t, _rf, _ff); for (let i = 0; i < 3; i++) b[3 + i] += _t[i];
    cross(_t, _rr, _fr); for (let i = 0; i < 3; i++) b[3 + i] += _t[i];
    b[6] += dot(_s, _ff); b[7] += dot(_d, _fr); b[8] += o * dot(F.axleR, _ff);
    const Is = B.steerInertia;
    cross(_t, w, _s); for (let i = 0; i < 3; i++) b[3 + i] += Is * this.steerRate * _t[i];

    // --- mass matrix ----------------------------------------------------------------------------------
    const rI = rd.attached ? RIDER.inertia : _zeroI;
    const Ix = B.inertia.roll + rI.roll, Iy = B.inertia.yaw + rI.yaw, Iz = B.inertia.pitch + rI.pitch;
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
      I3[i * 3 + j] = Ix * R[i * 3] * R[j * 3] + Iy * R[i * 3 + 1] * R[j * 3 + 1] + Iz * R[i * 3 + 2] * R[j * 3 + 2];
    }
    mulMV(_t, I3, w); cross(_p, w, _t); b[3] -= _p[0]; b[4] -= _p[1]; b[5] -= _p[2];
    M.fill(0);
    const mt = mc + mf + mr;
    M[0] = M[10] = M[20] = mt;
    const rf2 = dot(_rf, _rf), rr2 = dot(_rr, _rr);
    for (let i = 0; i < 3; i++) {
      for (let j = 0; j < 3; j++) {
        const e = i === j ? 1 : 0;
        M[(3 + i) * N + 3 + j] = I3[i * 3 + j] + mf * (rf2 * e - _rf[i] * _rf[j]) + mr * (rr2 * e - _rr[i] * _rr[j]);
      }
      _p[i] = mf * _rf[i] + mr * _rr[i];
    }
    // lower triangle only (Cholesky reads nothing else): rows w, columns v = sum m [r]x
    M[3 * N + 1] = -_p[2]; M[3 * N + 2] = _p[1]; M[4 * N] = _p[2]; M[4 * N + 2] = -_p[0]; M[5 * N] = -_p[1]; M[5 * N + 1] = _p[0];
    cross(_t, _rf, _s); for (let i = 0; i < 3; i++) { M[6 * N + i] = mf * _s[i]; M[6 * N + 3 + i] = mf * _t[i]; }
    M[6 * N + 6] = mf;
    cross(_t, _rr, _d); for (let i = 0; i < 3; i++) { M[7 * N + i] = mr * _d[i]; M[7 * N + 3 + i] = mr * _t[i]; }
    M[7 * N + 7] = mr * L * L;
    cross(_t, _rf, F.axleR);
    for (let i = 0; i < 3; i++) { M[8 * N + i] = mf * o * F.axleR[i]; M[8 * N + 3 + i] = mf * o * _t[i] - Is * _s[i]; }
    M[8 * N + 8] = mf * o * o + Is;

    solveSPD(M, b, N);

    // --- semi-implicit Euler ------------------------------------------------------------------------------
    for (let i = 0; i < 3; i++) { this.vel[i] += b[i] * dt; w[i] += b[3 + i] * dt; }
    this.forkV += b[6] * dt; this.thetaV += b[7] * dt; this.steerRate += b[8] * dt;
    if (rd.attached) {
      for (let i = 0; i < 3; i++) { rd.vel[i] += rf[i] / RIDER.mass * dt; }
      rd.vel[1] -= g * dt;
      for (let i = 0; i < 3; i++) rd.pos[i] += rd.vel[i] * dt;
    }
    for (let i = 0; i < 3; i++) this.pos[i] += this.vel[i] * dt;
    this.fork += this.forkV * dt; this.theta += this.thetaV * dt; this.steer += this.steerRate * dt;
    integrateQuat(this.q, w, dt);
    this.derive();
  }

  addForce(r, f) {
    const b = this.b; b[0] += f[0]; b[1] += f[1]; b[2] += f[2];
    cross(_t2, r, f); b[3] += _t2[0]; b[4] += _t2[1]; b[5] += _t2[2];
  }

  /**
   * Contact + tyre for one wheel. Adds the force to the chassis equations and returns the ground
   * torque about the spin axis. `wc` = angular velocity of the part carrying the axle.
   */
  wheelForces(W, C, wc, r, dt) {
    if (!wheelContact(this.terrain, W.axle, W.axleR, C, _out)) {
      if (W.contact) { W.contact = false; W.N = W.pen = W.Fx = W.Fy = W.kappa = W.alpha = W.rho = 0; W.ux = W.uy = 0; W.F.fill(0); W.slipV = 0; }
      return 0;
    }
    const n = _out.n, rho = _out.rho;
    copy(W.n, n); copy(W.rhoV, rho); W.surf = _out.surf; W.pen = _out.pen;
    cross(W.t, n, W.axleR); normalize(W.t); cross(W.sv, W.t, n);
    // carrier velocity at the contact without the component about the spin axis
    const c = dot(wc, W.axleR);
    for (let i = 0; i < 3; i++) _p[i] = wc[i] - c * W.axleR[i];
    cross(_t, _p, rho); for (let i = 0; i < 3; i++) _p[i] = W.axleVel[i] + _t[i];
    const vn = dot(_p, n), vx = dot(_p, W.t), vy = dot(_p, W.sv);
    // spin contribution a x rho, a = -axleR
    cross(_t, rho, W.axleR);
    const reff = -dot(_t, W.t), vsx = vx - W.spin * reff;
    const pen = W.pen;
    let Nf = C.kRadial * pen * (1 + 6 * Math.max(0, pen - 0.02) / 0.03) - C.cRadial * vn * Math.min(1, pen / 0.004) * (damping.enabled ? 1 : 0);
    if (Nf < 0) Nf = 0;
    W.camber = -Math.asin(clamp(dot(W.axleR, n), -1, 1));
    const S = SURFACES[W.surf];
    if (O_friction.on) tireForce(W, Nf, vx, vsx, vy, W.camber, S, dt); else { W.Fx = W.Fy = 0; }
    if (!W.contact) this.landing = Math.max(this.landing, -vn);
    W.contact = true; W.N = Nf; W.vx = vx; W.slipV = Math.hypot(vsx, vy);
    for (let i = 0; i < 3; i++) { W.F[i] = n[i] * Nf + W.t[i] * W.Fx + W.sv[i] * W.Fy; W.point[i] = W.axle[i] + rho[i]; }
    // axle force on the chassis, plus the part of the moment the bearing can transmit
    cross(_m, rho, W.F);
    const am = dot(_m, W.axleR);                      // component about the axle goes to the spin
    addS(_m, W.axleR, -am);
    copy(W === this.front ? _mF : _mR, _m);
    this.addForce(r, W.F);
    this.b[3] += _m[0]; this.b[4] += _m[1]; this.b[5] += _m[2];
    let T = -am;                                      // about a = -axleR
    if (this.options.rolling) T -= S.crr * Nf * C.radius * Math.tanh(W.spin / 0.8);
    return T;
  }

  /** Frame, bars, pegs and rider body against the ground: penalty normal force + Coulomb friction. */
  hardContacts() {
    const { R, w, terrain } = this;
    this.sideContact = false; this.skidForce = 0; this.hardForce = 0; this.riderContact = 0; this.riderHit = 0;
    const low = terrain.height(this.pos[0], this.pos[2]);
    if (this.pos[1] - low > 2.8) return;
    for (const h of this.shapes) {
      mulMV(_p, R, h.l);
      const x = this.pos[0] + _p[0], y = this.pos[1] + _p[1], z = this.pos[2] + _p[2];
      set(h.w, x, y, z); h.f = 0;
      const gy = terrain.height(x, z);
      if (y - h.r > gy + 0.02) continue;
      terrain.normal(x, z, _n);
      const pen = (gy - y) * _n[1] + h.r;
      if (pen <= 0) continue;
      addS(_p, _n, -(h.r - pen));
      cross(_t, w, _p);
      const vx = this.vel[0] + _t[0], vy = this.vel[1] + _t[1], vz = this.vel[2] + _t[2];
      const vn = vx * _n[0] + vy * _n[1] + vz * _n[2];
      const f = Math.max(0, B.hardK * pen * (1 + pen * 15) - B.hardC * vn);
      const tx = vx - vn * _n[0], ty = vy - vn * _n[1], tz = vz - vn * _n[2], vt = Math.hypot(tx, ty, tz);
      const k = -B.hardMu * f / Math.max(vt, 0.25);
      set(_f, _n[0] * f + tx * k, _n[1] * f + ty * k, _n[2] * f + tz * k);
      this.addForce(_p, _f);
      h.f = f; this.hardForce += f;
      if (h.side) this.sideContact = true; else this.skidForce = Math.max(this.skidForce, f);
    }
    if (!this.rider.attached) return;
    const rd = this.rider;
    for (let i = 0; i < this.riderShapes.length; i++) {
      const s = this.riderShapes[i];
      mulMV(_p, R, s.l);
      const x = rd.pos[0] + _p[0], y = rd.pos[1] + _p[1], z = rd.pos[2] + _p[2];
      set(s.w, x, y, z);
      const pen = terrain.height(x, z) - (y - s.r);
      if (pen <= 0) continue;
      const v = Math.hypot(rd.vel[0], rd.vel[1], rd.vel[2]);
      this.riderContact = i === 0 ? 2 : Math.max(this.riderContact, 1);
      this.riderHit = Math.max(this.riderHit, v);
      // the body only gets pushed up here, the crash logic takes over within a few steps
      rd.force[1] += clamp(30e3 * pen - 900 * rd.vel[1], 0, 9000);
    }
  }
}

// switches for the validation tests
export const O_friction = { on: true };

const _zeroI = { roll: 0, yaw: 0, pitch: 0 };
const _l = V(), _fs = V(), _s = V(), _rf = V(), _rr = V(), _d = V(), _d2 = V(), _uf = V(), _ur = V(), _t = V(), _t2 = V(), _wf = V();
const _p = V(), _af = V(), _ar = V(), _ff = V(), _fr = V(), _m = V(), _mF = V(), _mR = V(), _n = V(), _f = V(), I3 = new Float64Array(9);
const _out = { pen: 0, n: V(), rho: V(), surf: 0 };
const _mPerp = () => _mF;
