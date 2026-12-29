import { PHYS, CRASH, BIKE, RIDER } from '../config.js';
import { Motorcycle } from './motorcycle.js';
import { Ragdoll } from './ragdoll.js';
import { clamp } from './math.js';

export class FlatTerrain {
  constructor(surf = 0, slopeX = 0, y = 0) { this.surf = surf; this.k = slopeX; this.y = y; }
  height(x) { return this.y + this.k * x; }
  normal(x, z, n) { const l = 1 / Math.hypot(1, this.k); n[0] = -this.k * l; n[1] = l; n[2] = 0; return this.height(x); }
  surface() { return this.surf; }
}

// interpolated render state: pos3 q4 fork theta steer spinF spinR rider3 stand com3 + ragdoll33
const SNAP = 20 + 33;

/** Owns the fixed-step loop, crash detection and the interpolated state. No rendering, no DOM. */
export class PhysicsWorld {
  constructor(terrain) {
    this.terrain = terrain;
    this.bike = new Motorcycle(terrain);
    this.ragdoll = new Ragdoll();
    this.prev = new Float64Array(SNAP); this.curr = new Float64Array(SNAP); this.view = new Float64Array(SNAP);
    this.acc = 0; this.time = 0; this.steps = 0; this.dropped = 0;
    this.wheelAngle = [0, 0];
    this.events = [];                 // drained by the game: landing, crash, bottom, shift
    this.onStep = null;               // hook called after each fixed step (telemetry, lap timing)
    this.t = { side: 0, body: 0, inv: 0, crash: 0 };
    this.lastGear = 1; this.maxAir = 0; this.crashReason = '';
  }
  spawn(x, z, heading, speed = 0) {
    this.bike.spawn(x, z, heading, speed);
    this.ragdoll.active = false; this.t.side = this.t.body = this.t.inv = this.t.crash = 0;
    this.lastGear = this.bike.gearbox.gear; this.bike.landing = 0; this.maxAir = 0; this.settle = 0.4;
    this.snapshot(this.curr); this.prev.set(this.curr); this.view.set(this.curr); this.acc = 0;
  }
  /** Advance by a rendered frame. Physics runs in fixed steps, the remainder is interpolated. */
  update(frameDt, timeScale = 1) {
    this.acc += clamp(frameDt, 0, 0.1) * timeScale;
    let n = 0;
    while (this.acc >= PHYS.step - 1e-9) {
      if (n++ >= PHYS.maxCatchUp) { this.dropped += this.acc; this.acc = 0; break; }
      this.acc -= PHYS.step;
      this.step();
    }
    const a = clamp(this.acc / PHYS.step, 0, 1), { prev, curr, view } = this;
    for (let i = 0; i < SNAP; i++) view[i] = prev[i] + (curr[i] - prev[i]) * a;
    let d = 0;                                   // shortest arc, then normalise
    for (let i = 3; i < 7; i++) d += prev[i] * curr[i];
    const s = d < 0 ? -1 : 1; let l = 0;
    for (let i = 3; i < 7; i++) { view[i] = prev[i] * (1 - a) + curr[i] * a * s; l += view[i] * view[i]; }
    l = 1 / Math.sqrt(l); for (let i = 3; i < 7; i++) view[i] *= l;
    return n;
  }
  step() {
    const b = this.bike, dt = PHYS.step, h = dt / PHYS.substeps;
    this.prev.set(this.curr);
    const air = b.airTime;
    b.control(dt);
    let skid = 0;
    for (let i = 0; i < PHYS.substeps; i++) {
      b.substep(h);
      if (b.skidForce > skid) skid = b.skidForce;
      this.wheelAngle[0] += b.front.spin * h; this.wheelAngle[1] += b.rear.spin * h;
    }
    if (this.ragdoll.active) this.ragdoll.step(this.terrain, dt);
    if (!this.finite()) { this.events.push({ type: 'nan' }); this.bad = true; return; }
    this.time += dt; this.steps++;
    this.maxAir = Math.max(this.maxAir, b.airTime);
    if (b.landing > 1.2 && b.grounded) this.events.push({ type: 'landing', v: b.landing, air });
    b.landing = 0;
    if (skid > 4000) this.events.push({ type: 'bottom', f: skid });
    if (b.gearbox.gear !== this.lastGear) { this.lastGear = b.gearbox.gear; this.events.push({ type: 'shift' }); }
    this.crashLogic(dt, skid);
    this.snapshot(this.curr);
    if (this.onStep) this.onStep(this, dt);
  }
  finite() {
    const b = this.bike;
    const s = b.pos[0] + b.pos[1] + b.pos[2] + b.vel[0] + b.vel[1] + b.vel[2] + b.w[0] + b.w[1] + b.w[2] + b.q[0] + b.q[3] + b.fork + b.theta + b.steer +
      b.front.spin + b.rear.spin + b.crank + b.rider.pos[0] + b.rider.pos[1] + b.rider.vel[1];
    return Number.isFinite(s) && b.speed < 200;
  }
  crashLogic(dt, skid) {
    const b = this.bike, t = this.t;
    if (b.crashed) { t.crash += dt; return; }
    if (this.settle > 0) { this.settle -= dt; return; }
    // 1. rider touches the ground: at once for a hard head hit, after a moment for the body
    t.body = b.riderContact ? t.body + dt : 0;
    if ((b.riderContact === 2 && b.riderHit > CRASH.headImpact) || t.body > CRASH.bodyTime) return this.crash('rider down');
    // 2. bars, pegs or fender on the ground with a large lean
    const lying = Math.abs(b.lean) > CRASH.leanGround || b.upY < 0.35;   // on its side or looped out
    t.side = b.sideContact && lying ? t.side + dt : Math.max(0, t.side - dt);
    if (t.side > CRASH.leanTime) return this.crash(b.upY < 0.35 && Math.abs(b.pitch) > 0.9 ? (b.pitch > 0 ? 'looped out' : 'over the bars') : 'low side');
    // 3. severe hit on the frame, 4. body torn off the bike
    if (skid > CRASH.chassisImpact) return this.crash('heavy impact');
    if (b.rider.overload > 1) return this.crash('thrown off');
    // 5. upside down while something touches the ground (airborne attitude alone never counts)
    t.inv = b.upY < -0.1 && b.hardForce > 0 ? t.inv + dt : 0;
    if (t.inv > CRASH.invertedTime) this.crash('upside down');
  }
  crash(reason) {
    const b = this.bike;
    this.ragdoll.start(b, PHYS.step);
    b.crashed = true; b.rider.attached = false; b.engine.dead = true; this.t.crash = 0; this.crashReason = reason;
    this.events.push({ type: 'crash', v: b.speed, reason });
  }
  snapshot(a) {
    const b = this.bike;
    a.set(b.pos, 0); a.set(b.q, 3); a[7] = b.fork; a[8] = b.theta; a[9] = b.steer; a[10] = this.wheelAngle[0]; a[11] = this.wheelAngle[1];
    a.set(b.rider.rel, 12); a[15] = b.rider.stand; a.set(b.com, 16); a[19] = b.rider.cmd[2];
    if (this.ragdoll.active) a.set(this.ragdoll.p, 20);
  }
}
export { BIKE, RIDER, PHYS };
