import { RIDER as C, BIKE } from '../config.js';
import { V, clamp, mulMV, mulMTV, copy } from './math.js';

const rel = V(), rv = V(), tmp = V(), Fl = V();

/**
 * The rider is a separate 75 kg mass with its own position and velocity in the WORLD frame.
 * Legs and arms are a force-limited spring-damper towards a commanded posture. The force acts on the
 * rider and, reversed and at the same point, on the chassis, so moving the body can never create net
 * linear or angular momentum. No pitch or roll torque is ever applied "because the stick moved".
 */
export class Rider {
  constructor() {
    this.pos = V(); this.vel = V(); this.force = V(); this.rel = V(); this.relVel = V();
    this.cmd = V(); this.cmdVel = V();           // smoothed posture target, chassis-local
    this.stand = 0; this.standing = false; this.attached = true; this.overload = 0;
  }
  target(lx, lz, out) {                          // commanded posture for stick input -1..1
    const s = this.standing ? 1 : 0, a = C.seated, b = C.standing;
    out[0] = (s ? b[0] : a[0]) - BIKE.chassisCoM[0] + lx * C.rangeX;
    out[1] = (s ? b[1] : a[1]) - BIKE.chassisCoM[1] - (s ? 0.10 : 0.03) * lx * lx;  // crouch at the extremes
    out[2] = lz * C.rangeZ;
    return out;
  }
  place(chassis) {                               // put the body in posture with no relative motion
    this.target(0, 0, this.cmd); this.cmdVel.fill(0);
    copy(this.rel, this.cmd); this.relVel.fill(0);
    mulMV(tmp, chassis.R, this.cmd);
    for (let i = 0; i < 3; i++) this.pos[i] = chassis.pos[i] + tmp[i];
    this.attached = true; this.overload = 0; this.stand = this.standing ? 1 : 0;
  }
  /** Move the posture target like a body would: limited acceleration and speed (per outer step). */
  updateCommand(lx, lz, dt) {
    this.target(lx, lz, tmp);
    for (let i = 0; i < 3; i++) {
      const e = tmp[i] - this.cmd[i];
      const vWant = clamp(e * 14, -1, 1) * Math.min(C.maxSpeed, Math.sqrt(2 * C.maxAccel * 0.8 * Math.abs(e)));
      this.cmdVel[i] += clamp(vWant - this.cmdVel[i], -C.maxAccel * dt, C.maxAccel * dt);
      this.cmd[i] += this.cmdVel[i] * dt;
    }
    this.stand += clamp((this.standing ? 1 : 0) - this.stand, -dt * 4, dt * 4);
  }
  /** World force on the rider from the bike. */
  computeForce(ch) {
    const f = this.force;
    if (!this.attached) { f.fill(0); return f; }
    for (let i = 0; i < 3; i++) tmp[i] = this.pos[i] - ch.pos[i];
    mulMTV(rel, ch.R, tmp);
    const w = ch.w;
    rv[0] = this.vel[0] - ch.vel[0] - (w[1] * tmp[2] - w[2] * tmp[1]);
    rv[1] = this.vel[1] - ch.vel[1] - (w[2] * tmp[0] - w[0] * tmp[2]);
    rv[2] = this.vel[2] - ch.vel[2] - (w[0] * tmp[1] - w[1] * tmp[0]);
    mulMTV(this.relVel, ch.R, rv); copy(this.rel, rel);
    const s = this.stand;
    let over = 0;
    for (let i = 0; i < 3; i++) {
      const k = C.kSeated[i] + (C.kStanding[i] - C.kSeated[i]) * s;
      const c = C.cSeated[i] + (C.cStanding[i] - C.cSeated[i]) * s;
      const e = rel[i] - this.cmd[i];
      let F = clamp(-k * e - c * (this.relVel[i] - this.cmdVel[i]), -C.maxForce[i], C.maxForce[i]);
      const lo = i === 1 ? -(C.stopDown * (0.35 + 0.65 * s)) : i === 0 ? -C.stopX : -C.stopZ;
      const hi = i === 1 ? C.stopUp : i === 0 ? C.stopX : C.stopZ;
      const b = e < lo ? e - lo : e > hi ? e - hi : 0;
      if (b !== 0) {                             // tank, seat, bars: stiff but dissipative
        const Fs = -C.kStop * b - C.cStop * this.relVel[i];
        if (Fs * b < 0) F += Fs;
      }
      over = Math.max(over, Math.abs(e) / C.throwDistance);
      Fl[i] = F;
    }
    this.overload = over;
    mulMV(f, ch.R, Fl);
    return f;
  }
}
