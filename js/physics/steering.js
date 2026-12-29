import { STEERING as S, BIKE, PHYS, RIDER } from '../config.js';
import { clamp, lerp, smooth } from './math.js';

/**
 * Virtual rider for steering and balance. It only reads the bike state and returns
 *   - a torque on the handlebar (limited by arm strength), and
 *   - a small, bounded roll torque standing in for feet and upper-body balance.
 * To lean right the lean error first turns the bars LEFT: countersteering comes out of the
 * roll equation   (I/mh) phi'' = g tan(phi) - a_lat   that the controller inverts.
 */
export class SteeringController {
  constructor() { this.reset(); }
  reset() { this.torque = 0; this.assist = 0; this.target = 0; this.leanTarget = 0; this.held = 0; }

  update(b, input, A) {
    const steer = clamp(input.steer, -1, 1);
    const v = b.forwardSpeed, av = Math.abs(v);
    const grounded = b.front.contact || b.rear.contact;
    let want;
    this.assist = 0;
    if (!grounded || b.crashed) {
      want = steer * S.airAngle;            // in the air the bars are just bars
      this.leanTarget = 0;
    } else {
      const fast = smooth(S.lowSpeed, S.highSpeed, av);
      // lean of the line contact -> combined CoM: chassis lean plus the lateral body offset
      const riderAng = Math.atan2(b.comLocalZ, b.comHeight);
      const lean = b.lean + riderAng;
      // lean request; the limit follows the grip and the banking the tyres are standing on
      let maxLean = A.leanMax * Math.PI / 180;
      let req = steer * maxLean;
      if (A.gripLimit > 0 && b.groundMu > 0) {
        const lim = Math.atan(b.groundMu * A.gripLimit);
        req = clamp(req, Math.min(0, -lim + b.groundBank), Math.max(0, lim + b.groundBank));
      }
      // no more lean than the tightest turn possible at this speed can hold
      const kin = Math.atan(v * v * Math.tan(S.directAngle) / (BIKE.wheelbase * PHYS.g));
      req = clamp(req, -kin, kin);
      req += riderAng * S.riderLean;
      this.leanTarget = req;
      const err = lean - req;
      // lateral acceleration that produces the wanted roll acceleration
      const g = PHYS.g, reach = 0.98;
      let alat = g * Math.tan(clamp(lean, -1.1, 1.1)) + reach * (A.kp * err + A.kd * b.leanRate);
      const aMax = g * (0.95 * Math.max(0.5, b.groundMu) + Math.abs(Math.sin(b.groundBank)) + 0.25);
      alat = clamp(alat, -aMax, aMax);
      const L = BIKE.wheelbase;
      const v2 = Math.max(v * v, 3);
      let lc = Math.atan(L * alat / v2) * Math.cos(b.lean) / Math.cos(BIKE.rake);
      // slide: point the front wheel where the bike is actually going
      lc -= clamp(b.rearSlipAngle - 0.10 * Math.sign(b.rearSlipAngle) * Math.min(1, Math.abs(b.rearSlipAngle) / 0.1), -0.6, 0.6)
        * A.slide;
      // low speed: direct steering, the feet keep the bike up
      const direct = steer * S.directAngle / (1 + av * 0.12) + 0.6 * err * smooth(0.5, 2, av);
      want = lerp(direct, lc, fast);
      if (v < -0.2) want = steer * S.directAngle * 0.6;

      const slow = 1 - smooth(1.5, 7, av);
      const lim = lerp(A.balanceFast, A.balance, slow) * (b.crashed ? 0 : 1);
      const lowReq = req;
      if (Math.abs(b.lean) < S.fallAngle && b.upY > 0.2) {
        // at speed the help only catches disturbances: a lasting error is washed out, so a steady
        // corner is held by the tyres alone and never by this torque (Beginner keeps it: steadyHold)
        const raw = lean - lowReq;
        this.held += (raw - this.held) * Math.min(1, PHYS.step / PHYS.substeps / 0.6);
        const e = raw - this.held * (1 - slow) * (1 - A.steadyHold);
        const load = clamp((b.front.N + b.rear.N) / 900, 0, 1);
        this.assist = clamp(-1500 * e - 330 * b.leanRate, -lim, lim) * load;
      }
    }
    const max = BIKE.steerLimit * 0.95;
    this.target = clamp(want, -max, max);
    this.torque = clamp(S.armStiffness * (this.target - b.steer) - S.armDamping * b.steerRate, -S.armTorque, S.armTorque);
    return this.torque;
  }
}
