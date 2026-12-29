// Independent bookkeeping of momentum and energy, written directly from the body list
// (it does not reuse the equations of motion in motorcycle.js).
import { BIKE as B, RIDER, PHYS, ENGINE } from '../js/config.js';
import { GEO } from '../js/physics/motorcycle.js';
import { V, cross, mulMV, dot, quatToMat } from '../js/physics/math.js';
import { springEnergy } from '../js/physics/suspension.js';

/** Recompute axle positions/velocities from the generalised state (no half-step lag). */
export function bodies(b) {
  const R = quatToMat(new Float64Array(9), b.q), out = [];
  const add = (m, l, lv) => {
    const r = mulMV(V(), R, l), u = mulMV(V(), R, lv), wr = cross(V(), b.w, r);
    out.push({ m, x: [0, 1, 2].map((i) => b.pos[i] + r[i]), v: [0, 1, 2].map((i) => b.vel[i] + wr[i] + u[i]) });
  };
  add(B.mChassis, [0, 0, 0], [0, 0, 0]);
  const c = Math.cos(b.steer), s = Math.sin(b.steer), o = B.forkOffset, f = GEO.f0, S = GEO.s;
  const fs = [f[0] * c, f[1] * c, s], ar = [-f[0] * s, -f[1] * s, c];
  add(B.mFront, [0, 1, 2].map((i) => GEO.axis0[i] + S[i] * b.fork + o * fs[i]), [0, 1, 2].map((i) => S[i] * b.forkV + o * ar[i] * b.steerRate));
  const ct = Math.cos(b.theta), st = Math.sin(b.theta), L = GEO.L;
  add(B.mRear, [GEO.pivot[0] - L * ct, GEO.pivot[1] + L * st, 0], [L * st * b.thetaV, L * ct * b.thetaV, 0]);
  if (b.rider.attached) out.push({ m: RIDER.mass, x: [...b.rider.pos], v: [...b.rider.vel] });
  return { list: out, R, axF: mulMV(V(), R, ar), axR: [R[2], R[5], R[8]], s: mulMV(V(), R, S) };
}

export function system(b) {
  const { list, R, axF, axR, s } = bodies(b);
  let M = 0; const c = [0, 0, 0], v = [0, 0, 0];
  for (const k of list) { M += k.m; for (let i = 0; i < 3; i++) { c[i] += k.m * k.x[i]; v[i] += k.m * k.v[i]; } }
  for (let i = 0; i < 3; i++) { c[i] /= M; v[i] /= M; }
  const L = [0, 0, 0], t = V(); let E = 0;
  for (const k of list) {
    cross(t, k.x.map((q, i) => q - c[i]), k.v.map((q) => q));
    for (let i = 0; i < 3; i++) L[i] += k.m * t[i];
    E += k.m * (dot(k.v, k.v) / 2 + PHYS.g * k.x[1]);
  }
  const rI = b.rider.attached ? RIDER.inertia : { roll: 0, yaw: 0, pitch: 0 };
  const I = [B.inertia.roll + rI.roll, B.inertia.yaw + rI.yaw, B.inertia.pitch + rI.pitch], Is = B.steerInertia;
  for (let a = 0; a < 3; a++) {
    const ax = [R[a], R[3 + a], R[6 + a]], wa = dot(ax, b.w);
    E += I[a] * wa * wa / 2;
    for (let i = 0; i < 3; i++) L[i] += I[a] * wa * ax[i];
  }
  const ws = dot(b.w, s), sd = b.steerRate;
  E += Is * (sd * sd / 2 - ws * sd);
  const hf = B.front.spinInertia * b.front.spin, hr = B.rear.spinInertia * b.rear.spin + (b.options.engine ? ENGINE.inertia * b.crank : 0);
  for (let i = 0; i < 3; i++) L[i] += -Is * sd * s[i] - hf * axF[i] - hr * axR[i];
  E += B.front.spinInertia * b.front.spin ** 2 / 2 + B.rear.spinInertia * b.rear.spin ** 2 / 2;
  // potential energy of struts, tyres and the rider's spring
  E += springEnergy(B.suspF, b.fork) + springEnergy(B.suspR, GEO.L * (Math.sin(b.theta) - GEO.sinExt));
  if (b.rider.attached) {
    const d = V(), r = V(); for (let i = 0; i < 3; i++) d[i] = b.rider.pos[i] - b.pos[i];
    for (let a = 0; a < 3; a++) r[a] = R[a] * d[0] + R[3 + a] * d[1] + R[6 + a] * d[2];
    for (let a = 0; a < 3; a++) E += RIDER.kSeated[a] * (r[a] - b.rider.cmd[a]) ** 2 / 2;
  }
  return { M, com: c, vel: v, L, E };
}
/** Radial tyre energy for the penalty law used in motorcycle.js: k p (1 + 200 max(0, p - 0.02)) */
export function tyreEnergy(k, p) {
  const q = Math.max(0, p - 0.02);
  return k * (p * p / 2 + 200 * (q * q * q / 3 + 0.02 * q * q / 2));
}
