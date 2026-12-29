import { V, dot, normalize, cross, set } from './math.js';

const e0 = V(), e1 = V(), n = V(), p = V();
const ANG = [-1.15, -0.75, -0.38, 0, 0.38, 0.75, 1.15];
const C = ANG.map(Math.cos), S = ANG.map(Math.sin), DEP = new Float64Array(7);

/**
 * Swept-circle wheel contact against the height field. The wheel is a disc of radius
 * (radius - tube) with a round tread of radius `tube`. Seven points around the part of the rim that
 * faces the ground are tested, so a steep ramp face is felt by the front of the tyre and not by a
 * single vertical ray. The deepest one is refined twice on the surface normal.
 * out: { pen, n, rho (axle -> contact point), surf }
 */
export function wheelContact(terrain, c, axleR, wheel, out) {
  const Rd = wheel.radius - wheel.tube;
  out.pen = 0;
  const h0 = terrain.height(c[0], c[2]);
  if (c[1] - h0 > wheel.radius * 2.2) return false;
  terrain.normal(c[0], c[2], n);
  const na = dot(n, axleR);
  set(e0, -(n[0] - na * axleR[0]), -(n[1] - na * axleR[1]), -(n[2] - na * axleR[2]));
  if (dot(e0, e0) < 1e-6) return false;   // wheel flat on its side: the hard points take over
  normalize(e0); cross(e1, axleR, e0);
  let best = -1, bi = 0;
  for (let i = 0; i < 7; i++) {
    const x = c[0] + Rd * (C[i] * e0[0] + S[i] * e1[0]);
    const y = c[1] + Rd * (C[i] * e0[1] + S[i] * e1[1]);
    const z = c[2] + Rd * (C[i] * e0[2] + S[i] * e1[2]);
    const d = (terrain.height(x, z) - y) * n[1] + wheel.tube;
    DEP[i] = d;
    if (i === 0 || d > best) { best = d; bi = i; }
  }
  let ang = ANG[bi];
  if (bi > 0 && bi < 6) {                 // parabola through the three deepest samples
    const a = DEP[bi - 1], b = DEP[bi], q = DEP[bi + 1], den = a - 2 * b + q;
    if (den < -1e-9) ang += 0.5 * (a - q) / den * 0.38;
  }
  let pen = 0;
  for (let it = 0; it < 2; it++) {
    const cs = Math.cos(ang), sn = Math.sin(ang);
    p[0] = c[0] + Rd * (cs * e0[0] + sn * e1[0]);
    p[1] = c[1] + Rd * (cs * e0[1] + sn * e1[1]);
    p[2] = c[2] + Rd * (cs * e0[2] + sn * e1[2]);
    const h = terrain.normal(p[0], p[2], n);
    pen = (h - p[1]) * n[1] + wheel.tube;
    if (it === 0) {                       // Newton-like step: the deepest point faces -n
      const a2 = Math.atan2(-dot(n, e1), -dot(n, e0));
      ang += Math.max(-0.3, Math.min(0.3, (a2 - ang) * 0.7));
    }
  }
  if (pen <= 0) return false;
  out.pen = pen;
  out.n[0] = n[0]; out.n[1] = n[1]; out.n[2] = n[2];
  const d = wheel.tube - pen;
  for (let i = 0; i < 3; i++) out.rho[i] = p[i] - c[i] - n[i] * d;
  out.surf = terrain.surface(p[0], p[2]);
  return true;
}
