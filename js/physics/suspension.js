// Spring-damper strut. x = compression [m] (0 = fully extended), v = compression speed.
// Returns the force that pushes the wheel away from the chassis (extension positive).
export const damping = { enabled: true };   // switched off only by the energy test

export function springForce(s, x) {
  let f = s.preload + s.k1 * x + s.k2 * x * Math.abs(x);
  const b = x - (s.travel - s.bumpZone);
  if (b > 0) f += s.kBump * b * b;            // progressive bump stop
  if (x < 0) f += s.kTop * x - s.preload * Math.min(1, -x / 0.004); // top-out: the strut pulls back
  return f;
}

export function springEnergy(s, x) {
  let e = s.preload * x + s.k1 * x * x / 2 + s.k2 * Math.abs(x) * x * x / 3;
  const b = x - (s.travel - s.bumpZone);
  if (b > 0) e += s.kBump * b * b * b / 3;
  if (x < 0) {
    e += s.kTop * x * x / 2;
    e += x > -0.004 ? s.preload * x * x / 0.008 : -s.preload * (x + 0.002);
  }
  return e;
}

export function damperForce(s, x, v) {
  if (!damping.enabled) return 0;
  const c = v > 0 ? s.cComp : s.cReb, a = Math.abs(v);
  // digressive: full slope up to the knee, reduced slope beyond it
  let f = (a < s.vKnee ? c * a : c * (s.vKnee + (a - s.vKnee) * s.highSpeed)) * Math.sign(v);
  const b = x - (s.travel - s.bumpZone);
  if (b > 0) f += s.cBump * v * Math.min(1, b / s.bumpZone);
  if (x < 0) f += s.cTop * v * Math.min(1, -x / 0.01);
  return f;                                   // always the sign of v, so it only dissipates
}

export function strutForce(s, x, v) {
  const f = springForce(s, x) + damperForce(s, x, v);
  // oil can hold the wheel back, but only top-out may turn into a net pull beyond the damper itself
  return f;
}
