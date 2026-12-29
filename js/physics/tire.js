import { TIRE } from '../config.js';

/**
 * Off-road tyre, transient combined slip.
 * The carcass deflection (ux, uy) follows a first-order relaxation, which removes the 0/0 of
 * slip ratios at standstill, gives static friction, and turns into kappa / tan(alpha) at speed:
 *     du/dt = -Vs - |Vx| u / sigma        kappa' = ux / sigmaX    alpha' = uy / sigmaY
 * Force direction and size come from the slip normalised by its peak value (friction ellipse).
 * st: { ux, uy, Fx, Fy, kappa, alpha, rho }
 */
export function tireForce(st, N, vx, vsx, vsy, camber, surf, dt) {
  if (N <= 0) { st.ux = st.uy = st.Fx = st.Fy = st.kappa = st.alpha = st.rho = 0; return; }
  const T = TIRE, sp = Math.abs(vx);
  st.ux = (st.ux - vsx * dt) / (1 + sp * dt / T.sigmaX);
  st.uy = (st.uy - vsy * dt) / (1 + sp * dt / T.sigmaY);
  let k = st.ux / T.sigmaX / surf.kp;
  let a = st.uy / T.sigmaY / surf.ap;
  let rho = Math.hypot(k, a);
  if (rho > T.maxRho) {                     // sliding: the carcass cannot wind up any further
    const f = T.maxRho / rho; st.ux *= f; st.uy *= f; k *= f; a *= f;
  }
  const mu = surf.mu * Math.max(0.7, 1 - T.loadSens * (N / T.refLoad - 1));
  // camber thrust as an equivalent slip: initial slope of g() is 2
  a += T.camberStiffness * Math.tan(Math.max(-1.1, Math.min(1.1, camber))) / (2 * mu);
  rho = Math.hypot(k, a);
  let Fx = 0, Fy = 0;
  if (rho > 1e-9) {
    const peak = 2 * rho / (1 + rho * rho);
    const g = rho < 1 ? peak : surf.tail + (1 - surf.tail) * peak;
    Fx = mu * N * g * k / rho; Fy = mu * N * g * a / rho;
  }
  if (sp < 2.5) {                           // extra damping close to standstill
    const c = T.lowSpeedDamp * (1 - sp / 2.5) * Math.min(1, N / 500);
    Fx -= c * vsx; Fy -= c * vsy;
    const lim = mu * N, m = Math.hypot(Fx, Fy);
    if (m > lim) { Fx *= lim / m; Fy *= lim / m; }
  }
  st.Fx = Fx; st.Fy = Fy; st.rho = rho;
  const v = Math.max(sp, 0.5);
  st.kappa = -vsx / v; st.alpha = Math.atan(-vsy / v);
}
