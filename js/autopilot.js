// Test rider. It only uses the inputs a player has (sticks and buttons); no access to forces.
// Used by the automated laps, the browser tests and the demo (engineering menu).
import { STEERING, BIKE } from './config.js';

export class Autopilot {
  constructor(track, { pace = 0.85 } = {}) {
    this.track = track; const L = track.line, N = L.n, ds = L.ds; this.L = L;
    const v = new Float32Array(N);
    const banked = new Uint8Array(N); for (const b of track.def.berms) { const c = this.near(b.at); for (let k = -b.half / ds | 0; k <= b.half / ds; k++) banked[(c + k + N) % N] = 1; }
    for (let i = 0; i < N; i++) {
      const surf = track.terrain.surface(L.x[i], L.z[i]), a = (banked[i] ? 8.6 : 6.6) * (surf === 3 ? 0.72 : surf === 1 ? 0.72 : 1);
      v[i] = Math.min(26, Math.sqrt(a * pace / Math.max(1e-4, Math.abs(L.k[i]))));
    }
    for (const f of track.features) {                 // take-off speed that reaches the landing
      const slope = 2 * f.h / f.up, s = Math.atan(slope), carry = f.type === 'table' ? f.top + 2.4 : f.type === 'double' ? f.gap + 1.6 : 0;
      const cap = carry ? Math.sqrt(carry * 9.81 / Math.sin(2 * s)) * 1.02 : { whoops: 8.5, rollers: 7.5, single: 10, bumps: 25 }[f.type];
      for (let u = -2; u < (carry ? f.up : f.len); u += ds) { const i = (Math.round((f.s0 + u) / ds) + N) % N; v[i] = Math.min(v[i], cap); }
    }
    for (let p = 0; p < 2; p++) for (let i = N - 1; i >= 0; i--) { const n = v[(i + 1) % N]; v[i] = Math.min(v[i], Math.sqrt(n * n + 2 * 5.2 * pace * ds)); }
    this.v = v;
  }
  near(p) { let b = 0, d = 1e9; const L = this.L; for (let i = 0; i < L.n; i++) { const q = (L.x[i] - p[0]) ** 2 + (L.z[i] - p[1]) ** 2; if (q < d) { d = q; b = i; } } return b; }
  drive(b, out) {
    const { L, v } = this, N = L.n, T = this.track.terrain, k = T.index(b.pos[0], b.pos[2]);
    let s = T.s[k]; if (s < 0) s = this.near([b.pos[0], b.pos[2]]) * L.ds;
    let jump = null, stand = false;
    for (const f of this.track.features) {
      const u = s - f.s0; if (u > -10 && u < f.len + 10) stand = true;
      if (u > -9 && u < f.len + 1 && f.type !== 'bumps') jump = f;
    }
    const sp = Math.max(0, b.forwardSpeed), i0 = Math.round(s / L.ds), Ld = (3.2 + sp * 0.62) * (jump ? 1.6 : 1), i = (i0 + Math.round(Ld / L.ds)) % N;
    const dx = L.x[i] - b.pos[0], dz = L.z[i] - b.pos[2], h = b.heading;
    const fx = Math.cos(h), fz = -Math.sin(h), fwd = dx * fx + dz * fz, right = -dx * fz + dz * fx, d = Math.hypot(dx, dz);
    const sa = right / d, a = 2 * sp * sp * sa / d;
    const lean = Math.atan(a / 9.81) * 1.05, dir = Math.atan(2 * BIKE.wheelbase * sa / d) * (1 + sp * 0.12) / STEERING.directAngle;
    const t = Math.min(1, Math.max(0, (sp - 1) / 2));
    let st = dir * (1 - t) + lean / (b.assist.leanMax * Math.PI / 180) * t; if (fwd < 0) st = Math.sign(right);
    const cap = jump && jump.type !== 'whoops' ? 0.35 : 1;       // no hard steering on a face or a landing
    out.steer = b.grounded ? Math.max(-cap, Math.min(cap, st)) : 0;
    const want = v[(i0 + Math.round(sp * 0.15 / L.ds)) % N], e = want - sp;
    out.throttle = e > 0 ? Math.min(1, 0.18 + e * 0.45) : 0; out.brake = e < -0.6 ? Math.min(0.9, (-e - 0.6) * 0.35) * (1 - 0.7 * Math.abs(out.steer)) : 0;
    if (b.grounded && !b.front.contact) out.throttle *= Math.max(0, 1 - Math.max(0, (b.pitch - b.groundPitch()) * 2.5 + b.pitchRate * 0.6));   // manage wheelies
    out.throttle *= 1 - 0.75 * Math.max(0, Math.abs(b.lean - b.groundBank) - 0.25) / 0.4;                                          // roll on as the bike stands up
    out.throttle = Math.max(0, out.throttle);
    out.rearBrake = 0;
    const face = jump && (jump.type === 'table' || jump.type === 'double') && s - jump.s0 > -3 && s - jump.s0 < jump.up + 1;
    if (b.grounded) out.riderX = face ? -0.5 : out.throttle > 0.5 ? 0.5 : out.brake > 0.2 || (jump && jump.type === 'whoops') ? -0.6 : 0;
    else {                                                       // in flight: throttle lifts, rear brake drops the nose
      const q = b.pitch + 0.14 + b.pitchRate * 0.25;
      out.throttle = Math.max(0, Math.min(1, 0.1 - q * 3.5)); out.brake = 0; out.rearBrake = q > 0.3 && b.airTime > 0.2 ? 0.6 : 0;
      out.riderX = b.airTime > 0.1 ? Math.max(-1, Math.min(1, -q * 1.6)) : out.riderX || 0;
    }
    out.riderZ = 0; out.stand = stand;
    return out;
  }
}
