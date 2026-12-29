import { PHYS } from './config.js';
import { THREE } from './graphics/geo.js';
const D = 180 / Math.PI;
// name, unit, decimals, getter(bike, world)
export const CHANNELS = [
  ['time', 's', 3, (b, w) => w.time], ['speed', 'km/h', 1, (b) => b.forwardSpeed * 3.6], ['rpm', '', 0, (b) => b.rpm], ['gear', '', 0, (b) => b.gearbox.gear], ['clutch', '', 2, (b) => b.gearbox.engage],
  ['throttle', '', 2, (b) => b.throttleOut], ['brake_front', 'Nm', 0, (b) => b.brakeF], ['brake_rear', 'Nm', 0, (b) => b.brakeR], ['steer', 'deg', 1, (b) => b.steer * D],
  ['roll', 'deg', 1, (b) => b.lean * D], ['pitch', 'deg', 1, (b) => b.pitch * D], ['roll_rate', 'deg/s', 0, (b) => b.leanRate * D], ['pitch_rate', 'deg/s', 0, (b) => b.pitchRate * D], ['yaw_rate', 'deg/s', 0, (b) => b.yawRate * D],
  ['susp_front', 'mm', 0, (b) => b.compF * 1000], ['susp_rear', 'mm', 0, (b) => b.compR * 1000], ['load_front', 'N', 0, (b) => b.front.N], ['load_rear', 'N', 0, (b) => b.rear.N],
  ['slip_front', '', 2, (b) => b.front.kappa], ['slip_rear', '', 2, (b) => b.rear.kappa], ['alpha_front', 'deg', 1, (b) => b.front.alpha * D], ['alpha_rear', 'deg', 1, (b) => b.rear.alpha * D],
  ['rider_x', 'm', 3, (b) => b.rider.rel[0]], ['rider_y', 'm', 3, (b) => b.rider.rel[1]], ['rider_z', 'm', 3, (b) => b.rider.rel[2]], ['com_x', 'm', 2, (b) => b.com[0]], ['com_y', 'm', 2, (b) => b.com[1]], ['com_z', 'm', 2, (b) => b.com[2]],
  ['airborne', '', 0, (b) => (b.grounded ? 0 : 1)], ['assist_roll', 'Nm', 0, (b) => b.controller.assist],
];
const SKIP = new Set(['time', 'com_x', 'com_y', 'com_z', 'clutch']);

export class Telemetry {
  constructor(scene) {
    this.on = false; this.vec = false; this.recording = false; const N = this.max = 120 * 180; this.n = 0; this.buf = null; this.maxN = N;
    this.panel = document.getElementById('telemetry'); this.t = 0;
    this.V = new Float32Array(120 * 3); this.C = new Float32Array(120 * 3); const g = this.g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(this.V, 3)); g.setAttribute('color', new THREE.BufferAttribute(this.C, 3));
    this.lines = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ vertexColors: true, depthTest: false, transparent: true })); this.lines.renderOrder = 20; this.lines.frustumCulled = false; this.lines.visible = false; scene.add(this.lines);
  }
  /** called after every fixed step */
  record(w) { if (!this.recording) return; this.buf ||= new Float32Array(this.maxN * CHANNELS.length); if (this.n >= this.maxN) { this.recording = false; return; } const o = this.n++ * CHANNELS.length; for (let i = 0; i < CHANNELS.length; i++) this.buf[o + i] = CHANNELS[i][3](w.bike, w); }
  start() { this.n = 0; this.recording = true; }
  csv() { const k = CHANNELS.length, L = [CHANNELS.map((c) => c[0] + (c[1] ? `_${c[1].replace('/', 'p')}` : '')).join(',')]; for (let r = 0; r < this.n; r++) { const q = []; for (let i = 0; i < k; i++) q.push(+this.buf[r * k + i].toFixed(CHANNELS[i][2] + 2)); L.push(q.join(',')); } return L.join('\n'); }
  download() { if (!this.n) return false; const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([this.csv()], { type: 'text/csv' })); a.download = 'pippo-poppi-mx-telemetry.csv'; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 5000); return true; }
  update(world, dt, info) {
    this.panel.hidden = !this.on; this.lines.visible = this.vec; if (this.vec) this.vectors(world);
    if (!this.on || (this.t += dt) < 0.1) return; this.t = 0; const b = world.bike;
    let s = `FPS ${info.fps.toFixed(0)} · draw calls ${info.calls} · ${(info.tris / 1000).toFixed(0)}k tris\nstep 1/${Math.round(1 / PHYS.step)} s x ${PHYS.substeps} · CoM ${[...b.com].map((v) => v.toFixed(2)).join(' ')}\n`;
    let c = 0; for (const [n, u, d, f] of CHANNELS) { if (SKIP.has(n)) continue; s += `${n.replace('_', ' ').padEnd(12)}${f(b, world).toFixed(d).padStart(7)} ${u.padEnd(6)}${c++ % 2 ? '\n' : ' '}`; } if (this.recording) s += `\n● REC ${(this.n / 120).toFixed(0)} s`; this.panel.textContent = s;
  }
  vectors(world) {
    const b = world.bike, V = this.V, C = this.C; let n = 0;
    const seg = (p, x, y, z, r, g, bl) => { if (n > 116) return; const o = n * 3; V[o] = p[0]; V[o + 1] = p[1]; V[o + 2] = p[2]; V[o + 3] = p[0] + x; V[o + 4] = p[1] + y; V[o + 5] = p[2] + z; for (let i = 0; i < 2; i++) { C[o + i * 3] = r; C[o + i * 3 + 1] = g; C[o + i * 3 + 2] = bl; } n += 2; };
    const cross = (p, s, r, g, bl) => { seg([p[0] - s, p[1], p[2]], 2 * s, 0, 0, r, g, bl); seg([p[0], p[1] - s, p[2]], 0, 2 * s, 0, r, g, bl); seg([p[0], p[1], p[2] - s], 0, 0, 2 * s, r, g, bl); };
    const k = 1 / 1500; for (const w of [b.front, b.rear]) if (w.contact) { cross(w.point, 0.06, 1, 1, 0); seg(w.point, w.n[0] * w.N * k, w.n[1] * w.N * k, w.n[2] * w.N * k, 0, 1, 0.2); const x = w.t[0] * w.Fx + w.sv[0] * w.Fy, y = w.t[1] * w.Fx + w.sv[1] * w.Fy, z = w.t[2] * w.Fx + w.sv[2] * w.Fy; seg(w.point, x * k, y * k, z * k, 1, 0.2, 0.1); }
    const R = b.R, sF = (b.Fsf || 0) * k, sR = (b.Fsr || 0) * k, sn = Math.sin(0.471), cn = Math.cos(0.471); seg(b.front.axle, (-sn * R[0] + cn * R[1]) * sF, (-sn * R[3] + cn * R[4]) * sF, (-sn * R[6] + cn * R[7]) * sF, 0.2, 0.7, 1); seg(b.rear.axle, R[1] * sR, R[4] * sR, R[7] * sR, 0.2, 0.7, 1);
    cross(b.pos, 0.09, 0.1, 0.9, 0.9); if (b.rider.attached) cross(b.rider.pos, 0.09, 1, 0.3, 0.7); cross(b.com, 0.12, 1, 1, 1); seg(b.com, b.vel[0] * 0.15, b.vel[1] * 0.15, b.vel[2] * 0.15, 1, 0.6, 0);
    for (const h of b.shapes) cross(h.w, h.r, 0.8, 0.5, 1);
    this.g.setDrawRange(0, n); this.g.attributes.position.needsUpdate = true; this.g.attributes.color.needsUpdate = true;
  }
}
