import { ENGINE as E } from '../config.js';
import { clamp } from './math.js';
export const RPM = 60 / (2 * Math.PI);

export function fullTorque(rpm) {
  const c = E.curve;
  if (rpm <= 0) return c[0][1];
  for (let i = 1; i < c.length; i++) {
    if (rpm < c[i][0]) {
      const t = (rpm - c[i - 1][0]) / (c[i][0] - c[i - 1][0]);
      return c[i - 1][1] + t * (c[i][1] - c[i - 1][1]);
    }
  }
  return 0;
}

export class Engine {
  constructor() { this.reset(); }
  reset() { this.throttle = 0; this.cut = false; this.torque = 0; this.dead = false; this.limiting = false; }
  /** Net crank torque. w = crank speed relative to the engine cases [rad/s]. */
  update(w, throttleCmd, dt, spark = false) {   // spark: ignition cut
    const rpm = w * RPM;
    if (!spark) this.throttle += (throttleCmd - this.throttle) * Math.min(1, dt / E.throttleLag);
    if (rpm > E.limiter) this.cut = true; else if (rpm < E.limiter - E.limiterHyst) this.cut = false;
    const drag = E.friction[0] + E.friction[1] * clamp(rpm / 14000, 0, 1.2);
    let open = this.dead ? 0 : this.throttle;
    if (!this.dead) open = Math.max(open, clamp((E.idle - rpm) / 500, 0, 0.6));   // idle governor
    if (this.cut || spark) open = 0;
    this.limiting = this.cut && this.throttle > 0.1;
    // gross torque (net curve + drag) scales with throttle opening, drag is always there
    const gross = (fullTorque(rpm) + drag) * open;
    this.torque = gross - drag * Math.tanh(w / 8);
    return this.torque;
  }
}
