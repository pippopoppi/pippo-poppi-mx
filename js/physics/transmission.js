import { GEARBOX as G, ENGINE as E } from '../config.js';
import { clamp, lerp, smooth } from './math.js';
import { RPM } from './engine.js';

/** Five-speed box with automatic shifting and an automatic + manual clutch. */
export class Transmission {
  constructor() { this.reset(); }
  reset(gear = 1) {
    this.gear = gear; this.shiftT = 0; this.sinceShift = 1; this.engage = 0; this.lever = 0; this.pending = 0;
    this.torque = 0; this.lock = 0; this.cutting = false; this.up = false;
  }
  ratio(g = this.gear) { return G.primary * G.gears[g - 1] * G.final; }

  /** Shift logic, called once per outer step. groundRpmPerRatio = wheel rolling speed * RPM. */
  logic(engineRpm, wheelRpm, throttle, grounded, clutchLever, dt) {
    this.sinceShift += dt;
    if (this.shiftT > 0) {
      this.shiftT -= dt;
      if (this.shiftT <= 0 && this.pending) { this.gear = this.pending; this.pending = 0; }
      return;
    }
    if (!grounded || clutchLever > 0.3 || this.sinceShift < G.minInterval) return;
    // rpm the engine would have without wheelspin, so a spinning wheel does not fool the box
    const r = wheelRpm * this.ratio();
    const up = lerp(G.upLight, G.upFull, throttle), down = lerp(G.downLight, G.downFull, throttle);
    if (this.gear < 5 && r > up * 0.93 && engineRpm > up) this.start(this.gear + 1);
    else if (this.gear > 1 && r < down) {
      const next = wheelRpm * this.ratio(this.gear - 1);
      if (next < lerp(G.upLight, G.upFull, throttle) * 0.86) this.start(this.gear - 1);
    }
  }
  start(g) { this.up = g > this.gear; this.cutting = this.up; this.pending = g; this.shiftT = G.shiftTime; this.sinceShift = 0; }

  /** After an upshift the ignition stays cut until crank and gear speed have met. */
  sync(slip) { if (this.cutting && this.shiftT <= 0 && (slip < 25 || this.sinceShift > 0.4)) this.cutting = false; }

  /** Clutch engagement 0..1 */
  updateClutch(w, throttle, lever, dt) {
    const rpm = w * RPM;
    // centrifugal-style take-up; with the throttle open the clutch slips at a higher rpm
    const lo = E.idle + 350 + 1500 * throttle, hi = lo + 1500 + 1700 * throttle;
    let target = smooth(lo, hi, rpm);
    if (this.lock > 0.5 && rpm > E.idle + 500) target = 1;
    if (lever > 0) target = Math.min(target, 1 - lever);
    if (this.shiftT > 0) target = 0; else if (this.cutting) target = Math.min(target, 0.35);
    const up = lever === 0 && this.lever > 0.02 ? G.clutchRelease : 1 / G.reengage;
    this.lever = lever > 0 ? lever : Math.max(0, this.lever - G.clutchRelease * dt);
    this.engage = clamp(target, this.engage - dt * 40, this.engage + dt * up);
    return this.engage;
  }

  /**
   * Coulomb clutch solved implicitly: the torque that would remove the slip within this step,
   * limited by the friction capacity.
   */
  clutchTorque(slip, Te, Text, Ie, Iw, dt) {
    const g = this.ratio(), cap = G.clutchCapacity * this.engage;
    if (cap <= 0) { this.lock = 0; return (this.torque = 0); }
    const T = (slip / dt + Te / Ie - g * Text / Iw) / (1 / Ie + g * g / Iw);
    this.torque = clamp(T, -cap, cap);
    this.lock += ((Math.abs(T) <= cap ? 1 : 0) - this.lock) * Math.min(1, dt * 60);
    return this.torque;
  }
}
