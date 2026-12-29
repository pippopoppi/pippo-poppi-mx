// Touch, keyboard and gamepad -> one neutral control state. No physics, no rendering.
const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);
const $ = (id) => document.getElementById(id);

export class Input {
  constructor(settings) {
    this.s = settings; this.enabled = false;
    this.out = { steer: 0, throttle: 0, brake: 0, frontBrake: 0, rearBrake: 0, clutch: 0, riderX: 0, riderZ: 0 };
    this.sticks = { L: this.stick('stickL', 'L'), R: this.stick('stickR', 'R') };
    this.hold = { rear: 0, clutch: 0, gas: 0, front: 0 }; this.keys = {}; this.k = { steer: 0, thr: 0, brk: 0, rx: 0, rz: 0 };
    this.on = {}; this.touchUsed = false; this.padPrev = [];
    this.buttons(); this.sliders(); this.keyboard(); this.guards();
  }
  /** Register a callback for: stand, reset, camera, pause, debug, slow, mute */
  bind(name, fn) { this.on[name] = fn; }
  fire(name) { if (this.on[name]) this.on[name](); }

  stick(id, side) {
    const el = $(id), st = { el, knob: el.querySelector('i'), zone: $('zone' + side), id: null, x: 0, y: 0, cx: 0, cy: 0, side };
    const move = (e) => {
      const r = st.r, dx = e.clientX - st.cx, dy = e.clientY - st.cy;
      // each axis is normalised on its own and is full at 70 % of the radius, so a diagonal reaches 1,1
      st.x = clamp(dx / (r * 0.70), -1, 1); st.y = clamp(-dy / (r * 0.70), -1, 1);
      const d = Math.hypot(dx, dy), k = d > r ? r / d : 1; st.knob.style.transform = `translate(${(dx * k).toFixed(1)}px,${(dy * k).toFixed(1)}px)`;
    };
    st.zone.addEventListener('pointerdown', (e) => {
      if (st.id !== null || !this.enabled) return; e.preventDefault(); this.touchUsed = true;
      const b = el.getBoundingClientRect(); st.r = b.width / 2;
      if (this.s.floating) { const z = st.zone.getBoundingClientRect(); st.cx = clamp(e.clientX, z.left + st.r * 0.7, z.right - st.r * 0.7); st.cy = clamp(e.clientY, z.top + st.r * 0.7, z.bottom - st.r * 0.7); const h = $('controls').getBoundingClientRect(); el.style.left = st.cx - st.r - h.left + 'px'; el.style.top = st.cy - st.r - h.top + 'px'; el.style.bottom = el.style.right = 'auto'; }
      else { st.cx = b.left + st.r; st.cy = b.top + st.r; if (Math.hypot(e.clientX - st.cx, e.clientY - st.cy) > st.r * 1.45) return; }
      st.id = e.pointerId; try { st.zone.setPointerCapture(e.pointerId); } catch (_) { /* synthetic events */ }
      el.classList.add('on'); move(e);
    });
    st.zone.addEventListener('pointermove', (e) => { if (e.pointerId === st.id) { e.preventDefault(); move(e); } });
    const end = (e) => { if (e.pointerId !== st.id) return; st.id = null; el.classList.remove('on'); if (this.s.stickReturn || !this.isBody(st)) this.center(st); };
    for (const t of ['pointerup', 'pointercancel', 'lostpointercapture']) st.zone.addEventListener(t, end);
    return st;
  }
  isBody(st) { return (st.side === 'R') !== this.s.leftHanded; }
  center(st) { st.x = st.y = 0; st.knob.style.transform = ''; if (this.s.floating) { st.el.style.left = st.el.style.top = st.el.style.right = st.el.style.bottom = ''; } }
  release() { for (const k of ['L', 'R']) { this.sticks[k].id = null; this.center(this.sticks[k]); this.sticks[k].el.classList.remove('on'); } for (const k in this.hold) this.hold[k] = 0; this.keys = {}; document.querySelectorAll('#controls .on').forEach((e) => e.classList.remove('on')); }

  buttons() {
    for (const [id, key] of [['btnRear', 'rear'], ['btnClutch', 'clutch']]) {
      const b = $(id); let pid = null;
      b.addEventListener('pointerdown', (e) => { if (pid !== null) return; e.preventDefault(); pid = e.pointerId; try { b.setPointerCapture(pid); } catch (_) { /* synthetic */ } this.hold[key] = 1; b.classList.add('on'); });
      const up = (e) => { if (e.pointerId === pid) { pid = null; this.hold[key] = 0; b.classList.remove('on'); } }; for (const t of ['pointerup', 'pointercancel', 'lostpointercapture']) b.addEventListener(t, up);
    }
    for (const [id, name] of [['btnStand', 'stand'], ['btnReset', 'reset'], ['btnCam', 'camera'], ['btnPause', 'pause']]) $(id).addEventListener('pointerdown', (e) => { e.preventDefault(); this.fire(name); });
  }
  sliders() {     // advanced layout: analogue throttle and front brake
    for (const [id, key] of [['sldGas', 'gas'], ['sldFront', 'front']]) {
      const el = $(id), fill = el.querySelector('i'); let pid = null;
      const mv = (e) => { const r = el.getBoundingClientRect(), v = clamp((r.bottom - e.clientY) / (r.height * 0.88), 0, 1); this.hold[key] = v; fill.style.height = v * 100 + '%'; };
      el.addEventListener('pointerdown', (e) => { if (pid !== null) return; e.preventDefault(); pid = e.pointerId; try { el.setPointerCapture(pid); } catch (_) { /* synthetic */ } mv(e); });
      el.addEventListener('pointermove', (e) => { if (e.pointerId === pid) mv(e); });
      const up = (e) => { if (e.pointerId === pid) { pid = null; this.hold[key] = 0; fill.style.height = '0'; } }; for (const t of ['pointerup', 'pointercancel', 'lostpointercapture']) el.addEventListener(t, up);
    }
  }
  keyboard() {
    const once = { KeyC: 'stand', KeyV: 'camera', KeyR: 'reset', KeyP: 'pause', Escape: 'pause', F2: 'debug', Backquote: 'debug', KeyT: 'slow', KeyM: 'mute' };
    addEventListener('keydown', (e) => {
      if (/^(INPUT|SELECT|TEXTAREA)$/.test(document.activeElement?.tagName) && !this.enabled) return;
      if (/^(Arrow|Space)/.test(e.code) && this.enabled) e.preventDefault();
      if (!e.repeat && once[e.code] && !e.ctrlKey && !e.metaKey) this.fire(once[e.code]); this.keys[e.code] = true;
    });
    addEventListener('keyup', (e) => { this.keys[e.code] = false; }); addEventListener('blur', () => this.release());
  }
  guards() {      // no scrolling, zooming, selection or long-press menus while riding
    const stop = (e) => { if (!e.target.closest?.('.scroll')) e.preventDefault(); };
    for (const t of ['touchmove', 'gesturestart', 'gesturechange', 'contextmenu', 'selectstart', 'dragstart']) document.addEventListener(t, stop, { passive: false });
    $('controls').addEventListener('touchstart', (e) => e.preventDefault(), { passive: false });
    let last = 0; document.addEventListener('touchend', (e) => { const n = Date.now(); if (n - last < 320 && !e.target.closest('button,input,select,label')) e.preventDefault(); last = n; }, { passive: false });
  }
  /** dead zone, then a blend of linear and cubic response */
  curve(v, expo) { const d = this.s.deadZone, a = Math.abs(v); if (a <= d) return 0; const t = (a - d) / (1 - d); return Math.sign(v) * (t * (1 - expo) + t * t * t * expo); }

  update(dt) {
    const o = this.out, s = this.s, K = this.keys, k = this.k, bikeS = s.leftHanded ? this.sticks.R : this.sticks.L, bodyS = s.leftHanded ? this.sticks.L : this.sticks.R;
    const ramp = (n, on, up, down) => { k[n] += clamp(on - k[n], -(Math.abs(on) < Math.abs(k[n]) || on * k[n] < 0 ? down : up) * dt, (Math.abs(on) < Math.abs(k[n]) || on * k[n] < 0 ? down : up) * dt); return k[n]; };
    let steer = clamp(this.curve(bikeS.x, s.steerExpo) * s.steerSens, -1, 1), thr = 0, brk = 0, rx = this.curve(bodyS.y, 0.2) * s.bodySens, rz = this.curve(bodyS.x, 0.2) * s.bodySens;
    if (s.layout === 'advanced') { thr = this.hold.gas; } else { const y = this.curve(bikeS.y, s.throttleExpo); thr = Math.max(0, y); brk = Math.max(0, -y); }
    let front = this.hold.front, rear = this.hold.rear, clutch = this.hold.clutch;
    steer += ramp('steer', (K.KeyD ? 1 : 0) - (K.KeyA ? 1 : 0), 2.6, 5.5); thr += ramp('thr', K.KeyW ? 1 : 0, 3.0, 8); brk += ramp('brk', K.KeyS ? 1 : 0, 3.2, 9);
    rx += ramp('rx', (K.ArrowUp ? 1 : 0) - (K.ArrowDown ? 1 : 0), 5, 6); rz += ramp('rz', (K.ArrowRight ? 1 : 0) - (K.ArrowLeft ? 1 : 0), 5, 6);
    if (K.Space) rear = 1; if (K.ShiftLeft || K.ShiftRight) clutch = 1;
    const pads = navigator.getGamepads ? navigator.getGamepads() : [];
    for (const p of pads) if (p && p.connected && p.mapping === 'standard') {
      const a = p.axes, B = p.buttons, v = (i) => B[i]?.value || 0; steer += this.curve(a[0], s.steerExpo); rz += this.curve(a[2], 0.2); rx -= this.curve(a[3], 0.2); thr += v(7); front += v(6); rear = Math.max(rear, v(0)); clutch = Math.max(clutch, v(4));
      [[1, 'reset'], [2, 'stand'], [3, 'camera'], [9, 'pause']].forEach(([i, n]) => { const d = B[i]?.pressed; if (d && !this.padPrev[i]) this.fire(n); this.padPrev[i] = d; }); break;
    }
    o.steer = clamp(steer, -1, 1); o.throttle = clamp(thr, 0, 1); o.brake = clamp(brk, 0, 1); o.frontBrake = clamp(front, 0, 1); o.rearBrake = clamp(rear, 0, 1); o.clutch = clamp(clutch, 0, 1); o.riderX = clamp(rx, -1, 1); o.riderZ = clamp(rz, -1, 1);
    return o;
  }
}
