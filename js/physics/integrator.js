// Orientation integration and the small dense solver used by the multibody equations.

/** q <- exp(w dt / 2) * q, exact for a constant world angular velocity, then normalised. */
export function integrateQuat(q, w, dt) {
  const a = Math.hypot(w[0], w[1], w[2]) * dt * 0.5;
  const s = a > 1e-9 ? Math.sin(a) / a * dt * 0.5 : dt * 0.5;
  const x = w[0] * s, y = w[1] * s, z = w[2] * s, c = Math.cos(a);
  const qx = q[0], qy = q[1], qz = q[2], qw = q[3];
  q[0] = c * qx + x * qw + y * qz - z * qy;
  q[1] = c * qy - x * qz + y * qw + z * qx;
  q[2] = c * qz + x * qy - y * qx + z * qw;
  q[3] = c * qw - x * qx - y * qy - z * qz;
  const n = 1 / Math.hypot(q[0], q[1], q[2], q[3]);
  q[0] *= n; q[1] *= n; q[2] *= n; q[3] *= n;
}

/** Solve the symmetric positive definite system M x = b in place (x returned in b). */
export function solveSPD(M, b, n) {
  for (let j = 0; j < n; j++) {
    let d = M[j * n + j];
    for (let k = 0; k < j; k++) d -= M[j * n + k] * M[j * n + k];
    d = Math.sqrt(d); M[j * n + j] = d;
    for (let i = j + 1; i < n; i++) {
      let s = M[i * n + j];
      for (let k = 0; k < j; k++) s -= M[i * n + k] * M[j * n + k];
      M[i * n + j] = s / d;
    }
  }
  for (let i = 0; i < n; i++) {
    let s = b[i];
    for (let k = 0; k < i; k++) s -= M[i * n + k] * b[k];
    b[i] = s / M[i * n + i];
  }
  for (let i = n - 1; i >= 0; i--) {
    let s = b[i];
    for (let k = i + 1; k < n; k++) s -= M[k * n + i] * b[k];
    b[i] = s / M[i * n + i];
  }
}
