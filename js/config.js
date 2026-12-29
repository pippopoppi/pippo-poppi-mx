// Pippo Poppi MX - all tunable parameters live here. SI units everywhere.
//
// WORLD FRAME   right-handed, X east, Y up, Z south. Gravity = -Y.
// LOCAL FRAME   right-handed, x forward, y up, z right. Origin = CoM of the sprung chassis.
// DESIGN FRAME  same axes as LOCAL, but the origin is on the ground under the rear axle, with the
//               bike level and both suspensions at "designSag". Every point below is written in it.
// ROTATIONS     right-hand rule: roll > 0 leans right (about +x), yaw > 0 turns left (about +y),
//               pitch > 0 nose up (about +z). Steering angle and wheel spin have their own signs:
//               steer > 0 = handlebar to the right, spin > 0 = rolling forward.

export const PHYS = {
  g: 9.81,
  step: 1 / 120,      // fixed outer step [s]
  substeps: 8,        // inner steps -> 960 Hz
  maxCatchUp: 6,      // outer steps allowed per rendered frame
};

export const BIKE = {
  // --- masses: 75 + 13.5 + 16.5 = 105 kg --------------------------------------------------
  mChassis: 75,             // frame, engine, plastics, upper fork
  mFront: 13.5,             // front wheel + fork lowers (point mass at the axle)
  mRear: 16.5,              // rear wheel + effective swingarm part (point mass at the axle)
  chassisCoM: [0.728, 0.677],
  // Own inertia of the chassis incl. the diametral inertia of both wheels [kg m2]
  inertia: { roll: 4.6, yaw: 6.2, pitch: 8.0 },

  // --- geometry ---------------------------------------------------------------------------
  wheelbase: 1.48,
  rake: 27 * Math.PI / 180, // steering axis inclination from vertical
  forkOffset: 0.045,        // axle offset ahead of the steering axis -> about 0.13 m of trail
  steerLimit: 42 * Math.PI / 180,
  steerInertia: 0.85,       // front assembly about the steering axis
  steerDamping: 2.5,        // [N m s/rad]
  swingPivot: [0.585, 0.435],
  designSagF: 0.075,
  designSagR: 0.10,

  // --- wheels -----------------------------------------------------------------------------
  front: { radius: 0.35, tube: 0.045, spinInertia: 0.52, kRadial: 150e3, cRadial: 420 },
  rear: { radius: 0.33, tube: 0.055, spinInertia: 0.60, kRadial: 160e3, cRadial: 450 },

  // --- suspension: F = preload + k1 x + k2 x^2 + c(v) v + bump. Fork values act along the fork
  // axis, rear values are WHEEL rates (vertical at the axle, linkage already included). ------
  suspF: {
    travel: 0.31, preload: 40, k1: 7600, k2: 13000,
    cComp: 620, cReb: 900, vKnee: 1.6, highSpeed: 0.55,  // above vKnee the damper slope is scaled
    bumpZone: 0.055, kBump: 1.5e6, cBump: 1600, kTop: 60e3, cTop: 700,
  },
  suspR: {
    travel: 0.31, preload: 260, k1: 5400, k2: 11000,
    cComp: 650, cReb: 1050, vKnee: 1.6, highSpeed: 0.55,
    bumpZone: 0.060, kBump: 1.5e6, cBump: 1700, kTop: 60e3, cTop: 700,
  },
  chainSprocketR: 0.100,    // rear sprocket pitch radius (anti-squat leverage)
  chainLineY: 0.018,        // height of the upper chain run above the swingarm pivot

  // --- brakes: maximum torque at the wheel --------------------------------------------------
  brakeF: 620, brakeR: 330,
  combinedF: 0.64, combinedR: 0.17,   // share of each maximum used by the combined brake

  // --- aerodynamics -------------------------------------------------------------------------
  CdA: 0.80, airDensity: 1.2, aeroPoint: [0.70, 1.02],

  // --- hard points that may touch the ground [x, y, z, radius] -------------------------------
  // side: true -> contact there means the bike is lying down
  hardPoints: [
    { p: [0.78, 0.36, 0], r: 0.07 },                  // front of the skid plate
    { p: [0.50, 0.37, 0], r: 0.07 },                  // rear of the skid plate
    { p: [1.08, 1.17, 0.40], r: 0.035, side: true },  // bar ends
    { p: [1.08, 1.17, -0.40], r: 0.035, side: true },
    { p: [0.52, 0.40, 0.25], r: 0.03, side: true },   // footpegs
    { p: [0.52, 0.40, -0.25], r: 0.03, side: true },
    { p: [0.95, 0.80, 0.18], r: 0.06, side: true },   // radiator shrouds
    { p: [0.95, 0.80, -0.18], r: 0.06, side: true },
    { p: [-0.30, 1.00, 0], r: 0.07, side: true },     // rear fender
    { p: [1.20, 1.10, 0], r: 0.08, side: true },      // number plate
    { p: [0.45, 0.95, 0], r: 0.09, side: true },      // seat
  ],
  hardK: 70e3, hardC: 1500, hardMu: 0.55,
};

export const RIDER = {
  mass: 75,
  inertia: { roll: 4.2, yaw: 1.5, pitch: 4.6 },  // own rotational inertia, carried by the chassis
  seated: [0.60, 1.10],     // CoM in the design frame, neutral position
  standing: [0.64, 1.33],
  rangeX: 0.30, rangeZ: 0.25,
  maxSpeed: 1.5,            // limit on commanded body speed [m/s]
  maxAccel: 11,             // limit on commanded body acceleration [m/s2]
  // Muscle spring-damper, chassis frame (x, y, z)
  kSeated: [30e3, 42e3, 26e3], cSeated: [2100, 2300, 1900],
  kStanding: [24e3, 17e3, 22e3], cStanding: [1900, 1500, 1750],
  maxForce: [2400, 6500, 1900],
  // hard stops: how far the body can move past its target before tank/seat/bars stop it
  stopDown: 0.27, stopUp: 0.20, stopX: 0.24, stopZ: 0.22, kStop: 60e3, cStop: 900,
  throwDistance: 0.40,      // farther than this from the target posture = thrown off
  // rider collision spheres relative to the rider CoM (chassis axes)
  spheres: [
    { p: [0.18, 0.42, 0], r: 0.15 },   // helmet
    { p: [0.02, 0.12, 0.17], r: 0.14 }, { p: [0.02, 0.12, -0.17], r: 0.14 }, // shoulders
    { p: [-0.10, -0.15, 0], r: 0.17 }, // hips
  ],
};

export const ENGINE = {
  inertia: 0.0095,          // crankshaft + clutch [kg m2]
  idle: 1900, limiter: 13800, limiterHyst: 250,
  throttleLag: 0.045,       // first-order intake response [s]
  // full-throttle crank torque [rpm, N m]. Peak 29.5 N m, 33.2 kW (45 hp) near 12000 rpm
  curve: [[0, 8], [1500, 13], [3000, 19], [4500, 23], [6000, 26], [7500, 28.6], [9000, 29.5],
    [10000, 29.0], [11000, 27.9], [12000, 26.4], [13000, 23.6], [14000, 19.0], [15000, 0]],
  friction: [2.6, 5.2],     // closed-throttle drag: a + b*(rpm/14000) [N m]
};

export const GEARBOX = {
  primary: 3.04, gears: [2.14, 1.75, 1.45, 1.23, 1.02], final: 3.77, efficiency: 0.92,
  shiftTime: 0.075, reengage: 0.07, minInterval: 0.35,
  upLight: 7600, upFull: 12700, downLight: 4300, downFull: 7600,
  clutchCapacity: 85,       // [N m] at the crank
  clutchRelease: 9,         // re-engagement rate after the lever is released [1/s]
};

// Terrain surfaces. mu = peak grip, tail = grip left at large slip / peak grip,
// kp/ap = slip ratio / slip angle [rad] at the peak, crr = rolling resistance coefficient
export const SURFACES = [
  { name: 'Compact dirt', mu: 1.06, tail: 0.86, kp: 0.17, ap: 0.21, crr: 0.022, dust: 0.7 },
  { name: 'Loose dirt', mu: 0.92, tail: 0.92, kp: 0.26, ap: 0.27, crr: 0.045, dust: 1.0 },
  { name: 'Grass', mu: 0.74, tail: 0.82, kp: 0.20, ap: 0.24, crr: 0.060, dust: 0.25 },
  { name: 'Sand', mu: 0.80, tail: 0.98, kp: 0.38, ap: 0.36, crr: 0.115, dust: 1.2 },
];

export const TIRE = {
  sigmaX: 0.18, sigmaY: 0.24,   // relaxation lengths [m]
  camberStiffness: 0.75,        // camber thrust = this * N * tan(camber) for small slip
  loadSens: 0.05,               // loss of mu per multiple of the reference load
  refLoad: 900,
  maxRho: 3.5,                  // carcass deflection limit in units of peak slip
  lowSpeedDamp: 260,            // extra contact damping near standstill [N s/m]
};

// Virtual rider: everything here is an assist or a skill model, never part of the core dynamics.
export const ASSISTS = {
  beginner: { balance: 420, balanceFast: 170, leanMax: 46, gripLimit: 0.74, wheelie: 1.0, wheelieFrom: 0.02, abs: 1, absRear: 1, steadyHold: 1, leanBrake: 0.9, traction: 0.8, slide: 1.0, kp: 20, kd: 8.5 },
  simulation: { balance: 330, balanceFast: 110, leanMax: 50, gripLimit: 0.76, wheelie: 0.85, wheelieFrom: 0.14, abs: 0.5, absRear: 0, steadyHold: 0, leanBrake: 0.6, traction: 0.65, slide: 1.0, kp: 18, kd: 8.0 },
  expert: { balance: 170, balanceFast: 0, leanMax: 60, gripLimit: 0, wheelie: 0, wheelieFrom: 0.6, abs: 0, absRear: 0, steadyHold: 0, leanBrake: 0, traction: 0, slide: 0.35, kp: 15, kd: 6.5 },
};

export const STEERING = {
  lowSpeed: 1.0, highSpeed: 3.0,   // direct steering below, lean control above, blended between
  directAngle: 36 * Math.PI / 180,
  armStiffness: 420, armDamping: 14, armTorque: 95,   // the rider's arms on the bars
  airAngle: 22 * Math.PI / 180,
  riderLean: 0.55,          // share of the lateral body offset that becomes a lean request
  fallAngle: 62 * Math.PI / 180,   // beyond this the balance assist gives up
};

export const CRASH = {
  leanGround: 63 * Math.PI / 180, leanTime: 0.30,
  headImpact: 1.2, bodyTime: 0.12,
  invertedTime: 0.35,
  chassisImpact: 38e3,      // [N] on the skid plate
  respawnDelay: 2.6,
};
