# Physics of Pippo Poppi MX

All parameters are in `js/config.js`. Test results are in `docs/VALIDATION.md`.

## Conventions

World axes: X east, Y up, Z south, right-handed. Chassis axes: x forward, y up, z right, origin at the centre of mass (CoM) of the sprung chassis. Roll > 0 leans right, yaw > 0 turns left, pitch > 0 is nose up, steer > 0 is bars to the right, wheel spin > 0 rolls forward. SI units.

## Bodies and degrees of freedom

| Part | Mass | Freedom |
| --- | --- | --- |
| Chassis, engine | 75 kg | 6 (position, quaternion) |
| Front wheel and fork lowers | 13.5 kg | travel along the fork; turns with the steering |
| Rear wheel and swingarm | 16.5 kg | swingarm angle |
| Steering assembly | 0.85 kg m² | steering angle |
| Wheels, crankshaft | 0.52, 0.60, 0.0095 kg m² | one spin each |
| Rider | 75 kg | 3 (own position and velocity) |

The chassis, fork, swingarm and steering share nine generalised velocities `u = [v, ω, ḟ, θ̇, δ̇]`:

    M(q) u̇ = Q(q, u)

`M` is assembled from the partial velocities of each mass (Kane's method) and solved by Cholesky factorisation at every inner step. `Q` holds gravity, tyre, suspension, chain, brake, aerodynamic and gyroscopic terms and the velocity-product terms. The wheels and crank are scalar equations; every torque on them has an equal and opposite reaction on the bike.

## Tyres

Slip velocity at the contact is `Vsx = Vx − ωr` and `Vsy`. The carcass deflection relaxes over a length σ:

    u̇ = −Vs − |Vx| u / σ       κ′ = ux/σx       α′ = uy/σy

It stays finite at standstill and gives static grip. Slips are divided by their peak values and combined:

    k = κ′/κp    a = α′/αp + camber term    ρ = √(k² + a²)
    g(ρ) = 2ρ/(1+ρ²)                 for ρ < 1
    g(ρ) = t + (1−t)·2ρ/(1+ρ²)       for ρ ≥ 1   (t = share of grip left when sliding)
    (Fx, Fy) = μ N g(ρ) (k, a)/ρ

So driving, braking and cornering share one friction limit. `μ` falls slightly with load. Four surfaces (compact dirt, loose dirt, grass, sand) have their own `μ, t, κp, αp` and rolling resistance.

The normal force is a radial spring and damper on the penetration of the tyre. Contact is searched at seven points around the rim and refined on the surface normal, so a ramp face is felt by the front of the tyre.

## Suspension

    F = F0 + k1 x + k2 x² + c(v) v + bump stop

Compression and rebound damping differ and flatten above 1.6 m/s. The bump stop is quadratic; top-out pulls the wheel back. Fork values act along the 27° fork axis, rear values are wheel rates with the linkage included. The chain force acts on the swingarm through the sprocket radius less the chain-line offset (anti-squat).

## Engine and gearbox

Torque comes from a curve (29.5 N m peak, about 33 kW) scaled by throttle with a 45 ms lag, minus engine drag, with a limiter at 13,800 rpm. The clutch is a Coulomb element solved implicitly: it passes the torque that removes the slip in one step, up to its capacity. Five automatic gears; the ignition is cut on upshifts until the speeds match.

## Rider coupling

The rider is a separate mass held to a commanded posture by a force-limited spring and damper:

    F = clamp(−K (r − r_cmd) − C (ṙ − ṙ_cmd), ±Fmax)

The force acts on the rider and, reversed at the same point, on the chassis. The stick moves only `r_cmd`, with limits of 1.5 m/s and 11 m/s². No torque is applied because a stick moved: load transfer, unloading over bumps and rotation in the air all come from this force. Standing uses softer legs and a higher CoM. If the body is torn more than 0.40 m from its posture, the rider falls off.

## In the air

With no contact, only gravity and drag act.

- The combined CoM follows a parabola whatever the rider does.
- Total angular momentum is conserved apart from drag. Speeding up the rear wheel raises the nose; braking it lowers the nose.
- Moving the body rotates the bike the opposite way. Body forward raises the nose while the body is moving, body back lowers it, and the rotation stops when the body stops. This is the reverse of what many games do.

## Steering and riding aids

These are models of rider skill, kept apart from the equations above.

- **Steering** applies a limited torque (95 N m) to the bars. Above about 3 m/s the stick asks for a lean angle, and the controller inverts the roll equation, so the bars first turn the opposite way (countersteering).
- **Balance** adds an external roll torque: at most 420 / 330 / 170 N m near standstill and 170 / 110 / 0 N m at speed (Beginner / Simulation / Expert). At speed in Simulation any lasting error is washed out in 0.6 s, so the tyres alone hold a steady corner. Beginner keeps it. This torque is not physical; telemetry shows it as `assist roll`.
- **Throttle and brake aids** only reduce the throttle or release a brake.

## Integration

Semi-implicit Euler at a fixed 960 Hz (120 Hz × 8), independent of the display rate. Rendering interpolates between the last two states. A frame longer than six steps slows the game instead of growing the step. Non-finite states trigger a reset.

## Crashes

A crash is declared when the rider hits the ground, the bike lies on its side or upside down, the frame takes more than 38 kN, or the rider is torn off. The rider then becomes a chain of linked particles. That ragdoll is visual and does not push the bike.

## Simplifications

- The rider's rotational inertia is attached to the chassis; only the CoM moves separately.
- Fork, swingarm and frame do not flex. The rear linkage is a fixed progressive wheel rate.
- Wheels touch the ground at one point each.
- The ground is rigid: no ruts, and sand is only a friction and drag setting.
- Scenery has no collision.
- Tests compare with closed-form or rigid-body results, not with measurements from a real motorcycle.
