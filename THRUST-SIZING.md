# Sizing rotors for mass

How `thrust-sizing` works, and why it changes the four numbers it changes.

## The problem

A gz model's mass and its thrust are set in two different places by two
different people. Change `<mass>` and nothing about the rotors moves, so a
heavier vehicle simply saturates: a stock x500 with its mass set to 25 kg has
a thrust-to-weight ratio of 0.139 and reaches an altitude of 0.04 m.

The fix is not a mass parameter. It is `motorConstant`, and it has to be
solved for.

## The plant

Three equations, none of them ours.

**PX4 → Gazebo.** `GZMixingInterfaceESC::updateOutputs` publishes the
normalised actuator outputs onto `/<model>/command/motor_speed`, and the
mixer's output scaling turns throttle `u` into a rotor speed:

```
omega = EC_MIN + u * (EC_MAX - EC_MIN)          rad/s, verbatim
```

`EC_MIN` and `EC_MAX` are `SIM_GZ_EC_MIN*` / `SIM_GZ_EC_MAX*`. They are **not**
module defaults — the multirotor airframes set them, e.g.
`ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500` sets 150 and 1000.

**Gazebo.** `gz::sim::systems::MulticopterMotorModel` lags that speed through a
first-order filter (`timeConstantUp` / `timeConstantDown`), clamps it at
`maxRotVelocity`, and applies:

```
thrust = motorConstant  * omega^2               on the rotor link
torque = momentConstant * thrust                yaw, on the base link
```

**Hover.** Weight equals thrust, and full throttle is `maxRotVelocity`:

```
omega_hover = maxRotVelocity / sqrt(T/W)
u_hover     = (omega_hover - EC_MIN) / (EC_MAX - EC_MIN)
k           = m * g / (N * omega_hover^2)       <- the number we write
```

That is the whole calculator. Everything else in the tool is deciding what
*not* to touch.

## Inputs

**Mass and thrust-to-weight.** Not mass and hover throttle. The two
parameterisations determine each other exactly — `T/W = (omega_max/omega_h)^2`
— but hover throttle is an artifact of the gz ESC scaling, offset by
`EC_MIN = 150` and nonlinear in `T/W`. It is easy to be wrong about: a
half-throttle hover is `T/W` **3.0**, not 2. So `T/W` is typed and hover
throttle is derived, printed, and handed to `MPC_THR_HOVER`.

Mass means the **total** model mass — every link, because gravity acts on every
link. Sizing on `base_link` alone under-thrusts by the rotors' share.

## What is deliberately not a knob

**`maxRotVelocity` is pinned to `EC_MAX`.** The `omega` axis is gauge freedom:
scale `SIM_GZ_EC_*` and `maxRotVelocity` by `1/c`, scale `motorConstant` by
`c^2` and `rotorDragCoefficient` by `c`, and the throttle-to-thrust map is
bit-identical. "Big props spin slower" is expressible in this plant but not
observable in it, so there is nothing to gain by picking any other value.
`k` absorbs the entire sizing problem.

**`momentConstant` is untouchable in generate mode.** With inertia scaled with
mass and geometry left alone, angular acceleration per unit actuator command is
*mass-invariant* — the `k = mg/(N omega_h^2)` numerator and the `I ∝ m`
denominator cancel:

```
roll/pitch:  alpha ∝ arm / omega_h
yaw:         alpha ∝ momentConstant / omega_h
```

`arm` is fixed by "geometry untouched" and `omega_h` is the user's request, so
`momentConstant` is the only remaining parameter that could move the closed-loop
dynamics off the plant that was flown. Across PX4's own models it spans 0.01 to
0.09 — 0.6× to 5.6× the x500's — and getting it wrong by 5.6× produced a ±30°
lightly-damped heading wallow that a hover test does not catch. Generate mode's
promise is "flies on stock gains", so nothing writes it.

**The secondaries stay stock.** `timeConstantUp` / `timeConstantDown` are
0.0125 / 0.025 in every PX4 gz model without exception. `rollingMomentCoefficient`
is 1e-6 everywhere. `rotorDragCoefficient` varies about 10× across models but is
horizontal body drag: invisible in hover.

## Inertia

Never synthesised. Two policies, and the difference between them was settled by
flying both:

| | inertia | geometry | `momentConstant` |
|---|---|---|---|
| **A** (default) | `∝ mass` | untouched | untouched |
| **B** (`--geometric`) | `∝ mass · s²`, `s = ratio^(1/3)` | lengths `× s` | `× s` |

A at 12.5× the stock mass is indistinguishable from the stock x500 on stock
gains. B hovers, but its first form held heading to ±30°: `momentConstant` is a
*length* (yaw torque = `momentConstant × thrust`), so scaling the arms without
scaling it starves yaw authority by `s`. With that one correction, B holds
heading to 0.3°.

`patch` mode synthesises nothing at all. The user's inertia is real and stays.

## Files touched

`generate` copies the x500's two-directory split and edits:

| file | what changes |
|---|---|
| `<name>_base/model.sdf` | `base_link` `<mass>`, `<ixx> <iyy> <izz>`, model name; rotor link `<pose>` under `--geometric` only |
| `<name>_base/model.config` | model name |
| `<name>/model.sdf` | `<motorConstant>`, `<maxRotVelocity>`, model name, the `model://` include; `<momentConstant>` under `--geometric` only |
| `<name>/model.config` | model name |
| `launch.sh` | new — the out-of-tree launch recipe with `MPC_THR_HOVER` baked in |

`patch` edits one file: `<motorConstant>` and `<maxRotVelocity>` in the model
you named, in place, with a `.bak` alongside. It never reads the base model's
meshes — 26 MB, to change four numbers — and never touches mass or inertia.

SDFs are parsed with ElementTree to be understood, and rewritten with anchored
single-match regexes that fail loudly. A full serialise-and-write would
reformat the file and turn a four-number change into an unreviewable diff.

## Verification

Every model below was generated by the tool and flown by the `launch.sh` the
tool wrote, through the same scripted flight: auto takeoff to 10 m, 72 m
reposition, 30 s hold. `u_pred` is the forward model; `u_obs` is what the
motors actually held.

| model | mass | T/W | u_pred | u_obs | err | alt hold | heading p-p | roll RMS | yaw RMS |
|---|---|---|---|---|---|---|---|---|---|
| stock x500 | 2.06 kg | 1.69 | 0.7287 | 0.7285 | −0.03 % | 0.035 m | 0.15° | 0.48 | 1.44 |
| generated | 25 kg | 1.20 | 0.8975 | 0.8972 | −0.03 % | 0.032 m | 0.23° | 0.62 | 2.35 |
| generated | 25 kg | 1.69 | 0.7285 | 0.7282 | −0.05 % | 0.033 m | 0.23° | 0.48 | 1.95 |
| generated | 25 kg | 2.50 | 0.5676 | 0.5673 | −0.05 % | 0.031 m | 0.21° | 0.40 | 1.60 |
| generated | 25 kg | 3.00 | 0.5028 | 0.5026 | −0.04 % | 0.035 m | 0.21° | 0.45 | 1.46 |

Rate errors in deg/s; altitude hold is the peak-to-peak band over the last 30 s.
Every hover-throttle figure is guarded by a motor-spread check — a steady hold
with unequal motors means the vehicle is fighting a trim, and its mean throttle
means nothing.

Three things this says:

- **The forward model is exact.** Under 0.05 % at 12× the mass and across a
  2.5× range of thrust-to-weight.
- **The velocity loop does not care about the gain change.** Hover throttle
  spans 0.90 to 0.50 across those rows, so the throttle-to-acceleration gain
  roughly doubles. Altitude hold is 0.03 m in every one of them.
- **Yaw is the axis that moves.** Rate RMS falls monotonically as `T/W` rises,
  which is `alpha_yaw ∝ momentConstant / omega_h` showing up in the data
  without anything being fitted. A scaled model also tracks yaw somewhat worse
  than the stock x500 at the same `T/W` (1.95 vs 1.44 deg/s), which the
  mass-invariance argument does not predict; the effect is inside the spread
  the `T/W` sweep itself covers, and heading holds to a quarter degree either
  way, so it is recorded rather than explained.

**Verified envelope: 25 kg, `T/W` 1.2 to 3.0.** Outside it the tool prints a
warning rather than a promise.

## What this is not

A 25 kg vehicle on the x500's 13" props needs 61 N per rotor, which is
716 N/m² of disc loading. Real heavy-lift multirotors run 100–200. The tool
will build it and say so, with the number:

```
Rotor plausibility: 61.3 N/rotor on a 13" disc (0.0856 m^2) = 716 N/m^2 disc loading.
Real heavy-lift multirotors run 100-200 N/m^2. This is ~3.6x past any propeller
that exists. Aspirational propulsion: SITL plant sizing, not a buildable aircraft.
```

This is a plant-sizing tool. It makes the simulated vehicle you asked for
behave like a vehicle of that mass. It does not claim such a vehicle could be
built, and it models no battery, no motor curve, and no propeller aerodynamics
beyond `thrust ∝ omega^2`.
