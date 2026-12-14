# Autonomous Lunar Landing Simulator

## Project Plan and Status (originally the Phase 6.6.1 design plan)

**Project:** Autonomous Lunar Landing: Physics-Based Simulation and
Reinforcement Learning\
**Current stage:** Phase 10 closed; Phase 11 (Pygame visualization) next (see section 0)\
**Working directory:** `E:\project\space_proj`\
**Platform:** Windows 11, PowerShell, Python virtual environment

------------------------------------------------------------------------

## 0. CURRENT PROJECT STATUS (updated 2026-12-14)

> Sections 1-17 below are the original **Phase 6.6.1 design plan**. They are kept
> as design history. Phase 6 is complete and the project is well past it.
> This section and sections 16-17 are the live status.

**Working directory:** `E:\project\space_proj` (venv: `venv\`)
**Current stage:** Phases 10-11 finished, including slopes (0.12); PID guidance handles slopes up to about 4 deg. Phase 12 (Gymnasium) was built early and is kept. Phase 13 (DQN) is NOT started.

### 0.1 Phase status

| Phase | Scope | Status |
|---|---|---|
| 1-5 | Vertical, 2D, variable mass, integration, early visualization | Complete |
| 6 | Rotation, torque, MOI, RCS, gimbal, unified state, integrator | Complete (`spacecraft/`, `physics/`, tests pass) |
| 7 | Landing gear geometry, contact, impulse/friction, crash and stability classification | Complete (`physics/landing_gear.py`) |
| 8 | Sensors, noise, complementary/Kalman estimation, fuel-mass estimation | Complete |
| 9 | Integrated PID guidance and control | Complete |
| 9 baseline | 5.74 m horizontal landing error (documented limitation) | **Superseded** by experiments 21-28 |
| 10 | Autonomous landing validation | **Closed 2026-12-14** with documented limitations (0.8) |
| 11 | Pygame visualization | Working: live demo with 5 scenarios, stepped terrain, hull contact, settle/crash banners, HUD (0.9). Open items in 0.12 |
| 12 | Gymnasium environment | Built early 2026-12-14 and kept (0.11). Parked until 10-11 are finished |
| 13-15 | DQN, PPO, PID vs DQN vs PPO comparison | Not started |

### 0.2 Latest closed-loop baseline

File: `experiments/28_phase_10_10_terminal_engine_shutdown.py`, run on 2026-12-14.
Start: x=20 m, altitude 100 m, vy=-2 m/s, target x=0.

| Metric | Phase 9 baseline | Now |
|---|---:|---:|
| Duration | 49.64 s | 49.64 s |
| Classification | PROVISIONAL_HARD_OR_UNSTABLE | **SAFE_LANDING** |
| Horizontal error | 5.740 m | **0.123 m** |
| Final vx / vy | 1.034 / -0.292 m/s | 0.000 / 0.030 m/s |
| Final attitude | -2.911 deg | -0.037 deg |
| Fuel remaining | 13.96 kg | 14.00 kg |
| Max gimbal | 0.871 deg | 2.480 deg |
| Position estimation RMSE | 0.0113 m | 0.0067 m |

Limits are still respected: throttle in [0, 1], gimbal within 5 deg, RCS within 40 N.m.

### 0.3 Phase 10 audit: what already exists

Contact physics is **already implemented and wired in**. Do not rebuild it.

| Capability | Where |
|---|---|
| Leg and foot geometry, body-to-world | `physics/landing_gear.py` `calculate_landing_gear` |
| Ground contact and penetration depth | `detect_ground_contact`, `identify_contact_points` |
| Contact-point velocity (v + omega x r) | `calculate_contact_point_velocity` |
| Normal impulse, Coulomb friction, coupled solve | `calculate_normal_collision_impulse`, `calculate_tangential_friction_impulse`, `resolve_coupled_collision` |
| Simultaneous multi-leg contact | `prepare_multiple_contact_collision`, `resolve_multiple_contact_collision` |
| Penetration correction | `correct_ground_penetration` |
| Impact severity (pre-collision) | `evaluate_impact_severity` |
| Stability and crash classification | `evaluate_landing_stability`, `evaluate_crash` |
| Integration into the physics step | `physics/integrator.py` section 15 (`enable_ground_contact=True`) |
| Live runner with terminal outcome | `simulation/phase_10_10_runner.py` (`SAFE_LANDING`, `UNSTABLE_CONTACT`, `CRASHED`) |

Current thresholds, hard-coded as defaults in three functions: vertical 2.0 m/s,
horizontal 1.0 m/s, angular 0.2 rad/s, tilt 5 deg.

### 0.4 Phase 10 gaps: what is left

| # | Gap | Detail |
|---|---|---|
| G1 | ~~Tipping not detected~~ **DONE 2026-12-14** | `calculate_tip_angle` / `evaluate_tipping` in `landing_gear.py` (static criterion, tip angle 30.07 deg). Integrator reports `TIPPED_OVER`, which outranks `CRASHED`. Limitation: static only, ignores angular momentum. |
| G2 | ~~No settle check~~ **DONE 2026-12-14** | Runner cuts engine/RCS at first contact, keeps simulating, and ends `SAFE_LANDING` only after 1.0 s continuous stability. `TIPPED_OVER` or a hard crash ends it at once. 5.0 s without stability gives `UNSTABLE_CONTACT`. Interim telemetry class is `SETTLING`. |
| G3 | ~~No uneven terrain~~ **DONE (stepped terrain)** | `config.terrain_steps`, `config.ground_at(x)`. Slopes added later (0.12). |
| G4 | ~~No consolidated 13-scenario suite~~ **DONE 2026-12-14** | `TESTS/test_phase_10_landing_validation.py`: 13 passive-physics scenarios, each printing initial / expected / actual / PASS-FAIL (13/13). The table below lists the older scattered unit coverage. |
| G5 | ~~No full-dynamics scenario tests~~ **Mostly done** | `test_tipping_and_settle` runs 20 and 35 deg touchdowns through `simulation_step` and the closed loop through the runner. |
| G6 | ~~4 failing legacy tests~~ **DONE 2026-12-14** | Tests updated to current APIs (0.5). |
| G7 | ~~Structural failure undefined~~ **DECIDED: thresholds only** | Crash = impact-speed, tilt and rate thresholds. No leg-load model. See 0.8. |
| G8 | **Thresholds duplicated** | The same four limits are default args in `evaluate_crash`, `evaluate_landing_stability`, `evaluate_impact_severity`. Candidate for one config source. Only if you want it. |

Coverage of the 13 required scenarios (matched by test titles, not audited line by line):

| # | Scenario | Coverage |
|---|---|---|
| 1 | Safe vertical landing | Unit: `test_landing_classification` T2, `test_crash_detection` T1 |
| 2 | Hard vertical landing | Unit: `test_impact_severity` T2, `test_crash_detection` T2 |
| 3 | Excess horizontal velocity | Unit: `test_impact_severity` T3, `test_crash_detection` T3, `test_collision_edge_cases` T1 |
| 4 | Excess angular velocity | Unit: `test_impact_severity` T4, `test_crash_detection` T4 |
| 5 | Tilted touchdown | `test_tipping_and_settle` T3 (20 deg: CRASHED, 35 deg: TIPPED_OVER) through `simulation_step`; unit: `test_impact_severity` T5 |
| 6 | Single-leg contact | Unit: `test_collision_validation` T2 |
| 7 | Two-leg simultaneous | `test_ground_contact_integration` T3, `test_multiple_contact_collision` |
| 8 | Uneven terrain | Stepped terrain only: `test_tipping_and_settle` T6, T7c (0.15 m ledge: SAFE_LANDING), T7d (0.60 m ledge: topples) |
| 9 | Spacecraft tipping | `test_tipping_and_settle` T1-T4 (static criterion; no dynamic rollover test yet) |
| 10 | No ground contact | `test_ground_contact_integration` T1, `test_crash_detection` T6 |
| 11 | Landing gear collision | `test_collision_*`, `test_coupled_collision`, `test_combined_collision` |
| 12 | Ground penetration | `test_ground_contact_integration` T4, `test_collision_validation` T4 |
| 13 | Successful stable landing | `test_tipping_and_settle` T5 (runner closed loop with settle). Still no 13-scenario suite (G4) |

### 0.5 Test suite health (run 2026-12-14)

Command: `$env:PYTHONPATH="E:\project\space_proj"; python TESTS\<file>.py`
(the tests need the project root on `PYTHONPATH`).

**82 of 82 test files pass** (my run after slopes; 81 after the 0.12 fixes, 80 after Phase 12; was 77 of 77 at Phase 10 closure, 72 of 76 before the stale-test fixes).

The 4 formerly failing tests were stale against current APIs. Only tests were changed:

| Test | Fix |
|---|---|
| `test_telemetry.py` | Removed the `angular_acceleration` kwarg the estimator no longer takes |
| `test_pygame_app.py` | `app.update_effects(dt)` became `app.effects.update(dt)` |
| `test_coordinated_thrust_vector_allocator.py` | Import now `control.coordinated_thrust_vector_allocator` |
| `test_allocator_physics_edge_cases.py` | `direction_unachievable` no longer exists. Now asserts achievable vertical acceleration > desired |

New: `TESTS/test_tipping_and_settle.py` (12 checks, about 24 s, runs the closed loop).

### 0.6 Housekeeping notes

- Cleanup done, see 0.10. Remaining: `markdowns/lunar_lander_simulator_technical_reference.md`
  is stale (stops at Phase 6.8, says landing is not implemented). Read plan.md instead.
- `physics/landing_gear.py` is about 2000 lines. It works, but it is large.
- Running experiments recreates `__pycache__` and telemetry CSVs. These are disposable.

### 0.7 Phase 10 closure (2026-12-14)

Phase 10 is closed. Done: contact physics audit, tipping detection, post-touchdown
settle check, 4 stale tests repaired, `test_tipping_and_settle.py`, 77 of 77 test
files passing (user-run and verified).

Extended after closure (2026-12-14, my run, not yet re-run by you): stepped terrain, crash/tip
run-on, and animation of all of it (0.9). Suite still 77 of 77 after these changes.

### 0.8 Documented limitations accepted at closure

| Limitation | Decision |
|---|---|
| **Terrain:** steps (`terrain_steps`) and slopes up to 20 deg (`terrain_slopes`). Guidance knows the slope height under it but not the steps, and flies upright. | Steps tested (`test_tipping_and_settle` T6, T7c-d), slopes tested (`test_slopes`). PID lands slopes up to about 4 deg. |
| **Structural failure = thresholds**: vertical 2.0 m/s, horizontal 1.0 m/s, angular 0.2 rad/s, tilt 5 deg. No leg loads, no stroke. | Accepted. Also, the thresholds are duplicated in three functions (G8). |
| **Tipping is a static criterion** (30.07 deg). Angular momentum is ignored and a dynamic rollover after a soft touchdown is untested. | Accepted. `shortcut:` comment in `landing_gear.py`. |
| Horizontal accuracy 0.123 m, **noiseless** sensors only. | The closed-loop result was not run with sensor noise or varied initial conditions. |
| Closed-loop result was one scenario. | Now measured on 20 seeded random starts: 17/20 SAFE (0.11). Failures are recorded, not tuned away. |
| Runner assumes flat ground at `config.ground_height` for guidance. | Accepted. |

### 0.9 Animation features (Phase 11 groundwork, 2026-12-14)

Live demo: `python experiments\29_phase_11_live_lander.py [flat|ledge|boulder|tilt|tip]`
(set `$env:PYTHONPATH` to the project root first).

| Scenario | Outcome | What you see |
|---|---|---|
| `flat` | SAFE_LANDING | 100 m descent, engine cuts, amber SETTLING banner with timer, then final |
| `ledge` | SAFE_LANDING | 0.15 m step under the right foot, drawn in the terrain |
| `slope` | SAFE_LANDING | PID on a 4 deg slope |
| `steep` | SAFE_LANDING | passive aligned landing on a 15 deg slope (physics demo) |
| `boulder` | UNSTABLE_CONTACT | 0.60 m step: lander rests tilted about 11 deg across the ledge (does not topple) |
| `tilt` | CRASHED | 20 deg touchdown, cause "Tilt" |
| `tip` | TIPPED_OVER | 34 deg touchdown, keeps rotating for 3 s after the verdict |

On screen: stepped terrain, SETTLING banner and HUD settle timer, TILT / TIP LIMIT row (turns
red near 30.1 deg), crash/tip cause list, and a 3 s run-on after CRASHED or TIPPED_OVER so
the consequence is visible. Checked by headless screenshots and `test_tipping_and_settle`;
I have not watched it in a live window.

Known visual limits: the hull has no ground contact (only feet do), so a toppling lander is
not stopped by its body and can look like it rotates above the surface. The run ends at 90 deg
or after 3 s.

### 0.10 Cleanup log (2026-12-14)

Backup of everything (except `venv` and caches) before deleting:
`E:\project\space_proj_backup_before_cleanup_20261214.zip`.

Deleted: all `__pycache__`; `control/rcs_actuator_mapper_fixed.py` (identical to
`rcs_actuator_mapper.py`); `lunar_lander.py` and `main.py` (stock Gymnasium Box2D, nothing
imported them); experiments 21-24 (near-identical intermediate Phase 10.10 iterations) and
25 horizontal-braking analysis; 8 superseded telemetry CSVs and the old regression archive.
Kept: experiments 1-20 (reference implementations), 25 predictive, 26 regression, 28, 29.

Not consolidated, on purpose: `control/coordinated_thrust_vector_allocator.py` (older, still
used by its test), and the overlapping collision test files. Both work, and merging them is
churn without a bug to fix.

------------------------------------------------------------------------

### 0.10b Second cleanup (2026-12-14, before the first git commit)

Backup: `E:\project\space_proj_backup_before_cleanup2_20261214.zip` (182 files, no venv).

| Change | Why |
|---|---|
| Old `control/coordinated_thrust_vector_allocator.py` deleted, the predictive version renamed to that name. Imports in the runner, experiments 25 and 28 and the allocator test updated. | The old one was a retired algorithm used only by its own test. One allocator now. The test moved to the live one, with one assertion rewritten to the current semantics (`achieved_thrust_angle` = current attitude + gimbal, `desired_body_attitude + commanded_gimbal` = requested direction). |
| Experiment 16: four matplotlib variants merged into one `16_full_spacecraft_visualization.py` (the richest, ex `_advanced_telemetry`) | Not a clean superset of each other, all superseded by the Pygame app |
| Experiment 27 (matplotlib lander animation) deleted | Superseded by the Pygame demo (29) |
| Generated telemetry CSVs and `experiments/regression_archives/` deleted | Experiments 25, 26 and 28 regenerate them |
| All `__pycache__` removed | Regenerated on every run |

Kept on purpose: `experiments/phase_12_pid_baseline.csv` (7 minutes to regenerate, needed for Phase 15), experiments 1-15 and 17-20 (reference implementations), the stale technical reference (physics derivations), and the overlapping collision tests (each covers a different function). After this cleanup: 82 of 82 test files pass, regression test 26 passes (14 checks), experiment 28 lands SAFE_LANDING.

### 0.11 Phase 12: Gymnasium environment and simulator completion (2026-12-14)

**Files**

| File | Role |
|---|---|
| `environment/lunar_lander_env.py` | `LunarLanderEnv`, registered as `LunarLanderSim-v0` (`import environment`) |
| `simulation/scenarios.py` | `sample_initial_condition(rng)`, shared by the env and the PID baseline |
| `simulation/evaluation.py` | `run_pid_episode`, `summarize`: same metrics for PID, DQN and PPO |
| `experiments/30_phase_12_env_and_baseline.py` | `check_env`, SB3 smoke training, PID baseline CSV |
| `experiments/31_phase_12_watch_env.py` | Watch the env in a window with a scripted policy (`--random` for random) |
| `TESTS/test_lunar_lander_env.py` | 10 env checks |
| `TESTS/test_phase_10_landing_validation.py` | The 13 required landing scenarios (G4) |

**Environment contract**

- Observation, float32 (10): dx/50, foot clearance/100, vx/5, vy/5, theta/0.5, omega/0.5, fuel fraction, left contact, right contact, tilt margin (1 - |theta| / tip angle).
- Actions: `discrete` = Discrete(9), throttle {0, 0.6, 1.0} x RCS {off, cw, ccw}. `continuous` = Box(3) in [-1, 1]: throttle, gimbal, RCS.
- One agent step = 5 physics steps (0.1 s). Time limit 90 s gives truncation.
- Reward: potential-based shaping (distance, speed, tilt), -0.1 x throttle, -0.02 for RCS, +100 SAFE_LANDING, -30 UNSTABLE_CONTACT, -100 CRASHED / TIPPED_OVER / out of bounds.
- Same verdict rules as the PID runner (engine cut at touchdown, 1.0 s settle, 5.0 s timeout, rocking tolerated). Episodes end at the verdict, with no run-on.
- Start states: `sample_initial_condition` (x +-30 m, altitude 50-100 m, vx +-2, vy -4..0, small tilt). `randomize=False, initial={...}` gives a fixed start.
- Speed: about 1700 agent steps/s (about 8500 physics steps/s). `render_mode` = `human` or `rgb_array` (Phase 11 renderer, no HUD).

**Also added to the simulator this session:** hull-to-ground contact (a toppled lander now rests on its body), run-on until at rest, desktop-size window clamp.

**Verification**

- `check_env` passes for both action modes. A scripted policy lands in the env (SAFE_LANDING, reward +126, 56.5 kg fuel). Free fall gives CRASHED, a 34 deg touchdown gives TIPPED_OVER.
- SB3 PPO (continuous) and DQN (discrete) both train for 4000 steps without error. These are smoke runs, not trained agents.
- Test suite: 80 of 80 files pass (my run).

**PID baseline on 20 seeded random starts** (`experiments/phase_12_pid_baseline.csv`, seed 0), after the 0.12 fixes: **20 of 20 SAFE_LANDING**, mean horizontal error 0.22 m, mean fuel 172 kg of 200 (worst 190 kg), mean time 46.5 s. Before the fixes it was 17 of 20 (see 0.12 for the causes). These are the PID numbers DQN and PPO have to beat in Phase 15.

**Known limits of Phase 12:** observations are true state, noiseless (no sensor model in the env). The discrete action set has no gimbal. No trained agent exists yet. Fuel margin is thin: the worst baseline landing used 190 of 200 kg.

### 0.12 Phase 10-11 completion fixes (2026-12-14)

The user chose to finish Phases 10-11 before RL work. Done:

| Item | Result |
|---|---|
| PID failed 3 of 20 random starts | **Fixed, 20 of 20 now safe.** Two causes. (1) Episodes 5 and 19: the lander sat perfectly still and was rated UNSTABLE_CONTACT because the stability check wanted both feet at exactly zero height, while the ground correction allows 1 cm of slop, so one foot rested about 2 mm up. `evaluate_landing_stability` now accepts feet within 2 cm. (2) Episode 2: it touched down at 6.1 deg tilt while still correcting 2 m sideways (limit 5 deg). The runner now has a **terminal hold**: between 6 m and 1.5 m clearance it hovers at 4 m clearance until within 1 m and 0.3 m/s of the pad (capped at 12 s). Shown in the animation as a blue "TERMINAL HOLD" banner. |
| Baseline CSV bug | The CSV's `vy` column held the final `vy`, not the start `vy` (name clash). Now `final_vy`. CSV regenerated. |
| Sensor noise | `Phase1010Runner(sensor_noise={...})`. 10 seeded starts each: mild noise (accel 0.05 m/s^2 std, 0.02 bias, gyro 0.002 rad/s) gives 10/10 safe, mean error 0.24 m. Heavy noise (0.20, 0.10, 0.010) gives 10/10 safe but position error grows (mean 2.5 m, worst 10 m), because accelerometer bias drifts the position estimate. Reported, not tuned. `experiments/33_pid_sensor_noise_study.py` |
| Dynamic rollover | Tested: 25.8 deg touchdown (below the 30.07 deg static tip angle) with 0.6 rad/s spin tips over and ends TIPPED_OVER lying down. Classification follows the real motion, so the static criterion is not a hole. |
| Thresholds duplicated (G8) | **Fixed.** `MAX_LANDING_*` constants at the top of `landing_gear.py`, used by all three checks. |
| Duplicate crash cause | **Fixed.** A tip-over lists `Tipped Over` only, not `Tilt` as well. |
| Live demo | `random [seed]` scenario (PID from a seeded random start), `noisy` scenario, and the **N key** starts a fresh run (next seed in `random`). |
| `boulder` scenario | Behaviour changed with the hold. It now rests tilted about 11 deg across the 0.60 m ledge (UNSTABLE_CONTACT) instead of toppling. That is the physically right outcome for a 0.60 m step. Test and demo text updated. |
| **Slopes** | **Done 2026-12-14**, with limits. `config.terrain_slopes=((x_start, dh/dx), ...)`: continuous ground anchored at `ground_height` at x=0, straight segments (ramps, plateaus, tilted pad), steps add on top, validated to +-20 deg. The contact solver (`physics/landing_gear.py`) now works along the real ground normal and tangent per contact (flat ground reproduces the old results, all contact tests unchanged). Speeds and tilt for crash, stability and impact checks are measured against the ground (`surface_velocity`, `surface_tilt_degrees`). The static tip angle needs no change (gravity is vertical, so it is the same in the world frame). Verified: aligned passive landings on +-5, 10, 15, 20 deg slopes are SAFE and do not creep; an upright touchdown on 10 deg is CRASHED on tilt to the ground; impact speed is the normal component. **PID limit:** the guidance flies upright, so it lands slopes up to about 4 deg (tested +-4, SAFE). 6 deg and steeper crash on touchdown tilt. I tried blending the thrust direction toward the slope normal. It made things worse, so it was removed rather than tuned. Slope landing beyond 4 deg is a guidance task, not a physics one. Beyond 22 deg the contact solver stops converging, hence the 20 deg limit. |

New tests: `TESTS/test_slopes.py` (geometry, aligned landings to 20 deg, tilt and impact against the ground, PID on +-4 deg), `TESTS/test_pid_robustness.py` (resting classification, the 3 former failures, mild noise, dynamic rollover, app restart). Suite: 82 of 82 test files pass, regression test 26 (14 checks) passes.

## 1. Project Context

We are building a custom 2D lunar lander physics simulator from scratch.
The project is not based on Gymnasium's existing LunarLander physics.
Our eventual objective is to develop our own physics engine, add
classical control, create a custom Gymnasium-compatible environment, and
compare PID, DQN, and PPO for autonomous lunar landing.

The development pipeline is:

**Physics → Propulsion → Translation → Rotation → Landing Mechanics →
Sensors → PID → Reinforcement Learning → Evaluation**

### 1.1 Completed work

The following experimental implementations have already been developed
and should be preserved:

  --------------------------------------------------------------------------------
  Phase                   Work completed          Reference file
  ----------------------- ----------------------- --------------------------------
  1                       Understanding lunar     ---
                          lander physics          

  2                       1D vertical physics     `1_vertical_simulator.py`
                          simulator               

  3--4                    Rocket propulsion and   ---
                          variable-mass modelling 

  5                       2D translational        `2_2d_simulator.py`,
                          physics and             `3_visualization.py`
                          visualization           

  5.8                     Variable-mass 2D        `4_variable_mass_2d.py`
                          propulsion              

  5.9                     Variable-mass 2D        `5_variable_mass_animation.py`
                          animation               

  6.1                     Orientation             ---
                          fundamentals            

  6.2                     Basic rotational        `6_rotational_simulator.py`
                          simulator               

  6.3                     Torque calculations     `7_torque_calculator.py`

  6.4                     Moment of inertia       `8_moment_of_inertia.py`

  6.5.1                   Reaction Control System `9_rcs_thrusters.py`
                          (RCS)                   

  6.5.2                   Engine gimbal           `10_engine_gimbal.py`

  6.5.3                   Simplified angular      `11_angular_damping.py`
                          damping                 
  --------------------------------------------------------------------------------

The individual experiments are reference implementations and validation
tools. They must not be overwritten or destroyed during integration.

### 1.2 Current project parameters used in earlier experiments

  Parameter                                Example value
  -------------------------------------- ---------------
  Dry mass                                        800 kg
  Initial fuel                                    200 kg
  Initial total mass                             1000 kg
  Exhaust velocity                               400 m/s
  Fuel consumption rate                           5 kg/s
  Engine thrust                                   2000 N
  Lunar gravity                                1.62 m/s²
  Spacecraft width                                   2 m
  Spacecraft height                                  4 m
  Engine distance below centre of mass               2 m
  Simulation timestep                             0.02 s

These are reference values for initial experiments, not immutable
constants for every future simulation.

------------------------------------------------------------------------

## 2. Why a Unified Spacecraft State Is Needed

Earlier phases represented different parts of the same spacecraft using
separate state collections.

Translational state:

\[ S\_{translation} = (x, y, v_x, v_y) \]

Rotational state:

\[ S\_{rotation} = (`\theta`{=tex}, `\omega`{=tex}) \]

Propulsion state:

\[ S\_{propulsion} = (fuel) \]

These subsystems describe one physical object. They cannot remain
isolated once the simulator combines thrust, translation, rotation,
gimbal motion, and fuel consumption.

For example:

1.  The engine produces thrust.
2.  The thrust creates translational acceleration.
3.  If the thrust line does not pass through the centre of mass, it
    creates torque.
4.  Torque changes angular velocity.
5.  Angular velocity changes spacecraft orientation.
6.  Spacecraft orientation changes the absolute direction of engine
    thrust.
7.  Engine operation consumes fuel.
8.  Fuel consumption changes total spacecraft mass.

A unified state gives every physics module one authoritative description
of the spacecraft at a given simulation time.

**Design principle:** There must be one authoritative spacecraft state.
Physics modules must not maintain separate, conflicting copies of
position, velocity, orientation, or fuel.

------------------------------------------------------------------------

## 3. What a Simulation State Represents

A simulation state is the collection of dynamic quantities needed to
describe the current condition of a system at a particular instant.

For this project, the proposed dynamic state is:

\[ S(t) = (x, y, v_x, v_y, `\theta`{=tex}, `\omega`{=tex}, fuel, time)
\]

  Variable   Meaning                                    Unit
  ---------- ------------------------------------------ -------
  `x`        Horizontal position in world coordinates   m
  `y`        Vertical position in world coordinates     m
  `vx`       Horizontal velocity                        m/s
  `vy`       Vertical velocity                          m/s
  `theta`    Spacecraft orientation                     rad
  `omega`    Angular velocity                           rad/s
  `fuel`     Remaining propellant mass                  kg
  `time`     Elapsed simulation time                    s

### 3.1 Example state

``` python
x = 10.0
y = 100.0

vx = 2.0
vy = -5.0

theta = 0.1
omega = 0.02

fuel = 150.0
time = 0.0
```

Interpretation:

-   The spacecraft is 10 m to the right of the world origin.
-   It is 100 m above the reference ground level.
-   It is moving right at 2 m/s.
-   It is descending at 5 m/s.
-   It is tilted slightly to the right.
-   It has a positive angular velocity under the project's chosen
    convention.
-   It has 150 kg of fuel remaining.

------------------------------------------------------------------------

## 4. Dynamic State vs. Configuration

A core design decision is to separate quantities that evolve during
simulation from parameters that describe the spacecraft's physical
design.

### 4.1 Dynamic state

Dynamic state variables change as the simulation advances.

Examples:

-   Position: `x`, `y`
-   Velocity: `vx`, `vy`
-   Orientation: `theta`
-   Angular velocity: `omega`
-   Remaining fuel: `fuel`
-   Elapsed time: `time`

These belong in `SpacecraftState`.

### 4.2 Configuration parameters

Configuration parameters describe the spacecraft and simulation setup.

Examples:

  -------------------------------------------------------------------------
  Parameter                 Meaning                 Unit
  ------------------------- ----------------------- -----------------------
  `dry_mass`                Spacecraft mass without kg
                            usable propellant       

  `initial_fuel`            Initial propellant      kg
                            quantity                

  `exhaust_velocity`        Effective exhaust       m/s
                            velocity                

  `fuel_consumption_rate`   Propellant mass flow    kg/s
                            rate                    

  `max_thrust`              Engine thrust limit     N

  `width`                   Spacecraft body width   m

  `height`                  Spacecraft body height  m

  `engine_mount_x`          Engine mount            m
                            x-coordinate in body    
                            frame                   

  `engine_mount_y`          Engine mount            m
                            y-coordinate in body    
                            frame                   

  `max_gimbal_angle`        Maximum permitted       rad
                            gimbal deflection       

  `lunar_gravity`           Magnitude of lunar      m/s²
                            gravitational           
                            acceleration            

  `dt`                      Simulation timestep     s

  `moment_of_inertia`       Configured or           kg·m²
                            model-derived inertia,  
                            subject to the chosen   
                            mass model              
  -------------------------------------------------------------------------

These belong in `SpacecraftConfig` or an equivalent configuration
object.

### 4.3 Why this separation matters

The same physics engine should be usable with different spacecraft
designs and initial conditions. Changing dry mass, fuel capacity, engine
parameters, or geometry should not require rewriting the physics
modules.

Configuration is normally established before a run. Dynamic state
evolves during the run. If a parameter is intentionally made
time-varying in a later model, that behaviour must be designed
explicitly rather than silently mixing it into the configuration.

------------------------------------------------------------------------

## 5. Mass and Fuel Representation

The spacecraft's current total mass is:

\[ m = m\_{dry} + m\_{fuel} \]

Where:

-   \(m\) is current total mass in kg.
-   (m\_{dry}) is dry mass in kg.
-   (m\_{fuel}) is remaining fuel in kg.

Example:

\[ m\_{dry}=800 kg \]

\[ m\_{fuel}=150 kg \]

\[ m=800+150=950 kg \]

### 5.1 Recommended representation

Store `dry_mass` in configuration and `fuel` in the dynamic state.
Calculate current mass from them:

``` python
mass = config.dry_mass + state.fuel
```

Do not independently update and store a second mutable `mass` value
unless a later design has a clear reason to do so. Maintaining both
independently can create inconsistent values.

### 5.2 Fuel constraints

Fuel must satisfy:

\[ 0 `\leq `{=tex}m\_{fuel} `\leq `{=tex}m\_{fuel,initial} \]

The propulsion update must prevent fuel from becoming negative. When
fuel is exhausted, the main engine must not continue producing powered
thrust.

Fuel depletion and engine shutdown will be implemented and tested in the
propulsion integration subphase, not in this state-design-only step.

------------------------------------------------------------------------

## 6. Derived Quantities and Control Inputs

Not every quantity associated with the spacecraft needs to be a stored
state variable.

### 6.1 Derived quantities

These are calculated from the state, configuration, and forces:

  Quantity               How it is obtained
  ---------------------- ----------------------------------------------------
  Current mass           `dry_mass + fuel`
  Linear acceleration    Net force divided by current mass
  Angular acceleration   Net torque divided by moment of inertia
  Thrust components      Thrust magnitude and absolute thrust direction
  Altitude               Position relative to the selected ground reference

Acceleration and angular acceleration may be recorded for plotting and
diagnostics, but they do not need to be independent fundamental state
variables.

### 6.2 Control inputs

Control inputs describe commands supplied to the spacecraft during a
timestep.

Examples:

-   Main engine throttle or thrust command.
-   Engine gimbal command.
-   RCS thruster activation commands.

The gimbal angle is a command relative to the spacecraft body, not
automatically a permanent physical state variable. The control system
supplies it. If a future model includes gimbal actuator dynamics, the
actual actuator position may become an additional dynamic state.

Likewise, RCS activation is an input. If the thrusters later have
spool-up, lag, or other actuator dynamics, those may require additional
state variables.

### 6.3 Engine status

An engine operating flag may be useful for representing engine shutdown
and fuel exhaustion. Its exact representation should be finalized with
the propulsion model. It is not necessary to add it to the minimal state
object before the propulsion behaviour is designed.

------------------------------------------------------------------------

## 7. Coordinate Conventions and Units

All integrated modules must use the same conventions.

### 7.1 World coordinate system

  Convention   Meaning
  ------------ ------------------------------
  Positive X   Right
  Negative X   Left
  Positive Y   Up
  Negative Y   Down
  Gravity      Acts in negative Y direction

Lunar gravitational acceleration:

\[ g = 1.62 m/s\^2 \]

Gravity vector:

\[ `\vec{g}`{=tex} =
```{=tex}
\begin{bmatrix}
0\\
-1.62
\end{bmatrix}
```
\]

### 7.2 Orientation convention

The project uses:

  Orientation                       Meaning
  --------------------------------- ---------------------
  (0\^`\circ`{=tex})                Vertically upward
  (+90\^`\circ`{=tex})              Horizontal right
  (-90\^`\circ`{=tex})              Horizontal left
  (`\pm180`{=tex}\^`\circ`{=tex})   Vertically downward

Angles are stored internally in radians:

\[ `\theta`{=tex}*{rad} = `\theta`{=tex}*{deg}`\frac{\pi}{180}`{=tex} \]

Positive orientation means the spacecraft tilts right. This is a
clockwise-positive convention when viewed in the usual world coordinate
frame with positive Y upward.

### 7.3 Thrust components

For thrust magnitude (T) and absolute thrust angle (`\theta`{=tex}):

\[ T_x = T`\sin`{=tex}(`\theta`{=tex}) \]

\[ T_y = T`\cos`{=tex}(`\theta`{=tex}) \]

Example:

\[ T=2000 N,`\quad `{=tex}`\theta=30`{=tex}\^`\circ`{=tex} \]

\[ T_x=2000`\sin`{=tex}(30\^`\circ`{=tex})=1000 N \]

\[ T_y=2000`\cos`{=tex}(30\^`\circ`{=tex})`\approx1732.05`{=tex} N \]

The angle used here must be the absolute thrust direction in world
coordinates, not merely the gimbal deflection relative to the body.

------------------------------------------------------------------------

## 8. Body Coordinates and World Coordinates

The integrated simulator must distinguish the spacecraft-fixed body
frame from the global world frame.

### 8.1 Body frame

The body frame moves and rotates with the spacecraft. Geometry such as
the engine mount and RCS thruster positions is naturally specified in
this frame.

Example engine mount:

\[ r\_{body} =
```{=tex}
\begin{bmatrix}
0\\
-2
\end{bmatrix}
```
\]

This means the engine is 2 m below the centre of mass in body
coordinates.

### 8.2 World frame

The world frame remains fixed. Position, velocity, gravity, and net
translational forces are represented in this frame.

### 8.3 Body-to-world transformation

For the project's clockwise-positive orientation convention, use:

\[ R(`\theta`{=tex})=
```{=tex}
\begin{bmatrix}
\cos\theta & \sin\theta\\
-\sin\theta & \cos\theta
\end{bmatrix}
```
\]

A body-frame vector is transformed into world coordinates by:

\[ r\_{world}=R(`\theta`{=tex})r\_{body} \]

The same convention must be applied consistently when transforming
body-frame force vectors.

### 8.4 Torque sign convention warning

The existing experimental torque calculator uses:

\[ `\tau `{=tex}= r_yF_x-r_xF_y \]

This is the negative of the conventional mathematical 2D cross-product
z-component:

\[ `\tau`{=tex}\_z = r_xF_y-r_yF_x \]

The integrated engine must preserve one clearly documented convention
throughout. Do not mix formulas from different sign conventions without
an explicit conversion.

The body/world transformations, engine torque, and RCS torque must be
tested together during integration.

------------------------------------------------------------------------

## 9. How the Physics Modules Will Communicate

The unified state is the shared interface between the physics modules.

Conceptual data flow:

``` text
                         main.py
                            |
                            v
                         lander.py
                            |
                            v
                  Unified Spacecraft State
                            |
             +--------------+--------------+
             |              |              |
             v              v              v
         Propulsion     Translation      Rotation
             |              |              |
             +--------------+--------------+
                            |
                            v
                    Updated State
                            |
                            v
                    Control Systems
```

The exact update order and ownership of each calculation will be
finalized in the central simulation-loop subphase. The diagram
represents the intended modular responsibility, not a finalized
numerical integration sequence.

### 9.1 Module responsibilities

  -----------------------------------------------------------------------
  Module                              Responsibility
  ----------------------------------- -----------------------------------
  `spacecraft/state.py`               Dynamic spacecraft state

  `spacecraft/configuration.py`       Physical and simulation
                                      configuration

  `spacecraft/lander.py`              Central spacecraft model and
                                      coordination

  `physics/propulsion.py`             Engine thrust, fuel consumption,
                                      variable mass, fuel exhaustion

  `physics/translation.py`            Net force, linear acceleration,
                                      velocity, and position

  `physics/rotation.py`               Torque, moment of inertia, angular
                                      acceleration, angular velocity, and
                                      orientation

  `control/rcs_controller.py`         RCS command handling and thruster
                                      configuration

  `control/gimbal_controller.py`      Engine gimbal command handling

  `visualization/animation.py`        Spacecraft animation and diagnostic
                                      display

  `main.py`                           Simulation setup and execution
  -----------------------------------------------------------------------

Modules should receive the state and configuration they need and return
or apply well-defined results. They should not create independent,
conflicting copies of the spacecraft state.

------------------------------------------------------------------------

## 10. Proposed Folder Structure

The integrated architecture will be created progressively.

``` text
our_simulator/
│
├── experiments/
│   ├── 1_vertical_simulator.py
│   ├── 2_2d_simulator.py
│   ├── 3_visualization.py
│   ├── 4_variable_mass_2d.py
│   ├── 5_variable_mass_animation.py
│   ├── 6_rotational_simulator.py
│   ├── 7_torque_calculator.py
│   ├── 8_moment_of_inertia.py
│   ├── 9_rcs_thrusters.py
│   ├── 10_engine_gimbal.py
│   └── 11_angular_damping.py
│
├── physics/
│   ├── __init__.py
│   ├── propulsion.py
│   ├── translation.py
│   └── rotation.py
│
├── spacecraft/
│   ├── __init__.py
│   ├── state.py
│   ├── configuration.py
│   └── lander.py
│
├── control/
│   ├── __init__.py
│   ├── rcs_controller.py
│   └── gimbal_controller.py
│
├── visualization/
│   └── animation.py
│
├── main.py
│
└── venv/
```

The `experiments/` directory is for preserving the original standalone
implementations. The integrated modules are developed separately.

The folder structure may be refined when implementation reveals a
concrete need. Avoid creating empty modules prematurely.

------------------------------------------------------------------------

## 11. Numerical Integration and Variable-Mass Design Decisions

These decisions guide later integration. They are not implemented in
Phase 6.6.1.

### 11.1 Initial integration method

The project has used semi-implicit Euler integration. We intend to
retain it initially for consistency and simplicity.

Translation:

\[ v\_{new}=v\_{old}+a`\Delta `{=tex}t \]

\[ x\_{new}=x\_{old}+v\_{new}`\Delta `{=tex}t \]

Rotation:

\[
`\omega`{=tex}*{new}=`\omega`{=tex}*{old}+`\alpha`{=tex}`\Delta `{=tex}t
\]

\[
`\theta`{=tex}*{new}=`\theta`{=tex}*{old}+`\omega`{=tex}\_{new}`\Delta `{=tex}t
\]

The integrated implementation must define how forces, mass, fuel, and
torque are evaluated within each timestep. The exact ordering will be
designed and validated in Phase 6.6.6.

### 11.2 Variable-mass propulsion

The engine model uses:

\[ T=`\dot{m}`{=tex}v_e \]

Where:

-   \(T\) is thrust in N.
-   (`\dot{m}`{=tex}) is propellant mass flow rate in kg/s.
-   (v_e) is effective exhaust velocity in m/s.

The translational acceleration is obtained from the net force and the
spacecraft's current mass:

\[ a=`\frac{F_{net}}{m}`{=tex} \]

The implementation must use a consistent finite-step variable-mass
formulation. Do not apply a rocket-equation velocity increment and
ordinary thrust acceleration for the same propulsive effect in one
timestep. That would double-count propulsion.

The finite-step update will be reviewed against the existing Phase 5.8
implementation before integration.

### 11.3 Moment of inertia

The earlier experiment used the uniform rectangular-body approximation:

\[ I=`\frac{1}{12}`{=tex}m(w^2+h^2) \]

Fuel consumption can change not only total mass but also mass
distribution, centre of mass, and moment of inertia.

The initial integrated model may use a simplified mass-dependent
approximation, but its assumptions must be documented. A more detailed
model can be introduced when fuel-tank geometry and mass distribution
are modelled.

### 11.4 Engine gimbal

The absolute engine thrust direction is:

\[
`\theta`{=tex}*{engine}=`\theta`{=tex}*{spacecraft}+`\delta`{=tex}\_{gimbal}
\]

Where:

-   (`\theta`{=tex}\_{spacecraft}) is spacecraft orientation.
-   (`\delta`{=tex}\_{gimbal}) is gimbal deflection relative to the
    spacecraft body.

Thrust components in world coordinates are:

\[ T_x=T`\sin`{=tex}(`\theta`{=tex}\_{engine}) \]

\[ T_y=T`\cos`{=tex}(`\theta`{=tex}\_{engine}) \]

The engine mount position must also be transformed from body coordinates
into world coordinates before torque is calculated around the centre of
mass.

------------------------------------------------------------------------

## 12. Phase 6.6.1 Implementation Plan

The first implementation milestone is deliberately small. We will not
build the entire physics engine at once.

### Step 1 --- Create the package structure

Create the `spacecraft/` directory and its `__init__.py` file.

Do not move or delete the existing experimental scripts.

### Step 2 --- Create `spacecraft/state.py`

Implement a Python dataclass representing dynamic spacecraft state.

Proposed initial fields:

``` python
from dataclasses import dataclass

@dataclass
class SpacecraftState:
    x: float = 0.0
    y: float = 100.0

    vx: float = 0.0
    vy: float = 0.0

    theta: float = 0.0
    omega: float = 0.0

    fuel: float = 200.0

    time: float = 0.0
```

This is the proposed minimal state. Validation and any additional fields
will be considered before the design is finalized.

### Step 3 --- Create `spacecraft/configuration.py`

Implement a separate configuration dataclass for physical parameters,
including:

-   Dry mass.
-   Initial fuel.
-   Exhaust velocity.
-   Fuel consumption rate.
-   Engine thrust limit.
-   Spacecraft dimensions.
-   Engine mount coordinates.
-   Maximum gimbal angle.
-   Lunar gravity.
-   Simulation timestep.

Use sensible defaults based on earlier experiments where appropriate.
Keep units explicit in documentation and variable naming where ambiguity
is possible.

### Step 4 --- Add derived current mass

Current mass should be obtained from:

``` python
mass = config.dry_mass + state.fuel
```

Avoid storing an independently mutable current-mass value in the state
unless a later model establishes a specific need.

### Step 5 --- Validate state and configuration

Test:

1.  Default state initialization.
2.  Custom initial position and velocity.
3.  Initial fuel value.
4.  Current mass calculation.
5.  Fuel lower and upper bounds.
6.  Separation between configuration and dynamic state.
7.  Correct units and angle conventions.

The exact validation mechanism should be chosen during implementation.
Invalid physical inputs should fail clearly rather than silently
producing impossible spacecraft conditions.

### Step 6 --- Mark the design complete

Only after the implementation and tests pass should Phase 6.6.1 be
marked complete.

Then proceed to Phase 6.6.2 --- Integrating Translational Physics.

------------------------------------------------------------------------

## 13. Phase 6.6.1 Acceptance Criteria

> **Status (2026-12-14): COMPLETE.** `spacecraft/state.py` and `configuration.py` exist and `TESTS/test_spacecraft_state.py` passes. Checkboxes below are the original criteria, left unticked.


Phase 6.6.1 is complete only when all of the following are satisfied:

-   [ ] A unified spacecraft state has been defined.
-   [ ] Dynamic state is separate from physical configuration.
-   [ ] Current mass is derived consistently from dry mass and remaining
    fuel.
-   [ ] Fuel bounds are validated.
-   [ ] Coordinate conventions are documented.
-   [ ] Units are documented.
-   [ ] Orientation and torque sign conventions are explicit.
-   [ ] Body and world coordinate systems are distinguished.
-   [ ] Module responsibilities are defined.
-   [ ] Existing experimental files remain preserved.
-   [ ] `state.py` has been implemented and tested.
-   [ ] `configuration.py` has been implemented and tested.
-   [ ] Initialization and derived-mass tests pass.

Do not mark the phase complete merely because the code runs.

------------------------------------------------------------------------

## 14. Remaining Phase 6 Roadmap

> **Status (2026-12-14): all Phase 6 subphases below are complete.** Kept for history.


  -----------------------------------------------------------------------
  Subphase                Description             Status
  ----------------------- ----------------------- -----------------------
  6.6.1                   Unified spacecraft      In progress
                          state and configuration 
                          design                  

  6.6.2                   Integrate translational Pending
                          physics                 

  6.6.3                   Integrate variable-mass Pending
                          propulsion              

  6.6.4                   Integrate rotational    Pending
                          dynamics                

  6.6.5                   Integrate RCS, gimbal,  Pending
                          and attitude control    

  6.6.6                   Build the central       Pending
                          simulation loop         

  6.6.7                   Run integrated physics  Pending
                          experiments             

  6.7                     Build rotating          Pending
                          spacecraft animation    

  6.8                     Complete physics        Pending
                          validation              
  -----------------------------------------------------------------------

### Phase 6.6.2 --- Translational integration

Integrate:

-   Horizontal and vertical position.
-   Horizontal and vertical velocity.
-   Lunar gravity.
-   Thrust forces.
-   Consistent coordinate conventions.

### Phase 6.6.3 --- Variable-mass propulsion

Integrate:

-   Fuel consumption.
-   Changing mass.
-   Rocket thrust.
-   Exhaust velocity.
-   Fuel exhaustion.
-   Engine shutdown.

Use the verified Phase 5.8 implementation as a reference.

### Phase 6.6.4 --- Rotational integration

Integrate:

-   Orientation.
-   Angular velocity.
-   Torque.
-   Moment of inertia.
-   Angular acceleration.
-   Rotational integration.

Document the initial mass-distribution approximation.

### Phase 6.6.5 --- Attitude-control integration

Integrate:

-   RCS forces and torques.
-   Engine gimbal.
-   Simplified angular damping or opposing control torque.

Verify body-to-world transformations and torque signs.

### Phase 6.6.6 --- Central simulation loop

Design a consistent timestep update that:

1.  Reads the current state.
2.  Receives control inputs.
3.  Calculates engine output and propellant use.
4.  Calculates RCS forces.
5.  Calculates net translational force.
6.  Calculates net torque.
7.  Calculates linear and angular acceleration.
8.  Updates velocities and position.
9.  Updates angular velocity and orientation.
10. Updates fuel and elapsed time.
11. Returns the updated state.

The exact ordering and finite-step formulation must be justified before
implementation.

### Phase 6.6.7 --- Integrated physics experiments

Required experiments:

1.  Vertical thrust only.
2.  Horizontal movement.
3.  Gravity without thrust.
4.  Variable-mass propulsion.
5.  Zero gimbal angle.
6.  Positive gimbal angle.
7.  Negative gimbal angle.
8.  RCS rotation.
9.  Angular damping.
10. Combined translation and rotation.
11. Fuel exhaustion.
12. Engine shutdown.

Compare against earlier experimental implementations wherever
applicable.

### Phase 6.7 --- Rotating spacecraft animation

Upgrade the existing animation to support:

-   Rotating spacecraft body.
-   Landing legs that rotate with the body.
-   Engine nozzle orientation.
-   Engine flame aligned with thrust direction.
-   Horizontal and vertical movement.
-   Variable mass and fuel.
-   RCS visualization where useful.
-   Trajectory tracking.
-   Real-time telemetry.

Display position, velocity, altitude, orientation, angular velocity,
fuel, mass, thrust, and gimbal angle.

Preserve the useful functionality of the Phase 5.9 animation.

### Phase 6.8 --- Complete physics validation

Validate translational physics, propulsion, rotation, attitude control,
numerical stability, coordinate transformations, force and torque signs,
edge cases, and timestep sensitivity.

Compare numerical results with analytical solutions wherever possible.
Check conservation principles where applicable.

Phase 6 is complete only after the integrated implementation and
important validation tests pass.

------------------------------------------------------------------------

## 15. Engineering and Teaching Rules

These rules apply throughout the project.

### Teach before coding

For each new concept:

1.  Explain what it is.
2.  Explain why the simulator needs it.
3.  Introduce the mathematical equation.
4.  Explain every variable and unit.
5.  Work through a numerical example.
6.  Connect it to the lunar lander.
7.  Then implement it in Python.

### Build progressively

For every subphase:

**Teach → Design → Implement → Execute → Validate → Explain results →
Continue**

Do not dump a large implementation without explaining it.

### Preserve existing implementations

Do not overwrite working experimental files unnecessarily. Use them as
references and validation programs.

### Provide complete executable code

For every new Python file, specify:

-   Filename and directory.
-   Dependencies.
-   PowerShell execution command.
-   Expected output.
-   Validation procedure.

### Validate the physics

A program executing without an error does not prove that its physics is
correct. Use analytical calculations, numerical comparisons, graphs,
varied initial conditions, and edge-case tests.

### Explain approximations

Clearly identify simplifications, assumptions, idealizations, and
numerical limitations. Do not describe a simplified model as a complete
high-fidelity spacecraft model.

### Do not rush into reinforcement learning

The custom physics engine must be sufficiently developed and validated
before PID, DQN, or PPO development begins.

------------------------------------------------------------------------

## 16. Project Phases (current numbering)

The earlier plan numbered later phases differently. This table replaces it.

| Phase | Main objective | Status |
|---|---|---|
| 7 | Landing gear, contact detection, collision response, friction, safe-landing classification | Complete |
| 8 | Sensors, noise, state estimation, Kalman filtering | Complete |
| 9 | Integrated PID guidance and control | Complete |
| 10 | Autonomous landing validation | **Closed 2026-12-14** (see section 0.8) |
| 11 | Complete Pygame visualization: animation, surface, flames, RCS, gear, dashboard | **Complete** (`visualization/`, experiment 29) |
| 12 | Custom Gymnasium environment: observation/action space, reward, reset/step, validation | Built early, kept, parked (section 0.11) |
| 13 | DQN agent: discrete control, replay, target network | Not started |
| 14 | PPO agent: continuous control, actor-critic, GAE | Not started |
| 15 | Comparison: PID vs DQN vs PPO (success rate, accuracy, fuel, stability, compute) | Not started |

Evaluation metrics: landing success rate, impact velocity, fuel consumption,
landing accuracy, landing angle, crash rate, training convergence, robustness.

The final research question is:

> How effectively can reinforcement learning algorithms learn autonomous
> lunar landing compared with classical PID-based control in a custom
> physics-based simulation environment?

------------------------------------------------------------------------

## 17. Immediate Next Action

Phase 10-11 completion fixes and slopes are done (section 0.12); the one open item is PID guidance on slopes steeper than 4 deg. The
Phase 12 environment exists (section 0.11). DQN training was started once by
mistake and stopped, with no model saved. Start Phase 13 only when asked.

Rules that still apply: inspect before editing, explain the physics before
implementing it, do not replace working physics code, validate each step and
review real test output before moving on, and do not tune the controller
further.

**The objective is to build an understandable, modular, testable
spacecraft simulation---not merely a collection of Python scripts that
happen to run.**
