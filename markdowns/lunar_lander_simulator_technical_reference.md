> **STALE (2026-12-14):** this reference stops at Phase 6.8 and says landing mechanics are not implemented. Landing, sensors, estimation, control and visualization now exist. See `plan.md` section 0 for current status.

# Autonomous Lunar Landing Simulator

## Technical Reference, Physics Handbook, Architecture, State/Configuration Guide, and Validation Manual

**Project:** Autonomous Lunar Landing: Physics-Based Simulation and
Reinforcement Learning\
**Working directory:** `E:\project\space_proj`\
**Documentation status:** Updated through the Phase 6.8 combined-motion
validation performed on 25 November 2026\
**Current development stage:** Integrated translational, propulsion,
rotational, engine-gimbal and RCS physics; landing mechanics not yet
implemented.

------------------------------------------------------------------------

# 0. Important note about code fidelity

This document consolidates the project decisions, formulas,
architecture, variable definitions, interfaces, test procedures, and
observed outputs available from the development history.

There is one important limitation: the complete current contents of
every `.py` file in your local `E:\project\space_proj` directory were
not available for direct inspection while preparing this document. The
project history contains detailed descriptions, function signatures,
test outputs, and some complete test scripts, but it does **not**
contain every exact source line from every experimental file and
integrated module.

Therefore:

-   File names, responsibilities, parameters, documented interfaces,
    formulas, and recorded test results below are based on the project
    history.
-   Code fragments labelled **documented interface** show the known API
    and behaviour; they are not represented as byte-for-byte copies of
    your local files.
-   Test scripts shown as **reference test code** reproduce the tests
    developed in this conversation. Check them against your local copy
    before replacing any file.
-   Experimental scripts from Phases 1--6.5 are inventoried and
    explained, but their complete source listings are not fabricated.
-   Do not overwrite your working source files with a reconstructed
    listing merely because it appears in this document.

For a truly exact, line-by-line appendix containing every current source
file, provide a ZIP of the current `space_proj` directory. This document
is still intended to be a useful standalone engineering reference.

------------------------------------------------------------------------

# 1. Project overview

## 1.1 What are we building?

We are building a custom two-dimensional lunar lander simulator from the
ground up.

The simulator is intended to become a physics environment in which a
spacecraft can:

1.  Move horizontally and vertically.
2.  Consume propellant and change mass.
3.  Rotate around its centre of mass.
4.  Change thrust direction using an engine gimbal.
5.  Use reaction-control thrusters (RCS) to control attitude.
6.  Detect and respond to landing-surface contact.
7.  Estimate its state using simulated sensors.
8.  Land autonomously using a classical controller.
9.  Serve as the environment for reinforcement-learning agents.
10. Support quantitative comparisons between classical control and
    reinforcement learning.

This is **not** a project that simply trains an agent using the built-in
physics of Gymnasium's LunarLander. The long-term objective is to create
and own the simulator physics.

## 1.2 Research direction

The intended research question is:

> How effectively can reinforcement learning algorithms learn autonomous
> lunar landing compared with classical PID-based control in a custom
> physics-based simulation environment?

The final comparison is expected to consider:

-   Landing success rate.
-   Landing position error.
-   Vertical landing speed.
-   Horizontal landing speed.
-   Spacecraft tilt at touchdown.
-   Fuel consumed.
-   Crash rate.
-   Robustness to initial-condition changes and disturbances.
-   Generalisation to different spacecraft configurations.

## 1.3 Development pipeline

``` text
Conceptual physics
      |
      v
1D vertical simulator
      |
      v
Rocket propulsion and variable mass
      |
      v
2D translational simulator
      |
      v
Spacecraft rotational dynamics
      |
      v
Unified physics engine
      |
      v
Landing gear and collision mechanics
      |
      v
Sensors and state estimation
      |
      v
Classical PID landing controller
      |
      v
Custom Gymnasium-compatible environment
      |
      v
DQN and PPO agents
      |
      v
Evaluation, comparison and research report
```

The architecture is deliberately incremental. Physics is implemented and
validated before control and learning are layered on top.

------------------------------------------------------------------------

# 2. Units, coordinate system, and sign conventions

The simulator uses SI units.

  Quantity                Unit             Symbol
  ----------------------- ---------------- --------
  Position                metre            m
  Velocity                metre/second     m/s
  Acceleration            metre/second²    m/s²
  Mass                    kilogram         kg
  Force                   newton           N
  Time                    second           s
  Angle                   radian           rad
  Angular velocity        radian/second    rad/s
  Angular acceleration    radian/second²   rad/s²
  Torque                  newton-metre     N·m
  Moment of inertia       kg·m²            kg·m²
  Fuel consumption rate   kg/s             kg/s
  Exhaust velocity        m/s              m/s

## 2.1 World coordinates

The world coordinate convention is:

-   Positive X points right.
-   Negative X points left.
-   Positive Y points upward.
-   Negative Y points downward.
-   Lunar gravity acts in the negative Y direction.

The translational state is:

\[ `\mathbf{s}`{=tex}\_{trans} = (x,y,v_x,v_y) \]

where:

-   `x`: horizontal position.
-   `y`: vertical position or altitude relative to the chosen surface
    reference.
-   `vx`: horizontal velocity.
-   `vy`: vertical velocity.

## 2.2 Orientation convention

The project uses this orientation convention:

-   `theta = 0`: spacecraft points vertically upward.
-   Positive `theta`: spacecraft tilts clockwise/rightward according to
    the project's chosen convention.
-   Negative `theta`: spacecraft tilts counter-clockwise/leftward.
-   Angles are stored in radians.
-   Degrees are used only for human-readable output and plots.

The engine's thrust direction is measured from the positive vertical
axis, not the positive horizontal axis. This is why the X and Y thrust
components use sine and cosine in the order shown later.

**Do not casually replace this convention with the more common
mathematical convention.** The project code, body-to-world
transformation, torque sign, and tests must all use one consistent
convention.

------------------------------------------------------------------------

# 3. Physical concepts and equations

## 3.1 Newton's second law

Newton's second law connects net force, mass, and acceleration:

\[ `\mathbf{F}`{=tex}\_{net}=m`\mathbf{a}`{=tex} \]

Therefore:

\[ `\mathbf{a}`{=tex}=`\frac{\mathbf{F}_{net}}{m}`{=tex} \]

Definitions:

-   `F_net`: vector sum of all forces acting on the spacecraft, in
    newtons.
-   `m`: current spacecraft mass, in kilograms.
-   `a`: resulting acceleration, in m/s².

A force does not directly set velocity. It causes acceleration, and
acceleration changes velocity over time.

### Numerical example

If a 1,000 kg spacecraft experiences a net horizontal force of 100 N:

\[ a_x=`\frac{100}{1000}`{=tex}=0.1 `\mathrm{m/s^2}`{=tex} \]

After 2 seconds at constant acceleration from rest:

\[ v_x=0+0.1(2)=0.2 `\mathrm{m/s}`{=tex} \]

## 3.2 Lunar gravity

The project's simplified lunar gravitational acceleration is:

\[ g\_{moon}=1.62 `\mathrm{m/s^2}`{=tex} \]

The gravitational force magnitude is:

\[ F_g=mg\_{moon} \]

Because gravity points downward in our world coordinates:

\[ F\_{g,x}=0 \]

\[ F\_{g,y}=-mg\_{moon} \]

For a 1,000 kg spacecraft:

\[ F_g=1000(1.62)=1620 `\mathrm{N}`{=tex} \]

The vertical force contribution is therefore -1,620 N.

This model treats lunar gravity as constant over the simulation region.
It does not model changes in gravity with altitude or local terrain.

## 3.3 Thrust and thrust components

The main engine generates thrust magnitude `T`. The project defines the
thrust angle relative to the positive vertical axis.

\[ T_x=T`\sin`{=tex}(`\phi`{=tex}) \]

\[ T_y=T`\cos`{=tex}(`\phi`{=tex}) \]

where:

-   `T`: engine thrust magnitude, N.
-   `phi`: absolute thrust direction in world coordinates, rad.
-   `Tx`: horizontal thrust component, N.
-   `Ty`: vertical thrust component, N.

Examples:

    Absolute thrust angle   Horizontal component   Vertical component
  ----------------------- ---------------------- --------------------
                       0°                      0                    T
                     +30°                  +0.5T              +0.866T
                     -30°                  -0.5T              +0.866T
                     +90°                     +T      approximately 0
                     -90°                     -T      approximately 0

For 2,000 N at 30°:

\[ T_x=2000`\sin`{=tex}(30\^`\circ`{=tex})=1000 `\mathrm{N}`{=tex} \]

\[
T_y=2000`\cos`{=tex}(30\^`\circ`{=tex})`\approx1732.05`{=tex} `\mathrm{N}`{=tex}
\]

## 3.4 Net translational force

The integrated translation model includes engine thrust, external forces
(such as RCS), and gravity.

\[ F\_{net,x}=T_x+F\_{external,x} \]

\[ F\_{net,y}=T_y+F\_{external,y}-mg \]

Then:

\[ a_x=`\frac{F_{net,x}}{m}`{=tex} \]

\[ a_y=`\frac{F_{net,y}}{m}`{=tex} \]

External force inputs are important because RCS thrusters can cause both
rotation and translation. A pair of opposing RCS thrusters may cancel
their net force while their torques add.

## 3.5 Translational numerical integration

The project uses semi-implicit Euler integration.

First update velocity:

\[ v\_{x,new}=v\_{x,old}+a_x`\Delta `{=tex}t \]

\[ v\_{y,new}=v\_{y,old}+a_y`\Delta `{=tex}t \]

Then update position using the new velocity:

\[ x\_{new}=x\_{old}+v\_{x,new}`\Delta `{=tex}t \]

\[ y\_{new}=y\_{old}+v\_{y,new}`\Delta `{=tex}t \]

where `dt` is the simulation timestep.

The current default timestep is:

\[ `\Delta `{=tex}t=0.02 `\mathrm{s}`{=tex} \]

This corresponds to 50 simulation updates per simulated second.

### Why semi-implicit Euler?

Explicit Euler updates position using the old velocity. Semi-implicit
Euler updates velocity first and then position using the new velocity.
It is a simple and commonly useful integration method for mechanical
simulations, though it is not exact and still has timestep-dependent
error.

For constant acceleration, an analytical position solution is:

\[ x(t)=x_0+v\_{x,0}t+`\frac{1}{2}`{=tex}a_xt\^2 \]

\[ y(t)=y_0+v\_{y,0}t+`\frac{1}{2}`{=tex}a_yt\^2 \]

The numerical and analytical answers should approach one another as the
timestep is reduced, subject to the integration scheme and model
assumptions.

------------------------------------------------------------------------

# 4. Rocket propulsion and variable mass

## 4.1 Dry mass, fuel mass, and total mass

The spacecraft consists of:

-   Dry mass: structure, engine, tanks, electronics, landing gear, and
    other non-propellant components.
-   Fuel mass: remaining propellant.
-   Total mass: dry mass plus remaining fuel.

\[ m(t)=m\_{dry}+m\_{fuel}(t) \]

Project defaults:

  Parameter                 Value
  -------------------- ----------
  Dry mass                 800 kg
  Initial fuel             200 kg
  Initial total mass     1,000 kg

As fuel is consumed, the spacecraft's total mass decreases. The mass
used in force-to-acceleration calculations must therefore be the current
mass, not always the initial 1,000 kg.

## 4.2 Mass flow rate

The fuel consumption rate at full throttle is:

\[ `\dot `{=tex}m=5 `\mathrm{kg/s}`{=tex} \]

The dot indicates a rate with respect to time. In this project, the
configured value is a positive fuel-consumption magnitude. Physically,
the spacecraft's fuel mass decreases:

\[ `\frac{dm_{fuel}}{dt}`{=tex}=-`\dot `{=tex}m \]

For throttle `u` between 0 and 1:

\[ `\dot `{=tex}m\_{actual}=`\dot `{=tex}m\_{max}u \]

Over a timestep:

\[
`\Delta `{=tex}m\_{fuel,requested}=`\dot `{=tex}m\_{max}u`\Delta `{=tex}t
\]

The actual fuel consumed cannot exceed the available fuel:

\[
`\Delta `{=tex}m\_{fuel}=`\min`{=tex}(`\dot `{=tex}m\_{max}u`\Delta `{=tex}t, m\_{fuel})
\]

Then:

\[ m\_{fuel,new}=m\_{fuel,old}-`\Delta `{=tex}m\_{fuel} \]

Fuel must never become negative.

## 4.3 Throttle

Throttle is a dimensionless control input:

\[ 0`\leq `{=tex}u`\leq1`{=tex} \]

-   `u = 0`: engine off.
-   `u = 0.5`: 50% commanded thrust and configured fuel-flow rate.
-   `u = 1`: full thrust and full configured fuel-flow rate.

The simplified engine model uses:

\[ T=T\_{max}u \]

Project maximum thrust:

\[ T\_{max}=2000 `\mathrm{N}`{=tex} \]

At 50% throttle:

\[ T=2000(0.5)=1000 `\mathrm{N}`{=tex} \]

## 4.4 Exhaust velocity and thrust equation

The ideal rocket thrust relationship used in the project is:

\[ T=`\dot `{=tex}m v_e \]

where:

-   `T`: thrust, N.
-   `mdot`: propellant mass flow rate, kg/s.
-   `ve`: effective exhaust velocity, m/s.

With:

-   `mdot = 5 kg/s`
-   `ve = 400 m/s`

we get:

\[ T=5(400)=2000 `\mathrm{N}`{=tex} \]

This is consistent with the configured maximum thrust.

The simple model does not separately model pressure thrust or changing
engine efficiency.

## 4.5 Tsiolkovsky rocket equation

The ideal rocket equation gives the velocity change available from
expelling propellant:

\[
`\Delta `{=tex}v=v_e`\ln`{=tex}`\left`{=tex}(`\frac{m_0}{m_f}`{=tex}`\right`{=tex})
\]

where:

-   `ve`: effective exhaust velocity.
-   `m0`: initial mass.
-   `mf`: final mass.
-   `ln`: natural logarithm.

For this project's initial and dry masses:

\[
`\Delta `{=tex}v=400`\ln`{=tex}`\left`{=tex}(`\frac{1000}{800}`{=tex}`\right`{=tex})
\]

This gives the ideal propulsive delta-v for the specified mass ratio,
under the rocket-equation assumptions. It is not the actual landing
velocity and does not include gravity, thrust direction changes, or
control losses.

**Important modelling distinction:** The integrated simulator uses
force-based timestep integration with changing mass. Do not also apply
the rocket-equation delta-v as an additional velocity increment in the
same timestep. Doing both would double-count propulsion.

## 4.6 Partial fuel burn within a timestep

A particularly important edge case occurs when the spacecraft has less
fuel than is needed for a full timestep.

At full throttle:

-   Full-timestep requested fuel = `5 × 1 × 0.02 = 0.1 kg`.
-   If only 0.05 kg remains, fuel lasts:

\[ t\_{burn}=`\frac{0.05}{5}`{=tex}=0.01 `\mathrm{s}`{=tex} \]

The remaining timestep is:

\[ t\_{coast}=0.02-0.01=0.01 `\mathrm{s}`{=tex} \]

The integrator therefore divides the timestep into:

1.  A powered burn interval.
2.  An unpowered coast interval.

The engine must not continue generating thrust during the coast portion
or subsequent timesteps after the tank is empty.

The propulsion module reports the actual burn duration so the integrator
can handle this case.

------------------------------------------------------------------------

# 5. Rotational dynamics

## 5.1 Orientation, angular velocity, and angular acceleration

Translational movement describes where the spacecraft moves. Rotational
movement describes how it turns.

-   `theta`: spacecraft orientation, rad.
-   `omega`: angular velocity, rad/s.
-   `alpha`: angular acceleration, rad/s².

Angular velocity tells us how quickly orientation changes. Angular
acceleration tells us how quickly angular velocity changes.

## 5.2 Torque

Torque is the rotational effect of a force applied away from the centre
of mass.

For a force applied at a lever arm:

\[ \|`\tau`{=tex}\|=rF`\sin`{=tex}(`\beta`{=tex}) \]

where:

-   `r`: distance from the centre of mass to the force application
    point.
-   `F`: force magnitude.
-   `beta`: angle between the lever arm and force.
-   `tau`: torque magnitude.

A force whose line of action passes through the centre of mass produces
no torque about that centre. A larger lever arm or larger perpendicular
force component produces more torque.

The project uses a specific 2D torque sign convention:

\[ `\tau`{=tex}\_{project}=r_yF_x-r_xF_y \]

This is the negative of the conventional 2D cross-product scalar
`rx*Fy - ry*Fx`. It is a deliberate project convention. Preserve it
consistently across the engine, RCS, tests, and controller.

## 5.3 Engine torque

The engine mount is configured in body coordinates:

-   `engine_mount_x = 0 m`
-   `engine_mount_y = -2 m`

This means the engine is 2 m below the centre of mass in the
spacecraft's body frame.

The gimballed thrust is applied at this offset. A sideways thrust
component therefore produces torque.

At 5° relative gimbal and 2,000 N thrust:

\[
T_x=2000`\sin`{=tex}(5\^`\circ`{=tex})`\approx174.31`{=tex} `\mathrm{N}`{=tex}
\]

For a vertical spacecraft, the mount is at `(0,-2)` in world
coordinates. Using the project's torque convention:

\[ `\tau`{=tex}=(-2)(174.31)-(0)(T_y) \]

\[ `\tau`{=tex}`\approx-348.62`{=tex} `\mathrm{N\,m}`{=tex} \]

This matches the recorded engine torque test.

The torque sign is meaningful only together with the project's
clockwise-positive orientation convention and the selected torque
formula.

## 5.4 Moment of inertia

Moment of inertia measures resistance to angular acceleration. It is the
rotational analogue of mass.

For a uniform rectangular body rotating about its centre, perpendicular
to the rectangle:

\[ I=`\frac{m(w^2+h^2)}{12}`{=tex} \]

where:

-   `m`: mass, kg.
-   `w`: width, m.
-   `h`: height, m.
-   `I`: moment of inertia, kg·m².

Project geometry:

-   Width = 2 m.
-   Height = 4 m.

At mass 1,000 kg:

\[ I=`\frac{1000(2^2+4^2)}{12}`{=tex} =`\frac{1000(20)}{12}`{=tex}
`\approx1666.67`{=tex} `\mathrm{kg\,m^2}`{=tex} \]

At mass 900 kg:

\[ I=`\frac{900(20)}{12}`{=tex}=1500 `\mathrm{kg\,m^2}`{=tex} \]

The current implementation can use a configured explicit moment of
inertia if supplied. If it is `None`, the simplified rectangular-body
estimate is calculated using current total mass.

**Approximation:** This treats the spacecraft as a uniform rectangle. A
real lander has concentrated masses and a changing fuel distribution.
Removing fuel does not necessarily change the real moment of inertia in
the same way as uniformly scaling the entire body. This approximation
should be refined if high-fidelity rotational dynamics become a research
requirement.

## 5.5 Angular acceleration and integration

Rotational Newton's law:

\[ `\tau`{=tex}=I`\alpha`{=tex} \]

Therefore:

\[ `\alpha`{=tex}=`\frac{\tau}{I}`{=tex} \]

The current rotation update uses:

\[
`\omega`{=tex}*{new}=`\omega`{=tex}*{old}+`\alpha`{=tex}`\Delta `{=tex}t
\]

Then:

\[
`\theta`{=tex}*{new}=`\theta`{=tex}*{old}+`\omega`{=tex}\_{new}`\Delta `{=tex}t
\]

This is semi-implicit Euler integration applied to rotation.

## 5.6 Body coordinates and world coordinates

The spacecraft has a coordinate frame attached to its body. Engine
mounts and RCS locations are naturally defined in this body frame.
Forces and positions must be transformed into world coordinates before
combining them with world-frame translation and torque calculations.

For the project's clockwise-positive convention, the body-to-world
transform is:

\[
```{=tex}
\begin{bmatrix}
x_w\\y_w
\end{bmatrix}
```
=
```{=tex}
\begin{bmatrix}
\cos\theta&\sin\theta\\
-\sin\theta&\cos\theta
\end{bmatrix}
\begin{bmatrix}
x_b\\y_b
\end{bmatrix}
```
\]

Thus:

\[ x_w=x_b`\cos`{=tex}`\theta`{=tex}+y_b`\sin`{=tex}`\theta`{=tex} \]

\[ y_w=-x_b`\sin`{=tex}`\theta`{=tex}+y_b`\cos`{=tex}`\theta`{=tex} \]

The same rotation convention is applied to body-frame forces.

Do not use a standard counter-clockwise rotation matrix in one module
and this clockwise-positive matrix in another.

------------------------------------------------------------------------

# 6. Engine gimbal and RCS

## 6.1 Engine gimbal angle

The engine gimbal angle is **relative to the spacecraft body**.

-   `theta`: spacecraft orientation in world coordinates.
-   `gimbal_angle`: engine deflection relative to the spacecraft.
-   `thrust_angle`: absolute engine thrust direction in world
    coordinates.

The relationship is:

\[ `\phi`{=tex}\_{world}=`\theta`{=tex}+gimbal \]

Then:

\[ T_x=T`\sin`{=tex}(`\phi`{=tex}\_{world}) \]

\[ T_y=T`\cos`{=tex}(`\phi`{=tex}\_{world}) \]

Maximum configured gimbal magnitude:

\[ \|gimbal\|`\leq5`{=tex}\^`\circ`{=tex} \]

The engine can therefore point in different world directions as the
spacecraft rotates, even when the relative gimbal command remains
unchanged.

A zero gimbal angle does not mean world-vertical thrust. It means thrust
aligned with the spacecraft's current body axis.

## 6.2 Reaction-control system (RCS)

RCS thrusters are small thrusters used to control spacecraft attitude.
Unlike the main engine, they can be positioned around the body to create
torque.

The current simplified RCS arrangement is:

  Thruster   Body position   Body force
  ---------- --------------- --------------
  upper      `(0, +2)` m     `(+10, 0)` N
  lower      `(0, -2)` m     `(-10, 0)` N

Each thruster's force and position are transformed into world
coordinates before the net force and torque are calculated.

The current RCS module reports:

-   Net horizontal force.
-   Net vertical force.
-   Total torque.
-   Per-thruster diagnostics.

Recorded tests:

  Active thrusters     Net force X   Net force Y   Total torque
  ------------------ ------------- ------------- --------------
  upper + lower                0 N           0 N        +40 N·m
  upper only                 +10 N           0 N        +20 N·m
  lower only                 -10 N           0 N        +20 N·m
  none                         0 N           0 N          0 N·m

This is why RCS is not merely a torque input. A single RCS thruster also
changes translational motion.

## 6.3 Angular damping

An earlier standalone experiment implemented simplified angular damping.
Damping is an opposing torque intended to reduce angular velocity.

A simple model can be expressed as:

\[ `\tau`{=tex}\_d=-c`\omega`{=tex} \]

where `c` is a damping coefficient.

This is a simplified control/actuator model, not ordinary aerodynamic
drag. A spacecraft in vacuum does not experience air resistance. Damping
also does not automatically command the spacecraft to a desired angle;
it only resists angular motion.

The current integrated file inventory described in the project history
does not include a separate `physics/damping.py`. Do not assume the old
standalone damping experiment is already part of the unified
`simulation_step()` unless the local integrator confirms it.

------------------------------------------------------------------------

# 7. Spacecraft state: every variable

The state represents the spacecraft's **current dynamic condition**.
These values change as the simulation runs.

The current state design is:

\[ S=(x,y,v_x,v_y,`\theta`{=tex},`\omega`{=tex},fuel,time) \]

Current mass is derived from dry mass plus remaining fuel. It is not
stored as an independent state attribute in the current design.

  -------------------------------------------------------------------------------
  State field    Meaning             Unit           When it        Why it changes
                                                    changes        
  -------------- ------------------- -------------- -------------- --------------
  `x`            Horizontal position m              During         Horizontal
                                                    translation    velocity moves
                                                    update         the spacecraft

  `y`            Vertical            m              During         Vertical
                 position/altitude                  translation    velocity moves
                                                    update         the spacecraft

  `vx`           Horizontal velocity m/s            When net       Engine thrust
                                                    horizontal     and external
                                                    force acts     forces
                                                                   accelerate it

  `vy`           Vertical velocity   m/s            When net       Vertical
                                                    vertical force thrust,
                                                    acts           external
                                                                   forces and
                                                                   gravity
                                                                   accelerate it

  `theta`        Orientation         rad            During         Angular
                                                    rotation       velocity
                                                    update         changes
                                                                   spacecraft
                                                                   attitude

  `omega`        Angular velocity    rad/s          When net       Torque
                                                    torque acts    produces
                                                                   angular
                                                                   acceleration

  `fuel`         Remaining           kg             During         Engine
                 propellant                         propulsion     consumes
                                                    update         propellant
                                                                   when throttle
                                                                   is nonzero and
                                                                   fuel is
                                                                   available

  `time`         Elapsed simulation  s              Once per       Tracks
                 time                               completed      simulated
                                                    simulation     elapsed time
                                                    step           
  -------------------------------------------------------------------------------

## 7.1 Why is mass derived?

Current mass is:

\[ m=m\_{dry}+fuel \]

The state exposes a method documented as:

``` python
state.get_mass(config)
```

This is why the following is not valid for the current class:

``` python
state.mass
```

Use:

``` python
current_mass = state.get_mass(config)
```

This avoids storing both `fuel` and `mass` independently and
accidentally allowing them to disagree.

## 7.2 Initial state

A typical initial state is:

``` python
state = SpacecraftState(
    x=0,
    y=100,
    vx=0,
    vy=0,
    theta=0,
    omega=0,
    fuel=200
)
```

The state constructor uses defaults for fields not explicitly supplied,
including elapsed time. The documented state validation checks finite
numeric values, nonnegative fuel/time, and fuel not exceeding configured
initial capacity.

## 7.3 State lifecycle during one timestep

At a high level:

1.  Read the current state.
2.  Validate the requested throttle and gimbal command.
3.  Determine engine thrust and propellant consumption.
4.  Determine burn time and any coast time in the timestep.
5.  Calculate engine thrust direction and torque.
6.  Calculate RCS forces and torque.
7.  Update translation during the burn interval.
8.  Update translation during any coast interval.
9.  Combine the time-weighted torque and update rotation.
10. Advance simulation time.
11. Validate the resulting state.
12. Return diagnostics.

This ordering is important because mass, thrust, forces, and torques are
coupled.

------------------------------------------------------------------------

# 8. Configuration: every variable

Configuration contains relatively fixed physical parameters and
simulation settings. Unlike dynamic state, these values normally do not
change every timestep.

Documented default configuration:

  ---------------------------------------------------------------------------------
  Configuration field                     Default Unit             Purpose
  ------------------------- --------------------- ---------------- ----------------
  `dry_mass`                                  800 kg               Mass remaining
                                                                   when all fuel is
                                                                   exhausted

  `initial_fuel`                              200 kg               Initial
                                                                   propellant
                                                                   capacity

  `exhaust_velocity`                          400 m/s              Effective
                                                                   exhaust velocity
                                                                   used in thrust
                                                                   relationship

  `fuel_consumption_rate`                       5 kg/s             Full-throttle
                                                                   propellant
                                                                   consumption rate

  `max_thrust`                              2,000 N                Maximum
                                                                   main-engine
                                                                   thrust

  `width`                                       2 m                Simplified
                                                                   rectangular
                                                                   spacecraft width

  `height`                                      4 m                Simplified
                                                                   rectangular
                                                                   spacecraft
                                                                   height

  `engine_mount_x`                              0 m                Engine mount
                                                                   horizontal
                                                                   coordinate in
                                                                   body frame

  `engine_mount_y`                             -2 m                Engine mount
                                                                   vertical
                                                                   coordinate in
                                                                   body frame

  `max_gimbal_angle`                           5° rad internally   Maximum relative
                                                                   engine
                                                                   deflection

  `lunar_gravity`                            1.62 m/s²             Constant lunar
                                                                   gravitational
                                                                   acceleration

  `dt`                                       0.02 s                Simulation
                                                                   timestep

  `moment_of_inertia`                      `None` kg·m² if         Optional
                                                  supplied         explicit
                                                                   inertia;
                                                                   otherwise
                                                                   estimate from
                                                                   mass and
                                                                   dimensions
  ---------------------------------------------------------------------------------

The gimbal default is represented in code as `math.radians(5)`.

## 8.1 Which configuration values affect each module?

  -----------------------------------------------------------------------
  Module                              Configuration values used
  ----------------------------------- -----------------------------------
  Propulsion                          dry mass, initial fuel, exhaust
                                      velocity, fuel consumption rate,
                                      maximum thrust, timestep

  Translation                         timestep, lunar gravity

  Rotation                            moment of inertia, width, height,
                                      current mass, timestep

  Engine torque                       engine mount X/Y, spacecraft
                                      orientation, thrust and gimbal
                                      angle

  RCS                                 RCS thruster geometry and force
                                      definitions in the RCS module

  Integrator                          timestep, fuel/propulsion
                                      parameters, gravity, inertia,
                                      gimbal limit and engine geometry
  -----------------------------------------------------------------------

## 8.2 When should configuration change?

Configuration changes when conducting a new experiment or changing the
spacecraft design. Examples:

-   Increase dry mass to test a heavier lander.
-   Increase fuel capacity to test endurance.
-   Change engine thrust or fuel flow to model another engine.
-   Change dimensions to test another geometry.
-   Change timestep to study numerical accuracy.
-   Change maximum gimbal angle to test actuator authority.

Do not modify configuration values inside every physics update unless a
parameter is intentionally modelled as time-varying.

------------------------------------------------------------------------

# 9. Integrated code architecture and file inventory

## 9.1 Current working directory

``` text
E:\project\space_proj
```

The integrated architecture documented in the latest project history is:

``` text
space_proj/
│
├── spacecraft/
│   ├── __init__.py
│   ├── state.py
│   └── configuration.py
│
├── physics/
│   ├── __init__.py
│   ├── translation.py
│   ├── propulsion.py
│   ├── integrator.py
│   ├── rotation.py
│   ├── torque.py
│   └── rcs.py
│
├── 1_vertical_simulator.py
├── 2_2d_simulator.py
├── 3_visualization.py
├── 4_variable_mass_2d.py
├── 5_variable_mass_animation.py
├── 6_rotational_simulator.py
├── 7_torque_calculator.py
├── 8_moment_of_inertia.py
├── 9_rcs_thrusters.py
├── 10_engine_gimbal.py
├── 11_angular_damping.py
│
├── test_spacecraft_state.py
├── test_translation.py
├── test_external_force.py
├── test_propulsion.py
├── test_integrator.py
├── test_rotation.py
├── test_torque.py
├── test_rcs.py
├── test_full_integration.py
├── test_long_simulation.py
├── test_fuel_exhaustion.py
└── test_combined_motion.py
```

This is the file inventory established from the project history. Confirm
the actual tree in PowerShell before reorganising anything:

``` powershell
tree /F
```

The earlier experimental scripts should be preserved. The integrated
modules are separate from those experiments.

## 9.2 Package files

### `spacecraft/__init__.py`

Marks `spacecraft` as a Python package and may expose convenient
imports. It does not perform simulation physics.

### `physics/__init__.py`

Marks `physics` as a Python package. It does not perform simulation
physics.

## 9.3 `spacecraft/state.py`

Responsibility:

-   Define the spacecraft's dynamic state.
-   Provide the current-mass calculation.
-   Validate state values.
-   Keep dynamic state separate from physical configuration.

Documented class/API:

``` python
SpacecraftState(
    x=0.0,
    y=0.0,
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0,
    fuel=...,
    time=0.0
)

state.get_mass(config)
state.validate(config)
```

Important: the exact constructor defaults and validation implementation
should be read from the local file. The key verified design fact is that
mass is calculated through `get_mass(config)` rather than accessed as
`state.mass`.

## 9.4 `spacecraft/configuration.py`

Responsibility:

-   Store the spacecraft's physical parameters.
-   Store the simulation timestep.
-   Provide a single source of truth for default configuration.

Documented class/API:

``` python
config = SpacecraftConfig()
```

The class includes the configuration fields listed in Section 8.

## 9.5 `physics/propulsion.py`

Responsibility:

-   Validate throttle.
-   Calculate commanded thrust.
-   Calculate fuel consumption.
-   Prevent negative fuel.
-   Handle empty tanks.
-   Determine actual burn duration when fuel runs out partway through a
    timestep.
-   Return propulsion diagnostics.

Documented function:

``` python
update_propulsion(state, config, throttle)
```

Documented output keys include:

``` text
thrust
fuel_consumed
remaining_fuel
mass
actual_burn_time
```

Known behaviour:

-   Throttle must be finite and between 0 and 1.
-   If throttle is zero or fuel is empty, thrust and fuel consumption
    are zero.
-   Requested fuel is limited by available fuel.
-   Fuel is clamped at zero.
-   Actual burn duration is calculated from actual fuel consumed and the
    commanded fuel-flow rate.

## 9.6 `physics/translation.py`

Responsibility:

-   Calculate engine thrust components.
-   Add external forces.
-   Add lunar gravity.
-   Calculate net force and acceleration.
-   Update velocity and position.

Documented function signature:

``` python
update_translation(
    state,
    config,
    thrust,
    thrust_angle,
    dt=None,
    mass=None,
    external_force_x=0.0,
    external_force_y=0.0
)
```

The function supports an explicit mass override so the integrator can
use an appropriate mass during a burn/coast subinterval.

Documented diagnostics include:

``` text
thrust_x
thrust_y
ax
ay
acceleration_x
acceleration_y
engine_thrust_x
engine_thrust_y
external force components
net force components
gravity force components
```

Compatibility aliases `thrust_x`, `thrust_y`, `ax`, and `ay` were
retained because older tests use them.

## 9.7 `physics/rotation.py`

Responsibility:

-   Calculate moment of inertia.
-   Calculate angular acceleration.
-   Update angular velocity.
-   Update orientation.

Documented functions:

``` python
calculate_moment_of_inertia(state, config)
update_rotation(state, config, torque, dt=None)
```

The default inertia model is a uniform rectangular body:

\[ I=`\frac{m(w^2+h^2)}{12}`{=tex} \]

The angular update is:

\[ `\alpha`{=tex}=`\frac{\tau}{I}`{=tex} \]

\[ `\omega`{=tex}*{new}=`\omega`{=tex}*{old}+`\alpha `{=tex}dt \]

\[ `\theta`{=tex}*{new}=`\theta`{=tex}*{old}+`\omega`{=tex}\_{new}dt \]

## 9.8 `physics/torque.py`

Responsibility:

-   Determine absolute thrust direction.
-   Resolve thrust into world-coordinate components.
-   Transform the engine mount from body coordinates to world
    coordinates.
-   Calculate engine torque about the centre of mass.

Documented function:

``` python
calculate_engine_torque(state, config, thrust, gimbal_angle)
```

Documented return information includes thrust angle, thrust components,
engine mount world coordinates, and torque.

## 9.9 `physics/rcs.py`

Responsibility:

-   Define simplified RCS thruster positions and forces.
-   Transform each thruster's position and force into world coordinates.
-   Calculate net RCS force.
-   Calculate total RCS torque.
-   Return per-thruster diagnostics.

Documented functions:

``` python
body_to_world(x, y, theta)
calculate_rcs_effects(state, active_thrusters)
```

The documented active-thruster dictionary uses names such as `"upper"`
and `"lower"` with Boolean values.

## 9.10 `physics/integrator.py`

This is the central integration module.

Documented function signature:

``` python
simulation_step(
    state,
    config,
    throttle,
    gimbal_angle=0.0,
    active_thrusters=None,
    thrust_angle=None
)
```

The optional `thrust_angle` is a legacy compatibility input described in
the project history. New code should use relative `gimbal_angle`. Do not
mix the two angle meanings.

### Documented timestep sequence

1.  Validate the state and commands.
2.  Record initial mass and initial orientation.
3.  Resolve gimbal command and absolute thrust direction.
4.  Update propulsion and consume fuel.
5.  Determine final mass.
6.  Calculate average burn mass.
7.  Determine burn and coast durations.
8.  Calculate engine torque.
9.  Calculate RCS force and torque.
10. Update translation over the burn interval.
11. Update translation over the coast interval, if any.
12. Calculate the time-weighted average torque.
13. Update rotation.
14. Advance simulation time.
15. Validate the final state.
16. Return diagnostics.

The time-weighted torque documented for the current integrator is:

\[ `\tau`{=tex}\_{avg}=
`\frac{\tau_{engine}t_{burn}+\tau_{RCS}\Delta t}{\Delta t}`{=tex} \]

This reflects that the engine torque is applied during the burn
duration, while the RCS torque is applied for the full timestep in the
documented model.

The integrator returns diagnostics including mass, thrust, fuel
consumption, burn/coast duration, thrust angle, gimbal angle, engine
torque, RCS force and torque, average torque, translation diagnostics,
rotation diagnostics, position, velocity, orientation, angular velocity,
and time.

### Important numerical approximations

The current integrated model uses simplified timestep coupling:

-   Forces and torque are calculated using the orientation at the start
    of the timestep.
-   The thrust direction is held fixed during that timestep.
-   Rotation is updated using an average torque after the translational
    substeps.
-   The burn phase uses average initial/final mass as a simplified
    approximation.
-   The rectangular-body inertia model approximates the spacecraft mass
    distribution.

This is a workable development model, not a high-fidelity flight
dynamics solver. The next validation/refinement work should compare
different timestep sizes and consider tighter coupling between
translation, rotation, thrust direction, and mass distribution.

------------------------------------------------------------------------

# 10. Experimental scripts: what each file is for

These files preserve the development history and allow individual
physics concepts to be tested independently.

  --------------------------------------------------------------------------------
  File                             Main purpose            Main concepts
  -------------------------------- ----------------------- -----------------------
  `1_vertical_simulator.py`        First vertical lander   Gravity, thrust, mass,
                                   model                   velocity, altitude

  `2_2d_simulator.py`              2D movement             X/Y position, velocity,
                                                           thrust components

  `3_visualization.py`             2D visualisation        Animation, trajectory,
                                                           staged thrust

  `4_variable_mass_2d.py`          2D variable-mass model  Fuel, mass changes,
                                                           thrust and acceleration

  `5_variable_mass_animation.py`   Animated variable-mass  Body geometry, flame,
                                   model                   telemetry, graphs

  `6_rotational_simulator.py`      Standalone rotational   Orientation, angular
                                   dynamics                velocity, torque

  `7_torque_calculator.py`         Torque experiments      Force location, lever
                                                           arm, torque sign

  `8_moment_of_inertia.py`         Inertia calculations    Mass distribution
                                                           approximation

  `9_rcs_thrusters.py`             RCS experiments         Thruster forces, net
                                                           force, net torque

  `10_engine_gimbal.py`            Gimballed engine        Relative gimbal angle,
                                                           thrust components,
                                                           torque

  `11_angular_damping.py`          Simplified damping      Opposing torque and
                                   experiment              angular velocity
  --------------------------------------------------------------------------------

Do not delete these files simply because the integrated modules now
exist. They are useful references for debugging and comparing the
integrated implementation.

------------------------------------------------------------------------

# 11. Test files and what each validates

  -----------------------------------------------------------------------
  Test file                           Purpose
  ----------------------------------- -----------------------------------
  `test_spacecraft_state.py`          State defaults, mass calculation,
                                      and state validation

  `test_translation.py`               Vertical, horizontal, gravity-only,
                                      angled thrust, velocity handling

  `test_external_force.py`            External force support in
                                      translation

  `test_propulsion.py`                Full/half throttle, engine off, low
                                      fuel, empty tank, invalid throttle

  `test_integrator.py`                Propulsion + translation timestep
                                      coordination

  `test_rotation.py`                  Inertia, positive/negative/zero
                                      torque, changing mass

  `test_torque.py`                    Engine torque, gimbal sign, rotated
                                      spacecraft

  `test_rcs.py`                       RCS net force and torque

  `test_full_integration.py`          Engine gimbal, RCS, combined
                                      torque, rotated thrust direction

  `test_long_simulation.py`           5,000 consecutive steps and
                                      finite-state checks

  `test_fuel_exhaustion.py`           Partial final burn, engine
                                      shutdown, gravity after fuel
                                      exhaustion

  `test_combined_motion.py`           Simultaneous translation, rotation,
                                      fuel consumption, and changing
                                      thrust direction
  -----------------------------------------------------------------------

## 11.1 How to run the tests

From PowerShell, in the project root with the virtual environment
activated:

``` powershell
python test_spacecraft_state.py
python test_translation.py
python test_external_force.py
python test_propulsion.py
python test_integrator.py
python test_rotation.py
python test_torque.py
python test_rcs.py
python test_full_integration.py
python test_long_simulation.py
python test_fuel_exhaustion.py
python test_combined_motion.py
```

Run tests individually while developing. Once all tests pass
individually, run the complete suite.

If the project later adopts pytest, the suite can be run with:

``` powershell
python -m pytest -v
```

That command is only appropriate after the test functions and project
dependencies are compatible with pytest.

------------------------------------------------------------------------

# 12. Recorded validation examples and expected behaviour

These are the important results observed in the development
conversation. They are evidence of the current implementation's
behaviour, not a claim that every possible physical edge case has been
validated.

## 12.1 Translational test examples

### A. Vertical thrust

Given:

-   Mass approximately 1,000 kg.
-   Thrust = 2,000 N.
-   Gravity = 1.62 m/s².
-   Vertical thrust direction.
-   Timestep = 0.02 s.

The initial net vertical force is approximately:

\[ F\_{net,y}=2000-1000(1.62)=380 `\mathrm{N}`{=tex} \]

\[ a_y=`\frac{380}{1000}`{=tex}=0.38 `\mathrm{m/s^2}`{=tex} \]

Expected first-step velocity change is approximately:

\[ `\Delta `{=tex}v_y=0.38(0.02)=0.0076 `\mathrm{m/s}`{=tex} \]

The integrated test output was approximately `0.007602 m/s`, reflecting
the small mass change during the burn.

### B. Gravity only

With engine off:

\[ a_y=-1.62 `\mathrm{m/s^2}`{=tex} \]

For a spacecraft initially at rest:

\[ `\Delta `{=tex}v_y=-1.62(0.02)=-0.0324 `\mathrm{m/s}`{=tex} \]

This exact velocity change appeared in the integration and
fuel-exhaustion tests.

### C. Horizontal thrust

A spacecraft oriented at 90° with zero relative gimbal has its engine
pointing horizontally right.

Observed:

``` text
Horizontal thrust: 2000.0 N
Horizontal velocity: 0.0400020001 m/s
Horizontal position: 0.000800040002 m
```

The tiny vertical thrust component is floating-point round-off,
approximately `1.22e-13 N`, and is effectively zero.

## 12.2 Propulsion tests

Observed full-throttle behaviour for a 0.02 s timestep:

-   Thrust = 2,000 N.
-   Fuel consumed = 0.1 kg.
-   Remaining fuel = 199.9 kg.
-   Final mass = 999.9 kg.

At half throttle:

-   Thrust = 1,000 N.
-   Fuel consumed = 0.05 kg.
-   Remaining fuel = 199.95 kg.

With engine off:

-   Thrust = 0 N.
-   Fuel consumed = 0 kg.

Invalid throttle values outside `[0,1]` were rejected.

## 12.3 Rotational tests

For a 1,000 kg, 2 m × 4 m uniform rectangular approximation:

\[ I`\approx1666.6667`{=tex} `\mathrm{kg\,m^2}`{=tex} \]

For +100 N·m torque:

\[
`\alpha`{=tex}=`\frac{100}{1666.6667}`{=tex}`\approx0.06`{=tex} `\mathrm{rad/s^2}`{=tex}
\]

For `dt = 0.02 s`, starting from rest:

\[ `\omega`{=tex}\_{new}`\approx0.0012`{=tex} `\mathrm{rad/s}`{=tex} \]

The rotation tests also checked negative torque, zero torque, nonzero
initial angular velocity, mass-dependent inertia, and invalid torque.

## 12.4 Engine gimbal torque

With:

-   Thrust = 2,000 N.
-   Relative gimbal = +5°.
-   Engine mount = `(0,-2)` m.
-   Initial spacecraft orientation = 0°.

Observed engine torque:

``` text
-348.62297099063267 N·m
```

A -5° gimbal produced the opposite torque sign in the standalone torque
test.

## 12.5 RCS tests

Observed:

-   Upper + lower thrusters: zero net force, +40 N·m torque.
-   Upper only: +10 N horizontal force and +20 N·m torque.
-   Lower only: -10 N horizontal force and +20 N·m torque.
-   No thrusters: zero force and zero torque.

The tests also checked a rotated spacecraft and rejected invalid
activation values.

## 12.6 Full integration test

The four full integration tests all passed.

Recorded results:

  -----------------------------------------------------------------------
  Test                                Result
  ----------------------------------- -----------------------------------
  Engine gimbal                       Engine torque -348.623 N·m; angular
                                      velocity negative

  RCS rotation                        RCS torque +40 N·m; angular
                                      velocity positive

  Engine + RCS                        Average torque -308.623 N·m

  Rotated spacecraft thrust           2,000 N horizontal; approximately
                                      zero vertical
  -----------------------------------------------------------------------

Combined torque example:

\[ `\tau`{=tex}\_{avg}=-348.623+40=-308.623 `\mathrm{N\,m}`{=tex} \]

This equality applies to the test where the engine burns for the entire
timestep and the RCS acts for the entire timestep.

## 12.7 Long-duration test

Test setup:

-   5,000 steps.
-   `dt = 0.02 s`.
-   Total duration = 100 seconds.
-   Initial fuel = 200 kg.
-   Throttle = 0.5.
-   Fuel consumption = 2.5 kg/s.

Expected fuel exhaustion time:

\[ t\_{empty}=`\frac{200}{2.5}`{=tex}=80 `\mathrm{s}`{=tex} \]

Observed:

     Time      Altitude   Vertical velocity     Fuel
  ------- ------------- ------------------- --------
     20 s      879.30 m          -11.88 m/s   150 kg
     40 s      531.86 m          -22.66 m/s   100 kg
     60 s      -18.90 m          -32.19 m/s    50 kg
     80 s     -746.78 m          -40.34 m/s     0 kg
    100 s   -1,877.95 m          -72.74 m/s     0 kg

The test passed finite-value, fuel, mass, and elapsed-time checks.

**Interpretation:** The negative altitude is not a numerical failure. At
this stage, ground collision is not implemented in the integrated
simulator, so the spacecraft can pass through the notional lunar
surface. Phase 7 will add contact and collision response.

The final 20 seconds are unpowered. Gravity changes vertical velocity
by:

\[ `\Delta `{=tex}v_y=-1.62(20)=-32.4 `\mathrm{m/s}`{=tex} \]

This matched the observed change.

## 12.8 Dedicated fuel-exhaustion test

Initial fuel = 0.05 kg, full throttle, `dt = 0.02 s`.

The engine consumes 0.05 kg in 0.01 s, then coasts for 0.01 s.

Observed on the following timestep:

``` text
Thrust: 0.0
Remaining fuel: 0.0
Final mass: 800.0 kg
```

Gravity-only velocity change on that next full timestep:

``` text
Actual:   -0.032400000000000005 m/s
Expected: -0.032400000000000005 m/s
```

All three dedicated fuel-exhaustion tests passed.

## 12.9 Combined translation and rotation test

Test setup:

-   Initial altitude = 100 m.
-   Initial fuel = 200 kg.
-   Full throttle.
-   Relative engine gimbal = +5°.
-   `dt = 0.02 s`.
-   500 steps = 10 seconds.

Recorded final state:

  Quantity               Final value
  ------------------ ---------------
  Time                          10 s
  X position              -26.3883 m
  Y position               60.3351 m
  X velocity             -4.0134 m/s
  Y velocity            -12.8608 m/s
  Orientation             -610.7441°
  Angular velocity     -2.1460 rad/s
  Remaining fuel              150 kg
  Final mass                  950 kg

The test passed its checks for finite values, nonzero horizontal motion,
nonzero rotation, positive altitude, and valid fuel/mass.

### Important engineering interpretation

The spacecraft rotated by more than one full revolution because the
gimballed engine continued generating torque. As orientation changed,
the world direction of thrust changed too.

This is a useful integration demonstration. It is **not** evidence of a
stable landing trajectory or a physically complete attitude-control
system. There is not yet a controller counteracting the engine torque,
and there is no ground contact model.

------------------------------------------------------------------------

# 13. Reference test code

The following scripts reproduce the main integration tests developed
during the recent project work. They are included as reference material.
Compare with your local files before replacing them.

## 13.1 `test_full_integration.py`

``` python
import math

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.integrator import simulation_step

config = SpacecraftConfig()

print("=" * 60)
print("FULL SPACECRAFT INTEGRATION TEST")
print("=" * 60)

# TEST 1: ENGINE GIMBAL ROTATION
state = SpacecraftState(fuel=200)

result = simulation_step(
    state,
    config,
    throttle=1.0,
    gimbal_angle=math.radians(5)
)

assert result["engine_torque"] < 0
assert state.omega < 0
assert state.theta < 0
print("TEST 1 PASSED")

# TEST 2: RCS ROTATION
state = SpacecraftState(fuel=200)

result = simulation_step(
    state,
    config,
    throttle=0.0,
    gimbal_angle=0.0,
    active_thrusters={"upper": True, "lower": True}
)

assert math.isclose(result["rcs_torque"], 40.0, abs_tol=1e-6)
assert state.omega > 0
assert state.theta > 0
print("TEST 2 PASSED")

# TEST 3: ENGINE + RCS
state = SpacecraftState(fuel=200)

result = simulation_step(
    state,
    config,
    throttle=1.0,
    gimbal_angle=math.radians(5),
    active_thrusters={"upper": True, "lower": True}
)

expected_torque = result["engine_torque"] + result["rcs_torque"]

assert math.isclose(
    result["average_torque"],
    expected_torque,
    abs_tol=1e-6
)
assert state.omega < 0
print("TEST 3 PASSED")

# TEST 4: ROTATED SPACECRAFT THRUST
state = SpacecraftState(fuel=200, theta=math.pi / 2)

result = simulation_step(
    state,
    config,
    throttle=1.0,
    gimbal_angle=0.0
)

assert math.isclose(
    result["burn_diagnostics"]["thrust_x"],
    2000.0,
    abs_tol=1e-6
)
assert math.isclose(
    result["burn_diagnostics"]["thrust_y"],
    0.0,
    abs_tol=1e-6
)

print("TEST 4 PASSED")
print("ALL FULL INTEGRATION TESTS COMPLETED")
```

## 13.2 `test_long_simulation.py`

``` python
import math

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.integrator import simulation_step

config = SpacecraftConfig()

state = SpacecraftState(
    x=0,
    y=1000,
    vx=0,
    vy=0,
    theta=0,
    omega=0,
    fuel=200
)

TOTAL_STEPS = 5000

for step in range(TOTAL_STEPS):
    result = simulation_step(
        state,
        config,
        throttle=0.5,
        gimbal_angle=0.0
    )

    values = [
        state.x, state.y, state.vx, state.vy,
        state.theta, state.omega, state.fuel, state.time
    ]

    assert all(math.isfinite(value) for value in values)
    assert state.fuel >= 0
    assert state.get_mass(config) >= config.dry_mass

    if (step + 1) % 1000 == 0:
        print(
            f"Step {step + 1}: "
            f"time={state.time:.2f}s, "
            f"altitude={state.y:.3f}m, "
            f"vy={state.vy:.3f}m/s, "
            f"fuel={state.fuel:.3f}kg"
        )

assert math.isclose(
    state.time,
    TOTAL_STEPS * config.dt,
    abs_tol=1e-8
)

print("LONG-DURATION TEST PASSED")
```

## 13.3 `test_fuel_exhaustion.py`

``` python
import math

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.integrator import simulation_step

config = SpacecraftConfig()

state = SpacecraftState(
    x=0,
    y=100,
    vx=0,
    vy=0,
    theta=0,
    omega=0,
    fuel=0.05
)

# TEST 1: PARTIAL BURN AND FUEL EXHAUSTION
result = simulation_step(
    state,
    config,
    throttle=1.0,
    gimbal_angle=0.0
)

assert math.isclose(state.fuel, 0.0, abs_tol=1e-10)
assert result["thrust"] > 0
assert math.isclose(state.get_mass(config), config.dry_mass)

# TEST 2: ENGINE OFF AFTER FUEL EXHAUSTION
previous_velocity = state.vy
previous_altitude = state.y

result = simulation_step(
    state,
    config,
    throttle=1.0,
    gimbal_angle=0.0
)

assert result["thrust"] == 0
assert state.fuel == 0
assert state.get_mass(config) == config.dry_mass

# TEST 3: GRAVITY STILL ACTS
velocity_change = state.vy - previous_velocity
expected_change = -config.lunar_gravity * config.dt

assert math.isclose(
    velocity_change,
    expected_change,
    abs_tol=1e-9
)
assert state.y < previous_altitude

print("ALL FUEL EXHAUSTION TESTS COMPLETED")
```

## 13.4 `test_combined_motion.py`

``` python
import math

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from physics.integrator import simulation_step

config = SpacecraftConfig()

state = SpacecraftState(
    x=0,
    y=100,
    vx=0,
    vy=0,
    theta=0,
    omega=0,
    fuel=200
)

TOTAL_STEPS = 500

for step in range(TOTAL_STEPS):
    result = simulation_step(
        state,
        config,
        throttle=1.0,
        gimbal_angle=math.radians(5)
    )

    values = [
        state.x, state.y, state.vx, state.vy,
        state.theta, state.omega, state.fuel
    ]

    assert all(math.isfinite(value) for value in values)
    assert state.fuel >= 0
    assert state.get_mass(config) >= config.dry_mass

assert state.x != 0
assert state.vx != 0
assert state.theta != 0
assert state.omega != 0
assert state.y > 0

print("COMBINED MOTION TEST PASSED")
```

------------------------------------------------------------------------

# 14. Full simulation workflow: from initial state to one physics step

This section describes the full data flow.

## 14.1 Initialisation

A simulation starts by creating configuration and state:

``` python
config = SpacecraftConfig()
state = SpacecraftState(
    x=0,
    y=100,
    vx=0,
    vy=0,
    theta=0,
    omega=0,
    fuel=200
)
```

Configuration defines the spacecraft and environment. State defines the
spacecraft's current condition.

## 14.2 Controller/action input

A future controller will choose commands such as:

``` python
throttle = 0.6
gimbal_angle = math.radians(2.0)

active_thrusters = {
    "upper": False,
    "lower": True
}
```

At this stage, tests often supply commands directly rather than using an
autonomous controller.

## 14.3 Propulsion update

The propulsion module:

1.  Validates throttle.
2.  Calculates thrust.
3.  Calculates requested fuel consumption.
4.  Limits fuel consumption to available fuel.
5.  Updates remaining fuel.
6.  Reports actual burn time.

## 14.4 Force and torque calculation

The engine direction is determined by spacecraft orientation plus
relative gimbal angle.

Engine thrust is resolved into world X/Y components.

The engine mount position is transformed from body to world coordinates.
Engine torque is calculated about the centre of mass.

RCS thruster forces and positions are also transformed into world
coordinates. Their forces and torques are summed.

## 14.5 Translation update

The simulator adds:

-   Main-engine thrust.
-   RCS/external forces.
-   Lunar gravity.

It calculates acceleration, updates velocity, and then updates position.

If fuel runs out partway through a timestep, the integrator separates
powered and unpowered intervals.

## 14.6 Rotation update

The integrator combines the engine and RCS torque contributions using
the documented time weighting. The rotation module calculates moment of
inertia, angular acceleration, angular velocity, and orientation.

## 14.7 State validation and diagnostics

The simulator checks the state and returns diagnostics for inspection,
logging, plotting, and tests.

## 14.8 Repeated simulation loop

A complete open-loop run is conceptually:

``` python
for step in range(number_of_steps):
    result = simulation_step(
        state,
        config,
        throttle=commanded_throttle,
        gimbal_angle=commanded_gimbal,
        active_thrusters=commanded_rcs
    )
```

The next step uses the state produced by the previous step.

This repeated update is what creates the trajectory.

------------------------------------------------------------------------

# 15. Important limitations and engineering work still required

Passing the current tests does not mean the simulator is complete or
flight-certified. The following limitations are known.

## 15.1 No landing collision model yet

The long-duration test showed negative altitude because the spacecraft
can pass through the surface. There is not yet an integrated
ground-contact model.

Phase 7 must implement:

-   Lander geometry and landing-leg positions.
-   Contact-point detection.
-   Ground reaction forces.
-   Impact response.
-   Friction or simplified tangential contact.
-   Safe landing criteria.
-   Crash and tip-over classification.

## 15.2 Simplified moment of inertia

The current rectangular-body approximation ignores detailed mass
distribution and fuel-tank geometry. A better model may calculate
inertia from component masses and positions or model fuel distribution.

## 15.3 Simplified timestep coupling

The current integrator holds thrust direction and torque fixed during
each timestep and updates rotation after translation. This is an
approximation. A future refinement should compare timestep sizes and
consider more tightly coupled integration.

## 15.4 No autonomous attitude controller

The engine gimbal test showed that a constant 5° gimbal can rotate the
spacecraft continuously. That is expected when no controller counteracts
the torque.

A later attitude controller must command gimbal and/or RCS to track a
desired orientation and angular rate.

## 15.5 Angular damping is not a full controller

Damping reduces angular velocity. It does not by itself choose a desired
landing attitude.

## 15.6 No sensors or state estimator

The current physics engine directly accesses the true simulated state. A
realistic control pipeline will later use noisy sensor measurements and
an estimated state.

## 15.7 No RL environment yet

The simulator is not yet a complete Gymnasium environment. It still
needs:

-   Observation space.
-   Action space.
-   `reset()`.
-   `step()`.
-   Reward function.
-   Termination/truncation rules.
-   Episode randomisation.
-   Environment checks.

------------------------------------------------------------------------

# 16. Remaining project roadmap

## Phase 6 --- Integrated physics engine

Current status: core integrated modules and the recorded Phase 6.8 tests
have passed.

Remaining quality work includes stronger timestep-convergence checks,
conservation/consistency checks where applicable, and a review of the
coupled integration assumptions.

## Phase 7 --- Landing gear and collision physics

Implement:

1.  Spacecraft body and landing-leg geometry.
2.  Transform leg contact points from body to world coordinates.
3.  Detect leg/ground contact.
4.  Calculate penetration or contact constraint.
5.  Calculate normal reaction forces.
6.  Model tangential friction if required.
7.  Calculate impact velocity at each leg.
8.  Classify stable landing, hard landing, tip-over, and crash.
9.  Test multiple landing angles and speeds.

## Phase 8 --- Sensors and state estimation

Implement simulated:

-   Altimeter.
-   Accelerometer.
-   Gyroscope.
-   IMU.
-   Measurement noise and bias.
-   State estimator.
-   Kalman filtering where appropriate.

## Phase 9 --- PID autonomous landing

Develop control loops for:

-   Vertical descent speed.
-   Horizontal position and velocity.
-   Spacecraft orientation.
-   Angular velocity.
-   Throttle.
-   Engine gimbal and RCS.

A generic PID law is:

\[ u(t)=K_pe(t)+K_i`\int `{=tex}e(t),dt+K_d`\frac{de(t)}{dt}`{=tex} \]

where `e(t)` is the difference between desired and measured/estimated
state.

The controller must respect actuator limits, fuel availability, and
coupling between translation and rotation.

## Phase 10 --- Custom Gymnasium-compatible environment

Wrap the project's own simulator, not Gymnasium's built-in LunarLander
physics.

Implement:

-   Observation space.
-   Action space.
-   Reset.
-   Step.
-   Reward.
-   Termination.
-   Truncation.
-   Seeding.
-   Environment validation.

## Phase 11 --- Reinforcement learning

Train agents using algorithms such as:

-   DQN.
-   PPO.

The action design must be chosen carefully. DQN naturally fits discrete
action spaces; PPO can be used with discrete or continuous policy
distributions depending on the implementation.

## Phase 12 --- Evaluation and comparison

Compare PID, DQN, and PPO using repeated trials and consistent
initial-condition distributions.

Report means, standard deviations, success rates, and robustness---not
just the best single episode.

------------------------------------------------------------------------

# 17. Practical command checklist

## Activate the environment

From the project directory:

``` powershell
.\venv\Scripts\Activate.ps1
```

If the environment is already active, do not activate it again
unnecessarily.

## Inspect the project tree

``` powershell
tree /F
```

## Run an individual test

``` powershell
python test_integrator.py
```

## Run all currently documented tests one by one

``` powershell
python test_spacecraft_state.py
python test_translation.py
python test_external_force.py
python test_propulsion.py
python test_integrator.py
python test_rotation.py
python test_torque.py
python test_rcs.py
python test_full_integration.py
python test_long_simulation.py
python test_fuel_exhaustion.py
python test_combined_motion.py
```

## Preserve experiments

Do not delete the original experiment files when adding new modules.
They are the project's historical reference implementations.

------------------------------------------------------------------------

# 18. Final project status snapshot

As of the latest recorded test run:

  -----------------------------------------------------------------------
  Area                                Status
  ----------------------------------- -----------------------------------
  Conceptual lunar physics            Completed

  1D vertical simulator               Completed

  Rocket propulsion and variable mass Completed at current model level

  2D translation                      Completed at current model level

  2D visualisation experiments        Completed

  Standalone rotational experiments   Completed

  Engine torque and gimbal            Completed
  experiments                         

  RCS experiments                     Completed

  Unified spacecraft                  Implemented and tested
  state/configuration                 

  Integrated propulsion/translation   Implemented and tested

  Integrated rotational update        Implemented and tested

  RCS and engine torque integration   Implemented and tested

  Long-duration numerical checks      Passed recorded 5,000-step test

  Fuel exhaustion                     Passed dedicated test

  Combined translation/rotation       Passed recorded 500-step test

  Landing contact/collision           Not implemented yet

  Sensors/state estimation            Not implemented yet

  PID landing controller              Not implemented yet

  Custom RL environment               Not implemented yet

  DQN/PPO training                    Not implemented yet

  PID vs RL evaluation                Not implemented yet
  -----------------------------------------------------------------------

## The central idea to remember

The simulator is built around a simple separation:

-   **Configuration** says what the spacecraft and environment are like.
-   **State** says what the spacecraft is doing right now.
-   **Physics modules** calculate how forces and torques change the
    state.
-   **The integrator** coordinates the modules over one timestep.
-   **Tests** check whether the calculated behaviour matches expected
    physical and numerical behaviour.
-   **Controllers** will later choose the commands supplied to the
    physics engine.
-   **Reinforcement learning** will later learn those commands through
    repeated interaction with this same custom simulator.

That is the foundation on which the landing mechanics, PID controller,
and reinforcement-learning experiments will be built.
