import math


def update_translation(
    state,
    config,
    thrust,
    thrust_angle,
    dt=None,
    mass=None,
    external_force_x=0.0,
    external_force_y=0.0
):
    """
    Updates spacecraft translational motion.

    Includes:
    1. Main engine thrust
    2. External forces (e.g. RCS)
    3. Lunar gravity

    Uses semi-implicit Euler integration.
    """

    # =========================================
    # 1. INPUT VALIDATION
    # =========================================

    values = {
        "thrust": thrust,
        "thrust_angle": thrust_angle,
        "external_force_x": external_force_x,
        "external_force_y": external_force_y
    }

    for name, value in values.items():
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite.")

    if thrust < 0:
        raise ValueError("Thrust cannot be negative.")

    if dt is None:
        dt = config.dt

    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("Time step must be positive and finite.")

    if mass is None:
        mass = state.get_mass(config)

    if not math.isfinite(mass) or mass <= 0:
        raise ValueError("Mass must be positive and finite.")

    if state.fuel < 0:
        raise ValueError("Fuel cannot be negative.")

    gravity = config.lunar_gravity

    if not math.isfinite(gravity) or gravity < 0:
        raise ValueError("Gravity must be non-negative and finite.")

    # =========================================
    # 2. ENGINE THRUST COMPONENTS
    # =========================================

    engine_thrust_x = thrust * math.sin(thrust_angle)

    engine_thrust_y = thrust * math.cos(thrust_angle)

    # =========================================
    # 3. GRAVITY FORCE
    # =========================================

    gravity_force_x = 0.0

    gravity_force_y = -mass * gravity

    # =========================================
    # 4. NET FORCE
    # =========================================

    net_force_x = (
        engine_thrust_x
        + external_force_x
        + gravity_force_x
    )

    net_force_y = (
        engine_thrust_y
        + external_force_y
        + gravity_force_y
    )

    # =========================================
    # 5. ACCELERATION
    # =========================================

    acceleration_x = net_force_x / mass

    acceleration_y = net_force_y / mass

    # =========================================
    # 6. SEMI-IMPLICIT EULER INTEGRATION
    # =========================================

    # Update velocity first

    state.vx += acceleration_x * dt

    state.vy += acceleration_y * dt

    # Update position using new velocity

    state.x += state.vx * dt

    state.y += state.vy * dt

    # =========================================
    # 7. DIAGNOSTICS
    # =========================================

    return {

        "mass": mass,

        "dt": dt,

        "thrust": thrust,

        "thrust_angle": thrust_angle,

        "thrust_x": engine_thrust_x,

        "thrust_y": engine_thrust_y,

        "engine_thrust_x": engine_thrust_x,

        "engine_thrust_y": engine_thrust_y,

        "external_force_x": external_force_x,

        "external_force_y": external_force_y,

        "gravity_force_x": gravity_force_x,

        "gravity_force_y": gravity_force_y,

        "net_force_x": net_force_x,

        "net_force_y": net_force_y,

        "ax": acceleration_x,

        "ay": acceleration_y,

        "vx": state.vx,

        "vy": state.vy,

        "x": state.x,

        "y": state.y

    }