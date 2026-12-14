from math import isfinite


def calculate_moment_of_inertia(state, config):
    """
    Calculates spacecraft moment of inertia.

    Uses configured inertia if explicitly provided.
    Otherwise, approximates the spacecraft as a
    uniform rectangular body.
    """

    mass = state.get_mass(config)

    if config.moment_of_inertia is not None:
        return config.moment_of_inertia

    inertia = (
        mass * (config.width ** 2 + config.height ** 2)
    ) / 12

    return inertia


def update_rotation(state, config, torque, dt=None):
    """
    Updates spacecraft rotational motion.

    Inputs:
        state: Current spacecraft state
        config: Spacecraft configuration
        torque: Applied torque (clockwise-positive convention)
        dt: Simulation timestep

    Updates:
        Angular velocity
        Orientation
    """

    # =====================================
    # 1. TIMESTEP
    # =====================================

    if dt is None:
        dt = config.dt

    # =====================================
    # 2. INPUT VALIDATION
    # =====================================

    if not isfinite(torque):
        raise ValueError("Torque must be finite")

    if not isfinite(dt) or dt <= 0:
        raise ValueError("Timestep must be positive and finite")

    # =====================================
    # 3. MOMENT OF INERTIA
    # =====================================

    inertia = calculate_moment_of_inertia(
        state,
        config
    )

    if not isfinite(inertia) or inertia <= 0:
        raise ValueError("Moment of inertia must be positive")

    # =====================================
    # 4. ANGULAR ACCELERATION
    # =====================================

    angular_acceleration = torque / inertia

    # =====================================
    # 5. ANGULAR VELOCITY
    # =====================================

    state.omega += angular_acceleration * dt

    # =====================================
    # 6. ORIENTATION
    # =====================================

    state.theta += state.omega * dt

    # =====================================
    # 7. RETURN DIAGNOSTICS
    # =====================================

    return {
        "torque": torque,
        "moment_of_inertia": inertia,
        "angular_acceleration": angular_acceleration,
        "angular_velocity": state.omega,
        "orientation": state.theta
    }