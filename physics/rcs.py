from math import sin, cos, isfinite


# ==========================================
# RCS THRUSTER CONFIGURATION
# ==========================================

RCS_THRUSTERS = {

    # Clockwise torque pair

    "upper": {
        "position": (0.0, 2.0),
        "force": (10.0, 0.0)
    },

    "lower": {
        "position": (0.0, -2.0),
        "force": (-10.0, 0.0)
    },

    # Anticlockwise torque pair

    "upper_reverse": {
        "position": (0.0, 2.0),
        "force": (-10.0, 0.0)
    },

    "lower_reverse": {
        "position": (0.0, -2.0),
        "force": (10.0, 0.0)
    }
}


# ==========================================
# BODY TO WORLD TRANSFORMATION
# ==========================================

def body_to_world(x, y, theta):

    """
    Converts body-frame coordinates into world coordinates.

    Positive theta = clockwise.
    """

    world_x = (
        x * cos(theta)
        + y * sin(theta)
    )

    world_y = (
        -x * sin(theta)
        + y * cos(theta)
    )

    return world_x, world_y


# ==========================================
# RCS FORCE AND TORQUE CALCULATION
# ==========================================

def calculate_rcs_effects(state, active_thrusters):

    """
    Calculates total RCS force and torque.

    Returns:
        force_x
        force_y
        total_torque
        thruster_diagnostics
    """

    if not isfinite(state.theta):
        raise ValueError(
            "Spacecraft orientation must be finite"
        )

    total_force_x = 0.0
    total_force_y = 0.0

    total_torque = 0.0

    diagnostics = {}

    # Process each thruster

    for name, thruster in RCS_THRUSTERS.items():

        active = active_thrusters.get(name, False)

        if not isinstance(active, bool):

            raise ValueError(
                "Thruster activation must be boolean"
            )

        if not active:
            continue

        # Body-frame position

        rx_body, ry_body = thruster["position"]

        # Body-frame force

        fx_body, fy_body = thruster["force"]

        # Transform position into world coordinates

        rx_world, ry_world = body_to_world(
            rx_body,
            ry_body,
            state.theta
        )

        # Transform force into world coordinates

        fx_world, fy_world = body_to_world(
            fx_body,
            fy_body,
            state.theta
        )

        # Calculate torque

        torque = (
            ry_world * fx_world
            - rx_world * fy_world
        )

        # Accumulate force and torque

        total_force_x += fx_world
        total_force_y += fy_world

        total_torque += torque

        # Diagnostics

        diagnostics[name] = {

            "position_world": (
                rx_world,
                ry_world
            ),

            "force_world": (
                fx_world,
                fy_world
            ),

            "torque": torque
        }

    return {

        "force_x": total_force_x,

        "force_y": total_force_y,

        "total_torque": total_torque,

        "thruster_diagnostics": diagnostics
    }