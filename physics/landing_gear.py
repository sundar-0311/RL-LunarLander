"""
LANDING GEAR GEOMETRY
PHASE 7.1.2

Calculates landing leg and foot positions
in body coordinates and world coordinates.
"""

import numpy as np
import math

from physics.rcs import body_to_world


# Single source for the landing limits used by crash, stability and impact checks.
MAX_LANDING_VERTICAL_SPEED = 2.0      # m/s
MAX_LANDING_HORIZONTAL_SPEED = 1.0    # m/s
MAX_LANDING_ANGULAR_VELOCITY = 0.2    # rad/s
MAX_LANDING_TILT_DEGREES = 5.0


def surface_tilt_degrees(state, config):
    """Tilt (deg, signed) of the lander relative to the ground under it.
    Flat ground: simply theta in degrees."""
    return float(np.degrees(state.theta - config.ground_tilt_at(state.x)))


def surface_velocity(state, config):
    """Lander velocity split into (normal, tangential) to the ground under it.
    Flat ground: (vy, vx)."""
    nx, ny = config.ground_normal_at(state.x)
    return (state.vx * nx + state.vy * ny, state.vx * ny - state.vy * nx)


def transform_point(point, state):
    """
    Transform a body-frame point into world coordinates.
    """

    xb, yb = point

    xw, yw = body_to_world(
        xb,
        yb,
        state.theta
    )

    return np.array([
        state.x + xw,
        state.y + yw
    ])


def calculate_landing_gear(state, config):
    """
    Calculate complete landing gear geometry.

    Returns:
        Dictionary containing world coordinates
        of both legs, feet and foot endpoints.
    """

    # --------------------------------
    # BODY-FRAME GEOMETRY
    # --------------------------------

    left_attachment = (
        -config.landing_leg_attach_x,
        config.landing_leg_attach_y
    )

    right_attachment = (
        config.landing_leg_attach_x,
        config.landing_leg_attach_y
    )

    left_foot_center = (
        -config.landing_foot_center_x,
        config.landing_foot_center_y
    )

    right_foot_center = (
        config.landing_foot_center_x,
        config.landing_foot_center_y
    )

    half_width = config.landing_foot_width / 2

    left_foot_endpoints = [
        (
            left_foot_center[0] - half_width,
            left_foot_center[1]
        ),
        (
            left_foot_center[0] + half_width,
            left_foot_center[1]
        )
    ]

    right_foot_endpoints = [
        (
            right_foot_center[0] - half_width,
            right_foot_center[1]
        ),
        (
            right_foot_center[0] + half_width,
            right_foot_center[1]
        )
    ]

    # --------------------------------
    # TRANSFORM INTO WORLD COORDINATES
    # --------------------------------

    geometry = {
        "left_attachment": transform_point(
            left_attachment, state
        ),

        "right_attachment": transform_point(
            right_attachment, state
        ),

        "left_foot_center": transform_point(
            left_foot_center, state
        ),

        "right_foot_center": transform_point(
            right_foot_center, state
        ),

        "left_foot_endpoints": np.array([
            transform_point(point, state)
            for point in left_foot_endpoints
        ]),

        "right_foot_endpoints": np.array([
            transform_point(point, state)
            for point in right_foot_endpoints
        ]),

        # Hull corners: lets a toppled lander rest on its body.
        "hull_corners": np.array([
            transform_point(
                (sx * config.width / 2, sy * config.height / 2),
                state
            )
            for sx in (-1, 1)
            for sy in (-1, 1)
        ])
    }

    return geometry  

def detect_ground_contact(geometry, config, tolerance=1e-9):
    """
    Detect contact between landing foot endpoints
    and the lunar surface.

    Returns contact information without modifying
    the spacecraft state.
    """

    left_endpoints = geometry["left_foot_endpoints"]
    right_endpoints = geometry["right_foot_endpoints"]

    def depth(point):
        # Penetration below the terrain directly under this point.
        return config.ground_at(point[0]) - point[1]

    # --------------------------------
    # CHECK INDIVIDUAL ENDPOINTS
    # --------------------------------

    left_endpoint_contacts = [
        depth(point) >= -tolerance
        for point in left_endpoints
    ]

    right_endpoint_contacts = [
        depth(point) >= -tolerance
        for point in right_endpoints
    ]

    # --------------------------------
    # CHECK COMPLETE LANDING FEET
    # --------------------------------

    left_contact = any(left_endpoint_contacts)
    right_contact = any(right_endpoint_contacts)

    # --------------------------------
    # OVERALL CONTACT STATUS
    # --------------------------------

    hull_corners = geometry.get("hull_corners", [])

    hull_penetration = max(
        [0.0] + [depth(point) for point in hull_corners]
    )

    # Strict: a hull corner merely grazing the ground is not contact.
    hull_contact = any(
        depth(point) > tolerance for point in hull_corners
    )

    any_contact = left_contact or right_contact or hull_contact

    both_feet_contact = left_contact and right_contact

    return {
        "hull_contact": hull_contact,
        "hull_penetration": hull_penetration,

        "left_contact": left_contact,
        "right_contact": right_contact,

        "left_endpoint_contacts": left_endpoint_contacts,
        "right_endpoint_contacts": right_endpoint_contacts,

        "any_contact": any_contact,
        "both_feet_contact": both_feet_contact,

        "left_penetration": max(
            0.0,
            max(depth(point) for point in left_endpoints)
        ),

        "right_penetration": max(
            0.0,
            max(depth(point) for point in right_endpoints)
        )
    }

def calculate_contact_point_velocity(contact_point, state):
    """
    Calculate the world velocity of a contact point.

    Uses clockwise-positive angular velocity.

    Parameters:
        contact_point: World coordinates [x, y]
        state: Current spacecraft state

    Returns:
        NumPy array [vx, vy]
    """

    # Position of contact point relative to centre of mass

    rx = contact_point[0] - state.x
    ry = contact_point[1] - state.y

    # Translational + rotational velocity

    vx_contact = state.vx + state.omega * ry

    vy_contact = state.vy - state.omega * rx

    return np.array([
        vx_contact,
        vy_contact
    ])

def analyze_impact_velocity(contact_velocity, tolerance=1e-9, normal=None):
    """
    Analyse normal and tangential velocity at a
    landing contact point.

    Coordinate convention:
        Positive X = right
        Positive Y = upward

    Returns:
        Normal velocity
        Tangential velocity
        Downward impact speed
        Tangential speed
        Contact approach/separation status
    """

    vx = float(contact_velocity[0])
    vy = float(contact_velocity[1])

    # Ground normal (default flat ground) and the tangent along the surface.
    nx, ny = (0.0, 1.0) if normal is None else (float(normal[0]), float(normal[1]))

    # Velocity perpendicular to the ground
    normal_velocity = vx * nx + vy * ny

    # Velocity parallel to the ground
    tangential_velocity = vx * ny - vy * nx

    # Downward impact speed
    impact_speed = max(0.0, -normal_velocity)

    # Horizontal sliding speed
    tangential_speed = abs(tangential_velocity)

    # Determine contact motion
    is_approaching = normal_velocity < -tolerance

    is_separating = normal_velocity > tolerance

    is_stationary = abs(normal_velocity) <= tolerance

    return {
        "normal_velocity": normal_velocity,
        "tangential_velocity": tangential_velocity,
        "impact_speed": impact_speed,
        "tangential_speed": tangential_speed,
        "is_approaching": is_approaching,
        "is_separating": is_separating,
        "is_stationary": is_stationary
    }

def calculate_normal_collision_impulse(
    contact_velocity,
    contact_point,
    state,
    mass,
    moment_of_inertia,
    restitution=0.1,
    tolerance=1e-9
):
    """
    Calculate the normal collision impulse against
    a stationary horizontal surface.

    Uses clockwise-positive angular velocity.

    This function calculates the impulse only.
    It does not modify spacecraft state.

    Returns:
        Normal impulse magnitude (N.s)
        Effective mass
        Collision information
    """

    # --------------------------------
    # INPUT VALIDATION
    # --------------------------------

    if mass <= 0:
        raise ValueError("Mass must be positive")

    if moment_of_inertia <= 0:
        raise ValueError("Moment of inertia must be positive")

    if not 0.0 <= restitution <= 1.0:
        raise ValueError(
            "Restitution must be between 0 and 1"
        )

    # --------------------------------
    # CONTACT GEOMETRY
    # --------------------------------

    rx = contact_point[0] - state.x

    # --------------------------------
    # NORMAL VELOCITY
    # --------------------------------

    normal_velocity = float(contact_velocity[1])

    # No impulse if the contact point is not
    # approaching the ground.

    if normal_velocity >= -tolerance:

        return {
            "normal_impulse": 0.0,
            "effective_mass": 1.0 / (
                1.0 / mass + rx**2 / moment_of_inertia
            ),
            "approaching": False,
            "normal_velocity": normal_velocity
        }

    # --------------------------------
    # EFFECTIVE MASS
    # --------------------------------

    inverse_effective_mass = (
        1.0 / mass
        + rx**2 / moment_of_inertia
    )

    effective_mass = 1.0 / inverse_effective_mass

    # --------------------------------
    # NORMAL COLLISION IMPULSE
    # --------------------------------

    normal_impulse = (
        -(1.0 + restitution)
        * normal_velocity
        / inverse_effective_mass
    )

    return {
        "normal_impulse": normal_impulse,
        "effective_mass": effective_mass,
        "approaching": True,
        "normal_velocity": normal_velocity
    }

def apply_normal_collision_impulse(
    state,
    contact_point,
    normal_impulse,
    mass,
    moment_of_inertia
):
    """
    Apply a normal collision impulse to the spacecraft.

    Assumptions:
        - Horizontal stationary ground.
        - Upward normal impulse.
        - Clockwise-positive angular convention.

    Updates:
        - Vertical velocity.
        - Angular velocity.

    Does not update:
        - Position.
        - Orientation.
        - Horizontal velocity.
    """

    # =====================================
    # 1. INPUT VALIDATION
    # =====================================

    values = {
        "normal_impulse": normal_impulse,
        "mass": mass,
        "moment_of_inertia": moment_of_inertia,
        "contact_x": contact_point[0],
        "contact_y": contact_point[1]
    }

    for name, value in values.items():
        if not np.isfinite(value):
            raise ValueError(f"{name} must be finite")

    if mass <= 0:
        raise ValueError("Mass must be positive")

    if moment_of_inertia <= 0:
        raise ValueError(
            "Moment of inertia must be positive"
        )

    if normal_impulse < 0:
        raise ValueError(
            "Normal impulse cannot be negative"
        )

    # =====================================
    # 2. CONTACT POSITION
    # =====================================

    rx = contact_point[0] - state.x

    # =====================================
    # 3. CALCULATE VELOCITY CHANGES
    # =====================================

    delta_vy = normal_impulse / mass

    delta_omega = (
        -rx * normal_impulse
        / moment_of_inertia
    )

    # =====================================
    # 4. APPLY IMPULSE
    # =====================================

    state.vy += delta_vy

    state.omega += delta_omega

    # =====================================
    # 5. RETURN DIAGNOSTICS
    # =====================================

    return {
        "normal_impulse": normal_impulse,
        "delta_vy": delta_vy,
        "delta_omega": delta_omega,
        "new_vertical_velocity": state.vy,
        "new_angular_velocity": state.omega
    }

def calculate_tangential_friction_impulse(
    contact_velocity,
    contact_point,
    state,
    mass,
    moment_of_inertia,
    normal_impulse,
    friction_coefficient=0.6,
    tolerance=1e-9
):
    """
    Calculate tangential friction impulse.

    Uses clockwise-positive angular convention.

    The supplied contact velocity must be calculated
    AFTER applying the normal collision impulse.

    Returns:
        Tangential impulse
        Unconstrained impulse
        Maximum friction impulse
        Effective mass
    """

    # =====================================
    # 1. INPUT VALIDATION
    # =====================================

    values = {
        "mass": mass,
        "moment_of_inertia": moment_of_inertia,
        "normal_impulse": normal_impulse,
        "friction_coefficient": friction_coefficient,
        "contact_vx": contact_velocity[0],
        "contact_vy": contact_velocity[1],
        "contact_x": contact_point[0],
        "contact_y": contact_point[1]
    }

    for name, value in values.items():
        if not np.isfinite(value):
            raise ValueError(f"{name} must be finite")

    if mass <= 0:
        raise ValueError("Mass must be positive")

    if moment_of_inertia <= 0:
        raise ValueError(
            "Moment of inertia must be positive"
        )

    if normal_impulse < 0:
        raise ValueError(
            "Normal impulse cannot be negative"
        )

    if friction_coefficient < 0:
        raise ValueError(
            "Friction coefficient cannot be negative"
        )

    # =====================================
    # 2. CONTACT GEOMETRY
    # =====================================

    ry = contact_point[1] - state.y

    # =====================================
    # 3. TANGENTIAL VELOCITY
    # =====================================

    tangential_velocity = float(contact_velocity[0])

    # =====================================
    # 4. EFFECTIVE MASS
    # =====================================

    inverse_effective_mass = (
        1.0 / mass
        + ry**2 / moment_of_inertia
    )

    effective_mass = 1.0 / inverse_effective_mass

    # =====================================
    # 5. FRICTION LIMIT
    # =====================================

    maximum_friction_impulse = (
        friction_coefficient * normal_impulse
    )

    # No normal impulse means no Coulomb friction.
    # Also avoid unnecessary calculations for
    # negligible tangential velocity.

    if (
        normal_impulse <= tolerance
        or abs(tangential_velocity) <= tolerance
    ):

        return {
            "tangential_impulse": 0.0,
            "unconstrained_impulse": 0.0,
            "maximum_friction_impulse": maximum_friction_impulse,
            "effective_mass": effective_mass,
            "friction_limited": False
        }

    # =====================================
    # 6. UNCONSTRAINED FRICTION IMPULSE
    # =====================================

    unconstrained_impulse = (
        -tangential_velocity
        / inverse_effective_mass
    )

    # =====================================
    # 7. APPLY COULOMB FRICTION LIMIT
    # =====================================

    tangential_impulse = max(
        -maximum_friction_impulse,
        min(
            unconstrained_impulse,
            maximum_friction_impulse
        )
    )

    friction_limited = not np.isclose(
        tangential_impulse,
        unconstrained_impulse,
        rtol=1e-9,
        atol=tolerance
    )

    return {
        "tangential_impulse": tangential_impulse,
        "unconstrained_impulse": unconstrained_impulse,
        "maximum_friction_impulse": maximum_friction_impulse,
        "effective_mass": effective_mass,
        "friction_limited": friction_limited
    }

def apply_tangential_friction_impulse(
    state,
    contact_point,
    tangential_impulse,
    mass,
    moment_of_inertia
):
    """
    Apply horizontal friction impulse to spacecraft.

    Updates:
        Horizontal velocity
        Angular velocity

    Uses clockwise-positive angular convention.
    """

    # =====================================
    # 1. INPUT VALIDATION
    # =====================================

    values = {
        "tangential_impulse": tangential_impulse,
        "mass": mass,
        "moment_of_inertia": moment_of_inertia,
        "contact_x": contact_point[0],
        "contact_y": contact_point[1]
    }

    for name, value in values.items():
        if not np.isfinite(value):
            raise ValueError(f"{name} must be finite")

    if mass <= 0:
        raise ValueError("Mass must be positive")

    if moment_of_inertia <= 0:
        raise ValueError(
            "Moment of inertia must be positive"
        )

    # =====================================
    # 2. CONTACT GEOMETRY
    # =====================================

    ry = contact_point[1] - state.y

    # =====================================
    # 3. VELOCITY CHANGES
    # =====================================

    delta_vx = tangential_impulse / mass

    delta_omega = (
        ry * tangential_impulse
        / moment_of_inertia
    )

    # =====================================
    # 4. APPLY IMPULSE
    # =====================================

    state.vx += delta_vx

    state.omega += delta_omega

    # =====================================
    # 5. RETURN DIAGNOSTICS
    # =====================================

    return {
        "tangential_impulse": tangential_impulse,
        "delta_vx": delta_vx,
        "delta_omega": delta_omega,
        "new_horizontal_velocity": state.vx,
        "new_angular_velocity": state.omega
    }

def resolve_collision(
    state,
    contact_point,
    config,
    normal_velocity_tolerance=1e-9,
    restitution=0.1,
    friction_coefficient=0.6
):
    """
    Resolve a single landing-gear contact with the ground.

    Applies:
    1. Normal collision impulse.
    2. Tangential friction impulse.

    Assumes a horizontal, immovable ground surface.
    """

    from physics.rotation import calculate_moment_of_inertia

    mass = state.get_mass(config)
    inertia = calculate_moment_of_inertia(state, config)

    # --------------------------------
    # 1. Calculate initial contact velocity
    # --------------------------------

    initial_velocity = calculate_contact_point_velocity(
        contact_point, state
    )

    # --------------------------------
    # 2. Calculate normal collision impulse
    # --------------------------------

    normal_result = calculate_normal_collision_impulse(
        contact_velocity=initial_velocity,
        contact_point=contact_point,
        state=state,
        mass=mass,
        moment_of_inertia=inertia,
        restitution=restitution,
        tolerance=normal_velocity_tolerance
    )

    normal_impulse = normal_result["normal_impulse"]

    # --------------------------------
    # 3. Apply normal impulse
    # --------------------------------

    normal_application = apply_normal_collision_impulse(
        state=state,
        contact_point=contact_point,
        normal_impulse=normal_impulse,
        mass=mass,
        moment_of_inertia=inertia
    )

    # --------------------------------
    # 4. Recalculate contact velocity
    # --------------------------------

    velocity_after_normal = calculate_contact_point_velocity(
        contact_point, state
    )

    # --------------------------------
    # 5. Calculate tangential friction
    # --------------------------------

    friction_result = calculate_tangential_friction_impulse(
        contact_velocity=velocity_after_normal,
        contact_point=contact_point,
        state=state,
        mass=mass,
        moment_of_inertia=inertia,
        normal_impulse=normal_impulse,
        friction_coefficient=friction_coefficient
    )

    tangential_impulse = friction_result["tangential_impulse"]

    # --------------------------------
    # 6. Apply friction impulse
    # --------------------------------

    friction_application = apply_tangential_friction_impulse(
        state=state,
        contact_point=contact_point,
        tangential_impulse=tangential_impulse,
        mass=mass,
        moment_of_inertia=inertia
    )

    # --------------------------------
    # 7. Calculate final contact velocity
    # --------------------------------

    final_velocity = calculate_contact_point_velocity(
        contact_point, state
    )

    return {
        "mass": mass,
        "moment_of_inertia": inertia,
        "initial_contact_velocity": initial_velocity,
        "normal_impulse": normal_impulse,
        "normal_result": normal_result,
        "normal_application": normal_application,
        "velocity_after_normal": velocity_after_normal,
        "tangential_impulse": tangential_impulse,
        "friction_result": friction_result,
        "friction_application": friction_application,
        "final_contact_velocity": final_velocity
    }

def resolve_coupled_collision(
    state,
    contact_point,
    config,
    restitution=0.1,
    friction_coefficient=0.6,
    tolerance=1e-9
):
    """
    Resolve a single contact using a coupled 2D impulse solver.

    Coordinate convention:
        +X = right
        +Y = upward
        Positive angular velocity = clockwise

    Assumes:
        - Horizontal stationary ground.
        - One contact point.
        - Rigid spacecraft.
    """

    from physics.rotation import calculate_moment_of_inertia

    mass = state.get_mass(config)
    inertia = calculate_moment_of_inertia(state, config)

    if mass <= 0 or inertia <= 0:
        raise ValueError("Mass and inertia must be positive")

    if not 0.0 <= restitution <= 1.0:
        raise ValueError("Restitution must be between 0 and 1")

    if friction_coefficient < 0:
        raise ValueError("Friction coefficient cannot be negative")

    if not np.all(np.isfinite(contact_point)):
        raise ValueError("Contact point must be finite")

    # --------------------------------
    # 1. CONTACT GEOMETRY
    # --------------------------------

    rx = float(contact_point[0] - state.x)
    ry = float(contact_point[1] - state.y)

    # --------------------------------
    # 2. INITIAL CONTACT VELOCITY
    # --------------------------------

    initial_velocity = calculate_contact_point_velocity(
        contact_point, state
    )

    vx = float(initial_velocity[0])
    vy = float(initial_velocity[1])

    # No collision if contact is not approaching ground.
    if vy >= -tolerance:
        return {
            "collision_occurred": False,
            "normal_impulse": 0.0,
            "tangential_impulse": 0.0,
            "initial_contact_velocity": initial_velocity,
            "final_contact_velocity": initial_velocity
        }

    # --------------------------------
    # 3. COUPLED EFFECTIVE MASS MATRIX
    # --------------------------------

    inverse_mass = np.array([
        [
            1.0 / mass + ry**2 / inertia,
            -rx * ry / inertia
        ],
        [
            -rx * ry / inertia,
            1.0 / mass + rx**2 / inertia
        ]
    ])

    # --------------------------------
    # 4. DESIRED CONTACT VELOCITY CHANGE
    # --------------------------------

    # Restitution affects only the normal velocity.
    desired_velocity_change = np.array([
        -vx,
        -(1.0 + restitution) * vy
    ])

    # --------------------------------
    # 5. UNCONSTRAINED IMPULSE
    # --------------------------------

    unconstrained_impulse = np.linalg.solve(
        inverse_mass,
        desired_velocity_change
    )

    unconstrained_tangent = float(unconstrained_impulse[0])
    unconstrained_normal = float(unconstrained_impulse[1])

    # --------------------------------
    # 6. NORMAL IMPULSE
    # --------------------------------

    normal_impulse = max(0.0, unconstrained_normal)

    # --------------------------------
    # 7. COULOMB FRICTION LIMIT
    # --------------------------------

    maximum_friction = (
        friction_coefficient * normal_impulse
    )

    tangential_impulse = max(
        -maximum_friction,
        min(unconstrained_tangent, maximum_friction)
    )

    # --------------------------------
    # 8. APPLY BOTH IMPULSES
    # --------------------------------

    delta_vx = tangential_impulse / mass
    delta_vy = normal_impulse / mass

    # Clockwise-positive angular convention.
    delta_omega = (
        ry * tangential_impulse
        - rx * normal_impulse
    ) / inertia

    state.vx += delta_vx
    state.vy += delta_vy
    state.omega += delta_omega

    # --------------------------------
    # 9. FINAL CONTACT VELOCITY
    # --------------------------------

    final_velocity = calculate_contact_point_velocity(
        contact_point, state
    )

    return {
        "collision_occurred": True,
        "mass": mass,
        "moment_of_inertia": inertia,
        "initial_contact_velocity": initial_velocity,
        "inverse_effective_mass": inverse_mass,
        "unconstrained_impulse": unconstrained_impulse,
        "normal_impulse": normal_impulse,
        "tangential_impulse": tangential_impulse,
        "maximum_friction_impulse": maximum_friction,
        "friction_limited": not np.isclose(
            tangential_impulse,
            unconstrained_tangent,
            rtol=1e-9,
            atol=tolerance
        ),
        "delta_vx": delta_vx,
        "delta_vy": delta_vy,
        "delta_omega": delta_omega,
        "final_contact_velocity": final_velocity
    }

def identify_contact_points(geometry, config, tolerance=1e-9):
    """
    Identify representative ground contact points for
    the left and right landing feet.

    Each foot is represented by at most one contact point.

    If both endpoints touch at the same height, their
    midpoint is used as the representative contact point.

    Returns:
        Dictionary containing:
            left_contact
            right_contact
            contact_points
            contact_count
    """

    def identify_foot_contact(endpoints, foot_name):

        endpoints = np.asarray(endpoints, dtype=float)

        if endpoints.shape != (2, 2):
            raise ValueError(
                f"{foot_name} endpoints must have shape (2, 2)"
            )

        if not np.all(np.isfinite(endpoints)):
            raise ValueError(
                f"{foot_name} endpoints must be finite"
            )

        # Depth of each endpoint below the terrain under it.
        depths = np.array([
            config.ground_at(point[0]) - point[1]
            for point in endpoints
        ])

        deepest = float(np.max(depths))

        # No ground contact.
        if deepest < -tolerance:
            return None

        # Find the endpoint(s) with the greatest penetration.
        lowest_indices = np.where(
            np.abs(depths - deepest) <= tolerance
        )[0]

        lowest_points = endpoints[lowest_indices]

        # One endpoint or midpoint of tied endpoints.
        contact_point = np.mean(lowest_points, axis=0)

        # Project contact onto the ground plane.
        ground_point = np.array([
            contact_point[0],
            config.ground_at(contact_point[0])
        ])

        penetration = max(0.0, deepest)

        return {
            "foot": foot_name,
            "contact_point": ground_point,
            "lowest_point": contact_point.copy(),
            "penetration": penetration,
            "normal": np.array(config.ground_normal_at(ground_point[0]))
        }

    # Identify individual foot contacts.
    left_contact = identify_foot_contact(
        geometry["left_foot_endpoints"],
        "left"
    )

    right_contact = identify_foot_contact(
        geometry["right_foot_endpoints"],
        "right"
    )

    # Collect active contacts.
    contact_points = []

    # Hull corners touching the ground (toppled lander).
    for corner in geometry.get("hull_corners", []):
        corner_depth = config.ground_at(corner[0]) - corner[1]
        if corner_depth > tolerance:
            contact_points.append({
                "foot": "hull",
                "contact_point": np.array([
                    corner[0], config.ground_at(corner[0])
                ]),
                "lowest_point": np.array(corner, dtype=float),
                "penetration": max(0.0, corner_depth),
                "normal": np.array(config.ground_normal_at(corner[0]))
            })

    if left_contact is not None:
        contact_points.append(left_contact)

    if right_contact is not None:
        contact_points.append(right_contact)

    return {
        "left_contact": left_contact,
        "right_contact": right_contact,
        "contact_points": contact_points,
        "contact_count": len(contact_points),
        "any_contact": len(contact_points) > 0,
        "both_feet_contact": (
            left_contact is not None
            and right_contact is not None
        )
    }

def analyze_multiple_contact_velocities(
    contact_data,
    state,
    tolerance=1e-9
):
    """
    Calculate contact-point velocities and impact analysis
    for all active landing gear contacts.

    Parameters:
        contact_data: Output from identify_contact_points()
        state: Current spacecraft state

    Returns:
        Individual contact velocity and impact analysis.
    """

    results = []

    for contact in contact_data["contact_points"]:

        point = contact["contact_point"]

        # Calculate contact-point velocity.
        velocity = calculate_contact_point_velocity(
            point,
            state
        )

        # Analyse normal and tangential velocity.
        impact = analyze_impact_velocity(
            velocity,
            tolerance=tolerance,
            normal=contact.get("normal")
        )

        results.append({
            "foot": contact["foot"],
            "normal": contact.get("normal", np.array([0.0, 1.0])),
            "contact_point": point.copy(),
            "velocity": velocity,
            "normal_velocity": impact["normal_velocity"],
            "tangential_velocity": impact["tangential_velocity"],
            "impact_speed": impact["impact_speed"],
            "tangential_speed": impact["tangential_speed"],
            "is_approaching": impact["is_approaching"],
            "is_separating": impact["is_separating"],
            "is_stationary": impact["is_stationary"],
            "penetration": contact["penetration"]
        })

    return {
        "contact_count": len(results),
        "contacts": results,
        "any_approaching": any(
            item["is_approaching"] for item in results
        ),
        "any_separating": any(
            item["is_separating"] for item in results
        )
    }

def prepare_multiple_contact_collision(
    state,
    geometry,
    config,
    restitution=0.1,
    friction_coefficient=0.6,
    tolerance=1e-9
):
    """
    Prepare data for simultaneous multiple-contact collision resolution.

    This function does not modify spacecraft state.

    Returns:
        Contact information
        Initial contact velocities
        Mass and moment of inertia
        Collision parameters
    """

    from physics.rotation import calculate_moment_of_inertia

    # =====================================
    # 1. INPUT VALIDATION
    # =====================================

    if not 0.0 <= restitution <= 1.0:
        raise ValueError(
            "Restitution must be between 0 and 1"
        )

    if friction_coefficient < 0:
        raise ValueError(
            "Friction coefficient cannot be negative"
        )

    if tolerance <= 0:
        raise ValueError(
            "Tolerance must be positive"
        )

    if not np.isfinite(restitution):
        raise ValueError("Restitution must be finite")

    if not np.isfinite(friction_coefficient):
        raise ValueError("Friction coefficient must be finite")

    if not np.isfinite(tolerance):
        raise ValueError("Tolerance must be finite")

    # =====================================
    # 2. SPACECRAFT MASS AND INERTIA
    # =====================================

    mass = state.get_mass(config)

    inertia = calculate_moment_of_inertia(
        state,
        config
    )

    if mass <= 0 or inertia <= 0:
        raise ValueError(
            "Mass and moment of inertia must be positive"
        )

    # =====================================
    # 3. IDENTIFY ACTIVE CONTACT POINTS
    # =====================================

    contact_data = identify_contact_points(
        geometry,
        config,
        tolerance=tolerance
    )

    contacts = contact_data["contact_points"]

    # =====================================
    # 4. CALCULATE INITIAL CONTACT VELOCITIES
    # =====================================

    velocity_data = analyze_multiple_contact_velocities(
        contact_data,
        state,
        tolerance=tolerance
    )

    # =====================================
    # 5. PREPARE CONTACT INFORMATION
    # =====================================

    prepared_contacts = []

    for contact in velocity_data["contacts"]:

        point = np.asarray(
            contact["contact_point"],
            dtype=float
        )

        rx = float(point[0] - state.x)
        ry = float(point[1] - state.y)

        initial_vx = float(
            contact["tangential_velocity"]
        )

        initial_vy = float(
            contact["normal_velocity"]
        )

        # Ground normal and tangent (flat ground: (0, 1) and (1, 0)).
        normal = np.asarray(contact["normal"], dtype=float)
        tangent = np.array([normal[1], -normal[0]])

        # Lever arm of a unit impulse along each direction about the COM.
        arm_t = rx * tangent[1] - ry * tangent[0]
        arm_n = rx * normal[1] - ry * normal[0]

        # Local 2D inverse effective mass matrix, ordered [tangent, normal].
        effective_mass_matrix = np.array([
            [
                1.0 / mass + arm_t**2 / inertia,
                arm_t * arm_n / inertia
            ],
            [
                arm_t * arm_n / inertia,
                1.0 / mass + arm_n**2 / inertia
            ]
        ])

        prepared_contacts.append({

            "foot": contact["foot"],

            "contact_point": point,

            "rx": rx,
            "ry": ry,

            "normal": normal,
            "tangent": tangent,

            "initial_velocity": np.array([
                initial_vx,
                initial_vy
            ]),

            "initial_tangential_velocity": initial_vx,

            "initial_normal_velocity": initial_vy,

            "normal_target_velocity": (
                -restitution * initial_vy
                if initial_vy < -tolerance
                else 0.0
            ),

            "effective_mass_matrix": effective_mass_matrix,

            "normal_impulse": 0.0,

            "tangential_impulse": 0.0
        })

    # =====================================
    # 6. RETURN PREPARED DATA
    # =====================================

    return {

        "collision_occurred": any(
            contact["initial_normal_velocity"] < -tolerance
            for contact in prepared_contacts
        ),

        "contact_count": len(prepared_contacts),

        "mass": mass,

        "moment_of_inertia": inertia,

        "restitution": restitution,

        "friction_coefficient": friction_coefficient,

        "tolerance": tolerance,

        "contacts": prepared_contacts,

        "contact_data": contact_data,

        "velocity_analysis": velocity_data
    }

def resolve_multiple_contact_collision(
    state,
    geometry,
    config,
    restitution=0.1,
    friction_coefficient=0.6,
    max_iterations=100,
    convergence_tolerance=1e-8,
    tolerance=1e-9
):
    """
    Resolve simultaneous landing-gear contacts using
    an iterative projected Gauss-Seidel solver.

    Uses block updates for normal and tangential impulses.

    The spacecraft state is modified only when a collision
    is detected.

    Assumptions:
        - Rigid 2D spacecraft.
        - Stationary horizontal ground.
        - Clockwise-positive angular velocity.
        - Coulomb friction.

    Returns:
        Collision diagnostics and final spacecraft velocities.
    """

    # =====================================
    # 1. INPUT VALIDATION
    # =====================================

    if not isinstance(max_iterations, int) or max_iterations <= 0:
        raise ValueError("max_iterations must be a positive integer")

    if not np.isfinite(convergence_tolerance):
        raise ValueError("Convergence tolerance must be finite")

    if convergence_tolerance <= 0:
        raise ValueError("Convergence tolerance must be positive")

    # =====================================
    # 2. PREPARE CONTACT DATA
    # =====================================

    prepared = prepare_multiple_contact_collision(
        state=state,
        geometry=geometry,
        config=config,
        restitution=restitution,
        friction_coefficient=friction_coefficient,
        tolerance=tolerance
    )

    contacts = prepared["contacts"]

    mass = prepared["mass"]
    inertia = prepared["moment_of_inertia"]

    # Save initial generalized velocity.
    initial_state_velocity = np.array([
        state.vx,
        state.vy,
        state.omega
    ], dtype=float)

    # =====================================
    # 3. CHECK WHETHER COLLISION EXISTS
    # =====================================

    if not prepared["collision_occurred"]:

        return {
            "collision_occurred": False,
            "contact_count": prepared["contact_count"],
            "iterations": 0,
            "converged": True,
            "mass": mass,
            "moment_of_inertia": inertia,
            "initial_state_velocity": initial_state_velocity,
            "final_state_velocity": initial_state_velocity.copy(),
            "contacts": contacts
        }

        # =====================================
    # 4. PROJECTED GAUSS-SEIDEL SOLVER
    # =====================================

    # Start with zero accumulated impulses.
    # Normal and tangential impulses are solved iteratively.

    for contact in contacts:
        contact["normal_impulse"] = 0.0
        contact["tangential_impulse"] = 0.0

    converged = False
    iterations = 0
    final_normal_residual = float("inf")

    for iteration in range(max_iterations):

        maximum_impulse_change = 0.0

        # Resolve each contact using the latest shared
        # spacecraft velocity.
        for contact in contacts:

            rx = contact["rx"]
            ry = contact["ry"]

            normal = contact["normal"]
            tangent = contact["tangent"]

            K = contact["effective_mass_matrix"]

            # ---------------------------------
            # A. NORMAL IMPULSE UPDATE
            # ---------------------------------

            current_vy = (
                (state.vx + state.omega * ry) * normal[0]
                + (state.vy - state.omega * rx) * normal[1]
            )

            target_vy = contact["normal_target_velocity"]

            old_normal = contact["normal_impulse"]

            delta_normal = (
                target_vy - current_vy
            ) / K[1, 1]

            new_normal = max(
                0.0,
                old_normal + delta_normal
            )

            delta_normal = new_normal - old_normal

            # Apply normal impulse along the ground normal.
            state.vx += delta_normal * normal[0] / mass
            state.vy += delta_normal * normal[1] / mass

            state.omega -= (
                (rx * normal[1] - ry * normal[0])
                * delta_normal / inertia
            )

            contact["normal_impulse"] = new_normal

            maximum_impulse_change = max(
                maximum_impulse_change,
                abs(delta_normal)
            )

            # ---------------------------------
            # B. RECALCULATE CONTACT VELOCITY
            # ---------------------------------

            current_vx = (
                (state.vx + state.omega * ry) * tangent[0]
                + (state.vy - state.omega * rx) * tangent[1]
            )

            # ---------------------------------
            # C. TANGENTIAL FRICTION UPDATE
            # ---------------------------------

            old_tangent = contact["tangential_impulse"]

            delta_tangent = (
                -current_vx / K[0, 0]
            )

            candidate_tangent = (
                old_tangent + delta_tangent
            )

            maximum_friction = (
                friction_coefficient * new_normal
            )

            new_tangent = max(
                -maximum_friction,
                min(
                    candidate_tangent,
                    maximum_friction
                )
            )

            delta_tangent = (
                new_tangent - old_tangent
            )

            # Apply tangential impulse along the ground surface.
            state.vx += delta_tangent * tangent[0] / mass
            state.vy += delta_tangent * tangent[1] / mass

            state.omega -= (
                (rx * tangent[1] - ry * tangent[0])
                * delta_tangent / inertia
            )

            contact["tangential_impulse"] = new_tangent

            maximum_impulse_change = max(
                maximum_impulse_change,
                abs(delta_tangent)
            )

        iterations = iteration + 1

        # =====================================
        # D. CHECK PHYSICAL CONSTRAINTS
        # =====================================

        final_normal_residual = 0.0

        for contact in contacts:

            rx = contact["rx"]
            ry = contact["ry"]

            normal = contact["normal"]

            current_vy = (
                (state.vx + state.omega * ry) * normal[0]
                + (state.vy - state.omega * rx) * normal[1]
            )

            target_vy = contact["normal_target_velocity"]

            normal_impulse = contact["normal_impulse"]

            # Complementarity:
            # If impulse is positive, velocity must
            # reach its restitution target.
            #
            # If impulse is zero, contact velocity
            # must not be below its target.

            if normal_impulse > tolerance:

                residual = abs(current_vy - target_vy)

            else:

                residual = max(
                    0.0,
                    target_vy - current_vy
                )

            final_normal_residual = max(
                final_normal_residual,
                residual
            )

        if (
            maximum_impulse_change < convergence_tolerance
            and final_normal_residual < convergence_tolerance
        ):

            converged = True
            break
    # =====================================
    # 5. FINAL CONTACT VELOCITIES
    # =====================================

    final_contacts = []

    for contact in contacts:

        rx = contact["rx"]
        ry = contact["ry"]

        final_vx = (
            state.vx + state.omega * ry
        )

        final_vy = (
            state.vy - state.omega * rx
        )

        final_contacts.append({

            "foot": contact["foot"],

            "contact_point": contact["contact_point"],

            "initial_velocity": contact["initial_velocity"],

            "final_velocity": np.array([
                final_vx,
                final_vy
            ]),

            "normal_impulse": contact["normal_impulse"],

            "tangential_impulse": contact["tangential_impulse"],

            "maximum_friction": (
                friction_coefficient
                * contact["normal_impulse"]
            ),

            "normal_target_velocity": (
                contact["normal_target_velocity"]
            )
        })

    # =====================================
    # 6. FINAL SPACECRAFT VELOCITY
    # =====================================

    final_state_velocity = np.array([
        state.vx,
        state.vy,
        state.omega
    ])

    # =====================================
    # 7. RETURN DIAGNOSTICS
    # =====================================

    return {

        "collision_occurred": True,

        "contact_count": len(contacts),

        "iterations": iterations,

        "converged": converged,

        "mass": mass,

        "moment_of_inertia": inertia,

        "restitution": restitution,

        "friction_coefficient": friction_coefficient,

        "initial_state_velocity": initial_state_velocity,

        "final_state_velocity": final_state_velocity,

        "delta_velocity": (
            final_state_velocity - initial_state_velocity
        ),

        "contacts": final_contacts
    }

def correct_ground_penetration(
    state,
    config,
    correction_percentage=0.8,
    slop=0.01
):
    """
    Correct landing gear penetration below the lunar ground.

    Uses positional correction without changing velocity
    or spacecraft rotation.
    """

    if not 0.0 <= correction_percentage <= 1.0:
        raise ValueError(
            "correction_percentage must be between 0 and 1"
        )

    if slop < 0:
        raise ValueError("slop cannot be negative")

    # Calculate current landing gear geometry
    geometry = calculate_landing_gear(state, config)

    # Detect ground contact
    contact = detect_ground_contact(geometry, config)

    # Find maximum penetration
    maximum_penetration = max(
        contact["left_penetration"],
        contact["right_penetration"],
        contact["hull_penetration"]
    )

    # Calculate positional correction
    correction = max(maximum_penetration - slop, 0.0)

    correction *= correction_percentage

    if correction <= 0:
        return {
            "corrected": False,
            "penetration": maximum_penetration,
            "correction": 0.0
        }

    # Move spacecraft upward
    state.y += correction

    return {
        "corrected": True,
        "penetration": maximum_penetration,
        "correction": correction
    }

def evaluate_landing_stability(
    state,
    geometry,
    config,
    max_vertical_speed=MAX_LANDING_VERTICAL_SPEED,
    max_horizontal_speed=MAX_LANDING_HORIZONTAL_SPEED,
    max_angular_velocity=MAX_LANDING_ANGULAR_VELOCITY,
    max_tilt_angle=MAX_LANDING_TILT_DEGREES
):
    """
    Evaluate whether the spacecraft has achieved
    a safe and stable lunar landing.
    """

    # Resting feet can sit a few mm above ground, because penetration
    # correction tolerates 1 cm of slop on the other foot. 2 cm covers that.
    contact = detect_ground_contact(geometry, config, tolerance=0.02)

    tilt_degrees = surface_tilt_degrees(state, config)

    normal_speed, tangential_speed = surface_velocity(state, config)

    # Check ground contact
    both_feet_grounded = contact["both_feet_contact"]

    # Check spacecraft velocities (relative to the ground surface)
    vertical_speed_safe = (
        abs(normal_speed) <= max_vertical_speed
    )

    horizontal_speed_safe = (
        abs(tangential_speed) <= max_horizontal_speed
    )

    angular_velocity_safe = (
        abs(state.omega) <= max_angular_velocity
    )

    tilt_safe = (
        abs(tilt_degrees) <= max_tilt_angle
    )

    # Determine landing status
    if not contact["any_contact"]:
        status = "AIRBORNE"

    elif (
        both_feet_grounded
        and vertical_speed_safe
        and horizontal_speed_safe
        and angular_velocity_safe
        and tilt_safe
    ):
        status = "SAFE_LANDING"

    else:
        status = "UNSTABLE_CONTACT"

    return {
        "status": status,
        "both_feet_grounded": both_feet_grounded,
        "vertical_speed_safe": vertical_speed_safe,
        "horizontal_speed_safe": horizontal_speed_safe,
        "angular_velocity_safe": angular_velocity_safe,
        "tilt_safe": tilt_safe,
        "tilt_degrees": tilt_degrees
    }

# ============================================================
# CRASH DETECTION AND CLASSIFICATION
# ============================================================

def evaluate_crash(
    state,
    geometry,
    config,
    max_vertical_speed=MAX_LANDING_VERTICAL_SPEED,
    max_horizontal_speed=MAX_LANDING_HORIZONTAL_SPEED,
    max_angular_velocity=MAX_LANDING_ANGULAR_VELOCITY,
    max_tilt_angle=MAX_LANDING_TILT_DEGREES
):
    """
    Evaluate whether a spacecraft has crashed during landing.

    Returns:
        Dictionary containing:
        - status
        - crashed
        - reasons
    """

    contact_data = detect_ground_contact(
        geometry,
        config
    )

    # No ground contact means no landing crash yet.
    if not contact_data["any_contact"]:

        return {
            "status": "AIRBORNE",
            "crashed": False,
            "reasons": []
        }

    reasons = []

    normal_speed, tangential_speed = surface_velocity(state, config)

    vertical_speed = abs(normal_speed)
    horizontal_speed = abs(tangential_speed)
    angular_speed = abs(state.omega)

    tilt_angle = abs(surface_tilt_degrees(state, config))

    # Check vertical impact speed
    if vertical_speed > max_vertical_speed:
        reasons.append("EXCESSIVE_VERTICAL_SPEED")

    # Check horizontal impact speed
    if horizontal_speed > max_horizontal_speed:
        reasons.append("EXCESSIVE_HORIZONTAL_SPEED")

    # Check angular velocity
    if angular_speed > max_angular_velocity:
        reasons.append("EXCESSIVE_ANGULAR_VELOCITY")

    # Check spacecraft tilt
    if tilt_angle > max_tilt_angle:
        reasons.append("EXCESSIVE_TILT")

    if reasons:

        return {
            "status": "CRASHED",
            "crashed": True,
            "reasons": reasons
        }

    return {
        "status": "SAFE_LANDING",
        "crashed": False,
        "reasons": []
    }

def evaluate_impact_severity(
    state,
    geometry,
    config,
    max_vertical_impact_speed=MAX_LANDING_VERTICAL_SPEED,
    max_horizontal_impact_speed=MAX_LANDING_HORIZONTAL_SPEED,
    max_angular_velocity=MAX_LANDING_ANGULAR_VELOCITY,
    max_tilt_angle=MAX_LANDING_TILT_DEGREES
):
    """
    Evaluate impact severity using incoming contact-point
    velocities before collision resolution.
    """

    contact_data = identify_contact_points(geometry, config)

    velocity_data = analyze_multiple_contact_velocities(
        contact_data,
        state
    )

    reasons = []

    maximum_vertical_impact = max(
        (
            contact["impact_speed"]
            for contact in velocity_data["contacts"]
        ),
        default=0.0
    )

    maximum_horizontal_speed = max(
        (
            contact["tangential_speed"]
            for contact in velocity_data["contacts"]
        ),
        default=0.0
    )

    angular_speed = abs(state.omega)
    tilt_angle = abs(surface_tilt_degrees(state, config))

    if maximum_vertical_impact > max_vertical_impact_speed:
        reasons.append("EXCESSIVE_VERTICAL_IMPACT_SPEED")

    if maximum_horizontal_speed > max_horizontal_impact_speed:
        reasons.append("EXCESSIVE_HORIZONTAL_IMPACT_SPEED")

    if angular_speed > max_angular_velocity:
        reasons.append("EXCESSIVE_ANGULAR_VELOCITY")

    if tilt_angle > max_tilt_angle:
        reasons.append("EXCESSIVE_TILT")

    return {
        "crashed": bool(reasons),
        "status": "CRASHED" if reasons else "ACCEPTABLE_IMPACT",
        "reasons": reasons,
        "maximum_vertical_impact_speed": maximum_vertical_impact,
        "maximum_horizontal_contact_speed": maximum_horizontal_speed,
        "angular_speed": angular_speed,
        "tilt_degrees": tilt_angle,
        "contact_velocities": velocity_data
    }


# ============================================================
# TIPPING (ROLLOVER) DETECTION
# ============================================================

def calculate_tip_angle(config):
    """
    Static tip-over angle (radians) about the outer foot edge.

    The lander pivots on the outer edge of the downhill foot. It tips
    when the vertical line through the centre of mass passes outside
    that pivot:

        tan(tip_angle) = outer_edge_x / com_height_above_foot

    shortcut: foot centre height used for the COM lever arm, and the COM is
    taken at the body origin; refine if foot thickness or COM offset matter.
    """

    outer_edge_x = (
        abs(config.landing_foot_center_x)
        + config.landing_foot_width / 2.0
    )

    com_height = abs(config.landing_foot_center_y)

    return math.atan2(outer_edge_x, com_height)


def evaluate_tipping(state, config, contact):
    """
    Detect tip-over while in ground contact.

    tipped is True when any foot touches the ground and the tilt has
    reached the static tip angle.

    shortcut: static criterion only (ignores angular momentum, so a fast
    rotation that would overshoot the tip angle is not predicted), upgrade
    to an energy criterion if rocking dynamics matter.
    """

    tip_angle = calculate_tip_angle(config)
    tilt = abs(state.theta)

    tipped = bool(contact["any_contact"]) and tilt >= tip_angle

    return {
        "tipped": tipped,
        "tip_angle_degrees": math.degrees(tip_angle),
        "tilt_degrees": math.degrees(tilt),
        "margin_degrees": math.degrees(tip_angle - tilt),
    }
