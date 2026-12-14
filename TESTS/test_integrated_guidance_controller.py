import math

from spacecraft.configuration import SpacecraftConfig
from estimation.estimated_state import EstimatedState

from control.altitude_controller import AltitudeController
from control.vertical_velocity_controller import VerticalVelocityController
from control.horizontal_position_controller import HorizontalPositionController
from control.horizontal_velocity_controller import HorizontalVelocityController
from control.thrust_vector_allocator import ThrustVectorAllocator
from control.desired_attitude_controller import DesiredAttitudeController
from control.integrated_guidance_controller import IntegratedGuidanceController
from control.horizontal_braking_guidance import HorizontalBrakingGuidance


def create_controller(config):

    altitude = AltitudeController(
        kp=0.2,
        ki=0.0,
        kd=0.0,
        max_climb_velocity=10.0,
        max_descent_velocity=10.0
    )

    vertical_velocity = VerticalVelocityController(
        kp=1.0,
        ki=0.0,
        kd=0.0,
        max_upward_acceleration=5.0,
        max_downward_acceleration=5.0
    )

    horizontal_position = HorizontalPositionController(
        kp=0.5,
        ki=0.0,
        kd=0.0,
        max_horizontal_velocity=10.0
    )

    horizontal_velocity = HorizontalVelocityController(
        kp=1.0,
        ki=0.0,
        kd=0.0,
        max_acceleration=5.0,
        max_deceleration=5.0
    )

    allocator = ThrustVectorAllocator(config)

    attitude = DesiredAttitudeController(
        max_tilt_angle=math.radians(15.0)
    )

    horizontal_braking = HorizontalBrakingGuidance(
    braking_acceleration=0.2,
    max_velocity=10.0
)
    horizontal_braking_guidance=horizontal_braking

    return IntegratedGuidanceController(
        altitude_controller=altitude,
        vertical_velocity_controller=vertical_velocity,
        horizontal_position_controller=horizontal_position,
        horizontal_velocity_controller=horizontal_velocity,
        thrust_vector_allocator=allocator,
        desired_attitude_controller=attitude,
        horizontal_braking_guidance=horizontal_braking
    )


def create_state(
    x=0.0,
    y=100.0,
    vx=0.0,
    vy=0.0,
    theta=0.0,
    omega=0.0
):

    return EstimatedState(
        x=x,
        y=y,
        vx=vx,
        vy=vy,
        theta=theta,
        omega=omega,
        time=0.0
    )


def run_tests():

    config = SpacecraftConfig()
    controller = create_controller(config)

    mass = 1000.0
    dt = config.dt

    print("=" * 65)
    print("INTEGRATED GUIDANCE CONTROLLER VALIDATION")
    print("=" * 65)

    # =========================================
    # TEST 1: HORIZONTAL CORRECTION TO RIGHT
    # =========================================

    print("\nTEST 1: HORIZONTAL CORRECTION TO RIGHT")

    state = create_state(x=-10.0)

    result = controller.update(
        target_x=0.0,
        target_altitude=100.0,
        estimated_state=state,
        estimated_mass=mass,
        dt=dt
    )

    ax = result["guidance"]["desired_horizontal_acceleration"]

    assert ax > 0

    print("Desired horizontal acceleration:", ax)
    print("RESULT: PASS")

    # =========================================
    # TEST 2: HORIZONTAL CORRECTION TO LEFT
    # =========================================

    print("\nTEST 2: HORIZONTAL CORRECTION TO LEFT")

    controller.reset()

    state = create_state(x=10.0)

    result = controller.update(
        target_x=0.0,
        target_altitude=100.0,
        estimated_state=state,
        estimated_mass=mass,
        dt=dt
    )

    ax = result["guidance"]["desired_horizontal_acceleration"]

    assert ax < 0

    print("Desired horizontal acceleration:", ax)
    print("RESULT: PASS")

    # =========================================
    # TEST 3: DESCENT GUIDANCE
    # =========================================

    print("\nTEST 3: DESCENT GUIDANCE")

    controller.reset()

    state = create_state(y=100.0)

    result = controller.update(
        target_x=0.0,
        target_altitude=0.0,
        estimated_state=state,
        estimated_mass=mass,
        dt=dt
    )

    vy = result["guidance"]["desired_vertical_velocity"]
    ay = result["guidance"]["desired_vertical_acceleration"]

    assert vy < 0
    assert ay < 0

    print("Desired vertical velocity:", vy)
    print("Desired vertical acceleration:", ay)
    print("RESULT: PASS")

    # =========================================
    # TEST 4: ASCENT GUIDANCE
    # =========================================

    print("\nTEST 4: ASCENT GUIDANCE")

    controller.reset()

    state = create_state(y=50.0)

    result = controller.update(
        target_x=0.0,
        target_altitude=100.0,
        estimated_state=state,
        estimated_mass=mass,
        dt=dt
    )

    vy = result["guidance"]["desired_vertical_velocity"]
    ay = result["guidance"]["desired_vertical_acceleration"]

    assert vy > 0
    assert ay > 0

    print("Desired vertical velocity:", vy)
    print("Desired vertical acceleration:", ay)
    print("RESULT: PASS")

    # =========================================
    # TEST 5: ZERO POSITION AND VELOCITY ERROR
    # =========================================

    print("\nTEST 5: ZERO GUIDANCE ERROR")

    controller.reset()

    state = create_state(
        x=0.0,
        y=100.0,
        vx=0.0,
        vy=0.0,
        theta=0.0
    )

    result = controller.update(
        target_x=0.0,
        target_altitude=100.0,
        estimated_state=state,
        estimated_mass=mass,
        dt=dt
    )

    guidance = result["guidance"]
    allocation = result["allocation"]

    assert math.isclose(
        guidance["desired_horizontal_acceleration"], 0.0,
        abs_tol=1e-9
    )

    assert math.isclose(
        guidance["desired_vertical_acceleration"], 0.0,
        abs_tol=1e-9
    )

    assert math.isclose(allocation["gimbal_angle"], 0.0)
    assert math.isclose(allocation["throttle"], 0.81, abs_tol=1e-9)

    print("Desired horizontal acceleration:",
          guidance["desired_horizontal_acceleration"])

    print("Desired vertical acceleration:",
          guidance["desired_vertical_acceleration"])

    print("Hover throttle:", allocation["throttle"])
    print("RESULT: PASS")

    # =========================================
    # TEST 6: THRUST SATURATION
    # =========================================

    print("\nTEST 6: THRUST SATURATION")

    controller.reset()

    state = create_state(
        x=100.0,
        y=100.0
    )

    result = controller.update(
        target_x=-100.0,
        target_altitude=100.0,
        estimated_state=state,
        estimated_mass=mass,
        dt=dt
    )

    assert result["allocation"]["thrust_saturated"]

    print("Requested thrust:",
          result["allocation"]["required_thrust"])

    print("Available thrust:", config.max_thrust)
    print("RESULT: PASS")

    # =========================================
    # TEST 7: ATTITUDE GENERATION
    # =========================================

    print("\nTEST 7: DESIRED ATTITUDE GENERATION")

    controller.reset()

    state = create_state(
        x=10.0,
        y=100.0
    )

    result = controller.update(
        target_x=0.0,
        target_altitude=100.0,
        estimated_state=state,
        estimated_mass=mass,
        dt=dt
    )

    attitude = result["attitude"]

    assert math.isfinite(attitude["desired_attitude"])

    assert abs(attitude["desired_attitude"]) <= math.radians(15)

    print("Desired attitude:",
          math.degrees(attitude["desired_attitude"]))

    print("RESULT: PASS")

    # =========================================
    # TEST 8: INVALID MASS
    # =========================================

    print("\nTEST 8: INVALID MASS")

    try:

        controller.update(
            target_x=0.0,
            target_altitude=100.0,
            estimated_state=state,
            estimated_mass=0.0,
            dt=dt
        )

        assert False

    except ValueError:

        print("Invalid mass rejected.")
        print("RESULT: PASS")

    # =========================================
    # TEST 9: INVALID TIMESTEP
    # =========================================

    print("\nTEST 9: INVALID TIMESTEP")

    try:

        controller.update(
            target_x=0.0,
            target_altitude=100.0,
            estimated_state=state,
            estimated_mass=mass,
            dt=0.0
        )

        assert False

    except ValueError:

        print("Invalid timestep rejected.")
        print("RESULT: PASS")

    # =========================================
    # TEST 10: RESET
    # =========================================

    print("\nTEST 10: CONTROLLER RESET")

    controller.reset()

    assert controller.last_result is None

    print("All underlying controllers reset.")
    print("RESULT: PASS")

    print("\n" + "=" * 65)
    print("INTEGRATED GUIDANCE TESTS COMPLETED")
    print("=" * 65)

        # =========================================
    # TEST 11: BRAKING VELOCITY LIMIT
    # =========================================

    print("\nTEST 11: BRAKING VELOCITY LIMIT")

    controller.reset()

    state = create_state(
        x=5.0,
        y=100.0
    )

    result = controller.update(
        target_x=0.0,
        target_altitude=100.0,
        estimated_state=state,
        estimated_mass=mass,
        dt=dt
    )

    guidance = result["guidance"]

    expected_safe_velocity = -math.sqrt(2.0 * 0.2 * 5.0)

    assert math.isclose(
        guidance["safe_horizontal_velocity"],
        expected_safe_velocity,
        abs_tol=1e-9
    )

    assert abs(guidance["desired_horizontal_velocity"]) <= abs(
        guidance["safe_horizontal_velocity"]
    )

    print("Safe horizontal velocity:",
          guidance["safe_horizontal_velocity"])

    print("Desired horizontal velocity:",
          guidance["desired_horizontal_velocity"])

    print("RESULT: PASS")

    # =========================================
    # TEST 12: NO MOVEMENT AWAY FROM TARGET
    # =========================================

    print("\nTEST 12: NO MOVEMENT AWAY FROM TARGET")

    controller.reset()

    state = create_state(x=5.0, y=100.0)

    result = controller.update(
        target_x=0.0,
        target_altitude=100.0,
        estimated_state=state,
        estimated_mass=mass,
        dt=dt
    )

    desired_velocity = result["guidance"]["desired_horizontal_velocity"]

    assert desired_velocity <= 0.0

    print("Desired horizontal velocity:", desired_velocity)
    print("RESULT: PASS")

    # =========================================
    # TEST 13: ZERO DISTANCE
    # =========================================

    print("\nTEST 13: ZERO HORIZONTAL DISTANCE")

    controller.reset()

    state = create_state(x=0.0, y=100.0)

    result = controller.update(
        target_x=0.0,
        target_altitude=100.0,
        estimated_state=state,
        estimated_mass=mass,
        dt=dt
    )

    desired_velocity = result["guidance"]["desired_horizontal_velocity"]

    assert math.isclose(desired_velocity, 0.0, abs_tol=1e-9)

    print("Desired horizontal velocity:", desired_velocity)
    print("RESULT: PASS")


if __name__ == "__main__":
    run_tests()