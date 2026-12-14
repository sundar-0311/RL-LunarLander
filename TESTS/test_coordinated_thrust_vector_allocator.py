import math
import unittest

from control.coordinated_thrust_vector_allocator import (
    CoordinatedThrustVectorAllocator,
)


class PID:
    def __init__(self, kp, ki=0.0, kd=0.0, output_limits=(None, None)):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limits = output_limits
        self.integral_limits = (None, None)
        self.integral = 0.0
        self.previous_error = None
        self.p_term = self.i_term = self.d_term = self.output = 0.0


class AttitudeControllerStub:
    def __init__(self):
        self.angle_pid = PID(0.10, output_limits=(-0.20, 0.20))
        self.rate_pid = PID(1.0, output_limits=(-0.10, 0.10))


class State:
    def __init__(self, theta=0.0, omega=0.0):
        self.theta = theta
        self.omega = omega


class CoordinatedAllocatorTests(unittest.TestCase):
    def setUp(self):
        self.controller = AttitudeControllerStub()
        self.allocator = CoordinatedThrustVectorAllocator(
            attitude_controller=self.controller,
            max_tilt_angle=math.radians(10),
            max_gimbal_angle=math.radians(5),
            max_rcs_torque=40.0,
            engine_arm=2.0,
            search_samples=4001,
        )

    def test_gimbal_is_used_to_reduce_body_rotation(self):
        state = State(theta=0.0, omega=0.0)
        desired = math.radians(8.0)

        result = self.allocator.allocate(
            desired_thrust_angle=desired,
            estimated_state=state,
            thrust=1500.0,
            moment_of_inertia=1500.0,
            dt=0.02,
        )

        self.assertTrue(result["feasible"])
        self.assertGreater(result["commanded_gimbal"], 0.0)
        self.assertLessEqual(
            abs(result["commanded_gimbal"]),
            math.radians(5.0) + 1e-12,
        )
        self.assertLess(
            abs(result["desired_body_attitude"]),
            abs(desired),
        )
        # Target attitude plus gimbal reproduces the requested direction.
        self.assertAlmostEqual(
            result["desired_body_attitude"] + result["commanded_gimbal"],
            desired,
            delta=2e-3,
        )
        # The thrust the physics applies this step uses the CURRENT attitude.
        self.assertAlmostEqual(
            result["achieved_thrust_angle"],
            state.theta + result["commanded_gimbal"],
            delta=1e-12,
        )
        self.assertLessEqual(abs(result["required_rcs_torque"]), 40.0 + 1e-8)

    def test_negative_direction_is_symmetric(self):
        state = State()
        result = self.allocator.allocate(
            desired_thrust_angle=math.radians(-8.0),
            estimated_state=state,
            thrust=1500.0,
            moment_of_inertia=1500.0,
            dt=0.02,
        )
        self.assertTrue(result["feasible"])
        self.assertLess(result["commanded_gimbal"], 0.0)
        self.assertLess(result["desired_body_attitude"], 0.0)
        self.assertLessEqual(abs(result["required_rcs_torque"]), 40.0 + 1e-8)

    def test_body_and_gimbal_limits(self):
        result = self.allocator.allocate(
            desired_thrust_angle=math.radians(14.0),
            estimated_state=State(),
            thrust=1500.0,
            moment_of_inertia=1500.0,
            dt=0.02,
        )
        self.assertLessEqual(
            abs(result["desired_body_attitude"]),
            math.radians(10.0) + 1e-12,
        )
        self.assertLessEqual(
            abs(result["commanded_gimbal"]),
            math.radians(5.0) + 1e-12,
        )

    def test_allocator_does_not_mutate_pid_state(self):
        self.controller.angle_pid.integral = 0.123
        self.controller.angle_pid.previous_error = 0.456
        self.controller.rate_pid.integral = -0.321
        self.controller.rate_pid.previous_error = -0.654

        before = (
            self.controller.angle_pid.integral,
            self.controller.angle_pid.previous_error,
            self.controller.rate_pid.integral,
            self.controller.rate_pid.previous_error,
        )

        self.allocator.allocate(
            desired_thrust_angle=math.radians(7.0),
            estimated_state=State(theta=math.radians(1.0), omega=0.01),
            thrust=1400.0,
            moment_of_inertia=1400.0,
            dt=0.02,
        )

        after = (
            self.controller.angle_pid.integral,
            self.controller.angle_pid.previous_error,
            self.controller.rate_pid.integral,
            self.controller.rate_pid.previous_error,
        )
        self.assertEqual(before, after)


    def test_allocator_preserves_configured_rcs_torque_reserve(self):
        result = self.allocator.allocate(
            desired_thrust_angle=math.radians(8.0),
            estimated_state=State(),
            thrust=1500.0,
            moment_of_inertia=1500.0,
            dt=0.02,
        )
        self.assertTrue(result["feasible"])
        self.assertTrue(result["within_rcs_reserve"])
        self.assertLessEqual(
            abs(result["required_rcs_torque"]),
            result["reserved_rcs_torque_limit"] + 1e-8,
        )

    def test_zero_thrust_keeps_gimbal_neutral(self):
        result = self.allocator.allocate(
            desired_thrust_angle=math.radians(6.0),
            estimated_state=State(),
            thrust=0.0,
            moment_of_inertia=1500.0,
            dt=0.02,
        )
        self.assertEqual(result["commanded_gimbal"], 0.0)
        self.assertTrue(result["feasible"])

    def test_invalid_inputs_rejected(self):
        with self.assertRaises(ValueError):
            self.allocator.allocate(
                desired_thrust_angle=0.0,
                estimated_state=State(),
                thrust=-1.0,
                moment_of_inertia=1500.0,
                dt=0.02,
            )


if __name__ == "__main__":
    unittest.main(verbosity=2)
