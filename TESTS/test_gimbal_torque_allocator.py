import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))
import math

from control.gimbal_torque_allocator import GimbalTorqueAllocator


allocator = GimbalTorqueAllocator(
    max_gimbal_angle=math.radians(5),
    max_rcs_torque=40.0,
    engine_arm=2.0,
)

INERTIA = 1666.67
MAX_GIMBAL = math.radians(5)


def test_zero_gimbal():
    result = allocator.allocate(
        requested_gimbal=0.0,
        thrust=2000.0,
        desired_angular_acceleration=0.0,
        moment_of_inertia=INERTIA,
    )

    assert abs(result["commanded_gimbal"]) < 1e-9
    assert result["rcs_within_limits"]


def test_large_gimbal_is_restricted():
    result = allocator.allocate(
        requested_gimbal=MAX_GIMBAL,
        thrust=2000.0,
        desired_angular_acceleration=0.0,
        moment_of_inertia=INERTIA,
    )

    assert result["gimbal_adjusted"]
    assert result["rcs_within_limits"]
    assert abs(result["commanded_gimbal"]) < MAX_GIMBAL


def test_gimbal_respects_physical_limit():
    result = allocator.allocate(
        requested_gimbal=math.radians(10),
        thrust=1000.0,
        desired_angular_acceleration=0.0,
        moment_of_inertia=INERTIA,
    )

    assert abs(result["commanded_gimbal"]) <= MAX_GIMBAL


def test_impossible_angular_acceleration_reported():
    result = allocator.allocate(
        requested_gimbal=0.0,
        thrust=0.0,
        desired_angular_acceleration=0.1,
        moment_of_inertia=INERTIA,
    )

    assert not result["feasible"]
    assert not result["rcs_within_limits"]


def test_zero_thrust():
    result = allocator.allocate(
        requested_gimbal=math.radians(2),
        thrust=0.0,
        desired_angular_acceleration=0.0,
        moment_of_inertia=INERTIA,
    )

    assert abs(
        result["commanded_gimbal"] - math.radians(2)
    ) < 1e-9

    assert result["rcs_within_limits"]


if __name__ == "__main__":
    tests = [
        test_zero_gimbal,
        test_large_gimbal_is_restricted,
        test_gimbal_respects_physical_limit,
        test_impossible_angular_acceleration_reported,
        test_zero_thrust,
    ]

    for test in tests:
        test()
        print(f"PASS: {test.__name__}")

    print("\nAll gimbal torque allocator tests passed.")