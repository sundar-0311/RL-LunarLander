from types import SimpleNamespace

from physics.rcs import calculate_rcs_effects


def create_state(theta=0.0):

    return SimpleNamespace(theta=theta)


def test_clockwise_torque():

    state = create_state()

    result = calculate_rcs_effects(
        state,
        {
            "upper": True,
            "lower": True
        }
    )

    assert result["total_torque"] == 40.0

    assert abs(result["force_x"]) < 1e-9
    assert abs(result["force_y"]) < 1e-9

    print("CLOCKWISE TORQUE TEST: PASS")


def test_anticlockwise_torque():

    state = create_state()

    result = calculate_rcs_effects(
        state,
        {
            "upper_reverse": True,
            "lower_reverse": True
        }
    )

    assert result["total_torque"] == -40.0

    assert abs(result["force_x"]) < 1e-9
    assert abs(result["force_y"]) < 1e-9

    print("ANTICLOCKWISE TORQUE TEST: PASS")


def test_zero_activation():

    state = create_state()

    result = calculate_rcs_effects(
        state,
        {}
    )

    assert result["total_torque"] == 0.0
    assert result["force_x"] == 0.0
    assert result["force_y"] == 0.0

    print("ZERO ACTIVATION TEST: PASS")


def test_rotation_invariance():

    state = create_state(theta=0.7)

    result = calculate_rcs_effects(
        state,
        {
            "upper": True,
            "lower": True
        }
    )

    assert abs(result["total_torque"] - 40.0) < 1e-9

    assert abs(result["force_x"]) < 1e-9
    assert abs(result["force_y"]) < 1e-9

    print("ROTATION INVARIANCE TEST: PASS")


def test_reverse_rotation_invariance():

    state = create_state(theta=1.2)

    result = calculate_rcs_effects(
        state,
        {
            "upper_reverse": True,
            "lower_reverse": True
        }
    )

    assert abs(result["total_torque"] + 40.0) < 1e-9

    assert abs(result["force_x"]) < 1e-9
    assert abs(result["force_y"]) < 1e-9

    print("REVERSE ROTATION INVARIANCE TEST: PASS")


if __name__ == "__main__":

    print("=" * 55)
    print("BIDIRECTIONAL RCS VALIDATION")
    print("=" * 55)

    test_clockwise_torque()

    test_anticlockwise_torque()

    test_zero_activation()

    test_rotation_invariance()

    test_reverse_rotation_invariance()

    print("\nALL BIDIRECTIONAL RCS TESTS PASSED")