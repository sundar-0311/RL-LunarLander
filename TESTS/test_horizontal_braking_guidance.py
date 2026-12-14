import unittest
from types import SimpleNamespace

from control.horizontal_braking_guidance import (
    HorizontalBrakingGuidance
)


class TestHorizontalBrakingGuidance(unittest.TestCase):

    def setUp(self):
        self.controller = HorizontalBrakingGuidance(
            braking_acceleration=0.2,
            max_velocity=2.0
        )

    def test_far_from_target(self):
        state = SimpleNamespace(x=0.0)

        velocity = self.controller.update(100.0, state)

        self.assertEqual(velocity, 2.0)

    def test_near_target(self):
        state = SimpleNamespace(x=9.0)

        velocity = self.controller.update(10.0, state)

        expected = (2 * 0.2 * 1.0) ** 0.5

        self.assertAlmostEqual(velocity, expected)

    def test_target_to_left(self):
        state = SimpleNamespace(x=10.0)

        velocity = self.controller.update(0.0, state)

        self.assertLess(velocity, 0)

    def test_exactly_at_target(self):
        state = SimpleNamespace(x=10.0)

        velocity = self.controller.update(10.0, state)

        self.assertEqual(velocity, 0.0)

    def test_zero_braking_acceleration(self):
        controller = HorizontalBrakingGuidance(
            braking_acceleration=0.0,
            max_velocity=2.0
        )

        state = SimpleNamespace(x=0.0)

        velocity = controller.update(100.0, state)

        self.assertEqual(velocity, 0.0)

    def test_invalid_acceleration(self):
        with self.assertRaises(ValueError):
            HorizontalBrakingGuidance(
                braking_acceleration=-0.2,
                max_velocity=2.0
            )

    def test_invalid_max_velocity(self):
        with self.assertRaises(ValueError):
            HorizontalBrakingGuidance(
                braking_acceleration=0.2,
                max_velocity=0.0
            )


if __name__ == "__main__":
    unittest.main()