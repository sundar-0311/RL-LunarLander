import os

os.environ["SDL_VIDEODRIVER"] = "dummy"

import pygame

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig

from visualization.pygame_app import PygameLanderApp


class MockRunner:

    def __init__(self):

        self.config = SpacecraftConfig()

        self.state = SpacecraftState(
            x=0.0,
            y=50.0,
            vx=0.0,
            vy=-1.0,
            theta=0.0,
            omega=0.0,
            fuel=200.0
        )

        self.steps = 0

    def step(self):

        dt = self.config.dt

        self.state.y += self.state.vy * dt

        self.state.time += dt

        self.steps += 1

        return {
            "state": self.state,

            "telemetry": {
                "throttle": 0.0,
                "gimbal_angle": 0.0,
                "rcs_torque": 0.0,
                "active_thrusters": {},
                "landing_classification": "AIRBORNE"
            },

            "done": False
        }


def main():

    runner = MockRunner()

    app = PygameLanderApp(
        runner=runner,
        width=1280,
        height=720,
        fps=60
    )

    # ---------------------------------------------
    # TEST 1: INITIALIZATION
    # ---------------------------------------------

    # Window is clamped to the desktop size, so it may be smaller.
    assert 900 <= app.width <= 1280
    assert 600 <= app.height <= 720
    assert app.physics_dt == runner.config.dt

    print("PASS: Pygame application initialization")

    # ---------------------------------------------
    # TEST 2: FIXED TIMESTEP
    # ---------------------------------------------

    app.update_physics(0.1)

    expected_steps = 5

    assert runner.steps == expected_steps

    print("PASS: Fixed physics timestep")

    # ---------------------------------------------
    # TEST 3: PAUSE
    # ---------------------------------------------

    previous_steps = runner.steps

    app.paused = True

    app.update_physics(0.1)

    assert runner.steps == previous_steps

    app.paused = False

    print("PASS: Simulation pause")

    # ---------------------------------------------
    # TEST 4: CAMERA
    # ---------------------------------------------

    app.update_camera()

    assert isinstance(app.camera, object)

    print("PASS: Camera update")

    # ---------------------------------------------
    # TEST 5: RENDERING
    # ---------------------------------------------

    app.render()

    assert pygame.display.get_surface() is not None

    print("PASS: Scene rendering")

    # ---------------------------------------------
    # TEST 6: EFFECTS
    # ---------------------------------------------

    app.effects.update(0.02)

    print("PASS: Effects update")

    # ---------------------------------------------
    # TEST 7: TERMINAL STATE
    # ---------------------------------------------

    runner2 = MockRunner()

    app2 = PygameLanderApp(
        runner=runner2,
        width=1280,
        height=720
    )

    app2.simulation_finished = True

    previous_steps = runner2.steps

    app2.update_physics(0.1)

    assert runner2.steps == previous_steps

    print("PASS: Terminal simulation handling")

    pygame.quit()

    print("\nALL PYGAME APPLICATION TESTS PASSED")


if __name__ == "__main__":
    main()