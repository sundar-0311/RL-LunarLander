"""Smoke and layout tests for the polished Phase 11 Pygame interface."""

import os
os.environ["SDL_VIDEODRIVER"] = "dummy"
os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"

import pygame
from simulation.phase_10_10_runner import Phase1010Runner
from visualization.pygame_app import PygameLanderApp


def main():
    runner = Phase1010Runner()
    app = PygameLanderApp(runner, width=1440, height=810, fps=60)
    try:
        assert app.hud.panel_x >= 0
        assert app.hud.panel_x + app.hud.panel_width <= app.width
        assert app.hud.panel_y + app.hud.panel_height <= app.height
        print("PASS: HUD panel stays within the window")

        start = runner.steps
        app.update_physics(runner.config.dt * 2)
        assert runner.steps == start + 2
        print("PASS: Fixed-step physics integration")

        before = runner.steps
        app.paused = True
        app.update_physics(runner.config.dt * 4)
        assert runner.steps == before
        app.paused = False
        print("PASS: Pause freezes physics")

        app.update_camera()
        app.render()
        assert pygame.display.get_surface() is not None
        print("PASS: Full scene, landing zone, effects and compact HUD render")

        # Run HUD with terminal-style telemetry to check status rendering.
        app.telemetry = {
            "landing_classification": "SAFE_LANDING",
            "throttle": 0.0,
            "gimbal_angle": 0.0,
            "rcs_torque": 0.0,
            "active_thrusters": {},
        }
        app.render()
        print("PASS: Terminal telemetry renders")
    finally:
        app.close()

    print("\nALL PHASE 11 POLISH TESTS PASSED")


if __name__ == "__main__":
    main()
