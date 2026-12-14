import os

os.environ["SDL_VIDEODRIVER"] = "dummy"

import pygame

from spacecraft.state import SpacecraftState
from spacecraft.configuration import SpacecraftConfig
from visualization.camera import Camera
from visualization.effects import VisualEffects, Particle


def main():

    pygame.init()

    config = SpacecraftConfig()

    state = SpacecraftState(
        x=0,
        y=30,
        vx=0,
        vy=-2,
        theta=0.0,
        omega=0.0,
        fuel=150
    )

    camera = Camera(
        screen_width=1280,
        screen_height=720,
        pixels_per_meter=10,
        x=0,
        y=20
    )

    surface = pygame.Surface((1280, 720))

    effects = VisualEffects(seed=42)

    # =============================================
    # TEST 1: PARTICLE LIFECYCLE
    # =============================================

    particle = Particle(
        x=0,
        y=0,
        vx=1,
        vy=1,
        lifetime=1,
        color=(255, 255, 255)
    )

    particle.update(0.5)

    assert particle.alive
    assert abs(particle.x - 0.5) < 1e-9

    particle.update(0.6)

    assert not particle.alive

    print("PASS: Particle lifecycle")

    # =============================================
    # TEST 2: ENGINE EXHAUST
    # =============================================

    effects.emit_engine_exhaust(
        state,
        config,
        throttle=1.0,
        gimbal_angle=0.0,
        dt=0.1
    )

    assert len(effects.particles) > 0

    print("PASS: Engine exhaust generation")

    effects.reset()

    # =============================================
    # TEST 3: RCS EXHAUST
    # =============================================

    effects.emit_rcs_exhaust(
        state,
        config,
        {
            "left": True,
            "right": False,
            "front": True,
            "rear": False
        },
        dt=0.1
    )

    assert len(effects.particles) > 0

    print("PASS: RCS exhaust generation")

    effects.reset()

    # =============================================
    # TEST 4: TOUCHDOWN DUST
    # =============================================

    effects.trigger_touchdown(
        state,
        config
    )

    initial_count = len(effects.particles)

    assert initial_count > 0

    effects.trigger_touchdown(
        state,
        config
    )

    assert len(effects.particles) == initial_count

    print("PASS: Touchdown dust generation")

    effects.reset()

    # =============================================
    # TEST 5: CRASH EXPLOSION
    # =============================================

    effects.trigger_explosion(state)

    initial_count = len(effects.particles)

    assert initial_count == 180

    effects.trigger_explosion(state)

    assert len(effects.particles) == initial_count

    print("PASS: Crash explosion generation")

    # =============================================
    # TEST 6: PARTICLE UPDATE
    # =============================================

    effects.update(0.1)

    assert len(effects.particles) > 0

    print("PASS: Particle system update")

    # =============================================
    # TEST 7: PARTICLE RENDERING
    # =============================================

    effects.draw(
        surface,
        camera
    )

    pixels = pygame.surfarray.array3d(surface)

    assert pixels.any()

    print("PASS: Particle rendering")

    # =============================================
    # TEST 8: RESET
    # =============================================

    effects.reset()

    assert len(effects.particles) == 0
    assert not effects.explosion_triggered
    assert not effects.touchdown_triggered

    print("PASS: Effects reset")

    pygame.quit()

    print("\nALL EFFECTS TESTS PASSED")


if __name__ == "__main__":
    main()