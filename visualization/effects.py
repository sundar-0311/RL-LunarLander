"""
PHASE 11 — LUNAR LANDER VISUALIZATION
Visual Effects and Particle System

Effects:
    1. Engine exhaust
    2. RCS exhaust
    3. Lunar touchdown dust
    4. Crash explosion

IMPORTANT:
    This module is purely visual.
    It never modifies spacecraft physics state.
"""

import math
import random
import pygame


class Particle:
    """Individual visual particle."""

    def __init__(
        self,
        x,
        y,
        vx,
        vy,
        lifetime,
        color,
        radius=3
    ):
        self.x = float(x)
        self.y = float(y)

        self.vx = float(vx)
        self.vy = float(vy)

        self.lifetime = float(lifetime)
        self.max_lifetime = float(lifetime)

        self.color = color
        self.radius = radius

        self.alive = True

    def update(self, dt):
        """Advance particle animation."""

        if not self.alive:
            return

        self.x += self.vx * dt
        self.y += self.vy * dt

        self.lifetime -= dt

        if self.lifetime <= 0:
            self.alive = False

    def get_alpha(self):
        """Calculate particle opacity."""

        if self.max_lifetime <= 0:
            return 0

        ratio = max(
            0.0,
            min(1.0, self.lifetime / self.max_lifetime)
        )

        return int(255 * ratio)


class VisualEffects:

    # -------------------------------------------------
    # COLORS
    # -------------------------------------------------

    ENGINE_COLORS = [
        (255, 245, 190),
        (255, 180, 70),
        (255, 105, 35)
    ]

    RCS_COLORS = [
        (180, 225, 255),
        (90, 175, 255)
    ]

    DUST_COLORS = [
        (155, 150, 140),
        (190, 185, 175),
        (120, 115, 110)
    ]

    EXPLOSION_COLORS = [
        (255, 245, 160),
        (255, 145, 50),
        (235, 65, 35),
        (110, 105, 100)
    ]

    def __init__(self, seed=None):

        self.particles = []

        self.random = random.Random(seed)

        self.explosion_triggered = False
        self.touchdown_triggered = False

    # -------------------------------------------------
    # PARTICLE CREATION
    # -------------------------------------------------

    def add_particle(
        self,
        x,
        y,
        vx,
        vy,
        lifetime,
        color,
        radius=3
    ):

        self.particles.append(
            Particle(
                x=x,
                y=y,
                vx=vx,
                vy=vy,
                lifetime=lifetime,
                color=color,
                radius=radius
            )
        )

    # -------------------------------------------------
    # ENGINE EXHAUST
    # -------------------------------------------------

    def emit_engine_exhaust(
        self,
        state,
        config,
        throttle,
        gimbal_angle,
        dt
    ):

        throttle = max(
            0.0,
            min(1.0, throttle)
        )

        if throttle <= 0.01:
            return

        emission_count = max(
            1,
            int(35 * throttle * dt)
        )

        c = math.cos(state.theta)
        s = math.sin(state.theta)

        angle = state.theta + gimbal_angle

        # Engine mount in world coordinates.
        mount_x = (
            state.x
            + config.engine_mount_x * c
            + config.engine_mount_y * s
        )

        mount_y = (
            state.y
            - config.engine_mount_x * s
            + config.engine_mount_y * c
        )

        # Exhaust direction.
        exhaust_x = -math.sin(angle)
        exhaust_y = -math.cos(angle)

        for _ in range(emission_count):

            speed = self.random.uniform(5.0, 12.0)

            spread = self.random.uniform(
                -0.12,
                0.12
            )

            velocity_x = (
                exhaust_x * speed
                + spread
            )

            velocity_y = (
                exhaust_y * speed
                + spread
            )

            color = self.random.choice(
                self.ENGINE_COLORS
            )

            self.add_particle(
                mount_x,
                mount_y,
                velocity_x,
                velocity_y,
                self.random.uniform(0.15, 0.45),
                color,
                self.random.randint(2, 4)
            )

    # -------------------------------------------------
    # RCS EXHAUST
    # -------------------------------------------------

    def emit_rcs_exhaust(
        self,
        state,
        config,
        active_thrusters,
        dt
    ):

        if not active_thrusters:
            return

        c = math.cos(state.theta)
        s = math.sin(state.theta)

        # Each key is treated as a visual indicator.
        # This does not assume physical thruster locations.
        active_count = sum(
            bool(value)
            for value in active_thrusters.values()
        )

        if active_count == 0:
            return

        emission_count = max(
            1,
            int(20 * active_count * dt)
        )

        # Generic visual plume origins near the body.
        locations = [
            (-config.width / 2, 0.0),
            (config.width / 2, 0.0),
            (0.0, config.height / 2),
            (0.0, -config.height / 2)
        ]

        for index in range(
            min(active_count, len(locations))
        ):

            local_x, local_y = locations[index]

            world_x = (
                state.x
                + local_x * c
                + local_y * s
            )

            world_y = (
                state.y
                - local_x * s
                + local_y * c
            )

            for _ in range(emission_count):

                angle = self.random.uniform(
                    0,
                    2 * math.pi
                )

                speed = self.random.uniform(
                    3.0,
                    7.0
                )

                self.add_particle(
                    world_x,
                    world_y,
                    math.cos(angle) * speed,
                    math.sin(angle) * speed,
                    self.random.uniform(0.08, 0.20),
                    self.random.choice(self.RCS_COLORS),
                    2
                )

    # -------------------------------------------------
    # TOUCHDOWN DUST
    # -------------------------------------------------

    def trigger_touchdown(
        self,
        state,
        config,
        contact_data=None
    ):

        if self.touchdown_triggered:
            return

        self.touchdown_triggered = True

        c = math.cos(state.theta)
        s = math.sin(state.theta)

        foot_y = config.landing_foot_center_y

        foot_x = config.landing_foot_center_x

        contact_positions = [
            -foot_x,
            foot_x
        ]

        if isinstance(contact_data, dict):
            if contact_data.get("left_contact"):
                contact_positions = [-foot_x]

            elif contact_data.get("right_contact"):
                contact_positions = [foot_x]

        for local_x in contact_positions:

            world_x = (
                state.x
                + local_x * c
                + foot_y * s
            )

            world_y = (
                state.y
                - local_x * s
                + foot_y * c
            )

            for _ in range(45):

                angle = self.random.uniform(
                    math.radians(15),
                    math.radians(165)
                )

                speed = self.random.uniform(
                    1.0,
                    5.0
                )

                self.add_particle(
                    world_x,
                    world_y,
                    math.cos(angle) * speed,
                    math.sin(angle) * speed,
                    self.random.uniform(0.4, 1.2),
                    self.random.choice(self.DUST_COLORS),
                    self.random.randint(2, 5)
                )

    # -------------------------------------------------
    # CRASH EXPLOSION
    # -------------------------------------------------

    def trigger_explosion(self, state):

        if self.explosion_triggered:
            return

        self.explosion_triggered = True

        for _ in range(180):

            angle = self.random.uniform(
                0,
                2 * math.pi
            )

            speed = self.random.uniform(
                2.0,
                12.0
            )

            self.add_particle(
                state.x,
                state.y,
                math.cos(angle) * speed,
                math.sin(angle) * speed,
                self.random.uniform(0.4, 1.5),
                self.random.choice(
                    self.EXPLOSION_COLORS
                ),
                self.random.randint(2, 6)
            )

    # -------------------------------------------------
    # UPDATE
    # -------------------------------------------------

    def update(self, dt):

        dt = max(0.0, min(float(dt), 0.1))

        for particle in self.particles:
            particle.update(dt)

        self.particles = [
            particle
            for particle in self.particles
            if particle.alive
        ]

    # -------------------------------------------------
    # RENDER
    # -------------------------------------------------

    def draw(self, surface, camera):

        for particle in self.particles:

            screen_x, screen_y = camera.world_to_screen(
                particle.x,
                particle.y
            )

            if not camera.is_visible(
                particle.x,
                particle.y,
                margin=20
            ):
                continue

            radius = max(
                1,
                int(
                    particle.radius
                    * camera.pixels_per_meter
                    / 5
                )
            )

            # Surface allows alpha transparency.
            diameter = radius * 2

            particle_surface = pygame.Surface(
                (diameter, diameter),
                pygame.SRCALPHA
            )

            pygame.draw.circle(
                particle_surface,
                (*particle.color, particle.get_alpha()),
                (radius, radius),
                radius
            )

            surface.blit(
                particle_surface,
                (
                    screen_x - radius,
                    screen_y - radius
                )
            )

    # -------------------------------------------------
    # RESET
    # -------------------------------------------------

    def reset(self):

        self.particles.clear()

        self.explosion_triggered = False
        self.touchdown_triggered = False