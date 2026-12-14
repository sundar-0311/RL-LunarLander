"""
PHASE 11 — LUNAR LANDER VISUALIZATION
Spacecraft Renderer

Renders the spacecraft using its actual physical state
and configuration.

Coordinate conventions:
    World +X = right
    World +Y = upward
    Positive theta = clockwise

The renderer is READ-ONLY.
It never modifies the spacecraft state.
"""

import math
import pygame


class SpacecraftRenderer:

    # -------------------------------------------------
    # COLORS
    # -------------------------------------------------

    BACKGROUND = (8, 12, 25)
    TERRAIN = (105, 105, 115)
    TERRAIN_LIGHT = (155, 155, 165)

    BODY = (190, 200, 215)
    BODY_DARK = (90, 105, 125)
    BODY_HIGHLIGHT = (235, 240, 250)

    WINDOW = (65, 155, 210)
    WINDOW_HIGHLIGHT = (160, 220, 255)

    ENGINE = (115, 125, 145)

    FLAME_CORE = (255, 245, 190)
    FLAME_OUTER = (255, 135, 45)

    RCS_COLOR = (100, 190, 255)

    LANDING_PAD = (70, 75, 90)

    def __init__(self):
        self.font = pygame.font.SysFont("consolas", 15)

    # -------------------------------------------------
    # BODY COORDINATE TRANSFORMATION
    # -------------------------------------------------

    @staticmethod
    def local_to_world(local_x, local_y, state):
        """
        Transform body-local coordinates into world coordinates.

        Positive theta represents clockwise rotation.
        """

        c = math.cos(state.theta)
        s = math.sin(state.theta)

        world_x = state.x + local_x * c + local_y * s
        world_y = state.y - local_x * s + local_y * c

        return world_x, world_y

    def local_to_screen(self, local_x, local_y, state, camera):
        world_x, world_y = self.local_to_world(
            local_x,
            local_y,
            state
        )

        return camera.world_to_screen(world_x, world_y)

    # -------------------------------------------------
    # POLYGON HELPER
    # -------------------------------------------------

    def draw_local_polygon(
        self,
        surface,
        points,
        state,
        camera,
        color,
        width=0
    ):
        screen_points = [
            self.local_to_screen(x, y, state, camera)
            for x, y in points
        ]

        pygame.draw.polygon(
            surface,
            color,
            screen_points,
            width
        )

    # -------------------------------------------------
    # TERRAIN
    # -------------------------------------------------

    def draw_terrain(self, surface, camera, config):
        ground_y = config.ground_height

        left = camera.screen_to_world(0, 0)[0]
        right = camera.screen_to_world(
            camera.screen_width,
            0
        )[0]

        # Sample the (stepped) terrain once per 4 screen pixels.
        top = []
        for px in range(0, camera.screen_width + 4, 4):
            wx = left + (right - left) * px / camera.screen_width
            top.append(camera.world_to_screen(wx, config.ground_at(wx)))

        bottom = camera.screen_height + 10

        pygame.draw.polygon(
            surface,
            self.TERRAIN,
            top + [(top[-1][0], bottom), (top[0][0], bottom)]
        )

        pygame.draw.lines(
            surface,
            self.TERRAIN_LIGHT,
            False,
            top,
            3
        )

        # Landing platform
        pad_left = camera.world_to_screen(-5, config.ground_at(-5))
        pad_right = camera.world_to_screen(5, config.ground_at(5))

        if config.ground_at(-5) == config.ground_at(5):
            pygame.draw.line(
                surface,
                self.LANDING_PAD,
                pad_left,
                pad_right,
                7
            )

        # Landing-zone markers
        for x in (-5, 0, 5):
            point = camera.world_to_screen(x, config.ground_at(x))

            pygame.draw.line(
                surface,
                self.TERRAIN_LIGHT,
                (point[0], point[1] - 9),
                (point[0], point[1] + 9),
                2
            )

    # -------------------------------------------------
    # SPACECRAFT BODY
    # -------------------------------------------------

    def draw_body(self, surface, state, config, camera):

        half_width = config.width / 2
        half_height = config.height / 2

        body_points = [
            (-half_width, -half_height),
            (half_width, -half_height),
            (half_width, half_height),
            (-half_width, half_height)
        ]

        self.draw_local_polygon(
            surface,
            body_points,
            state,
            camera,
            self.BODY
        )

        self.draw_local_polygon(
            surface,
            body_points,
            state,
            camera,
            self.BODY_DARK,
            width=2
        )

        # Upper body highlight
        self.draw_local_polygon(
            surface,
            [
                (-half_width, half_height),
                (half_width, half_height),
                (half_width, half_height - 0.15),
                (-half_width, half_height - 0.15)
            ],
            state,
            camera,
            self.BODY_HIGHLIGHT
        )

        # Cockpit window
        window_points = [
            (-0.48, 1.25),
            (0.48, 1.25),
            (0.38, 0.55),
            (-0.38, 0.55)
        ]

        self.draw_local_polygon(
            surface,
            window_points,
            state,
            camera,
            self.WINDOW
        )

        self.draw_local_polygon(
            surface,
            window_points,
            state,
            camera,
            self.WINDOW_HIGHLIGHT,
            width=2
        )

    # -------------------------------------------------
    # LANDING GEAR
    # -------------------------------------------------

    def draw_landing_gear(self, surface, state, config, camera):

        attach_x = config.landing_leg_attach_x
        attach_y = config.landing_leg_attach_y

        foot_x = config.landing_foot_center_x
        foot_y = config.landing_foot_center_y

        foot_width = config.landing_foot_width

        for side in (-1, 1):

            # Attachment point
            start = self.local_to_screen(
                side * attach_x,
                attach_y,
                state,
                camera
            )

            # Foot centre
            end = self.local_to_screen(
                side * foot_x,
                foot_y,
                state,
                camera
            )

            # Landing leg
            pygame.draw.line(
                surface,
                self.BODY_HIGHLIGHT,
                start,
                end,
                4
            )

            # Foot
            half = foot_width / 2

            self.draw_local_polygon(
                surface,
                [
                    (side * foot_x - half, foot_y),
                    (side * foot_x + half, foot_y),
                    (side * foot_x + half, foot_y - 0.12),
                    (side * foot_x - half, foot_y - 0.12)
                ],
                state,
                camera,
                self.BODY_DARK
            )

    # -------------------------------------------------
    # ENGINE NOZZLE
    # -------------------------------------------------

    def draw_engine(self, surface, state, config, camera):

        mount_x = config.engine_mount_x
        mount_y = config.engine_mount_y

        nozzle_points = [
            (mount_x - 0.22, mount_y),
            (mount_x + 0.22, mount_y),
            (mount_x + 0.13, mount_y - 0.45),
            (mount_x - 0.13, mount_y - 0.45)
        ]

        self.draw_local_polygon(
            surface,
            nozzle_points,
            state,
            camera,
            self.ENGINE
        )

        self.draw_local_polygon(
            surface,
            nozzle_points,
            state,
            camera,
            self.BODY_HIGHLIGHT,
            width=2
        )

    # -------------------------------------------------
    # ENGINE PLUME
    # -------------------------------------------------

    def draw_engine_plume(
        self,
        surface,
        state,
        config,
        camera,
        throttle,
        gimbal_angle
    ):

        throttle = max(0.0, min(1.0, throttle))

        if throttle <= 0.01:
            return

        mount_x = config.engine_mount_x
        mount_y = config.engine_mount_y

        plume_length = 1.0 + 4.0 * throttle
        plume_width = 0.12 + 0.28 * throttle

        # Engine exhaust travels opposite to thrust.
        angle = gimbal_angle

        direction_x = -math.sin(angle)
        direction_y = -math.cos(angle)

        perpendicular_x = math.cos(angle)
        perpendicular_y = -math.sin(angle)

        base_left = (
            mount_x - perpendicular_x * plume_width,
            mount_y - perpendicular_y * plume_width
        )

        base_right = (
            mount_x + perpendicular_x * plume_width,
            mount_y + perpendicular_y * plume_width
        )

        tip = (
            mount_x + direction_x * plume_length,
            mount_y + direction_y * plume_length
        )

        self.draw_local_polygon(
            surface,
            [
                base_left,
                base_right,
                tip
            ],
            state,
            camera,
            self.FLAME_OUTER
        )

        # Inner flame
        inner_length = plume_length * 0.72
        inner_width = plume_width * 0.45

        inner_left = (
            mount_x - perpendicular_x * inner_width,
            mount_y - perpendicular_y * inner_width
        )

        inner_right = (
            mount_x + perpendicular_x * inner_width,
            mount_y + perpendicular_y * inner_width
        )

        inner_tip = (
            mount_x + direction_x * inner_length,
            mount_y + direction_y * inner_length
        )

        self.draw_local_polygon(
            surface,
            [
                inner_left,
                inner_right,
                inner_tip
            ],
            state,
            camera,
            self.FLAME_CORE
        )

    # -------------------------------------------------
    # RCS VISUAL EFFECTS
    # -------------------------------------------------

    def draw_rcs(
        self,
        surface,
        state,
        config,
        camera,
        active_thrusters=None
    ):

        if not active_thrusters:
            return

        # The physical thruster names are not assumed here.
        # This is a visual activity indicator, not a
        # reconstruction of individual thruster forces.

        active_count = sum(
            bool(value)
            for value in active_thrusters.values()
        )

        if active_count == 0:
            return

        locations = [
            (-config.width / 2, config.height / 2),
            (config.width / 2, config.height / 2),
            (-config.width / 2, -config.height / 2),
            (config.width / 2, -config.height / 2)
        ]

        for index in range(min(active_count, len(locations))):

            x, y = locations[index]

            point = self.local_to_screen(
                x,
                y,
                state,
                camera
            )

            pygame.draw.circle(
                surface,
                self.RCS_COLOR,
                point,
                5
            )

    # -------------------------------------------------
    # COMPLETE SPACECRAFT
    # -------------------------------------------------

    def draw_spacecraft(
        self,
        surface,
        state,
        config,
        camera,
        throttle=0.0,
        gimbal_angle=0.0,
        active_thrusters=None
    ):

        self.draw_engine_plume(
            surface,
            state,
            config,
            camera,
            throttle,
            gimbal_angle
        )

        self.draw_landing_gear(
            surface,
            state,
            config,
            camera
        )

        self.draw_engine(
            surface,
            state,
            config,
            camera
        )

        self.draw_body(
            surface,
            state,
            config,
            camera
        )

        self.draw_rcs(
            surface,
            state,
            config,
            camera,
            active_thrusters
        )

    # -------------------------------------------------
    # COMPLETE SCENE
    # -------------------------------------------------

    def draw(
        self,
        surface,
        state,
        config,
        camera,
        throttle=0.0,
        gimbal_angle=0.0,
        active_thrusters=None
    ):

        surface.fill(self.BACKGROUND)

        self.draw_terrain(
            surface,
            camera,
            config
        )

        self.draw_spacecraft(
            surface,
            state,
            config,
            camera,
            throttle,
            gimbal_angle,
            active_thrusters
        )