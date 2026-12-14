"""
PHASE 11 — LUNAR LANDER VISUALIZATION
Camera System

Responsibilities:
    1. Track spacecraft position.
    2. Convert world coordinates to screen coordinates.
    3. Convert screen coordinates back to world coordinates.
    4. Support smooth camera movement.
    5. Support dynamic zoom.
"""

from dataclasses import dataclass


@dataclass
class Camera:
    # Screen dimensions
    screen_width: int = 1280
    screen_height: int = 720

    # Initial scale: pixels per metre
    pixels_per_meter: float = 5.0

    # Camera position in world coordinates
    x: float = 0.0
    y: float = 50.0

    # Camera movement smoothing
    follow_smoothing: float = 0.08

    # Zoom limits
    min_zoom: float = 2.0
    max_zoom: float = 30.0

    def __post_init__(self):
        if self.screen_width <= 0 or self.screen_height <= 0:
            raise ValueError("Screen dimensions must be positive.")

        if self.pixels_per_meter <= 0:
            raise ValueError("Camera scale must be positive.")

        if not 0.0 < self.follow_smoothing <= 1.0:
            raise ValueError("Follow smoothing must be in (0, 1].")

        if self.min_zoom <= 0 or self.max_zoom < self.min_zoom:
            raise ValueError("Invalid zoom limits.")

    # -------------------------------------------------
    # CAMERA FOLLOW
    # -------------------------------------------------

    def follow(self, target_x, target_y, immediate=False):
        """
        Move camera towards the spacecraft.

        immediate=True:
            Camera instantly moves to target.

        immediate=False:
            Camera smoothly follows target.
        """

        if immediate:
            self.x = target_x
            self.y = target_y
            return

        alpha = self.follow_smoothing

        self.x += (target_x - self.x) * alpha
        self.y += (target_y - self.y) * alpha

    # -------------------------------------------------
    # WORLD TO SCREEN
    # -------------------------------------------------

    def world_to_screen(self, world_x, world_y):
        """
        Convert physics coordinates (metres)
        into screen coordinates (pixels).

        Physics:
            +X = right
            +Y = upward

        Screen:
            +X = right
            +Y = downward
        """

        screen_x = (
            (world_x - self.x) * self.pixels_per_meter
            + self.screen_width / 2
        )

        screen_y = (
            -(world_y - self.y) * self.pixels_per_meter
            + self.screen_height / 2
        )

        return round(screen_x), round(screen_y)

    # -------------------------------------------------
    # SCREEN TO WORLD
    # -------------------------------------------------

    def screen_to_world(self, screen_x, screen_y):
        """
        Convert screen coordinates back
        into physics world coordinates.
        """

        world_x = (
            (screen_x - self.screen_width / 2)
            / self.pixels_per_meter
            + self.x
        )

        world_y = (
            -(screen_y - self.screen_height / 2)
            / self.pixels_per_meter
            + self.y
        )

        return world_x, world_y

    # -------------------------------------------------
    # ZOOM
    # -------------------------------------------------

    def set_zoom(self, zoom):
        """
        Set camera zoom directly.
        """

        self.pixels_per_meter = max(
            self.min_zoom,
            min(self.max_zoom, zoom)
        )

    def zoom_in(self, amount=1.0):
        self.set_zoom(self.pixels_per_meter + amount)

    def zoom_out(self, amount=1.0):
        self.set_zoom(self.pixels_per_meter - amount)

    # -------------------------------------------------
    # CAMERA RESET
    # -------------------------------------------------

    def reset(self, x=0.0, y=50.0, zoom=5.0):
        """
        Reset camera position and zoom.
        """

        self.x = x
        self.y = y
        self.set_zoom(zoom)

    # -------------------------------------------------
    # VIEWPORT CHECK
    # -------------------------------------------------

    def is_visible(self, world_x, world_y, margin=50):
        """
        Check whether a world position is
        inside the visible screen region.
        """

        screen_x, screen_y = self.world_to_screen(
            world_x,
            world_y
        )

        return (
            -margin <= screen_x <= self.screen_width + margin
            and
            -margin <= screen_y <= self.screen_height + margin
        )