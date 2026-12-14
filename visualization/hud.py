"""Compact, clipped flight telemetry panel for Phase 11 Pygame UI."""

import math
import pygame


class FlightHUD:
    """Draw a self-contained telemetry card that never spills off-screen."""

    BG = (11, 20, 36)
    BORDER = (66, 91, 125)
    TEXT = (205, 218, 235)
    MUTED = (130, 151, 178)
    BLUE = (69, 169, 245)
    GREEN = (72, 220, 151)
    AMBER = (255, 196, 86)
    RED = (255, 105, 105)

    def __init__(self, width, height, panel_width=340, margin=18):
        self.width = int(width)
        self.height = int(height)
        self.margin = int(margin)
        self.panel_width = min(int(panel_width), self.width - 2 * self.margin)
        self.panel_x = self.width - self.panel_width - self.margin
        self.panel_y = self.margin
        self.panel_height = min(660, self.height - 2 * self.margin - 42)

        self.font_title = pygame.font.SysFont("consolas", 20, bold=True)
        self.font_section = pygame.font.SysFont("consolas", 15, bold=True)
        self.font_label = pygame.font.SysFont("consolas", 13)
        self.font_value = pygame.font.SysFont("consolas", 13, bold=True)
        self.font_small = pygame.font.SysFont("consolas", 11)

    @staticmethod
    def _number(data, key, default=0.0):
        try:
            value = float(data.get(key, default))
            return value if math.isfinite(value) else default
        except (TypeError, ValueError):
            return default

    def _text(self, surface, text, x, y, font, color):
        image = font.render(str(text), True, color)
        surface.blit(image, (x, y))
        return image.get_width()

    def _section(self, surface, title, y):
        self._text(surface, title, self.panel_x + 16, y,
                   self.font_section, self.BLUE)
        pygame.draw.line(
            surface, self.BORDER,
            (self.panel_x + 16, y + 22),
            (self.panel_x + self.panel_width - 16, y + 22), 1
        )
        return y + 29

    def _row(self, surface, label, value, y, color=None):
        x = self.panel_x + 16
        self._text(surface, label, x, y, self.font_label, self.MUTED)
        value_image = self.font_value.render(str(value), True, color or self.TEXT)
        surface.blit(value_image, (self.panel_x + self.panel_width - 16 - value_image.get_width(), y))
        return y + 21

    def _bar(self, surface, label, value, maximum, y, color):
        x = self.panel_x + 16
        right = self.panel_x + self.panel_width - 16
        self._text(surface, label, x, y, self.font_label, self.MUTED)
        pct = 0.0 if maximum <= 0 else max(0.0, min(1.0, value / maximum))
        value_text = f"{pct * 100:5.1f}%"
        value_image = self.font_value.render(value_text, True, self.TEXT)
        surface.blit(value_image, (right - value_image.get_width(), y))
        y += 17
        pygame.draw.rect(surface, (42, 56, 77), (x, y, right - x, 9), border_radius=4)
        if pct > 0:
            pygame.draw.rect(surface, color, (x, y, max(4, int((right - x) * pct)), 9), border_radius=4)
        return y + 17

    def draw(self, surface, state, config, telemetry=None):
        telemetry = telemetry or {}
        x, y = self.panel_x, self.panel_y
        w, h = self.panel_width, self.panel_height

        # Clip all panel drawing to its card; this is a final safety net.
        old_clip = surface.get_clip()
        card = pygame.Rect(x, y, w, h)
        surface.set_clip(card)
        pygame.draw.rect(surface, self.BG, card, border_radius=12)
        pygame.draw.rect(surface, self.BORDER, card, width=2, border_radius=12)

        y += 13
        self._text(surface, "LUNAR LANDER", x + 16, y, self.font_title, self.TEXT)
        y += 26
        self._text(surface, "FLIGHT TELEMETRY", x + 16, y, self.font_small, self.MUTED)
        y += 24

        classification = telemetry.get("landing_classification", "AIRBORNE") or "AIRBORNE"
        terminal = classification in {"SAFE_LANDING", "UNSTABLE_CONTACT", "CRASHED", "TIPPED_OVER"}
        status_color = self.GREEN if classification == "SAFE_LANDING" else self.RED if classification in ("CRASHED", "TIPPED_OVER") else self.AMBER if terminal else self.BLUE
        y = self._section(surface, "FLIGHT STATUS", y)
        y = self._row(surface, "MISSION TIME", f"{state.time:7.2f} s", y)
        y = self._row(surface, "FLIGHT PHASE", "TERMINAL" if terminal else ("LOW ALTITUDE" if state.y < 25 else "HIGH ALTITUDE"), y)
        y = self._row(surface, "LANDING STATUS", classification, y, status_color)
        if classification == "SETTLING":
            y = self._row(surface, "SETTLE TIMER",
                          f"{self._number(telemetry, 'settle_elapsed'):4.2f} / "
                          f"{self._number(telemetry, 'settle_required'):4.2f} s", y, self.AMBER)
        for reason in telemetry.get("crash_reasons") or []:
            y = self._row(surface, "CAUSE", reason.replace("EXCESSIVE_", "")[:24], y, self.RED)

        y += 2
        y = self._section(surface, "POSITION", y)
        altitude = max(0.0, state.y - config.ground_height)
        y = self._row(surface, "ALTITUDE", f"{altitude:7.2f} m", y)
        y = self._row(surface, "HORIZONTAL X", f"{state.x:7.2f} m", y)
        y = self._row(surface, "TARGET ERROR", f"{abs(state.x):7.2f} m", y)

        y += 2
        y = self._section(surface, "VELOCITY", y)
        speed = math.hypot(state.vx, state.vy)
        y = self._row(surface, "VERTICAL SPEED", f"{state.vy:7.3f} m/s", y, self.AMBER if abs(state.vy) > 1 else self.GREEN)
        y = self._row(surface, "HORIZONTAL SPEED", f"{state.vx:7.3f} m/s", y)
        y = self._row(surface, "TOTAL SPEED", f"{speed:7.3f} m/s", y)

        y += 2
        y = self._section(surface, "ATTITUDE", y)
        y = self._row(surface, "ANGLE", f"{math.degrees(state.theta):7.3f} deg", y)
        y = self._row(surface, "ANGULAR RATE", f"{math.degrees(state.omega):7.3f} deg/s", y)
        tilt = abs(math.degrees(state.theta))
        tip = self._number(telemetry, "tip_angle_degrees", 30.0)
        y = self._row(surface, "TILT / TIP LIMIT", f"{tilt:5.1f} / {tip:4.1f} deg", y,
                      self.RED if tilt >= 0.8 * tip else self.AMBER if tilt > 5.0 else self.GREEN)
        if config.terrain_slopes:
            # Landing limits are measured against the ground, not the vertical.
            slope = math.degrees(math.atan(config.ground_slope_at(state.x)))
            rel = abs(math.degrees(state.theta - config.ground_tilt_at(state.x)))
            y = self._row(surface, "SLOPE / TILT VS GROUND", f"{slope:5.1f} / {rel:4.1f} deg", y,
                          self.AMBER if rel > 5.0 else self.GREEN)

        y += 2
        y = self._section(surface, "PROPULSION", y)
        fuel = max(0.0, state.fuel)
        y = self._row(surface, "REMAINING FUEL", f"{fuel:7.2f} kg", y)
        y = self._bar(surface, "FUEL", fuel, config.initial_fuel, y, self.GREEN if fuel > 30 else self.RED)
        throttle = max(0.0, min(1.0, self._number(telemetry, "throttle")))
        y = self._bar(surface, "ENGINE THROTTLE", throttle, 1.0, y, self.BLUE)
        gimbal = math.degrees(self._number(telemetry, "gimbal_angle"))
        y = self._row(surface, "GIMBAL ANGLE", f"{gimbal:7.3f} deg", y)

        # RCS summary is deliberately compact so the entire card fits.
        if y + 80 < self.panel_y + self.panel_height:
            y += 2
            y = self._section(surface, "REACTION CONTROL", y)
            rcs = self._number(telemetry, "rcs_torque")
            active = telemetry.get("active_thrusters", {}) or {}
            active_count = sum(bool(v) for v in active.values()) if isinstance(active, dict) else 0
            y = self._row(surface, "RCS TORQUE", f"{rcs:7.2f} N.m", y)
            self._row(surface, "ACTIVE THRUSTERS", str(active_count), y)

        surface.set_clip(old_clip)
