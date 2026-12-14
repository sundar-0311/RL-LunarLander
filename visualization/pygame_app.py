"""
PHASE 11 — POLISHED LIVE PYGAME LUNAR LANDER

The Phase 10.10 runner remains the sole owner of simulation physics.
This application only advances its fixed timestep and renders the result.
"""

import math
import pygame

from visualization.camera import Camera
from visualization.renderer import SpacecraftRenderer
from visualization.hud import FlightHUD
from visualization.effects import VisualEffects


class PygameLanderApp:
    WIDTH, HEIGHT, FPS = 1440, 810, 60

    def __init__(self, runner, width=WIDTH, height=HEIGHT, fps=FPS,
                 title="Lunar Lander | Live Closed-Loop Simulation",
                 auto_zoom=True, runner_factory=None):
        for attr in ("state", "config", "step"):
            if not hasattr(runner, attr):
                raise TypeError(f"Runner is missing required attribute: {attr}")
        if width < 900 or height < 600 or fps <= 0:
            raise ValueError("Use a window of at least 900x600 and positive FPS.")

        self.runner = runner
        self.runner_factory = runner_factory  # N key starts a fresh run from it
        self.width, self.height, self.target_fps = int(width), int(height), int(fps)
        self.physics_dt = float(runner.config.dt)
        if self.physics_dt <= 0:
            raise ValueError("Physics timestep must be positive.")

        pygame.init()
        # Never open larger than the desktop (HUD sits at the right edge).
        desktop_w, desktop_h = pygame.display.get_desktop_sizes()[0]
        self.width = max(900, min(self.width, desktop_w - 80))
        self.height = max(600, min(self.height, desktop_h - 120))
        pygame.display.set_caption(title)
        self.screen = pygame.display.set_mode((self.width, self.height), pygame.RESIZABLE)
        self.clock = pygame.time.Clock()

        self.camera = Camera(
            screen_width=self.width, screen_height=self.height,
            pixels_per_meter=5.0, x=runner.state.x, y=runner.state.y - 15.0,
            follow_smoothing=0.08,
        )
        self.renderer = SpacecraftRenderer()
        self.hud = FlightHUD(self.width, self.height)
        self.effects = VisualEffects()

        self.running = False
        self.paused = False
        self.simulation_finished = bool(getattr(runner, "done", False))
        self.accumulator = 0.0
        self.max_physics_steps_per_frame = 10
        self.telemetry = dict(getattr(runner, "last_telemetry", {}) or {})
        self.physics_steps = int(getattr(runner, "steps", 0))
        self.auto_zoom = bool(auto_zoom)
        self.terminal_effect_triggered = False
        self.last_classification = self.telemetry.get("landing_classification", "AIRBORNE")

        self.font = pygame.font.SysFont("consolas", 20, bold=True)
        self.small_font = pygame.font.SysFont("consolas", 14)
        self.tiny_font = pygame.font.SysFont("consolas", 12)
        self.stars = self._make_stars(110)

    def _make_stars(self, count):
        # Deterministic decorative background points; no simulation randomness.
        import random
        rng = random.Random(11)
        return [(rng.randrange(self.width), rng.randrange(self.height),
                 rng.choice((1, 1, 1, 2)), rng.uniform(0.25, 0.8))
                for _ in range(count)]

    def _resize(self, width, height):
        self.width, self.height = max(900, width), max(600, height)
        self.screen = pygame.display.set_mode((self.width, self.height), pygame.RESIZABLE)
        self.camera.screen_width = self.width
        self.camera.screen_height = self.height
        self.hud = FlightHUD(self.width, self.height)
        self.stars = self._make_stars(110)

    def handle_events(self):
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
            elif event.type == pygame.VIDEORESIZE:
                self._resize(event.w, event.h)
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    self.running = False
                elif event.key == pygame.K_SPACE:
                    self.paused = not self.paused
                    self.accumulator = 0.0
                elif event.key in (pygame.K_EQUALS, pygame.K_PLUS, pygame.K_KP_PLUS):
                    self.auto_zoom = False
                    self.camera.zoom_in(1.2)
                elif event.key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                    self.auto_zoom = False
                    self.camera.zoom_out(1.2)
                elif event.key == pygame.K_n and self.runner_factory is not None:
                    self.restart()
                elif event.key == pygame.K_r:
                    self.camera.reset(x=self.runner.state.x,
                                      y=self.runner.state.y - 15.0, zoom=6.0)
                    self.auto_zoom = True
                elif event.key == pygame.K_z:
                    self.auto_zoom = not self.auto_zoom

    def restart(self):
        """Replace the runner with a fresh one and reset all per-run display state."""
        self.runner = self.runner_factory()
        self.simulation_finished = False
        self.accumulator = 0.0
        self.telemetry = dict(getattr(self.runner, "last_telemetry", {}) or {})
        self.physics_steps = 0
        self.terminal_effect_triggered = False
        self.last_classification = "AIRBORNE"
        self.effects = VisualEffects()
        self.camera.reset(x=self.runner.state.x, y=self.runner.state.y - 15.0, zoom=6.0)
        self.auto_zoom = True

    def _emit_effects(self, state, telemetry):
        throttle = float(telemetry.get("throttle", 0.0) or 0.0)
        gimbal = float(telemetry.get("gimbal_angle", 0.0) or 0.0)
        active = telemetry.get("active_thrusters", {}) or {}
        self.effects.emit_engine_exhaust(
            state=state, config=self.runner.config, throttle=throttle,
            gimbal_angle=gimbal, dt=self.physics_dt)
        self.effects.emit_rcs_exhaust(
            state=state, config=self.runner.config,
            active_thrusters=active, dt=self.physics_dt)

        classification = telemetry.get("landing_classification", "AIRBORNE")
        terminal = {"SAFE_LANDING", "UNSTABLE_CONTACT", "CRASHED", "TIPPED_OVER"}
        if classification in terminal and self.last_classification not in terminal:
            if classification in ("CRASHED", "TIPPED_OVER"):
                self.effects.trigger_explosion(state)
            else:
                self.effects.trigger_touchdown(
                    state, self.runner.config, telemetry.get("contact", {}) or {})
            self.terminal_effect_triggered = True
        self.last_classification = classification

    def advance_one_step(self):
        if self.simulation_finished:
            return
        result = self.runner.step()
        if not isinstance(result, dict) or "state" not in result:
            raise TypeError("runner.step() must return {'state': ..., 'telemetry': ..., 'done': ...}")
        self.telemetry = result.get("telemetry", {}) or {}
        if not isinstance(self.telemetry, dict):
            raise TypeError("Runner telemetry must be a dictionary.")
        self.physics_steps += 1
        self._emit_effects(result["state"], self.telemetry)
        self.simulation_finished = bool(result.get("done", getattr(self.runner, "done", False)))
        if self.simulation_finished:
            self.accumulator = 0.0

    def update_physics(self, frame_dt):
        if self.paused or self.simulation_finished:
            return
        self.accumulator += min(max(float(frame_dt), 0.0), 0.25)
        count = 0
        while (self.accumulator >= self.physics_dt - 1e-12
               and count < self.max_physics_steps_per_frame
               and not self.simulation_finished):
            self.advance_one_step()
            self.accumulator = max(0.0, self.accumulator - self.physics_dt)
            count += 1
        if count == self.max_physics_steps_per_frame:
            self.accumulator = min(self.accumulator, self.physics_dt)

    def update_camera(self):
        state = self.runner.state
        self.camera.follow(target_x=state.x, target_y=state.y - 4.5)
        if self.auto_zoom:
            altitude = max(0.0, state.y - self.runner.config.ground_height)
            # 6 px/m in high-altitude view, up to 25 px/m close to the surface.
            target = 6.0 + 19.0 * math.exp(-altitude / 16.0)
            target = max(5.0, min(25.0, target))
            self.camera.pixels_per_meter += (
                target - self.camera.pixels_per_meter) * 0.045

    def _draw_background_details(self):
        # Renderer clears the frame; overlay a subtle sparse starfield only in sky.
        for sx, sy, radius, brightness in self.stars:
            color = int(85 + 110 * brightness)
            pygame.draw.circle(self.screen, (color, color + 5, min(255, color + 18)),
                               (sx, sy), radius)

    def _draw_landing_pad(self):
        """Draw a clear, scale-aware landing target at world x=0, ground y."""
        config = self.runner.config
        ground = config.ground_at(0.0)
        left = self.camera.world_to_screen(-3.5, config.ground_at(-3.5))
        right = self.camera.world_to_screen(3.5, config.ground_at(3.5))
        center = self.camera.world_to_screen(0.0, ground)
        y = int(center[1])
        pygame.draw.line(self.screen, (96, 224, 166), left, right, 4)
        pygame.draw.line(self.screen, (49, 120, 100),
                         (left[0], left[1] + 5), (right[0], right[1] + 5), 2)
        for wx in (-3.5, 3.5):
            p1 = self.camera.world_to_screen(wx, config.ground_at(wx))
            p2 = self.camera.world_to_screen(wx, config.ground_at(wx) - 0.8)
            pygame.draw.line(self.screen, (96, 224, 166), p1, p2, 3)
        marker_top = self.camera.world_to_screen(0.0, ground + 1.2)
        pygame.draw.line(self.screen, (96, 224, 166),
                         (center[0], marker_top[1]), (center[0], y - 5), 1)
        label = self.tiny_font.render("LANDING ZONE", True, (120, 230, 180))
        self.screen.blit(label, (center[0] - label.get_width() // 2, y + 12))

    def _draw_mission_complete(self):
        status = self.telemetry.get(
            "landing_classification",
            getattr(self.runner, "terminal_status", "COMPLETE"))
        color = (91, 235, 164) if status == "SAFE_LANDING" else (
            (255, 105, 105) if status in ("CRASHED", "TIPPED_OVER") else (255, 199, 92))
        title = "MISSION COMPLETE"
        subtitle = status.replace("_", " ")
        reasons = self.telemetry.get("crash_reasons") or []
        box = pygame.Rect(24, 22, 410, 82 + 18 * len(reasons))
        pygame.draw.rect(self.screen, (9, 18, 32), box, border_radius=10)
        pygame.draw.rect(self.screen, color, box, 2, border_radius=10)
        self.screen.blit(self.font.render(title, True, color), (42, 32))
        self.screen.blit(self.small_font.render(subtitle, True, (220, 230, 242)), (43, 62))
        for i, reason in enumerate(reasons):
            text = reason.replace("EXCESSIVE_", "").replace("_", " ").title()
            self.screen.blit(
                self.small_font.render("- " + text, True, (255, 150, 150)),
                (43, 84 + 18 * i))

    def _draw_event_banner(self):
        """Top-left banner for SETTLING and for crash/tip run-on."""
        t = self.telemetry
        status = t.get("landing_classification")
        if status == "SETTLING":
            text = (f"SETTLING  {t.get('settle_elapsed', 0.0):.2f} / "
                    f"{t.get('settle_required', 0.0):.2f} s  |  ENGINE OFF")
            color = (255, 199, 92)
            lines = [text]
        elif t.get("terminal_hold") and status not in ("CRASHED", "TIPPED_OVER"):
            color = (120, 200, 255)
            lines = ["TERMINAL HOLD  |  ALIGNING OVER PAD"]
        elif status in ("CRASHED", "TIPPED_OVER"):
            color = (255, 105, 105)
            lines = [status.replace("_", " ")]
            lines += ["- " + r.replace("EXCESSIVE_", "").replace("_", " ").title()
                      for r in (t.get("crash_reasons") or [])]
        else:
            return
        width = max(self.small_font.size(line)[0] for line in lines) + 40
        box = pygame.Rect(24, 22, max(width, 300), 20 + 20 * len(lines))
        pygame.draw.rect(self.screen, (9, 18, 32), box, border_radius=10)
        pygame.draw.rect(self.screen, color, box, 2, border_radius=10)
        for i, line in enumerate(lines):
            font = self.font if i == 0 else self.small_font
            self.screen.blit(font.render(line, True, color), (40, 30 + 20 * i))

    def _draw_overlay(self):
        if self.paused:
            label = self.font.render("PAUSED  |  SPACE TO RESUME", True, (255, 205, 95))
            self.screen.blit(label, (24, 22))
        if self.simulation_finished:
            self._draw_mission_complete()
        else:
            self._draw_event_banner()

        help_text = "SPACE Pause   +/- Zoom   R Reset view   N New run   Z Auto zoom   ESC Exit"
        image = self.tiny_font.render(help_text, True, (190, 205, 225))
        pygame.draw.rect(self.screen, (8, 14, 25),
                         (12, self.height - 34, image.get_width() + 24, 24),
                         border_radius=5)
        self.screen.blit(image, (24, self.height - 30))

    def render(self):
        state, config = self.runner.state, self.runner.config
        throttle = self.telemetry.get("throttle", 0.0) or 0.0
        gimbal = self.telemetry.get("gimbal_angle", 0.0) or 0.0
        active = self.telemetry.get("active_thrusters", {}) or {}

        self.renderer.draw(
            surface=self.screen, state=state, config=config, camera=self.camera,
            throttle=throttle, gimbal_angle=gimbal, active_thrusters=active)
        self._draw_background_details()
        self._draw_landing_pad()
        self.effects.draw(self.screen, self.camera)
        self.hud.draw(self.screen, state, config, self.telemetry)
        self._draw_overlay()
        pygame.display.flip()

    def run(self, max_frames=None):
        self.running = True
        frame_count = 0
        print("=" * 64)
        print("PHASE 11 — POLISHED LIVE PYGAME LUNAR LANDER")
        print(f"Render target: {self.target_fps} FPS | Physics dt: {self.physics_dt:.3f} s")
        print("=" * 64)
        try:
            while self.running:
                frame_dt = self.clock.tick(self.target_fps) / 1000.0
                self.handle_events()
                self.update_physics(frame_dt)
                self.update_camera()
                self.effects.update(frame_dt)
                self.render()
                frame_count += 1
                if max_frames is not None and frame_count >= max_frames:
                    self.running = False
        finally:
            pygame.quit()

        s = self.runner.state
        print("\nFLIGHT VISUALIZATION CLOSED")
        print(f"Physics steps: {self.physics_steps}")
        print(f"Simulation time: {s.time:.2f} s")
        print(f"Final position: x={s.x:.3f} m, y={s.y:.3f} m")
        print(f"Final velocity: vx={s.vx:.3f} m/s, vy={s.vy:.3f} m/s")
        print(f"Landing status: {getattr(self.runner, 'terminal_status', 'NOT_TERMINAL')}")

    def close(self):
        pygame.quit()
