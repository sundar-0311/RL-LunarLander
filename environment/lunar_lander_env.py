"""
Gymnasium wrapper around the custom 2D lunar-lander physics (Phase 12).

The agent replaces the PID/guidance stack: it commands throttle, gimbal and RCS
directly and the same `simulation_step` physics, contact solver and landing
classifier used by the PID baseline decide the outcome.

Observation (float32, 10): [dx/50, clearance/100, vx/5, vy/5, theta/0.5,
    omega/0.5, fuel fraction, left foot contact, right foot contact, tilt-margin]
    dx = x - target (0), clearance = foot height above the ground under the
    lander (0 when standing), tilt-margin = 1 - |theta| / tip_angle.
Actions:
    discrete   Discrete(9): throttle {0, 0.6, 1.0} x RCS {none, cw, ccw}.
    continuous Box(3,) in [-1, 1]: throttle (mapped to 0..1), gimbal, RCS
               (> 0.33 cw, < -0.33 ccw, else off).
Each agent step holds the command for `frame_skip` physics steps (0.02 s each).
Reward: potential-based shaping on distance / speed / tilt, small engine cost,
    +100 safe landing, -100 crash / tip-over / out of bounds, -30 never settled.
"""
import math

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from physics.integrator import simulation_step
from physics.landing_gear import calculate_tip_angle
from simulation.scenarios import sample_initial_condition
from spacecraft.configuration import SpacecraftConfig
from spacecraft.state import SpacecraftState

THROTTLES = (0.0, 0.6, 1.0)
RCS_MODES = (None, "cw", "ccw")
# Clockwise torque pair is upper + lower; counter-clockwise is the reverse pair.
RCS_THRUSTERS = {
    None: {},
    "cw": {"upper": True, "lower": True},
    "ccw": {"upper_reverse": True, "lower_reverse": True},
}


class LunarLanderEnv(gym.Env):
    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 10}

    def __init__(self, action_mode="discrete", render_mode=None, frame_skip=5,
                 terrain_steps=(), terrain_slopes=(), initial=None, randomize=True,
                 max_episode_time=90.0, settle_time=1.0, max_settle_time=5.0):
        if action_mode not in ("discrete", "continuous"):
            raise ValueError("action_mode must be 'discrete' or 'continuous'")
        if render_mode not in (None, "human", "rgb_array"):
            raise ValueError(f"Unsupported render_mode: {render_mode}")
        if frame_skip < 1:
            raise ValueError("frame_skip must be >= 1")

        self.action_mode = action_mode
        self.render_mode = render_mode
        self.frame_skip = int(frame_skip)
        self.fixed_initial = dict(initial or {})
        self.randomize = randomize
        self.settle_time = settle_time
        self.max_settle_time = max_settle_time

        self.config = SpacecraftConfig(
            terrain_steps=tuple(terrain_steps), terrain_slopes=tuple(terrain_slopes))
        self.dt = self.config.dt
        self.max_steps = int(max_episode_time / (self.dt * self.frame_skip))
        self.tip_angle = calculate_tip_angle(self.config)
        self.stand_height = abs(self.config.landing_foot_center_y)
        self.bounds = {"x": 150.0, "clearance": 250.0}

        high = np.full(10, 5.0, dtype=np.float32)
        self.observation_space = spaces.Box(-high, high, dtype=np.float32)
        if action_mode == "discrete":
            self.action_space = spaces.Discrete(len(THROTTLES) * len(RCS_MODES))
        else:
            self.action_space = spaces.Box(-1.0, 1.0, shape=(3,), dtype=np.float32)

        self.state = None
        self._window = self._surface = self._clock = None
        self._camera = self._renderer = None
        self._last_command = (0.0, 0.0, {})

    # ------------------------------------------------------------------
    # Gym API
    # ------------------------------------------------------------------
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        initial = sample_initial_condition(self.np_random) if self.randomize else {
            "x": 20.0, "altitude": 100.0, "vx": 0.0, "vy": -2.0, "theta": 0.0, "omega": 0.0}
        initial.update(self.fixed_initial)
        initial.update((options or {}).get("initial", {}))

        self.state = SpacecraftState(
            x=initial["x"],
            y=self.config.ground_height + self.config.slope_height_at(initial["x"]) + initial["altitude"],
            vx=initial["vx"], vy=initial["vy"],
            theta=initial["theta"], omega=initial["omega"],
            fuel=self.config.initial_fuel)
        self.initial = initial
        self.steps = 0
        self.touchdown_time = None
        self.stable_steps = 0
        self.contact = (False, False)
        self.status = "AIRBORNE"
        self.crash_reasons = []
        self._last_command = (0.0, 0.0, {})
        self._potential = self._shaping()
        if self.render_mode == "human":
            self.render()
        return self._observe(), self._info()

    def step(self, action):
        if self.state is None:
            raise RuntimeError("Call reset() before step().")
        throttle, gimbal, thrusters = self._decode(action)
        if self.touchdown_time is not None:      # engine and RCS are cut after touchdown
            throttle, gimbal, thrusters = 0.0, 0.0, {}
        self._last_command = (throttle, gimbal, thrusters)

        verdict = None
        for _ in range(self.frame_skip):
            try:
                result = simulation_step(
                    state=self.state, config=self.config, throttle=throttle,
                    gimbal_angle=gimbal, active_thrusters=thrusters,
                    enable_ground_contact=True)
            except RuntimeError:                 # contact solver gave up on a tumbling body
                verdict = "CRASHED"
                self.crash_reasons = ["SOLVER_FAILURE"]
                break
            verdict = self._judge(result)
            if verdict is not None:
                break
            if self.touchdown_time is not None:
                throttle, gimbal, thrusters = 0.0, 0.0, {}
                self._last_command = (0.0, 0.0, {})
        self.steps += 1

        if verdict is None and self._out_of_bounds():
            verdict, self.crash_reasons = "OUT_OF_BOUNDS", ["OUT_OF_BOUNDS"]

        potential = self._shaping()
        reward = potential - self._potential - 0.1 * throttle - 0.02 * bool(thrusters)
        self._potential = potential

        terminated = verdict is not None
        if verdict is not None:
            self.status = verdict
            reward += {"SAFE_LANDING": 100.0, "UNSTABLE_CONTACT": -30.0}.get(verdict, -100.0)
        truncated = (not terminated) and self.steps >= self.max_steps

        if self.render_mode == "human":
            self.render()
        return self._observe(), float(reward), terminated, truncated, self._info()

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------
    def _decode(self, action):
        if self.action_mode == "discrete":
            if not self.action_space.contains(int(action)):
                raise ValueError(f"Invalid discrete action: {action}")
            throttle = THROTTLES[int(action) // len(RCS_MODES)]
            rcs = RCS_MODES[int(action) % len(RCS_MODES)]
            return throttle, 0.0, dict(RCS_THRUSTERS[rcs])
        a = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
        if a.shape != (3,) or not np.all(np.isfinite(a)):
            raise ValueError(f"Invalid continuous action: {action}")
        rcs = "cw" if a[2] > 0.33 else "ccw" if a[2] < -0.33 else None
        return (a[0] + 1.0) / 2.0, a[1] * self.config.max_gimbal_angle, dict(RCS_THRUSTERS[rcs])

    def _judge(self, result):
        """Same verdict rules as Phase1010Runner (settle check, rocking tolerance)."""
        cls = result["landing_classification"]
        diag = result["ground_contact_diagnostics"]
        contact = diag["contact"]
        self.contact = (bool(contact["left_contact"]), bool(contact["right_contact"]))
        reasons = (diag["impact"] or {}).get("reasons", [])
        self.status = cls if cls is not None else "AIRBORNE"

        if cls == "TIPPED_OVER":
            self.crash_reasons = [r for r in reasons if r != "EXCESSIVE_TILT"] + ["TIPPED_OVER"]
            return "TIPPED_OVER"
        if self.touchdown_time is None:
            if cls in ("SAFE_LANDING", "UNSTABLE_CONTACT"):
                self.touchdown_time, self.stable_steps = self.state.time, 0
            elif cls == "CRASHED":
                self.crash_reasons = list(reasons)
                return "CRASHED"
            return None
        if cls == "CRASHED" and not set(reasons) <= {"EXCESSIVE_TILT", "EXCESSIVE_ANGULAR_VELOCITY"}:
            self.crash_reasons = list(reasons)
            return "CRASHED"
        self.stable_steps = self.stable_steps + 1 if cls == "SAFE_LANDING" else 0
        if self.stable_steps * self.dt >= self.settle_time:
            return "SAFE_LANDING"
        if self.state.time - self.touchdown_time >= self.max_settle_time:
            return "UNSTABLE_CONTACT"
        return None

    def _clearance(self):
        s = self.state
        return s.y - self.config.ground_at(s.x) - self.stand_height

    def _out_of_bounds(self):
        return (abs(self.state.x) > self.bounds["x"]
                or self._clearance() > self.bounds["clearance"]
                or self._clearance() < -self.stand_height)

    def _observation_vector(self):
        s = self.state
        return np.array([
            s.x / 50.0, self._clearance() / 100.0, s.vx / 5.0, s.vy / 5.0,
            s.theta / 0.5, s.omega / 0.5, s.fuel / self.config.initial_fuel,
            float(self.contact[0]), float(self.contact[1]),
            1.0 - abs(s.theta) / self.tip_angle,
        ], dtype=np.float64)

    def _observe(self):
        return np.clip(self._observation_vector(), -5.0, 5.0).astype(np.float32)

    def _shaping(self):
        o = self._observation_vector()
        return -100.0 * math.hypot(o[0], o[1]) - 100.0 * math.hypot(o[2], o[3]) - 100.0 * abs(o[4]) * 0.5

    def _info(self):
        s = self.state
        return {
            "status": self.status, "time": s.time,
            "x_error": abs(s.x), "vy": s.vy, "fuel_used": self.config.initial_fuel - s.fuel,
            "tilt_deg": math.degrees(abs(s.theta)),
            "crash_reasons": list(self.crash_reasons), "initial": dict(self.initial),
        }

    # ------------------------------------------------------------------
    # Rendering (reuses the Phase 11 renderer; no HUD)
    # ------------------------------------------------------------------
    def _init_render(self):
        import pygame
        from visualization.camera import Camera
        from visualization.renderer import SpacecraftRenderer
        pygame.init()
        size = (960, 540)
        if self.render_mode == "human":
            self._window = pygame.display.set_mode(size)
            pygame.display.set_caption("Lunar Lander | Gymnasium environment")
            self._clock = pygame.time.Clock()
        self._surface = pygame.Surface(size)
        self._camera = Camera(screen_width=size[0], screen_height=size[1],
                              pixels_per_meter=6.0, x=self.state.x, y=self.state.y - 10.0,
                              follow_smoothing=0.2)
        self._renderer = SpacecraftRenderer()

    def render(self):
        if self.render_mode is None or self.state is None:
            return None
        import pygame
        if self._surface is None:
            self._init_render()
        throttle, gimbal, thrusters = self._last_command
        self._camera.follow(self.state.x, self.state.y - 4.5)
        self._renderer.draw(self._surface, self.state, self.config, self._camera,
                            throttle=throttle, gimbal_angle=gimbal, active_thrusters=thrusters)
        if self.render_mode == "human":
            pygame.event.pump()
            self._window.blit(self._surface, (0, 0))
            pygame.display.flip()
            self._clock.tick(self.metadata["render_fps"])
            return None
        return np.transpose(np.array(pygame.surfarray.pixels3d(self._surface)), (1, 0, 2))

    def close(self):
        if self._surface is not None:
            import pygame
            pygame.display.quit()
            pygame.quit()
            self._window = self._surface = None
