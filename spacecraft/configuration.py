# ============================================
# SPACECRAFT CONFIGURATION
# PHASE 6.6.1
# ============================================

from dataclasses import dataclass
from math import atan, isfinite, radians, sqrt, tan


@dataclass
class SpacecraftConfig:

    # ========================================
    # MASS AND PROPULSION
    # ========================================

    dry_mass: float = 800.0

    initial_fuel: float = 200.0

    exhaust_velocity: float = 400.0

    fuel_consumption_rate: float = 5.0

    max_thrust: float = 2000.0

    # ========================================
    # SPACECRAFT GEOMETRY
    # ========================================

    width: float = 2.0

    height: float = 4.0

    # Engine mount relative to centre of mass
    # Body coordinates

    engine_mount_x: float = 0.0

    engine_mount_y: float = -2.0

        # ========================================
    # LANDING GEAR CONFIGURATION
    # ========================================

    # Landing leg attachment points
    landing_leg_attach_x: float = 0.70
    landing_leg_attach_y: float = -1.50

    # Landing foot centre positions
    landing_foot_center_x: float = 1.45
    landing_foot_center_y: float = -2.85

    # Landing foot dimensions
    landing_foot_width: float = 0.40

    # Ground configuration
    ground_height: float = 0.0

    # Stepped terrain: ((x_start, height), ...) sorted by x. Ground is
    # ground_height left of the first step. Steps are vertical jumps.
    terrain_steps: tuple = ()

    # Sloped terrain: ((x_start, dh/dx), ...) sorted by x, slope 0 before the
    # first entry. The ground is continuous and anchored at ground_height at
    # x = 0, so the pad at the origin keeps its height. Each slope is a
    # straight segment with a tilted contact normal. Steps add on top.
    terrain_slopes: tuple = ()

    # ========================================
    # ENGINE GIMBAL
    # ========================================

    max_gimbal_angle: float = radians(5.0)

    # ========================================
    # ENVIRONMENT
    # ========================================

    lunar_gravity: float = 1.62

    # ========================================
    # SIMULATION
    # ========================================

    dt: float = 0.02

    # Optional: explicitly configured inertia.
    # None means a later physics model will
    # calculate it from mass and geometry.

    moment_of_inertia: float | None = None

    # ========================================
    # VALIDATION
    # ========================================

    def _slope_profile(self, x):
        """Integral of the slope profile from the first segment start to x."""
        total = 0.0
        starts = [segment[0] for segment in self.terrain_slopes]
        for i, (x_start, slope) in enumerate(self.terrain_slopes):
            x_end = starts[i + 1] if i + 1 < len(starts) else float("inf")
            total += slope * (min(max(x, x_start), x_end) - x_start)
        return total

    def slope_height_at(self, x):
        """Height (m) added by the slopes alone at x, zero at x = 0."""
        if not self.terrain_slopes:
            return 0.0
        return self._slope_profile(x) - self._slope_profile(0.0)

    def ground_slope_at(self, x):
        """Ground slope dh/dx at world x."""
        slope = 0.0
        for x_start, segment_slope in self.terrain_slopes:
            if x >= x_start:
                slope = segment_slope
        return slope

    def ground_normal_at(self, x):
        """Unit ground normal (nx, ny) at world x, pointing up and away from the ground."""
        slope = self.ground_slope_at(x)
        length = sqrt(1.0 + slope * slope)
        return (-slope / length if slope else 0.0, 1.0 / length)

    def ground_tilt_at(self, x):
        """Clockwise angle (rad) of the ground normal from vertical at x.
        A lander resting flat on the ground has theta equal to this."""
        return -atan(self.ground_slope_at(x))

    def ground_at(self, x):
        """Ground height (m) at world x."""
        height = self.ground_height
        for x_start, step_height in self.terrain_steps:
            if x >= x_start:
                height = step_height
        return height + self.slope_height_at(x)

    def __post_init__(self):

        values = {
            "dry_mass": self.dry_mass,
            "initial_fuel": self.initial_fuel,
            "exhaust_velocity": self.exhaust_velocity,
            "fuel_consumption_rate": self.fuel_consumption_rate,
            "max_thrust": self.max_thrust,
            "width": self.width,
            "height": self.height,
            "engine_mount_x": self.engine_mount_x,
            "engine_mount_y": self.engine_mount_y,
            "max_gimbal_angle": self.max_gimbal_angle,
            "lunar_gravity": self.lunar_gravity,
            "dt": self.dt,
            "landing_leg_attach_x": self.landing_leg_attach_x,
            "landing_leg_attach_y": self.landing_leg_attach_y,
            "landing_foot_center_x": self.landing_foot_center_x,
            "landing_foot_center_y": self.landing_foot_center_y,
            "landing_foot_width": self.landing_foot_width,
            "ground_height": self.ground_height,
        }

        for name, value in values.items():

            if not isfinite(value):
                raise ValueError(
                    f"{name} must be a finite number"
                )

        if self.moment_of_inertia is not None:

            if not isfinite(self.moment_of_inertia):
                raise ValueError(
                    "Moment of inertia must be finite"
                )

            if self.moment_of_inertia <= 0:
                raise ValueError(
                    "Moment of inertia must be positive"
                )

        if self.dry_mass <= 0:
            raise ValueError("Dry mass must be positive")

        if self.initial_fuel < 0:
            raise ValueError("Initial fuel cannot be negative")

        if self.exhaust_velocity <= 0:
            raise ValueError("Exhaust velocity must be positive")

        if self.fuel_consumption_rate < 0:
            raise ValueError("Fuel consumption rate cannot be negative")

        if self.max_thrust < 0:
            raise ValueError("Maximum thrust cannot be negative")

        if self.width <= 0 or self.height <= 0:
            raise ValueError("Spacecraft dimensions must be positive")

        if not 0 <= self.max_gimbal_angle <= radians(90):
            raise ValueError("Invalid maximum gimbal angle")

        if self.lunar_gravity <= 0:
            raise ValueError("Gravity must be positive")

        if self.dt <= 0:
            raise ValueError("Timestep must be positive")

        if self.landing_foot_width <= 0:
            raise ValueError("Landing foot width must be positive")

        xs = [step[0] for step in self.terrain_steps]
        if xs != sorted(xs) or not all(
            isfinite(v) for step in self.terrain_steps for v in step
        ):
            raise ValueError("terrain_steps must be finite and sorted by x")

        slope_xs = [segment[0] for segment in self.terrain_slopes]
        if slope_xs != sorted(slope_xs) or not all(
            isfinite(v) for segment in self.terrain_slopes for v in segment
        ):
            raise ValueError("terrain_slopes must be finite and sorted by x")
        # 20 deg: beyond about 22 deg the lander (tip angle 30 deg) has too little
        # margin and the contact solver stops converging.
        if any(abs(segment[1]) > tan(radians(20.0)) + 1e-9 for segment in self.terrain_slopes):
            raise ValueError("terrain slope must be within +-20 degrees")

        if self.ground_height < 0:
            raise ValueError("Ground height cannot be negative")