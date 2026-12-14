"""Hull contact: a toppled lander must stop on its body, not sink into the ground."""
import math
from simulation.phase_10_10_runner import Phase1010Runner

r = Phase1010Runner(initial=dict(x=0.0, altitude=3.0, vx=0.0, vy=-0.5, theta=0.60, omega=0.0))
while not r.step()["done"]:
    pass
s = r.state
print(f"final status={r.pending_status} theta={math.degrees(s.theta):.1f} deg y={s.y:.2f} omega={s.omega:.3f}")
assert r.pending_status == "TIPPED_OVER"
assert abs(math.degrees(s.theta)) > 80          # lying down
assert s.y > 0.9                                # hull half-width above ground, not sunk
assert abs(s.omega) < 0.05
print("ALL HULL CONTACT TESTS PASSED")
