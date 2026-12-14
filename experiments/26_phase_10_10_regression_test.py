"""
PHASE 10.10 — PREDICTIVE ATTITUDE RESPONSE REGRESSION TEST

Run from project root:
    python experiments/26_phase_10_10_regression_test.py

This script reruns the frozen predictive Phase 10.10 flight, archives the
previous telemetry, then validates landing outcome and safety metrics.
It does not modify physics/controller source files.
"""
from __future__ import annotations

import csv
import shutil
import subprocess
import sys
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EXPERIMENT = ROOT / "experiments" / "25_phase_10_10_predictive_attitude_response.py"
TELEMETRY = ROOT / "experiments" / "phase_10_10_predictive_attitude_response_telemetry.csv"
ARCHIVE_DIR = ROOT / "experiments" / "regression_archives"

# Broad tolerances: catch regressions without requiring byte-identical output.
LIMITS = {
    "max_abs_final_x_m": 0.50,
    "max_abs_final_vx_mps": 0.10,
    "max_abs_final_vy_mps": 0.15,
    "max_abs_final_theta_deg": 0.50,
    "min_fuel_remaining_kg": 5.0,
    "max_abs_impact_horizontal_speed_mps": 0.50,
    "max_abs_impact_vertical_speed_mps": 0.75,
}


def fail(message: str) -> None:
    print(f"[FAIL] {message}")
    raise SystemExit(1)


def main() -> None:
    if not EXPERIMENT.exists():
        fail(f"Flight experiment not found: {EXPERIMENT}")

    if TELEMETRY.exists():
        ARCHIVE_DIR.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        archived = ARCHIVE_DIR / f"predictive_telemetry_{stamp}.csv"
        shutil.copy2(TELEMETRY, archived)
        print(f"Previous telemetry archived: {archived.relative_to(ROOT)}")

    print("\nRunning predictive Phase 10.10 flight...\n")
    completed = subprocess.run(
        [sys.executable, str(EXPERIMENT)],
        cwd=ROOT,
        text=True,
    )
    if completed.returncode != 0:
        fail(f"Flight experiment exited with code {completed.returncode}")

    if not TELEMETRY.exists():
        fail(f"Expected telemetry was not created: {TELEMETRY}")

    with TELEMETRY.open("r", newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        fail("Telemetry CSV is empty")

    final = rows[-1]

    def number(row: dict, key: str) -> float:
        try:
            value = float(row[key])
        except (KeyError, TypeError, ValueError):
            fail(f"Missing or invalid telemetry field: {key}")
        if not (float("-inf") < value < float("inf")):
            fail(f"Non-finite telemetry value in {key}")
        return value

    classification = final.get("landing_classification", "")
    checks = [
        ("SAFE_LANDING classification", classification == "SAFE_LANDING"),
        ("ground contact detected", any(r.get("ground_contact") == "True" for r in rows)),
        ("both feet contacted", final.get("left_foot_contact") == "True"
         and final.get("right_foot_contact") == "True"),
        ("throttle remains in [0, 1]", all(
            -1e-9 <= number(r, "throttle") <= 1.0 + 1e-9 for r in rows
        )),
        ("gimbal remains within 5 degrees", all(
            abs(number(r, "gimbal_angle")) <= 5.0 * 3.141592653589793 / 180.0 + 1e-6
            for r in rows
        )),
        ("RCS torque remains within 40 N.m", all(
            abs(number(r, "rcs_torque")) <= 40.0 + 1e-6 for r in rows
        )),
        ("all telemetry numeric fields finite", all(
            number(r, key) == number(r, key)
            for r in rows
            for key in ("time", "actual_x", "actual_y", "actual_vx",
                        "actual_vy", "actual_theta", "actual_omega",
                        "actual_fuel", "throttle", "gimbal_angle")
        )),
    ]

    final_metrics = {
        "max_abs_final_x_m": abs(number(final, "actual_x")),
        "max_abs_final_vx_mps": abs(number(final, "actual_vx")),
        "max_abs_final_vy_mps": abs(number(final, "actual_vy")),
        "max_abs_final_theta_deg": abs(number(final, "actual_theta") * 180.0 / 3.141592653589793),
        "min_fuel_remaining_kg": number(final, "actual_fuel"),
        "max_abs_impact_horizontal_speed_mps": abs(number(final, "impact_horizontal_contact_speed")),
        "max_abs_impact_vertical_speed_mps": abs(number(final, "impact_vertical_speed")),
    }
    for metric, value in final_metrics.items():
        limit = LIMITS[metric]
        passed = value >= limit if metric == "min_fuel_remaining_kg" else value <= limit
        checks.append((f"{metric} ({value:.6f}; limit {limit})", passed))

    print("\n" + "=" * 72)
    print("PHASE 10.10 PREDICTIVE LANDING — REGRESSION RESULTS")
    print("=" * 72)
    print(f"Telemetry samples : {len(rows)}")
    print(f"Flight duration   : {number(final, 'time'):.2f} s")
    print(f"Classification    : {classification}")
    print(f"Final position    : x={number(final, 'actual_x'):.4f} m, "
          f"y={number(final, 'actual_y'):.4f} m")
    print(f"Final velocity    : vx={number(final, 'actual_vx'):.5f} m/s, "
          f"vy={number(final, 'actual_vy'):.5f} m/s")
    print(f"Final fuel        : {number(final, 'actual_fuel'):.3f} kg")
    print("-" * 72)
    for label, passed in checks:
        print(f"[{'PASS' if passed else 'FAIL'}] {label}")

    failed = [label for label, passed in checks if not passed]
    print("-" * 72)
    if failed:
        print(f"REGRESSION TEST FAILED: {len(failed)} check(s)")
        raise SystemExit(1)
    print(f"REGRESSION TEST PASSED: {len(checks)} checks")
    print("Baseline telemetry is preserved in experiments/regression_archives/")


if __name__ == "__main__":
    main()
