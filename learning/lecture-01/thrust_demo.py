"""Offline demonstration for lecture 1, p. 22. Uses the unmodified HKUST equations and RK4."""
import csv
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "assignments" / "proj1phase1"))
from sim.dynamics import quad_eom
from sim.math_utils import R_to_quaternion, ypr_to_R
from sim.model import QuadParams
from sim.simulator import rk4_step


def simulate(case, pitch_deg, maintain_height):
    params = QuadParams()
    dt = 0.002
    pitch = np.deg2rad(pitch_deg)
    thrust = params.mass * params.grav
    if maintain_height:
        thrust /= np.cos(pitch)
    state = np.zeros(13)
    state[2] = 1.0
    # Same world-to-body quaternion convention as simulator.initial_state().
    state[6:10] = R_to_quaternion(ypr_to_R(np.array([0.0, pitch, 0.0])).T)
    torque = np.zeros(3)
    disturbance = np.zeros(3)
    initial_accel = quad_eom(0.0, state, thrust, torque, disturbance, params)[3:6]
    rows = []
    for i in range(501):
        time = i * dt
        rows.append((case, time, thrust, *state[:6]))
        if i < 500:
            state = rk4_step(quad_eom, time, state, dt, thrust, torque, disturbance, params)
    # Constant attitude and thrust give constant acceleration in this model.
    np.testing.assert_allclose(state[:3], np.array([0, 0, 1]) + 0.5 * initial_accel, atol=1e-10)
    expected = [thrust / params.mass * np.sin(pitch), 0, thrust / params.mass * np.cos(pitch) - params.grav]
    np.testing.assert_allclose(initial_accel, expected, atol=1e-10)
    print(f"{case:<20} F={thrust:.3f} N   ax={initial_accel[0]:.3f}   az={initial_accel[2]:.3f} m/s²   x(1s)={state[0]:.3f}   z(1s)={state[2]:.3f} m")
    return rows


if __name__ == "__main__":
    output = Path(__file__).with_name("trajectory.csv")
    with output.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["case", "time_s", "thrust_N", "x_m", "y_m", "z_m", "vx_mps", "vy_mps", "vz_mps"])
        for case, angle, hold in [("level", 0, False), ("tilt", 20, False), ("tilt_compensated", 20, True)]:
            writer.writerows(simulate(case, angle, hold))
