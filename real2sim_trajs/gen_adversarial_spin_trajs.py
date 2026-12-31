#!/usr/bin/env python3
"""Generate 6 adversarial / non-sinusoidal / non-periodic variable-spin trajectories
for Daedalus closed-loop robustness scanning (100 Hz, 16 s, 3.5 m distance)."""

import math
import os
import random

OUT_DIR = os.path.dirname(os.path.abspath(__file__))
DT = 0.01
DURATION = 16.0
DIST_X = 3.5
Z_POS = 0.0


def write_traj(filename, vyaw_fn, x_fn=None, y_fn=None):
    path = os.path.join(OUT_DIR, filename)
    yaw = 0.0
    n = int(round(DURATION / DT))
    with open(path, "w") as f:
        f.write("t_s,x_ros,y_ros,z_ros,vx_ros,vy_ros,yaw_ros,vyaw_ros\n")
        for i in range(n + 1):
            t = i * DT
            w = vyaw_fn(t)
            if i > 0:
                w_prev = vyaw_fn((i - 1) * DT)
                yaw += 0.5 * (w_prev + w) * DT
            if x_fn is not None:
                x, vx = x_fn(t)
            else:
                x, vx = DIST_X, 0.0
            if y_fn is not None:
                y, vy = y_fn(t)
            else:
                y, vy = 0.0, 0.0
            f.write(f"{t:.4f},{x:.5f},{y:.5f},{Z_POS:.5f},{vx:.5f},{vy:.5f},{yaw:.6f},{w:.6f}\n")
    print(f"Wrote {path} ({n + 1} rows)")


def main():
    # 1. Chirp: frequency continuously sweeps 0.35 Hz -> 1.45 Hz (persistent frequency drift)
    def chirp_w(t):
        f0, f1 = 0.35, 1.45
        phase = 2.0 * math.pi * (f0 * t + 0.5 * (f1 - f0) * t * t / DURATION)
        return 8.5 + 4.0 * math.sin(phase)

    # 2. Step (Square wave): non-curve abrupt step between 4.5 and 13.5 rad/s every 1.4 s
    def step_w(t):
        period = 2.8
        return 13.5 if (t % period) < 1.4 else 4.5

    # 3. Asymmetric Sawtooth: slow ramp 4.0 -> 14.0 rad/s over 1.8 s, abrupt 0.15 s slam brake
    def sawtooth_w(t):
        period = 1.95
        u = t % period
        if u < 1.80:
            return 4.0 + 10.0 * (u / 1.80)
        return 14.0 - 10.0 * ((u - 1.80) / 0.15)

    # 4. Trapezoid Plateau: flat 12.5 rad/s (0.9 s) -> steep ramp (0.2 s) -> flat 4.5 rad/s (0.9 s)
    def trapezoid_w(t):
        period = 2.2
        u = t % period
        if u < 0.9:
            return 12.5
        elif u < 1.1:
            return 12.5 - 8.0 * ((u - 0.9) / 0.2)
        elif u < 2.0:
            return 4.5
        else:
            return 4.5 + 8.0 * ((u - 2.0) / 0.2)

    # 5. Aperiodic Random Walk (human manual throttle): random piece-wise steps & ramps
    rng = random.Random(20261231)
    knots = [(0.0, 7.0)]
    t_cur = 0.0
    while t_cur < DURATION + 2.0:
        hold = rng.uniform(0.45, 1.25)
        ramp = rng.uniform(0.08, 0.35)
        w_cur = knots[-1][1]
        w_next = rng.uniform(3.0, 14.5)
        if abs(w_next - w_cur) < 3.0:
            w_next = 13.5 if w_cur < 8.5 else 3.8
        knots.append((t_cur + hold, w_cur))
        knots.append((t_cur + hold + ramp, w_next))
        t_cur += hold + ramp

    def rand_walk_w(t):
        for i in range(len(knots) - 1):
            t0, w0 = knots[i]
            t1, w1 = knots[i + 1]
            if t0 <= t <= t1:
                if t1 <= t0 + 1e-9:
                    return w1
                return w0 + (w1 - w0) * (t - t0) / (t1 - t0)
        return knots[-1][1]

    # 6. Sign-Reversal Spin: crosses zero repeatedly (+10.5 <-> -10.5 rad/s)
    def reverse_w(t):
        return 10.5 * math.sin(2.0 * math.pi * 0.32 * t)

    write_traj("adv_spin_1_chirp.csv", chirp_w)
    write_traj("adv_spin_2_step.csv", step_w)
    write_traj("adv_spin_3_sawtooth.csv", sawtooth_w)
    write_traj("adv_spin_4_trapezoid.csv", trapezoid_w)
    write_traj("adv_spin_5_random_walk.csv", rand_walk_w)
    write_traj("adv_spin_6_reverse.csv", reverse_w)


if __name__ == "__main__":
    main()
