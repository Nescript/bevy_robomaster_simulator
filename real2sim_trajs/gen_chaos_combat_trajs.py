#!/usr/bin/env python3
"""Generate 6 extreme chaotic RoboMaster combat trajectories combining erratic X/Y/Z driving
with adversarial variable-spin waveforms (100 Hz, 16 s)."""

import math
import os
import random

OUT_DIR = os.path.dirname(os.path.abspath(__file__))
DT = 0.01
DURATION = 16.0


def write_traj(filename, pos_fn, vyaw_fn, include_z_col=False):
    path = os.path.join(OUT_DIR, filename)
    yaw = 0.0
    n = int(round(DURATION / DT))
    with open(path, "w") as f:
        if include_z_col:
            f.write("t_s,x_ros,y_ros,z_ros,vx_ros,vy_ros,yaw_ros,vyaw_ros,vz_ros\n")
        else:
            f.write("t_s,x_ros,y_ros,z_ros,vx_ros,vy_ros,yaw_ros,vyaw_ros\n")
        prev_x, prev_y, prev_z = pos_fn(0.0)
        prev_w = vyaw_fn(0.0)
        for i in range(n + 1):
            t = i * DT
            x, y, z = pos_fn(t)
            w = vyaw_fn(t)
            if i == 0:
                x1, y1, z1 = pos_fn(DT)
                vx, vy, vz = (x1 - x) / DT, (y1 - y) / DT, (z1 - z) / DT
            else:
                vx, vy, vz = (x - prev_x) / DT, (y - prev_y) / DT, (z - prev_z) / DT
                yaw += 0.5 * (prev_w + w) * DT
            prev_x, prev_y, prev_z, prev_w = x, y, z, w
            if include_z_col:
                f.write(f"{t:.4f},{x:.5f},{y:.5f},{z:.5f},{vx:.5f},{vy:.5f},{yaw:.6f},{w:.6f},{vz:.5f}\n")
            else:
                f.write(f"{t:.4f},{x:.5f},{y:.5f},{z:.5f},{vx:.5f},{vy:.5f},{yaw:.6f},{w:.6f}\n")
    print(f"Wrote {path} ({n + 1} rows)")


def make_piecewise_vel_path(seed, x0, y0, x_bounds, y_bounds, speed_range, seg_dur_range):
    """Smooth-but-erratic human-like driving with random sudden turns, stops, and speed bursts."""
    rng = random.Random(seed)
    n = int(round(DURATION / DT)) + 2
    xs, ys = [x0], [y0]
    vx, vy = 0.0, 0.0
    tvx, tvy = 0.0, 0.0
    seg_rem = 0.0
    for _ in range(1, n):
        if seg_rem <= 0.0:
            seg_rem = rng.uniform(*seg_dur_range)
            if rng.random() < 0.22:
                # Sudden stop / hesitation
                tvx, tvy = 0.0, 0.0
            else:
                spd = rng.uniform(*speed_range)
                ang = rng.uniform(-math.pi, math.pi)
                tvx, tvy = spd * math.cos(ang), spd * math.sin(ang)
        seg_rem -= DT
        # Bounce softly away from arena bounds
        if xs[-1] < x_bounds[0] and tvx < 0:
            tvx = abs(tvx)
        elif xs[-1] > x_bounds[1] and tvx > 0:
            tvx = -abs(tvx)
        if ys[-1] < y_bounds[0] and tvy < 0:
            tvy = abs(tvy)
        elif ys[-1] > y_bounds[1] and tvy > 0:
            tvy = -abs(tvy)
        # High-acceleration chassis response (~9 m/s^2)
        max_dv = 9.0 * DT
        dvx = max(-max_dv, min(max_dv, tvx - vx))
        dvy = max(-max_dv, min(max_dv, tvy - vy))
        vx += dvx
        vy += dvy
        xs.append(max(x_bounds[0] - 0.1, min(x_bounds[1] + 0.1, xs[-1] + vx * DT)))
        ys.append(max(y_bounds[0] - 0.1, min(y_bounds[1] + 0.1, ys[-1] + vy * DT)))

    def pos_fn(t):
        idx = min(len(xs) - 1, max(0, int(round(t / DT))))
        return xs[idx], ys[idx], 0.0

    return pos_fn


def make_random_spin(seed, w_min=3.0, w_max=14.5):
    rng = random.Random(seed)
    knots = [(0.0, 7.5)]
    t_cur = 0.0
    while t_cur < DURATION + 2.0:
        hold = rng.uniform(0.35, 1.10)
        ramp = rng.uniform(0.08, 0.30)
        w_cur = knots[-1][1]
        w_next = rng.uniform(w_min, w_max)
        if abs(w_next - w_cur) < 3.0:
            w_next = w_max - 1.0 if w_cur < 0.5 * (w_min + w_max) else w_min + 0.8
        knots.append((t_cur + hold, w_cur))
        knots.append((t_cur + hold + ramp, w_next))
        t_cur += hold + ramp

    def w_fn(t):
        for i in range(len(knots) - 1):
            t0, w0 = knots[i]
            t1, w1 = knots[i + 1]
            if t0 <= t <= t1:
                return w1 if t1 <= t0 + 1e-9 else (w0 + (w1 - w0) * (t - t0) / (t1 - t0))
        return knots[-1][1]

    return w_fn


def main():
    # CHAOS1: Drunk snake-dodge X/Y random bursts + random manual-throttle variable spin
    write_traj(
        "chaos_1_drunk_dodge_varspin.csv",
        make_piecewise_vel_path(101, 3.6, 0.0, (2.0, 5.4), (-1.8, 1.8), (1.4, 3.2), (0.35, 0.95)),
        make_random_spin(201, 3.0, 14.5),
    )

    # CHAOS2: High-speed figure-8 weaving + continuous chirp variable spin
    def fig8_pos(t):
        w = 1.15
        x = 3.8 + 1.15 * math.sin(2.0 * w * t) * 0.5
        y = 1.55 * math.sin(w * t)
        return x, y, 0.0

    def chirp_w(t):
        f0, f1 = 0.35, 1.45
        phase = 2.0 * math.pi * (f0 * t + 0.5 * (f1 - f0) * t * t / DURATION)
        return 8.5 + 4.0 * math.sin(phase)

    write_traj("chaos_2_figure8_chirp.csv", fig8_pos, chirp_w)

    # CHAOS3: Fake-peek sudden bursts & hard stops + abrupt step-wave spin (4.5 <-> 14.0)
    write_traj(
        "chaos_3_peek_burst_step.csv",
        make_piecewise_vel_path(103, 3.4, -0.5, (2.4, 4.6), (-1.6, 1.6), (2.2, 3.5), (0.25, 0.65)),
        lambda t: 14.0 if (t % 2.4) < 1.2 else 4.5,
    )

    # CHAOS4: Spiral rush from 5.8 m -> 1.8 m close-range brawl & retreat + asymmetric sawtooth spin
    def spiral_pos(t):
        dist = 3.8 + 1.9 * math.cos(2.0 * math.pi * t / 8.0)
        ang = 0.42 * math.sin(2.0 * math.pi * t / 3.2)
        return dist * math.cos(ang), dist * math.sin(ang), 0.0

    def sawtooth_w(t):
        u = t % 1.95
        return (4.0 + 10.0 * (u / 1.80)) if u < 1.80 else (14.0 - 10.0 * ((u - 1.80) / 0.15))

    write_traj("chaos_4_spiral_sawtooth.csv", spiral_pos, sawtooth_w)

    # CHAOS5: Collision impulse rebounds (instant velocity flips) + zero-crossing reverse spin
    base_col_pos = make_piecewise_vel_path(105, 3.5, 0.0, (2.2, 4.8), (-1.5, 1.5), (2.0, 3.4), (0.30, 0.70))
    write_traj(
        "chaos_5_collision_reverse.csv",
        base_col_pos,
        lambda t: 11.0 * math.sin(2.0 * math.pi * 0.34 * t),
    )

    # CHAOS6: Wheel-leg 3D erratic hopping & leg-height pumping + random dodge + random spin
    base_wl_pos = make_piecewise_vel_path(106, 3.3, 0.0, (2.2, 4.5), (-1.4, 1.4), (1.2, 2.8), (0.40, 0.90))

    def wl_3d_pos(t):
        x, y, _ = base_wl_pos(t)
        # Periodic crouch/extend + sporadic 0.32 m hops
        z_wave = 0.10 * (1.0 - math.cos(2.0 * math.pi * 0.75 * t))
        hop_cycle = t % 3.4
        z_hop = 0.0
        if 1.0 <= hop_cycle <= 1.45:
            u = (hop_cycle - 1.0) / 0.45
            z_hop = 0.28 * 4.0 * u * (1.0 - u)
        return x, y, z_wave + z_hop

    write_traj(
        "chaos_6_wheelleg_3d_chaos.csv",
        wl_3d_pos,
        make_random_spin(206, 3.5, 13.5),
        include_z_col=True,
    )


if __name__ == "__main__":
    main()
