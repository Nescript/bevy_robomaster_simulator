#!/usr/bin/env python3
"""Generate 5 Daedalus dynamics benchmark trajectories (D1-D5, sourced from BV1J3bi6kE3S)."""
import math
import os

OUT_DIR = os.path.dirname(os.path.abspath(__file__))
DT = 0.01  # 100 Hz smooth CSV sampling


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def trap_profile_1d(t: float, stroke: float, v_peak: float, accel: float):
    """Symmetric trapezoidal reciprocating 1D profile on [-stroke/2, +stroke/2]."""
    t_acc = v_peak / accel
    d_acc = 0.5 * accel * t_acc * t_acc
    if 2.0 * d_acc >= stroke:
        t_acc = math.sqrt(stroke / accel)
        t_cruise = 0.0
        v_eff = accel * t_acc
    else:
        t_cruise = (stroke - 2.0 * d_acc) / v_peak
        v_eff = v_peak
    t_trip = 2.0 * t_acc + t_cruise
    t_cycle = 2.0 * t_trip
    tau = t % t_cycle
    sign = 1.0
    if tau >= t_trip:
        tau -= t_trip
        sign = -1.0

    if tau < t_acc:
        d = 0.5 * accel * tau * tau
        v = accel * tau
    elif tau < t_acc + t_cruise:
        dt_c = tau - t_acc
        d = d_acc + v_eff * dt_c
        v = v_eff
    else:
        dt_d = tau - (t_acc + t_cruise)
        v = max(0.0, v_eff - accel * dt_d)
        d = stroke - 0.5 * accel * (t_trip - tau) ** 2

    if sign > 0:
        s = -0.5 * stroke + d
        vs = v
    else:
        s = 0.5 * stroke - d
        vs = -v
    return s, vs, t_trip


def write_csv(path: str, rows):
    with open(path, "w", encoding="utf-8") as f:
        f.write("t_s,x_ros,y_ros,z_ros,vx_ros,vy_ros,yaw_ros,vyaw_ros,vz_ros\n")
        for r in rows:
            f.write(",".join(f"{v:.6f}" for v in r) + "\n")

    dists = [math.hypot(r[1], r[2]) for r in rows]
    hspeeds = [math.hypot(r[4], r[5]) for r in rows]
    zs = [r[3] for r in rows]
    vyaws = [r[7] for r in rows]
    print(
        f"{os.path.basename(path):30s} | N={len(rows):4d} T={rows[-1][0]:5.2f}s | "
        f"dist=[{min(dists):.2f},{max(dists):.2f}]m | "
        f"vh_avg={sum(hspeeds)/len(hspeeds):.2f} vh_max={max(hspeeds):.2f} m/s | "
        f"z=[{min(zs):.2f},{max(zs):.2f}]m | "
        f"vyaw=[{min(vyaws):.2f},{max(vyaws):.2f}] rad/s"
    )


def gen_d1():
    """D1: Static shooting at linear rail + 6.4 rad/s spin."""
    rows = []
    stroke = 3.0
    v_peak = 1.45
    accel = 1.85
    _, _, t_trip = trap_profile_1d(0.0, stroke, v_peak, accel)
    t_total = 2.0 * t_trip
    n = int(round(t_total / DT))
    vyaw = 6.4
    for i in range(n + 1):
        t = i * DT
        y, vy, _ = trap_profile_1d(t, stroke, v_peak, accel)
        yaw = wrap_pi(vyaw * t)
        rows.append((t, 3.20, y, 0.0, 0.0, vy, yaw, vyaw, 0.0))
    write_csv(os.path.join(OUT_DIR, "dynamics_d1_rail_spin.csv"), rows)


def gen_d2():
    """D2: Static shooting at high-speed ramp jump (needs DAEDALUS_TRAJ_USE_Z=1)."""
    g = 9.81
    v_h = 3.05
    t_acc = 0.35
    d_acc = 0.5 * v_h * t_acc
    t_ramp = 0.30
    d_ramp = v_h * t_ramp
    z0 = 0.33
    vz0 = 1.70
    t_air = (vz0 + math.sqrt(vz0 * vz0 + 2.0 * g * z0)) / g
    d_air = v_h * t_air
    t_dec = 0.40
    d_dec = 0.5 * v_h * t_dec
    t_dwell = 0.25
    t_half = t_acc + t_ramp + t_air + t_dec + t_dwell
    d_total = d_acc + d_ramp + d_air + d_dec

    def ramp_z_vz(tau: float):
        u = tau / t_ramp
        h01 = -2.0 * u**3 + 3.0 * u**2
        h11 = u**3 - u**2
        dh01 = (-6.0 * u**2 + 6.0 * u) / t_ramp
        dh11 = (3.0 * u**2 - 2.0 * u) / t_ramp
        z = h01 * z0 + h11 * (vz0 * t_ramp)
        vz = dh01 * z0 + dh11 * (vz0 * t_ramp)
        return max(0.0, z), vz

    angle = math.radians(22.0)
    cx = 2.25
    t_cycle = 2.0 * t_half
    n = int(round(t_cycle / DT))
    rows = []
    for i in range(n + 1):
        t = i * DT
        tau = t % t_cycle
        sign = 1.0
        if tau >= t_half:
            tau -= t_half
            sign = -1.0

        if tau < t_acc:
            d = 0.5 * (v_h / t_acc) * tau * tau
            v = (v_h / t_acc) * tau
            z, vz = 0.0, 0.0
        elif tau < t_acc + t_ramp:
            tr = tau - t_acc
            d = d_acc + v_h * tr
            v = v_h
            z, vz = ramp_z_vz(tr)
        elif tau < t_acc + t_ramp + t_air:
            ta = tau - (t_acc + t_ramp)
            d = d_acc + d_ramp + v_h * ta
            v = v_h
            z = max(0.0, z0 + vz0 * ta - 0.5 * g * ta * ta)
            vz = vz0 - g * ta
        elif tau < t_acc + t_ramp + t_air + t_dec:
            td = tau - (t_acc + t_ramp + t_air)
            v = max(0.0, v_h * (1.0 - td / t_dec))
            d = d_acc + d_ramp + d_air + v_h * td - 0.5 * (v_h / t_dec) * td * td
            z, vz = 0.0, 0.0
        else:
            d = d_total
            v = 0.0
            z, vz = 0.0, 0.0

        s = (-0.5 * d_total + d) if sign > 0 else (0.5 * d_total - d)
        vs = v * sign
        x = cx + s * math.sin(angle)
        y = s * math.cos(angle)
        vx = vs * math.sin(angle)
        vy = vs * math.cos(angle)
        rows.append((t, x, y, z, vx, vy, 0.0, 0.0, vz))

    write_csv(os.path.join(OUT_DIR, "dynamics_d2_ramp_jump.csv"), rows)


def gen_d3():
    """D3: Self spin (7.85 rad/s) shooting at oblique linear rail + 6.4 rad/s spin."""
    rows = []
    stroke = 3.0
    v_peak = 1.50
    accel = 2.20
    _, _, t_trip = trap_profile_1d(0.0, stroke, v_peak, accel)
    t_total = 2.0 * t_trip
    n = int(round(t_total / DT))
    vyaw = 6.4
    angle = math.radians(52.0)
    cx = 3.20
    for i in range(n + 1):
        t = i * DT
        s, vs, _ = trap_profile_1d(t, stroke, v_peak, accel)
        x = cx + s * math.sin(angle)
        y = s * math.cos(angle)
        vx = vs * math.sin(angle)
        vy = vs * math.cos(angle)
        yaw = wrap_pi(vyaw * t)
        rows.append((t, x, y, 0.0, vx, vy, yaw, vyaw, 0.0))
    write_csv(os.path.join(OUT_DIR, "dynamics_d3_self_spin_rail.csv"), rows)


def gen_d4():
    """D4: Dual spin duel (self wheel-leg 9.4 rad/s, enemy 4.5 rad/s, slight drift)."""
    rows = []
    t_total = 12.0
    n = int(round(t_total / DT))
    vyaw = 4.5
    wx = 2.0 * math.pi / 6.0
    wy = 2.0 * math.pi / 4.0
    for i in range(n + 1):
        t = i * DT
        x = 2.40 + 0.25 * math.sin(wx * t)
        y = 0.20 * math.sin(wy * t + 0.7)
        vx = 0.25 * wx * math.cos(wx * t)
        vy = 0.20 * wy * math.cos(wy * t + 0.7)
        yaw = wrap_pi(vyaw * t)
        rows.append((t, x, y, 0.0, vx, vy, yaw, vyaw, 0.0))
    write_csv(os.path.join(OUT_DIR, "dynamics_d4_dual_spin.csv"), rows)


def gen_d5():
    """D5: Static shooting at wheel-legged lateral weave + vertical leg bounce (needs DAEDALUS_TRAJ_USE_Z=1)."""
    rows = []
    t_total = 12.0
    n = int(round(t_total / DT))
    wy = 2.0 * math.pi / 2.25
    wx = 2.0 * math.pi / 4.0
    wz = 2.0 * math.pi / 1.50
    for i in range(n + 1):
        t = i * DT
        x = 2.50 + 0.18 * math.sin(wx * t)
        y = 0.50 * math.sin(wy * t)
        vx = 0.18 * wx * math.cos(wx * t)
        vy = 0.50 * wy * math.cos(wy * t)
        z = 0.11 * (1.0 - math.cos(wz * t))
        vz = 0.11 * wz * math.sin(wz * t)
        rows.append((t, x, y, z, vx, vy, 0.0, 0.0, vz))
    write_csv(os.path.join(OUT_DIR, "dynamics_d5_wheel_leg_jump.csv"), rows)


if __name__ == "__main__":
    gen_d1()
    gen_d2()
    gen_d3()
    gen_d4()
    gen_d5()
