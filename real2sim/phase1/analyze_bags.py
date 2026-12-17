#!/usr/bin/env python3
"""Passive real-bag SysID and zero-phase opponent trajectory reconstruction.

The three TF-bearing traces produce daedalus_sim CsvTrajectory files. mix.csv is
used for camera/detection statistics only because it deliberately has no TF/PnP.
No causal filter is used for exported trajectories or their derivatives.
"""

import csv
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml
from scipy.optimize import minimize_scalar
from scipy.signal import butter, coherence, csd, medfilt, savgol_filter, sosfiltfilt, welch

ROOT = Path(__file__).resolve().parents[1]
TRACE_NAMES = ("3m_blue", "3m_red", "5m_blue", "mix")
TRAJ_NAMES = TRACE_NAMES[:3]
ARMOR_PERIOD = np.pi / 2.0  # four visually equivalent armors


@dataclass
class Armor:
    xyz: np.ndarray
    yaw: float
    confidence: float


@dataclass
class Frame:
    stamp: float
    dt: float
    k: np.ndarray
    d: np.ndarray
    has_tf: bool
    gimbal_xyz: np.ndarray
    width: int
    height: int
    armors: list = field(default_factory=list)


def finite(values):
    return np.all(np.isfinite(values))


def read_trace(path):
    frames = []
    with path.open(newline="") as stream:
        for line_no, row in enumerate(csv.reader(stream), 1):
            if not row:
                continue
            if row[0] == "F":
                if len(row) < 35:
                    raise ValueError(f"{path}:{line_no}: short F row")
                frames.append(Frame(
                    stamp=float(row[1]), dt=float(row[2]),
                    k=np.array([float(v) for v in row[3:7]]),
                    d=np.array([float(v) for v in row[7:12]]),
                    has_tf=bool(int(row[12])),
                    gimbal_xyz=np.array([float(v) for v in row[13:16]]),
                    width=int(row[33]), height=int(row[34])))
            elif row[0] == "A":
                if not frames or len(row) < 20:
                    raise ValueError(f"{path}:{line_no}: orphan/short A row")
                frames[-1].armors.append(Armor(
                    xyz=np.array([float(v) for v in row[14:17]]),
                    yaw=float(row[17]), confidence=float(row[5])))
    if len(frames) < 2:
        raise ValueError(f"{path}: fewer than two frames")
    return frames


def q(values, quantiles=(50, 95, 99)):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if not len(values):
        return {p: float("nan") for p in quantiles}
    return {p: float(v) for p, v in zip(quantiles, np.percentile(values, quantiles))}


def odd_window(dt, duration_s, n, poly=3):
    window = max(5, int(round(duration_s / dt)) | 1)
    window = min(window, n - 1 if n % 2 == 0 else n)
    if window <= poly:
        raise ValueError("not enough samples for Savitzky-Golay filter")
    return window


def interp_columns(t, values):
    values = np.asarray(values, dtype=float)
    valid = np.all(np.isfinite(values), axis=1)
    if valid.sum() < 2:
        raise ValueError("not enough finite observations to interpolate")
    return np.column_stack([np.interp(t, t[valid], values[valid, j])
                            for j in range(values.shape[1])])


def dropout_stats(frames):
    runs = []
    start = None
    for i, frame in enumerate(frames + [None]):
        missing = frame is not None and not frame.armors
        if missing and start is None:
            start = i
        elif not missing and start is not None:
            runs.append((start, i - 1))
            start = None
    durations = [frames[b].stamp - frames[a].stamp + np.median(np.diff(
        [f.stamp for f in frames])) for a, b in runs]
    return len(runs), max(durations, default=0.0), sum(b - a + 1 for a, b in runs)


def radius_fit(frames):
    multi = []
    for frame in frames:
        obs = [a for a in frame.armors if frame.has_tf and finite(a.xyz) and np.isfinite(a.yaw)]
        if len(obs) >= 2:
            p = np.array([a.xyz[:2] for a in obs])
            normal = np.array([[np.cos(a.yaw), np.sin(a.yaw)] for a in obs])
            multi.append((p, normal))

    def objective(radius):
        variances = []
        for p, normal in multi:
            centers = p + radius * normal
            variances.append(np.mean(np.sum((centers - centers.mean(axis=0)) ** 2, axis=1)))
        return float(np.median(variances))

    if not multi:
        return 0.2, np.array([])
    fit = minimize_scalar(objective, bounds=(0.10, 0.45), method="bounded")
    radius = float(fit.x)
    per_frame = []
    for p, normal in multi:
        # p_i = center - radius * normal_i; solve center and radius jointly.
        design = np.zeros((2 * len(p), 3))
        target = p.reshape(-1)
        for i, n in enumerate(normal):
            design[2 * i] = [1.0, 0.0, -n[0]]
            design[2 * i + 1] = [0.0, 1.0, -n[1]]
        solution, _, _, _ = np.linalg.lstsq(design, target, rcond=None)
        residual = np.linalg.norm(design @ solution - target) / np.sqrt(len(target))
        if 0.05 <= solution[2] <= 0.60 and residual < 0.30:
            per_frame.append(solution[2])
    return radius, np.array(per_frame)


def reversal_count(t, velocity):
    velocity = np.asarray(velocity)
    threshold = max(0.5, 0.05 * np.percentile(np.abs(velocity), 95))
    state = 0
    last_reversal = -np.inf
    count = 0
    for ti, value in zip(t, velocity):
        if state == 0 and abs(value) >= threshold:
            state = 1 if value > 0 else -1
        elif state and value * state <= -threshold and ti - last_reversal >= 0.10:
            state *= -1
            last_reversal = ti
            count += 1
    return count, threshold


def associate_armor_yaw(stamps, observations):
    """Symmetric four-armor association with rate prediction and innovation gating.

    Averaging all armor phasors is unstable when single-/double-board PnP biases
    alternate. Each pass instead selects the candidate closest to its predicted
    continuous phase. Forward/backward passes are averaged before zero-phase SG.
    """
    period = ARMOR_PERIOD
    valid = np.array([len(obs) > 0 for obs in observations])
    phasors = np.array([np.exp(4j * np.asarray(obs)).mean() if len(obs) else np.nan + 0j
                        for obs in observations])
    phase = np.angle(phasors[valid]) / 4.0
    unwrapped = np.unwrap(4.0 * phase) / 4.0
    guide = np.interp(stamps, stamps[valid], unwrapped)
    rejected = [0, 0]

    def one_pass(reverse):
        indices = np.arange(len(stamps) - 1, -1, -1) if reverse else np.arange(len(stamps))
        first = indices[0]
        initial = indices[:min(80, len(indices))]
        rate = float(np.polyfit(stamps[initial] - stamps[first], guide[initial], 1)[0])
        rate = float(np.clip(rate, -20.0, 20.0))
        output = np.full(len(stamps), np.nan)
        yaw = guide[first]
        output[first] = yaw
        last = first
        direction = -1.0 if reverse else 1.0
        for k in indices[1:]:
            dt = abs(stamps[k] - stamps[last])
            predicted = yaw + direction * rate * dt
            obs = observations[k]
            if len(obs):
                candidates = np.array([
                    value + period * np.round((predicted - value) / period) for value in obs])
                errors = np.abs(candidates - predicted)
                best = candidates[int(np.argmin(errors))]
                innovation = best - predicted
                if abs(innovation) <= 0.50:
                    yaw = best
                    # 50 rad/s^2 association bound suppresses one-frame PnP jumps
                    # while still allowing sustained physical braking/reversals.
                    rate_delta = direction * 0.10 * innovation / dt
                    rate += np.clip(rate_delta, -50.0 * dt, 50.0 * dt)
                    rate = float(np.clip(rate, -20.0, 20.0))
                else:
                    yaw = predicted
                    rejected[reverse] += 1
            else:
                yaw = predicted
            output[k] = yaw
            last = k
        return output

    forward = one_pass(False)
    backward = one_pass(True)
    backward += np.median(forward - backward)
    return 0.5 * (forward + backward), sum(rejected) / max(1, 2 * int(valid.sum()))


def build_trajectory(name, frames):
    radius, per_frame_radius = radius_fit(frames)
    raw_centers = []
    armor_distances = []
    observations = []
    for frame in frames:
        obs = [a for a in frame.armors if frame.has_tf and finite(a.xyz) and np.isfinite(a.yaw)]
        if obs:
            candidates = []
            for armor in obs:
                normal = np.array([np.cos(armor.yaw), np.sin(armor.yaw), 0.0])
                candidates.append(armor.xyz + radius * normal - frame.gimbal_xyz)
                armor_distances.append(np.linalg.norm((armor.xyz - frame.gimbal_xyz)[:2]))
            raw_centers.append(np.median(candidates, axis=0))
            observations.append(np.array([a.yaw for a in obs]))
        else:
            raw_centers.append(np.full(3, np.nan))
            observations.append(np.array([]))

    stamps = np.array([f.stamp for f in frames])
    t_original = stamps - stamps[0]
    dt = (stamps[-1] - stamps[0]) / (len(stamps) - 1)
    t = np.arange(len(frames)) * dt
    centers = interp_columns(t_original, np.array(raw_centers))
    centers = np.column_stack([np.interp(t, t_original, centers[:, j]) for j in range(3)])
    centers = np.column_stack([medfilt(centers[:, j], 5) for j in range(3)])
    center_window = odd_window(dt, 0.40, len(t))
    centers = savgol_filter(centers, center_window, 3, axis=0)
    velocities = savgol_filter(centers, center_window, 3, deriv=1, delta=dt, axis=0)

    yaw_original, rejected_fraction = associate_armor_yaw(stamps, observations)
    yaw = np.interp(t, t_original, yaw_original)
    yaw_window = odd_window(dt, 0.50, len(t))
    yaw = savgol_filter(yaw, yaw_window, 3)
    vyaw = savgol_filter(yaw, yaw_window, 3, deriv=1, delta=dt)

    # A constant rigid transform puts the shooter at (0,0) and the median target
    # bearing on +x. It preserves all relative distances, velocities and vyaw.
    phi = np.arctan2(np.median(centers[:, 1]), np.median(centers[:, 0]))
    c, s = np.cos(phi), np.sin(phi)
    x = c * centers[:, 0] + s * centers[:, 1]
    y = -s * centers[:, 0] + c * centers[:, 1]
    vx = c * velocities[:, 0] + s * velocities[:, 1]
    vy = -s * velocities[:, 0] + c * velocities[:, 1]
    y -= np.median(y)
    # Constant x offset is only a guard, never per-sample clipping.
    x_offset = max(0.0, 1.5 - float(np.min(x)))
    if np.max(x + x_offset) > 10.0:
        x_offset -= float(np.max(x + x_offset) - 10.0)
    x += x_offset
    yaw_ros = (yaw - phi + np.pi) % (2.0 * np.pi) - np.pi

    output = np.column_stack([t, x, y, np.zeros(len(t)), vx, vy, yaw_ros, vyaw])
    # SG endpoint derivatives use incomplete polynomial support and can create
    # large non-physical boundary speeds. Export only full-filter-support samples.
    margin = max(center_window, yaw_window) // 2
    output = output[margin:len(output) - margin].copy()
    output[:, 0] -= output[0, 0]
    t, x, y = output[:, 0], output[:, 1], output[:, 2]
    vx, vy, vyaw = output[:, 4], output[:, 5], output[:, 7]
    if len(output) < 200 or not np.all(np.isfinite(output)):
        raise ValueError(f"{name}: trajectory fails finite-sample requirement")
    if output[0, 0] != 0.0 or np.any(np.diff(output[:, 0]) <= 0):
        raise ValueError(f"{name}: invalid trajectory time base")
    if np.min(x) < 1.5 - 1e-9 or np.max(x) > 10.0 + 1e-9:
        raise ValueError(f"{name}: x_ros outside [1.5, 10.0]")

    out_path = ROOT / "trajectories" / f"{name}_traj.csv"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", newline="") as stream:
        stream.write("t_s,x_ros,y_ros,z_ros,vx_ros,vy_ros,yaw_ros,vyaw_ros\n")
        np.savetxt(stream, output, delimiter=",", fmt="%.9f")

    speed = np.linalg.norm(np.column_stack([vx, vy]), axis=1)
    reversals, reversal_threshold = reversal_count(t, vyaw)
    stats = {
        "samples": len(t), "duration": t[-1], "dt_ms": dt * 1000.0,
        "radius": radius, "radius_q": q(per_frame_radius, (5, 50, 95)),
        "distance_q": q(armor_distances, (5, 50, 95)),
        "speed_q": q(speed, (50, 95, 99)), "vyaw_q": q(vyaw, (5, 50, 95)),
        "abs_vyaw_q": q(np.abs(vyaw), (50, 95, 99)),
        "reversals": reversals, "reversal_hz": reversals / t[-1],
        "reversal_threshold": reversal_threshold,
        "x_range": (float(np.min(x)), float(np.max(x))),
        "y_range": (float(np.min(y)), float(np.max(y))),
        "z_relative_median": float(np.median(centers[:, 2])),
        "rotation_rad": float(phi), "x_offset": float(x_offset),
        "center_window": center_window, "yaw_window": yaw_window,
        "yaw_rejected_pct": 100.0 * rejected_fraction,
        "path": out_path,
    }
    # Smooth shooter-relative center in the original odom orientation is the
    # independent bearing reference used for gimbal tracking analysis.
    reference = {
        "t": stamps[0] + np.arange(len(frames)) * dt, "center": centers,
        "bearing": np.unwrap(np.arctan2(centers[:, 1], centers[:, 0])),
    }
    return stats, reference


def lowpass(values, fs, cutoff=20.0):
    sos = butter(4, cutoff / (0.5 * fs), btype="low", output="sos")
    return sosfiltfilt(sos, values, axis=0)


def tracking_bandwidth(t, reference, measured):
    n = len(t)
    fs = 1.0 / np.median(np.diff(t))
    nperseg = min(512, n)
    f, pxx = welch(reference - reference.mean(), fs=fs, nperseg=nperseg)
    _, pxy = csd(reference - reference.mean(), measured - measured.mean(),
                 fs=fs, nperseg=nperseg)
    _, coh = coherence(reference - reference.mean(), measured - measured.mean(),
                       fs=fs, nperseg=nperseg)
    total = np.trapz(pxx, f)
    excitation_bw = float(f[np.searchsorted(np.cumsum(pxx), 0.95 * np.sum(pxx))]) \
        if np.sum(pxx) > 0 and total > 0 else float("nan")
    usable = (f >= 0.2) & (coh >= 0.60) & (pxx > 0.01 * np.max(pxx))
    if not np.any(usable):
        return excitation_bw, float("nan")
    transfer = np.abs(pxy / np.maximum(pxx, 1e-20))
    low = usable & (f <= max(0.6, f[usable][0] + 0.2))
    gain0 = np.median(transfer[low]) if np.any(low) else np.median(transfer[usable])
    passed = usable & (transfer >= gain0 / np.sqrt(2.0))
    bandwidth = float(np.max(f[passed])) if np.any(passed) else float("nan")
    return excitation_bw, bandwidth


def estimate_lag(t, reference, measured):
    ref = lowpass(reference, 1.0 / np.median(np.diff(t)), 10.0)
    measured = lowpass(measured, 1.0 / np.median(np.diff(t)), 10.0)
    mask = (t >= t[0] + 0.25) & (t <= t[-1] - 0.25)

    def error(lag):
        shifted = np.interp(t - lag, t, ref)
        offset = np.median(measured[mask] - shifted[mask])
        return float(np.mean((measured[mask] - shifted[mask] - offset) ** 2))

    zero_error = error(0.0)
    fit = minimize_scalar(error, bounds=(-0.10, 0.10), method="bounded")
    improvement = 1.0 - fit.fun / max(zero_error, 1e-20)
    observable = np.std(ref[mask]) >= 0.003 and improvement >= 0.05
    return float(fit.x * 1000.0), float(improvement), bool(observable)


def analyze_gimbal(name, reference):
    data = np.genfromtxt(ROOT / "traces" / f"{name}_gimbal.csv", delimiter=",", skip_header=1)
    if data.ndim != 2 or len(data) < 100:
        raise ValueError(f"{name}: insufficient gimbal samples")
    # Many TF messages share the 100 Hz bag timestamp. Circular aggregation
    # avoids zero-dt derivatives and respects yaw wraparound.
    unique = np.unique(data[:, 0])
    angles = np.zeros((len(unique), 3))
    for j in range(3):
        z = np.exp(1j * data[:, j + 1])
        grouped = np.array([z[data[:, 0] == ti].mean() for ti in unique])
        angles[:, j] = np.angle(grouped)
    angles[:, 2] = np.unwrap(angles[:, 2])
    fs = 1.0 / np.median(np.diff(unique))
    t = unique[0] + np.arange(len(unique)) / fs
    sampled = np.column_stack([np.interp(t, unique, angles[:, j]) for j in range(3)])
    smooth = lowpass(sampled, fs, 20.0)
    dt = 1.0 / fs
    window = odd_window(dt, 0.08, len(t))
    rates = savgol_filter(smooth, window, 3, deriv=1, delta=dt, axis=0)
    accels = savgol_filter(smooth, window, 3, deriv=2, delta=dt, axis=0)
    residual = sampled - smooth

    ref = np.interp(t, reference["t"], reference["bearing"])
    yaw = np.interp(t, t, smooth[:, 2])
    excitation_bw, bandwidth = tracking_bandwidth(t, ref, yaw)
    lag_ms, lag_improvement, lag_observable = estimate_lag(t, ref, yaw)
    return {
        "raw_samples": len(data), "unique_samples": len(unique), "fs": fs,
        "rate_q": q(np.abs(rates[:, 2]), (50, 95, 99)),
        "pitch_rate_q": q(np.abs(rates[:, 1]), (50, 95, 99)),
        "acc_q": q(np.abs(accels[:, 2]), (50, 95, 99)),
        "pitch_acc_q": q(np.abs(accels[:, 1]), (50, 95, 99)),
        "rate_p999": float(np.percentile(np.abs(rates[:, 2]), 99.9)),
        "pitch_rate_p999": float(np.percentile(np.abs(rates[:, 1]), 99.9)),
        "acc_p999": float(np.percentile(np.abs(accels[:, 2]), 99.9)),
        "pitch_acc_p999": float(np.percentile(np.abs(accels[:, 1]), 99.9)),
        "jitter_yaw_deg": float(np.std(residual[:, 2]) * 180.0 / np.pi),
        "jitter_pitch_deg": float(np.std(residual[:, 1]) * 180.0 / np.pi),
        "excitation_bw": excitation_bw, "bandwidth": bandwidth,
        "lag_ms": lag_ms, "lag_improvement": lag_improvement,
        "lag_observable": lag_observable,
    }


def camera_stats(frames):
    stamps = np.array([f.stamp for f in frames])
    dts = np.diff(stamps)
    duration = stamps[-1] - stamps[0]
    k = np.median([f.k for f in frames], axis=0)
    width = int(np.median([f.width for f in frames]))
    height = int(np.median([f.height for f in frames]))
    detected = sum(bool(f.armors) for f in frames)
    tf = sum(f.has_tf for f in frames)
    valid_pnp = sum(any(f.has_tf and finite(a.xyz) for a in f.armors) for f in frames)
    runs, max_dropout, missing = dropout_stats(frames)
    return {
        "frames": len(frames), "armors": sum(len(f.armors) for f in frames),
        "duration": duration, "fps": (len(frames) - 1) / duration,
        "dt_mean_ms": 1000.0 * duration / (len(frames) - 1),
        "dt_std_ms": 1000.0 * float(np.std(dts)),
        "dt_q_ms": q(1000.0 * dts, (50, 95, 99)),
        "dt_max_ms": 1000.0 * float(np.max(dts)),
        "detected": detected, "detect_pct": 100.0 * detected / len(frames),
        "tf": tf, "tf_pct": 100.0 * tf / len(frames), "valid_pnp": valid_pnp,
        "dropout_runs": runs, "dropout_max_ms": 1000.0 * max_dropout,
        "dropout_frames": missing, "k": k, "width": width, "height": height,
        "fov_h": float(2.0 * np.arctan2(width, 2.0 * k[0]) * 180.0 / np.pi),
        "fov_v": float(2.0 * np.arctan2(height, 2.0 * k[1]) * 180.0 / np.pi),
        "confidence_q": q([a.confidence for f in frames for a in f.armors], (5, 50, 95)),
    }


def fmt(value, digits=3):
    return "N/A" if not np.isfinite(value) else f"{value:.{digits}f}"


def write_report(cameras, trajectories, gimbals, env_values, config_k):
    lines = [
        "# Real2Sim Phase 1 — Real-car SysID", "",
        "Generated by `phase1/analyze_bags.py` from the complete traces. "
        "The L0 controller baseline is in `l0_baseline_6115e4a.txt`.", "",
        "## Method and observability", "",
        "- Camera intrinsics are read directly from every `F` row; FOV uses the full 1440×1080 image.",
        "- Opponent centers use `armor_xyz + r·[cos(yaw),sin(yaw)]`, robust multi-armor aggregation, "
        "median outlier rejection and zero-phase Savitzky–Golay smoothing. Velocities and `vyaw` are filter derivatives.",
        "- Four equivalent armors make yaw observable modulo π/2. Symmetric forward/backward prediction associates "
        "the nearest board phase with a 0.50 rad innovation gate before zero-phase smoothing.",
        "- The exported rigid transform subtracts gimbal translation and rotates the median target bearing to +x. "
        "`z_ros=0` because `CsvTrajectory` ignores that column and the simulated chassis is on a flat floor. "
        "Incomplete-support SG boundary samples are discarded before `t_s` is reset to zero.",
        "- `mix.csv` has no TF, so it contributes camera/detection statistics but no metric PnP, gimbal or trajectory estimates.",
        "- Passive bags contain no auto-aim command stream. PID gains and separate inference/communication delays are not identifiable; "
        "their env values retain simulator defaults. Reported lag is target-bearing-to-gimbal response, not command latency.",
        "- Fitted radius is an apparent PnP geometry scale, not a replacement for a mechanical tape measurement.", "",
        "## Camera, timing and detection", "",
        "| trace | frames | armors | duration s | effective FPS | mean dt ms | dt std ms | dt p95 ms | max dt ms | detection % | TF % | dropouts / max ms | fx / fy | FOV H / V deg |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name in TRACE_NAMES:
        s = cameras[name]
        lines.append(f"| {name} | {s['frames']} | {s['armors']} | {s['duration']:.3f} | {s['fps']:.3f} | "
                     f"{s['dt_mean_ms']:.3f} | {s['dt_std_ms']:.3f} | {s['dt_q_ms'][95]:.3f} | "
                     f"{s['dt_max_ms']:.3f} | {s['detect_pct']:.3f} | {s['tf_pct']:.3f} | "
                     f"{s['dropout_runs']} / {s['dropout_max_ms']:.1f} | "
                     f"{s['k'][0]:.2f} / {s['k'][1]:.2f} | {s['fov_h']:.3f} / {s['fov_v']:.3f} |")
    s = cameras[TRAJ_NAMES[0]]
    lines += ["", f"Median intrinsics: `fx={s['k'][0]:.6f}`, `fy={s['k'][1]:.6f}`, "
              f"`cx={s['k'][2]:.6f}`, `cy={s['k'][3]:.6f}`; image `{s['width']}×{s['height']}`. "
              f"Horizontal FOV `{s['fov_h']:.4f}°`, vertical FOV `{s['fov_v']:.4f}°`. "
              f"`extract_cfg.yaml` has `fx={config_k[0]:.6f}`, `fy={config_k[4]:.6f}`, "
              f"`cx={config_k[2]:.6f}`, `cy={config_k[5]:.6f}`. "
              "All F rows in the three TF-bearing traces match these values. "
              f"`mix` has its own bag CameraInfo: `fx={cameras['mix']['k'][0]:.6f}`, "
              f"`fy={cameras['mix']['k'][1]:.6f}`, `cx={cameras['mix']['k'][2]:.6f}`, "
              f"`cy={cameras['mix']['k'][3]:.6f}`; it is not merged into the exported camera profile.", "",
              "Detection dropout means frames with zero accepted armors; TF gaps are reported separately. "
              "Offline detection is 100% on these bags and must not be interpreted as an online tracking guarantee.", "",
              "## Gimbal response", "",
              "Rates/accelerations use duplicate-stamp aggregation, 20 Hz zero-phase low-pass and an 80 ms SG derivative window. "
              "Jitter is RMS residual above that low-pass. `Excitation BW95` describes target-bearing motion; "
              "`closed-loop BW` is reported only where coherent input/output identification is possible.", "",
              "| trace | raw / unique TF | TF Hz | yaw rate p50 / p95 / p99 rad/s | yaw accel p95 / p99 rad/s² | jitter yaw / pitch deg RMS | excitation BW95 Hz | closed-loop BW Hz | response lag ms (improvement) |",
              "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for name in TRAJ_NAMES:
        g = gimbals[name]
        lag = f"{g['lag_ms']:.2f} ({100*g['lag_improvement']:.1f}%)" if g['lag_observable'] else "not observable"
        lines.append(f"| {name} | {g['raw_samples']} / {g['unique_samples']} | {g['fs']:.2f} | "
                     f"{g['rate_q'][50]:.3f} / {g['rate_q'][95]:.3f} / {g['rate_q'][99]:.3f} | "
                     f"{g['acc_q'][95]:.2f} / {g['acc_q'][99]:.2f} | "
                     f"{g['jitter_yaw_deg']:.5f} / {g['jitter_pitch_deg']:.5f} | "
                     f"{fmt(g['excitation_bw'])} | {fmt(g['bandwidth'])} | {lag} |")
    lines += ["", "A positive response lag means gimbal angle follows the reconstructed target bearing. "
              "It includes estimator, actuator and measurement effects and is intentionally not copied to `DAEDALUS_CMD_DELAY_MS`.", "",
              "## Opponent motion and armor geometry", "",
              "| trace | apparent radius fit m | per-frame radius p5 / p50 / p95 m | armor distance p5 / p50 / p95 m | speed p50 / p95 / p99 m/s | abs(vyaw) p50 / p95 / p99 rad/s | reversals / Hz |",
              "|---|---:|---:|---:|---:|---:|---:|"]
    for name in TRAJ_NAMES:
        s = trajectories[name]
        lines.append(f"| {name} | {s['radius']:.4f} | {s['radius_q'][5]:.3f} / {s['radius_q'][50]:.3f} / {s['radius_q'][95]:.3f} | "
                     f"{s['distance_q'][5]:.3f} / {s['distance_q'][50]:.3f} / {s['distance_q'][95]:.3f} | "
                     f"{s['speed_q'][50]:.3f} / {s['speed_q'][95]:.3f} / {s['speed_q'][99]:.3f} | "
                     f"{s['abs_vyaw_q'][50]:.3f} / {s['abs_vyaw_q'][95]:.3f} / {s['abs_vyaw_q'][99]:.3f} | "
                     f"{s['reversals']} / {s['reversal_hz']:.4f} |")
    lines += ["", f"Spin reversals require crossing ±max(0.5 rad/s, 5% of each trace's |vyaw| p95) with 100 ms dwell. "
              "This suppresses zero-crossing noise. Signed `vyaw` quantiles remain in the generated trajectory CSV.", "",
              "## Exported trajectory validation", "",
              "| file | samples | duration s | dt ms | x min / max m | y min / max m | finite | t0 | SG windows center / yaw (samples) | rejected yaw assoc. % |",
              "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for name in TRAJ_NAMES:
        s = trajectories[name]
        lines.append(f"| `trajectories/{name}_traj.csv` | {s['samples']} | {s['duration']:.3f} | {s['dt_ms']:.4f} | "
                     f"{s['x_range'][0]:.3f} / {s['x_range'][1]:.3f} | {s['y_range'][0]:.3f} / {s['y_range'][1]:.3f} | "
                     f"yes | 0.0 | {s['center_window']} / {s['yaw_window']} | {s['yaw_rejected_pct']:.2f} |")
    lines += ["", "Center smoothing uses a 0.40 s SG window; yaw/`vyaw` uses 0.50 s. "
              "These windows trade transient attenuation for rejection of alternating single-/double-board PnP bias.", "",
              "## Calibrated profile and domain gaps", "",
              "`real_car_profile.env` uses only variable names read by `daedalus_sim`/`eval_client` and propagated by the run scripts.", "",
              "| variable | value | provenance |", "|---|---:|---|"]
    provenance = {
        "DAEDALUS_CAMERA_FOV_DEG": "full-image vertical FOV from real K",
        "DAEDALUS_FIXED_DT_MS": "duration-weighted camera mean frame period",
        "DAEDALUS_NOISE_PROFILE": "enables calibrated jitter/dropout plus default unobserved noise terms",
        "DAEDALUS_GIMBAL_JITTER_YAW_DEG": "pooled high-frequency gimbal residual RMS",
        "DAEDALUS_GIMBAL_JITTER_PITCH_DEG": "pooled high-frequency gimbal residual RMS",
        "DAEDALUS_GIMBAL_MAX_RATE": "simulator unthrottled default; passive-bag slew too low to identify cap",
        "DAEDALUS_GIMBAL_MAX_YAW_ACC": "simulator unthrottled default; passive-bag accel too low to identify cap",
        "DAEDALUS_GIMBAL_MAX_PITCH_ACC": "simulator unthrottled default; passive-bag accel too low to identify cap",
        "DAEDALUS_IMG_DROPOUT_PROB": "zero detector-empty frames in all four complete traces",
        "DAEDALUS_GIMBAL_KP": "simulator default; not observable from passive bags",
        "DAEDALUS_GIMBAL_KI": "simulator default; not observable from passive bags",
        "DAEDALUS_GIMBAL_KD": "simulator default; not observable from passive bags",
        "DAEDALUS_GIMBAL_PITCH_KP": "simulator default; not observable from passive bags",
        "DAEDALUS_GIMBAL_PITCH_KI": "simulator default; not observable from passive bags",
        "DAEDALUS_GIMBAL_PITCH_KD": "simulator default; not observable from passive bags",
        "DAEDALUS_CMD_DELAY_MS": "simulator realistic default; command stream absent",
        "DAEDALUS_CMD_DELAY_JITTER_MS": "simulator realistic default; command stream absent",
        "DAEDALUS_INFER_DELAY_MS": "suite default; inference timestamps absent",
    }
    for key, value in env_values.items():
        lines.append(f"| `{key}` | `{value}` | {provenance.get(key, 'configuration')} |")
    lines += ["",
              "1. **Timing:** real image stamps alternate on a 10 ms clock around the mean period; simulation uses a fixed step. "
              "The profile matches mean throughput, not that quantization pattern.",
              "2. **Optics:** simulation exposes vertical FOV but not real `fx/fy/cx/cy` asymmetry or distortion coefficients. "
              "FOV matching therefore cannot reproduce every pixel exactly.",
              "3. **Geometry:** apparent multi-armor radius is inflated by PnP depth/yaw errors. Exported centers are filtered observations, not ground truth.",
              "4. **Detection:** offline gamma-0.5 detection has no empty frames; `DAEDALUS_IMG_DROPOUT_PROB=0` matches these traces only. "
              "Photometric gain/bias/pixel noise and motion blur cannot be identified from CSV detections and remain simulator defaults.",
              "5. **Control:** real PID gains, inference delay and packet delay require command/excitation logs. The profile leaves those at explicit defaults; "
              "measured response lag is diagnostic only.",
              "6. **TF:** the three trajectory bags have 99.75–100% per-frame TF coverage; missing PnP samples are interpolated before zero-phase filtering. "
              "`mix` has 0% TF and is correctly excluded from metric reconstruction.", ""]
    (ROOT / "sysid_report.md").write_text("\n".join(lines))


def main():
    config = yaml.safe_load((ROOT / "phase1" / "extract_cfg.yaml").read_text())
    config_k = config["camera_matrix"]
    traces = {name: read_trace(ROOT / "traces" / f"{name}.csv") for name in TRACE_NAMES}
    cameras = {name: camera_stats(frames) for name, frames in traces.items()}
    expected = np.array([config_k[0], config_k[4], config_k[2], config_k[5]])
    for name in TRAJ_NAMES:
        observed = np.array([f.k for f in traces[name]])
        if not np.allclose(observed, expected, rtol=0.0, atol=1e-5):
            raise ValueError(f"{name}: F-row intrinsics differ from extract_cfg.yaml")
    # mix has a different CameraInfo calibration and no TF. Verify its F rows
    # are internally consistent, but do not merge its optics into the profile.
    mix_k = np.array([f.k for f in traces["mix"]])
    if not np.allclose(mix_k, np.median(mix_k, axis=0), rtol=0.0, atol=1e-5):
        raise ValueError("mix: inconsistent F-row intrinsics")

    trajectories = {}
    references = {}
    for name in TRAJ_NAMES:
        trajectories[name], references[name] = build_trajectory(name, traces[name])
    gimbals = {name: analyze_gimbal(name, references[name]) for name in TRAJ_NAMES}

    # Match the complete acquisition set's mean frame period, weighted by duration.
    total_intervals = sum(cameras[n]["frames"] - 1 for n in TRACE_NAMES)
    total_duration = sum(cameras[n]["duration"] for n in TRACE_NAMES)
    fixed_dt_ms = 1000.0 * total_duration / total_intervals
    pooled_fov = float(np.mean([cameras[n]["fov_v"] for n in TRAJ_NAMES]))
    jitter_yaw = float(np.sqrt(np.mean([gimbals[n]["jitter_yaw_deg"] ** 2 for n in TRAJ_NAMES])))
    jitter_pitch = float(np.sqrt(np.mean([gimbals[n]["jitter_pitch_deg"] ** 2 for n in TRAJ_NAMES])))
    # Passive bags show very low gimbal excitation (p95 <= 0.05 rad/s), so actuator
    # saturation limits cannot be identified from them; keep unthrottled sim defaults.
    max_rate = 25.0
    max_yaw_acc = 0.0
    max_pitch_acc = 0.0
    env_values = {
        "DAEDALUS_CAMERA_FOV_DEG": f"{pooled_fov:.6f}",
        "DAEDALUS_FIXED_DT_MS": f"{fixed_dt_ms:.6f}",
        "DAEDALUS_NOISE_PROFILE": "realistic",
        "DAEDALUS_GIMBAL_JITTER_YAW_DEG": f"{jitter_yaw:.6f}",
        "DAEDALUS_GIMBAL_JITTER_PITCH_DEG": f"{jitter_pitch:.6f}",
        "DAEDALUS_GIMBAL_MAX_RATE": f"{max_rate:.6f}",
        "DAEDALUS_GIMBAL_MAX_YAW_ACC": f"{max_yaw_acc:.6f}",
        "DAEDALUS_GIMBAL_MAX_PITCH_ACC": f"{max_pitch_acc:.6f}",
        "DAEDALUS_IMG_DROPOUT_PROB": "0.000000",
        "DAEDALUS_GIMBAL_KP": "24.000000",
        "DAEDALUS_GIMBAL_KI": "0.000000",
        "DAEDALUS_GIMBAL_KD": "0.050000",
        "DAEDALUS_GIMBAL_PITCH_KP": "24.000000",
        "DAEDALUS_GIMBAL_PITCH_KI": "0.000000",
        "DAEDALUS_GIMBAL_PITCH_KD": "0.050000",
        "DAEDALUS_CMD_DELAY_MS": "10.000000",
        "DAEDALUS_CMD_DELAY_JITTER_MS": "1.500000",
        "DAEDALUS_INFER_DELAY_MS": "18.000000",
    }
    env_lines = [
        "# Generated by phase1/analyze_bags.py; source this file before run_eval.sh.",
        "# PID gains and delays are explicit simulator defaults, not passive-bag identifications.",
    ]
    env_lines += [f"export {key}={value}" for key, value in env_values.items()]
    (ROOT / "real_car_profile.env").write_text("\n".join(env_lines) + "\n")
    write_report(cameras, trajectories, gimbals, env_values, config_k)

    print(f"PROFILE fov_y={pooled_fov:.4f}deg fixed_dt={fixed_dt_ms:.4f}ms "
          f"jitter_yaw={jitter_yaw:.5f}deg jitter_pitch={jitter_pitch:.5f}deg")
    print(f"PROFILE max_rate={max_rate:.3f}rad/s max_yaw_acc={max_yaw_acc:.3f} "
          f"max_pitch_acc={max_pitch_acc:.3f}rad/s^2")
    for name in TRACE_NAMES:
        s = cameras[name]
        print(f"CAMERA {name} frames={s['frames']} fps={s['fps']:.3f} "
              f"dt_std_ms={s['dt_std_ms']:.3f} detect={s['detect_pct']:.3f}% tf={s['tf_pct']:.3f}%")
    for name in TRAJ_NAMES:
        s = trajectories[name]
        print(f"TRAJ {name} n={s['samples']} duration={s['duration']:.3f}s "
              f"x=[{s['x_range'][0]:.3f},{s['x_range'][1]:.3f}] "
              f"speed_p95={s['speed_q'][95]:.3f} abs_vyaw_p95={s['abs_vyaw_q'][95]:.3f} "
              f"radius={s['radius']:.3f} reversals={s['reversals']}")
        g = gimbals[name]
        print(f"GIMBAL {name} rate_p95={g['rate_q'][95]:.3f} acc_p95={g['acc_q'][95]:.3f} "
              f"bandwidth={fmt(g['bandwidth'])}Hz lag_ms={g['lag_ms']:.2f} "
              f"lag_observable={g['lag_observable']}")


if __name__ == "__main__":
    main()
