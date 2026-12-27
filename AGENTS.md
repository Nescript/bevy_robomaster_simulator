# Daedalus Simulator Agent Guide

Daedalus is the anti-cheat Bevy + Avian closed-loop RoboMaster simulator used to benchmark `dx_track` (`sp_vision_25`) via Talos shared-memory IPC (`eval_client/daedalus_eval`).

## Build Commands

- **Host simulator (Release, required for eval)**:
  ```bash
  PKG_CONFIG_PATH="$PWD/.pkgconfig" LIBRARY_PATH="$PWD/.pkgconfig" \
    cargo build --release --no-default-features --features talos
  ```
- **Eval client inside `ros1_noetic_dev` container** (rebuild after `dx_track/sp_vision_25` or `eval_client/` changes):
  ```bash
  docker exec ros1_noetic_dev bash -lc '
    cmake -S /home/nesc/track_ws/daedalus_sim/eval_client \
          -B /home/nesc/track_ws/daedalus_sim/eval_client/build \
          -DSP_VISION_DIR=/home/nesc/track_ws/src/dx_track/sp_vision_25 &&
    cmake --build /home/nesc/track_ws/daedalus_sim/eval_client/build -j$(nproc)
  '
  ```

## Standard Evaluation Commands

Always keep anti-cheat flags enabled (`DAEDALUS_STRICT_ARMOR_HIT=1`, `DAEDALUS_AERO_ENABLED=1`, `DAEDALUS_LOCKSTEP=1`, `DAEDALUS_NOISE_PROFILE=realistic`). Default measured NUC inference delay is `12.0 ms` (standard NUC) or `6.0 ms` (high-perf NUC), with unbiased nearest-tick delay rounding.

- **Core suite (`C0–C5`)**:
  ```bash
  DAEDALUS_JOBS=2 DAEDALUS_LOCKSTEP=1 DAEDALUS_FIXED_DT_MS=16.667 DAEDALUS_INFER_DELAY_MS=12.0 \
    ./run_suite.sh ./eval_client/build/daedalus_eval realistic 42 12 2 "C0 C1 C2 C3 C4 C5"
  ```
- **RM2026 Finals combat suite (`M1–M6`)**:
  ```bash
  DAEDALUS_JOBS=2 DAEDALUS_LOCKSTEP=1 DAEDALUS_FIXED_DT_MS=16.667 DAEDALUS_INFER_DELAY_MS=12.0 \
    ./run_suite.sh ./eval_client/build/daedalus_eval realistic 42 12 2 "M1 M2 M3 M4 M5 M6"
  ```
  - `M1`: 3D slope + 15° chassis tilt + `0.60 m` high-ground platform (`real2sim_trajs/match26_m1_slope_3d.csv`)
  - `M2`: Multi-target close cross (`DecoyInfantry` #4 blue robot crossing #3 primary target)
  - `M3`: Dual occlusion walls (`0.55–0.70 s` long occlusion) + edge peek
  - `M4`: `1.55 m` close-range + self-chassis spin (`DAEDALUS_SELF_VYAW=10.0`)
  - `M5`: Spin + sudden collision impulse (`real2sim_trajs/match26_m5_collision_impulse.csv`)
  - `M6`: `10.5 m` telephoto (`25° FOV`) + `0.75 m/s` bullet speed std
- **5-Case Dynamics suite (`D1–D5`, sourced from `BV1J3bi6kE3S`)**:
  ```bash
  DAEDALUS_JOBS=2 DAEDALUS_LOCKSTEP=1 DAEDALUS_FIXED_DT_MS=16.667 DAEDALUS_INFER_DELAY_MS=12.0 \
    ./run_suite.sh ./eval_client/build/daedalus_eval realistic 42 15 2 "D1 D2 D3 D4 D5"
  ```
  - `D1` (`dynamics_d1_rail_spin.csv`): linear rail + `6.4 rad/s` spin
  - `D2` (`dynamics_d2_ramp_jump.csv`, `TRAJ_USE_Z=1`): high-speed ramp jump (`0.48 m` apex)
  - `D3` (`dynamics_d3_self_spin_rail.csv`, `SELF_VYAW=7.85`): self-spin vs oblique rail + spin
  - `D4` (`dynamics_d4_dual_spin.csv`, `SELF_VYAW=9.4`): wheel-leg dual-spin duel
  - `D5` (`dynamics_d5_wheel_leg_jump.csv`, `TRAJ_USE_Z=1`): lateral weave + vertical leg bounce
- **From `dx_track`**: prefer `./scripts/test_daedalus_hit_rate.sh --suite core|fleet|match|dynamics` (or `--cases "M1 M2"`).
- **Single custom scenario**: `./run_eval.sh <baseline_static|sudden_stop|variable_spin|csv_traj> <duration_s> <warmup_s> [extra_eval_args]`

## Trajectory Persistence Rule

- Any benchmark CSV extracted from videos or real-car bags must be persisted in `real2sim_trajs/`, whitelisted in `.gitignore`, documented in [real2sim_trajs/README.md](real2sim_trajs/README.md) (source, motion specs, required env vars), and wired into `run_suite.sh` — never leave benchmark trajectories only in session `scratch/` directories.

## Key Environment Variables & Telemetry

- **3D & Tilt CSV (`csv_traj`)**: `DAEDALUS_TRAJ_USE_Z=1`, `DAEDALUS_TRAJ_TILT=1` (CSV supports optional `vz,pitch,roll`), `DAEDALUS_SELF_Z=<m>`.
- **Self-spin**: `DAEDALUS_SELF_VYAW=<rad/s>`, `DAEDALUS_SELF_SPIN_WOBBLE_DEG=<deg>`.
- **Decoy & Occlusion**: `DAEDALUS_DECOY_MODE=cross`, `DAEDALUS_DECOY_TEAM=blue|red`, `DAEDALUS_OCCL_WALLS=1`, `DAEDALUS_OCCL_CENTER_PILLAR=1`.
- **Ballistics & Diagnostics**: `DAEDALUS_BULLET_SPEED=<m/s>`, `DAEDALUS_BULLET_SPEED_STD=<m/s>`, `DAEDALUS_DEBUG_SHOTS=1`.
- **Eval output**: includes `z_rmse_mm`, `vz_rmse_mps`, and `fire_gate_breakdown` (`snap/angle/brake/occl/track/armor_hit/gimbal` + `mean_hit_prob`/`mean_center_blend`).

Full documentation: [docs/AUTO_AIM_ITERATION_GUIDE.md](docs/AUTO_AIM_ITERATION_GUIDE.md).
