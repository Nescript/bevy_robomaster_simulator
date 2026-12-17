# Auto-Aim & Real2Sim Milestone Archive (2026-11-28)

## 1. Git & Workspace Baseline Snapshot

| Repo / Component | Branch / State | Commit | Notes |
|---|---|---|---|
| `dx_track` (`/home/nesc/track_ws/src/dx_track`) | `feat/unified-agile-tracking` | `6115e4a` | Rollback-verified stable baseline; dirty only for pre-existing untracked `sp_vision_25/configs/series_legged2.yaml` |
| `dx_track` (archived experimental) | `opt/sudden-stop` | `a8c5ad5` | Unmerged: `+5.43pp` on `[C1, C8]` stop/reversal, rolled back due to `C4` `-8.00pp` and L1 Real2Sim `-4.67pp` (`3m_red -8.33pp`, `5m_blue -7.78pp`) |
| `dx_track` (archived experimental) | `opt/variable-spin` | `7d551d3` | Unmerged: `+3.68pp` predict / `+3.12pp` virtual shots on L0 real bags, not merged due to `-0.80pp` 5-case Daedalus spin lockstep (`C9C -5.54pp`, `C4 -2.26pp`) |
| `rm_controllers` (`/home/nesc/track_ws/src/rm_controllers`) | `feat/planner` | `e2280c4` | Synced planner command guards; pre-existing unrelated dirty chassis files untouched |

### `daedalus_sim` Infrastructure Modifications (Phase 2)
- `daedalus_sim/src/systems/input.rs`: Added `CsvTrajectory`, `ros_traj_to_bevy`, `"csv_traj"` scenario with Domain Randomization (`DAEDALUS_TRAJ_CSV`, `DAEDALUS_TRAJ_TIME_SCALE`, `DAEDALUS_TRAJ_LOOP`, `DAEDALUS_TRAJ_DIST_OFFSET`, `DAEDALUS_TRAJ_YAW_FLIP`, `DAEDALUS_TRAJ_YAW_OFFSET_DEG`), and unit tests.
- `daedalus_sim/src/main.rs`: Added `TimeUpdateStrategy::ManualDuration` driven by `DAEDALUS_FIXED_DT_MS`.
- `daedalus_sim/src/talos/capture.rs`: Added `LATEST_PUBLISHED_IMG_TS`, `LockstepCaptureGate`, deterministic virtual-time `TalosFrameStamp` progression, and startup duplicate-readback guard.
- `daedalus_sim/src/talos/plugin.rs`: Added non-blocking `Time<Virtual>::pause()` / `unpause()` lockstep ACK handshake + `DAEDALUS_CAMERA_FOV_DEG` + `DAEDALUS_INFER_DELAY_MS` injection into command/fire queues.
- `daedalus_sim/eval_client/daedalus_eval.cpp`: Added `DAEDALUS_LOCKSTEP=1` deterministic frame timestamping, skipped pre-loop Frame-0 discard in lockstep mode, passed `now_override` + `DAEDALUS_INFER_DELAY_MS` to `planner.plan(...)`, and scaled wall timeout for lockstep.
- `daedalus_sim/run_eval.sh`: Forwarded `DAEDALUS_LOCKSTEP` and `DAEDALUS_INFER_DELAY_MS` into `ros1_noetic_dev`.

---

## 2. Real2Sim MVP Inventory & SysID Key Findings

Located under `/home/nesc/track_ws/daedalus_sim/real2sim/`:
- `bags/{3m_blue,3m_red,5m_blue,mix}.bag`: Local copies of the 4 real Hikrobot camera ROS1 bags (original `/run/media/nesc/SSKData/bag/` untouched).
- `phase1/{CMakeLists.txt,extract_cfg.yaml,bag_extract.cpp,l0_bag_eval.cpp,analyze_bags.py}` + `build_p1/{bag_extract,l0_bag_eval}`: Zero-drop bag extractor, passive SysID & Savitzky–Golay trajectory reconstructor, and self-supervised future-frame evaluator.
- `traces/{3m_blue,3m_red,5m_blue,mix}.csv` & `*_gimbal.csv`: Full-frame extracted traces (`3570 / 2919 / 3231 / 1159` frames, `0` decode failures, `100.0%` detection with `gamma=0.5`, `99.75%–100.0%` TF coverage on the 3 combat bags; `mix.bag` has no `/tf`).
- `trajectories/{3m_blue,3m_red,5m_blue}_traj.csv`: Zero-phase SG smoothed opponent center trajectories (`3534 / 2885 / 3193` rows, `t_s=0..duration`, rigid-transformed to `+x_ros` in `[3.76, 5.13]m`).
- `real_car_profile.env` & `sysid_report.md`: Identified real intrinsics `fx=1797.80, fy=1794.77` (`1440×1080`, `VFOV=33.4904°`, `HFOV=43.6513°`), effective frame period `13.4703 ms` (`~74.2 Hz`), gimbal HF jitter `0.0070°` yaw / `0.0007°` pitch, while keeping unidentifiable PID/slew limits at simulator defaults (`DAEDALUS_GIMBAL_MAX_RATE=25.0`, `MAX_*_ACC=0.0`).
- `run_real2sim_suite.sh`: Automated L1 Real2Sim nominal + DR closed-loop evaluation script.

### Reproduction Commands
```bash
# L0: Offline future-frame self-supervised evaluation on real Hikrobot bags (inside container)
docker exec ros1_noetic_dev bash -c '
  CFG=/home/nesc/track_ws/daedalus_sim/real2sim/phase1/extract_cfg.yaml
  /home/nesc/track_ws/daedalus_sim/real2sim/build_p1/l0_bag_eval "$CFG" --infer-delay-ms 18.0 \
    /home/nesc/track_ws/daedalus_sim/real2sim/traces/{3m_blue,3m_red,5m_blue}.csv
'

# L1: Real2Sim closed-loop suite (real FOV + trajectories + DR + deterministic lockstep)
cd /home/nesc/track_ws/daedalus_sim
./real2sim/run_real2sim_suite.sh /home/nesc/track_ws/daedalus_sim/eval_client/build/daedalus_eval 18 2 42

# Daedalus Deterministic 60 Hz Lockstep Agile Suite
cd /home/nesc/track_ws/daedalus_sim
DAEDALUS_LOCKSTEP=1 DAEDALUS_FIXED_DT_MS=16.667 DAEDALUS_INFER_DELAY_MS=18.0 \
  ./run_suite.sh /home/nesc/track_ws/daedalus_sim/eval_client/build/daedalus_eval realistic 42 12 2 "C0 C1 C8 C4 C6 C7 C9C H7"
```

---

## 3. Verified Benchmark & Build Results

### L0 Real-Bag Future-Frame Self-Supervised Eval (`9401` eval frames, `infer_delay_ms=18.0`)
| Variant | 0.14s Predict Hit / 17mm | Virtual Shots Hit / 17mm | Shot Hits / Fired | `yaw_acc_rms` | `lateral_mean_m` |
|---|---:|---:|---:|---:|---:|
| **Merged HEAD (`6115e4a`)** (`l0_baseline_6115e4a.txt`) | 27.38% / **42.90%** | 56.74% / **65.86%** | 874 / 1327 | 3.2334 | 0.0754 |
| Archived `opt/sudden-stop` (`a8c5ad5`) | 27.99% / 43.60% | 56.93% / 65.78% | 869 / 1321 | 3.2193 | 0.0749 |
| Archived `opt/variable-spin` (`7d551d3`) | 30.98% / **46.58%** (+3.68pp) | 60.03% / **68.98%** (+3.12pp) | **894 / 1296** (+20 hits, -31 shots) | **2.8889** | **0.0689** |

### L1 Real2Sim V2 Nominal Trajectories (`FOV=33.49°`, `dt=13.470ms`, `lockstep=1`, `dur=12s`, `seed=42`)
| Scenario | HEAD `6115e4a` Hit Rate | HEAD `vel_rmse` / `vyaw_rmse` | Archived `a8c5ad5` Hit Rate | Decision Outcome |
|---|---:|---:|---:|---|
| `3m_blue_nominal` | 73.49% (61/83) | 0.286 m/s / 0.859 rad/s | 75.90% (63/83, +2.41pp) | Rolled back (`feat/unified-agile-tracking` kept at `6115e4a`) |
| `3m_red_nominal` | **78.57% (66/84)** | 0.275 m/s / 1.260 rad/s | 70.24% (59/84, **-8.33pp**) | Caught real-trajectory regression |
| `5m_blue_nominal` | **75.56% (68/90)** | 0.269 m/s / 1.508 rad/s | 67.78% (61/90, **-7.78pp**) | Caught real-trajectory regression |
| **Pooled L1 (3 bags)** | **75.88% (195/257)** | `resets=0`, `gt_sync=0` | 71.21% (183/257, **-4.67pp**) | Safety rollback validated |

### Daedalus 60 Hz Deterministic Lockstep (`dur=12s`, `warmup=2s`, `seed=42`)
Bit-for-bit determinism confirmed on 2× `spin_burst_3p5m` (`dur=6s`, `360` frames, `59.999 Hz`, `66/66 = 100.000%` identical).
- **`6115e4a` (HEAD)**: `C0=100.00% (133/133)`, `C1=61.42% (78/127)`, `C8=40.60% (54/133)`, `C4=67.78% (61/90)`, `C6=73.33% (66/90)`, `C7=99.12% (113/114)`, `C9C=45.75% (43/94)`, `H7=35.05% (34/97)`; all `resets=0`, `gt_sync_mismatches=0`.
- **`opt/sudden-stop` (`a8c5ad5`)**: `C1=64.57% (+3.15pp)`, `C8=48.09% (+7.49pp)`, `C7=99.12% (0.00pp)`, `H7=39.56% (+4.51pp)`, `C4=59.78% (-8.00pp)`.
- **`opt/variable-spin` (`7d551d3`)**: `C4=65.52% (-2.26pp)`, `C6=74.42% (+1.09pp)`, `C7=99.13% (+0.01pp)`, `C9C=40.21% (-5.54pp)`, `H7=35.96% (+0.90pp)`.

### Final Post-Rollback Builds & Unit Tests on `6115e4a`
- Rust `cargo test --bin daedalus systems::input::tests`: **5/5 passed** (`csv_trajectory_interpolates_wraps_yaw_and_applies_domain_randomization` included).
- C++ unit tests (built via `.worktrees/test_harness` against `sp_vision_25` at `6115e4a`):
  - `sudden_stop_test`: **ALL CHECKS PASSED** (`stop_settle: 440->50 ms`, `reverse_settle: 420->50 ms`).
  - `variable_spin_test`: **ALL CHECKS PASSED** (`S1: 26.24%->90.68%`, `S2: 62.95%->88.69%`, `S4: 28.31%->39.32%`).
  - `outpost_target_model_test`: **exit 0**.
- Targets rebuilt at `6115e4a`: `daedalus_eval`, `real2sim/build_p1/l0_bag_eval`, and `cmake --build /home/nesc/track_ws/build/superpower_track` (exit `0`; note whole-workspace `catkin build` scanning currently stops on an unrelated empty file `src/rm_vision/vision_bringup/package.xml` from Nov 4).

---

## 4. Next-Stage Priorities

1. **P0 — Variable-Spin + Translation Fire-Control Oblique-Plate Gating (`sp_vision_25/tasks/auto_aim/planner/planner.cpp`)**:
   - Observed symptom during slow-motion simulation: in `C4_var_spin_moving` (`vyaw_rmse=2.29 rad/s`, `140ms_phase_rmse=27.4°`, `p95=43.0°`), deceleration troughs cause EKF phase over-prediction (`planner.cpp:135, 341, 467-495`) to preemptively switch to an incoming sideways armor plate while `w_eff` dips into `[w_lo=4.4, w_hi=6.8]` (`decision_speed=8.0`, `planner.cpp:517-525`) and exits center-lock; meanwhile `angle_clear` uses fixed `spin_max_fire_angle=55°` (`planner.cpp:234`, `planner.hpp:99`) without uncertainty margin, emitting empty shots.
   - Proposed fix: tighten `spin_max_fire_angle` dynamically using EKF phase uncertainty / `|alpha|` and add downward hysteresis on `center_blend` across transient spin deceleration troughs.
2. **P1 — Isolate Track B (`7d551d3`) Real-Bag Gains Without `C9C` 7m Regression**:
   - Ablate `r_yaw` dual-armor tightening vs `planner.cpp` `mean_vyaw` support vs 4–6m support on L0 + L1 + full 18-case deterministic lockstep suite.
3. **P2 — Active Closed-Loop Real-Car Bag Logging**:
   - Record ROS1 bags with published auto-aim setpoints and inference timestamps so L1/SysID can identify real PID gains and end-to-end latency instead of relying on simulator defaults.
