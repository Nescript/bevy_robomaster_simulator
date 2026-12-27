# Daedalus 防做假账变更说明与自瞄迭代使用指南

本文档记录本 fork 在上游 [Blackjack200/bevy_robomaster_simulator](https://github.com/Blackjack200/bevy_robomaster_simulator) 基础上围绕**高保真物理防作弊（防做假账）**、**确定性锁步评测**与**实车轨迹闭环（Real2Sim）**所做的改造，并给出面向 `dx_track`（`sp_vision_25`）自瞄算法迭代的标准操作流程。

---

## 一、防做假账核心变更清单

自瞄迭代中最容易出现的“账面命中率虚高”，通常来自五类仿真漏洞：擦边/背面/反弹算命中、真空无阻力直线弹道、零延迟瞬移云台、无噪声理想图传、以及异步帧率抖动或并发污染。本次改造在物理层、控制层、传感层和评测脚本层逐一堵死这些路径。

### 1. 严格正面装甲板有效击中判定
相关实现：[collision.rs](../src/robomaster/armor/collision.rs)、[physics.rs](../src/components/physics.rs)

- **一撞即消费，禁止二次/反弹幽灵命中**：`handle_armor_collision` 在检测到弹丸首次 `CollisionStart`（包括击中地面、车体或被拒判的装甲板擦碰）时立即移除该弹丸的 `CollisionEventsEnabled`，防止弹丸弹跳或穿透后在同一弹道上刷出多次命中。
- **底盘外包圆柱体不遮挡装甲板**：`GameLayer::vehicle_body_collision_layers` 移除了对敌我弹丸层的交互，只保留装甲板 `vehicle_armor_collision_layers` 接收弹丸碰撞，避免外包圆柱体抢先吞掉正面有效命中。
- **真实正面矩形投影约束**：基于装甲板 `MarkerData` 四个角点构建世界坐标 2D Gram 矩阵（`ArmorFace::contains_contact`），并对 `SweptCcd` 产生的分离接触（`penetration < 0.0`）通过 `armor_surface_point` 恢复真实接触表面点，要求接触点落在装甲板正面平面公差 `FACE_CONTACT_TOLERANCE_M = 0.02 m` 及有效矩形范围内，拒绝支架、边缘凸起误判。
- **正面法向与相对撞击动力学门限**（`is_effective_armor_hit`）：
  - 在 Avian 物理求解器反转弹丸速度之前，由 `cache_preimpact_motion`（`PreImpactMotion`）缓存弹丸与目标刚体的撞前线速度与角速度，精确计算目标旋转/平动装甲板碰撞点瞬时速度。
  - 非分离接触要求接触法向与装甲板外法向对齐度 $\ge \cos(30^\circ) \approx 0.8660254$（`MIN_FRONT_FACE_ALIGNMENT`）。
  - 相对法向撞击速度必须满足 `normal_speed >= 8.0 m/s`（`DAEDALUS_ARMOR_MIN_NORMAL_SPEED`，默认 `8.0`）。
  - 最大入射角必须满足 $\theta \le 60.0^\circ$（`DAEDALUS_ARMOR_MAX_INCIDENCE_DEG`，默认 `60.0`），拒绝大倾角擦弹、背面擦碰和低速落弹。
- **默认开启，保留 A/B 对照开关**：`ArmorHitPolicy::from_env()` 默认 `strict = true`，`run_eval.sh` 默认导出 `DAEDALUS_STRICT_ARMOR_HIT=1`。仅在做新旧判据差异分析时可显式设 `DAEDALUS_STRICT_ARMOR_HIT=0`。

### 2. 空气动力学阻力与 17mm 弹道物理
相关实现：[projectile.rs](../src/systems/projectile.rs)、[config.toml](../config.toml)

- `config.toml` 中 `[projectile.aerodynamics]` 默认开启（`enabled = true`），采用 17mm 弹丸参数（`diameter = 0.017 m`、`mass = 0.0032 kg`、`speed = 25.0 m/s`、`air_density = 1.225 kg/m³`、`drag_coefficient = 0.22516`、`linear_damping = 0.0`）。
- `projectile_aerodynamics` 在 `FixedUpdate` 按二次阻力公式 $F_d = -\frac{1}{2}\rho C_d A \|v_{\text{rel}}\| v_{\text{rel}}$ 施加气动阻力；当设置了 `DAEDALUS_SCENARIO` 时默认强制启用（也可由 `DAEDALUS_AERO_ENABLED=1/0` 显式控制）。远距离（5m–7m）必须正确补偿空气阻力与重力下坠，不能靠无阻力直线弹道“做假账”。

### 3. 确定性锁步（Lockstep）与端到端延迟注入
相关实现：[main.rs](../src/main.rs)、[capture.rs](../src/talos/capture.rs)、[plugin.rs](../src/talos/plugin.rs)、[gimbal_pid.rs](../src/systems/gimbal_pid.rs)

- **固定步长与逐帧同步握手**：设置 `DAEDALUS_FIXED_DT_MS` 启用 `TimeUpdateStrategy::ManualDuration`；设置 `DAEDALUS_LOCKSTEP=1` 启用基于 `Time<Virtual>::pause()` / `unpause()`、`LockstepCaptureGate` 与 `LATEST_PUBLISHED_IMG_TS` 的非阻塞逐帧 ACK 握手。仿真器每渲染并发布一帧图像、Pose 与 GroundTruth 后暂停虚拟时间，等待评测端返回同时间戳 `GimbalCmd` 后再推进下一物理步，彻底消除宿主机 CPU/GPU 负载波动造成的跳帧与非确定性。
- **真实推理/通信/击发延迟队列**：`TalosPlugin` 在 `PendingGimbalCmdQueue` 与 `PendingFireQueue` 中使用无偏最近物理步长取整（`round()`），注入实测推理延迟 `DAEDALUS_INFER_DELAY_MS`（默认 `12.0 ms` 标准 NUC，高性能 NUC 可设 `6.0 ms`）、随机化指令传输延迟 `DAEDALUS_CMD_DELAY_MS`（`realistic` 默认 `10.0 ± 1.5 ms`）及击发延迟 `DAEDALUS_FIRE_DELAY_MS`（`realistic` 默认 `25.0 ± 3.0 ms`）。
- **速率与加速度饱和的 PID + 前馈闭环**：`gimbal_pid_controls` 不再瞬移云台姿态，而是在 `GimbalAimTracker` 上运行双轴独立 PID + 前馈闭环。启用 `DAEDALUS_SCENARIO` 时默认参数为 `kp=24.0`、`kd=0.05`、`max_rate=25.0 rad/s`、`max_yaw_acc=55.0 rad/s²`、`max_pitch_acc=90.0 rad/s²`（均可通过环境变量覆写）。

### 4. 多通道确定性噪声与图像退化注入
相关实现：[noise.rs](../src/noise.rs)、[capture.rs](../src/talos/capture.rs)、[projectile.rs](../src/systems/projectile.rs)

通过 `DAEDALUS_NOISE_PROFILE`（`off` / `realistic` / `harsh`）和 `DAEDALUS_NOISE_SEED`（默认 `42`）控制确定性随机过程：
- **云台机械与后坐力**：OU 有色抖动（$\tau=0.04\text{ s}$）+ 双频谐波振动 + 与云台角速度耦合的动态抖动 + 每次击发触发的后坐力踢动（$\tau=0.03\text{ s}$ 衰减）。
- **IMU 读数与时间同步误差**：慢漂随机游走（$\tau=3.0\text{ s}$）+ 姿态白噪声 + 同步时间抖动（`sync_jitter_ms`）。
- **弹丸初速与枪口散布**：`bullet_speed_std`（`realistic` 默认 `0.35 m/s`）与 `muzzle_spread_deg`（`realistic` 默认 `0.10°`）。
- **成像退化（评测客户端）**：按云台与目标相对像素运动施加定向快门运动模糊，叠加周期性增益/偏置漂移、传感高斯噪声及偶发失焦/欠曝退化帧（`dropout_prob`）。

### 5. 评测隔离、Release 基线与指标审计
相关实现：[run_eval.sh](../run_eval.sh)、[run_suite.sh](../run_suite.sh)、[shm.rs](../crates/talos-ipc/src/shm.rs)

- `run_eval.sh` 默认强制使用编译优化后的 `./target/release/daedalus`（禁止 Debug 慢帧改变仿真时间特性），并默认开启 `DAEDALUS_STRICT_ARMOR_HIT=1` 与 `DAEDALUS_AERO_ENABLED=1`。
- `crates/talos-ipc/src/shm.rs` 支持 `TALOS_SHM_DIR` 环境变量，`run_eval.sh` 按进程 PID 隔离共享内存目录，支持 `run_suite.sh` 通过 `DAEDALUS_JOBS` 多进程并发执行而不互相污染。
- 评测报告区分预热期（`warmup`）与正式窗口发弹/命中，并同步校验 `gt_sync_mismatches`（图像与真值帧同步）、`tracker_reset_count`（目标丢锁重置）以及云台指令加速度饱和率（`yaw_acc_sat_pct`、`yaw_acc_over50`、`sign_flip_hz`），防止通过高频剧烈甩头或虚报控制量刷命中率。

---

## 二、自瞄迭代使用指南

以下流程默认宿主机位于 `/home/nesc/track_ws/daedalus_sim`，ROS1 / OpenVINO 自瞄评测客户端运行在容器 `ros1_noetic_dev` 内。

### 1. 构建仿真器与评测客户端

**宿主机构建 Daedalus（Release）：**
```bash
cd /home/nesc/track_ws/daedalus_sim
PKG_CONFIG_PATH="$PWD/.pkgconfig" LIBRARY_PATH="$PWD/.pkgconfig" \
  cargo build --release --no-default-features --features talos
```
或者使用仓库自带的封装脚本（会优先沿用 `./env.sh` 与 `./build.sh` 并默认附加 `--release`）：
```bash
./cargo-wrapper.sh build --no-ros2
```

**容器内构建评测客户端（修改 `dx_track/sp_vision_25` 后必须重编）：**
```bash
docker exec ros1_noetic_dev bash -c '
  mkdir -p /home/nesc/track_ws/daedalus_sim/eval_client/build &&
  cd /home/nesc/track_ws/daedalus_sim/eval_client/build &&
  cmake .. && make -j$(nproc)
'
```
> 若修改了 ROS 节点（如 `superpower_track`），可同时检查：
> `docker exec ros1_noetic_dev bash -c 'cmake --build /home/nesc/track_ws/build/superpower_track -j4'`

### 2. 推荐的自瞄迭代四步验证闭环

在向 `dx_track` 主线合入任何 EKF / Tracker / Planner 改动前，建议严格按以下顺序逐级验证，避免“单项指标过拟合、实车/综合工况回退”：

1. **C++ 单元测试（快速回归）**：先跑 `sp_vision_25` 对应的运动学/火控单元测试（如 `sudden_stop_test`、`variable_spin_test`、`outpost_target_model_test`）。
2. **L0 离线真实录包自监督评估（如有 Real2Sim 管线）**：用真实海康录包提取的轨迹检验 0.14s 相位预测与虚拟命中率，防止改坏真实视觉特征下的估计精度。
3. **Daedalus 60 Hz 确定性锁步全套闭环（`run_suite.sh`）**：固定 `DAEDALUS_LOCKSTEP=1`、`DAEDALUS_FIXED_DT_MS=16.667`、`DAEDALUS_INFER_DELAY_MS=12.0`（或高性能 NUC `6.0`）与同一 `SEED=42`，对比改动前后全部工况的物理命中率、收敛时间和云台控制平滑度。
4. **L1 Real2Sim 实车轨迹闭环（若本地配置了 `real2sim/`）**：用实车 FOV（`33.49°`）和重构实车轨迹 + Domain Randomization 验证是否引入对真实非理想运动的过拟合回退。

### 3. 常用评测命令

#### A. 单场景快速运行（`run_eval.sh`）
语法：
```bash
./run_eval.sh <scenario> [duration_s] [warmup_s] [extra_eval_args]
```

示例 1：运行 60 Hz 锁步 + `realistic` 噪声的静态基线（3.5m）：
```bash
cd /home/nesc/track_ws/daedalus_sim
DAEDALUS_LOCKSTEP=1 DAEDALUS_FIXED_DT_MS=16.667 DAEDALUS_INFER_DELAY_MS=12.0 \
DAEDALUS_NOISE_PROFILE=realistic DAEDALUS_NOISE_SEED=42 \
DAEDALUS_TARGET_DIST=3.5 DAEDALUS_STATIC_VYAW=0.0 \
./run_eval.sh baseline_static 12 2
```

示例 2：单独调试急停换向场景并指定自定义 YAML 配置：
```bash
DAEDALUS_LOCKSTEP=1 DAEDALUS_FIXED_DT_MS=16.667 DAEDALUS_INFER_DELAY_MS=12.0 \
DAEDALUS_NOISE_PROFILE=realistic DAEDALUS_NOISE_SEED=42 \
DAEDALUS_STOP_SPEED=3.5 DAEDALUS_STOP_RANGE=1.35 DAEDALUS_STOP_ACCEL=9.0 \
DAEDALUS_STOP_ANGLE_DEG=20.0 DAEDALUS_STOP_DUR=0.45 DAEDALUS_STOP_VYAW=1.5 \
./run_eval.sh sudden_stop 12 2 "--config /home/nesc/track_ws/daedalus_sim/eval_client/configs/daedalus_auto_imm.yaml"
```

示例 3：仅使用视觉检测器或 GT 辅助隔离调试 Planner/EKF（**仅限诊断，禁止作为正式成绩**）：
```bash
# 在 extra_eval_args 中传 --gt-assist 1 可绕过 YOLO 检测定位，专门排查 Tracker/Planner 问题
./run_eval.sh variable_spin 12 2 "--gt-assist 1"
```

#### B. 多场景标准回归套件（`run_suite.sh`）
语法：
```bash
./run_suite.sh [eval_bin] [noise_profile] [seed] [duration_s] [warmup_s] [cases]
```

推荐标准锁步多进程回归（2 路并行，约覆盖静态、急停、变速小陀螺、远距离和恶劣工况）：
```bash
cd /home/nesc/track_ws/daedalus_sim
DAEDALUS_JOBS=2 \
DAEDALUS_LOCKSTEP=1 DAEDALUS_FIXED_DT_MS=16.667 DAEDALUS_INFER_DELAY_MS=12.0 \
./run_suite.sh \
  /home/nesc/track_ws/daedalus_sim/eval_client/build/daedalus_eval \
  realistic 42 12 2 \
  "C0 C1 C2 C3 C4 C5 C6 C7 C8 C9A C9B C9C H1 H2 H3 H4 H5 H6 H7"
```
> 若仅快速筛选核心工况，可先跑 `"C0 C1 C8 C4 C6 C7 C9C H7"`；定版前再跑全量 19 用例（含 `C9A–C9C` 7m 远距与 `H1–H7` 恶劣压力用例）。

**RM2026 赛场对抗专项套件（`M1`–`M6`）**：
```bash
cd /home/nesc/track_ws/daedalus_sim
DAEDALUS_JOBS=2 \
DAEDALUS_LOCKSTEP=1 DAEDALUS_FIXED_DT_MS=16.667 DAEDALUS_INFER_DELAY_MS=12.0 \
./run_suite.sh \
  /home/nesc/track_ws/daedalus_sim/eval_client/build/daedalus_eval \
  realistic 42 12 2 \
  "M1 M2 M3 M4 M5 M6"
```
> 在 `dx_track` 仓库中也可直接通过统一入口运行：`./scripts/test_daedalus_hit_rate.sh --suite match`（支持 `--infer-delay 6.0` 切换高性能 NUC 口径，或 `--cases "M1 M2"` 挑选单项）。

#### C. `csv_traj` 实车/3D 轨迹回放与 Real2Sim L0/L1 套件
任何符合 `t_s,x,y,z,vx,vy,yaw,vyaw[,vz,pitch,roll]`（ROS 坐标系；后三列可选，分别由 `DAEDALUS_TRAJ_USE_Z=1` 与 `DAEDALUS_TRAJ_TILT=1` 启用 3D 垂向运动与斜坡俯仰/横滚倾角，距离范围放宽至 `0.8–16.0 m`）的 CSV 轨迹都可以直接驱动目标车，并叠加时间缩放、距离偏置和航向镜像做 Domain Randomization：
```bash
DAEDALUS_LOCKSTEP=1 DAEDALUS_FIXED_DT_MS=13.470 DAEDALUS_INFER_DELAY_MS=18.0 \
DAEDALUS_CAMERA_FOV_DEG=33.4904 \
DAEDALUS_NOISE_PROFILE=realistic DAEDALUS_NOISE_SEED=42 \
DAEDALUS_TRAJ_CSV=/path/to/traj.csv \
DAEDALUS_TRAJ_TIME_SCALE=1.10 DAEDALUS_TRAJ_DIST_OFFSET=1.0 DAEDALUS_TRAJ_YAW_FLIP=0 \
./run_eval.sh csv_traj 12 2
```

本仓库已包含 `eval_client/` 与 `real2sim/` 离线/闭环评估管线，可直接运行实车录包基准：
```bash
# L0：容器内运行真实海康录包提取轨迹的未来帧自监督评测
docker exec ros1_noetic_dev bash -c '
  CFG=/home/nesc/track_ws/daedalus_sim/real2sim/phase1/extract_cfg.yaml
  /home/nesc/track_ws/daedalus_sim/real2sim/build_p1/l0_bag_eval "$CFG" --infer-delay-ms 18.0 \
    /home/nesc/track_ws/daedalus_sim/real2sim/traces/{3m_blue,3m_red,5m_blue}.csv
'

# L1：实车 FOV (33.49°) + 重构实车轨迹 + Domain Randomization 锁步闭环
cd /home/nesc/track_ws/daedalus_sim
./real2sim/run_real2sim_suite.sh /home/nesc/track_ws/daedalus_sim/eval_client/build/daedalus_eval 18 2 42
```
更多实车系统辨识细节见 [real2sim/sysid_report.md](../real2sim/sysid_report.md) 与 [real2sim/MILESTONE_SUMMARY.md](../real2sim/MILESTONE_SUMMARY.md)。

---

### 4. 标准测试矩阵（`run_suite.sh`）

| Case ID | 场景驱动 | 工况特点与考核重点 |
|---|---|---|
| `C0` / `C0_50` | `baseline_static` | 3.5m / 5.0m 静止靶，检查重力+风阻弹道解算与标定外参是否对齐 |
| `C1` | `sudden_stop` | 3.5m/s 斜向往返急停（20°，停顿 0.45s，低速旋转 1.5 rad/s），考核平动急停过冲与收敛时间 |
| `C2` | `sudden_stop` | 急停 + 9.0 rad/s 恒速小陀螺，考核平动制动与小陀螺解耦能力 |
| `C3` | `variable_spin` | 定点 `abs_sin5` 变速小陀螺（峰值 15 rad/s），考核角加速度估计与中心/换板切换 |
| `C4` | `variable_spin` | `abs_sin5` 变速小陀螺 + 正弦平移，考核平动/旋转耦合与减速波谷防空发 |
| `C5` | `sudden_stop` | 高加减速急停 + `abs_sin5` 变速小陀螺极限组合 |
| `C6` | `variable_spin` | 连续正弦调制小陀螺（`sin`，均值 7.5 ± 4.0 rad/s）+ 平移 |
| `C7` | `baseline_static` | 15 rad/s 恒速高速小陀螺基准 |
| `C8` | `sudden_stop` | 无停顿零驻留瞬间折返（`stop_dur=0.0`），考核反向加速度突变响应 |
| `C9A`–`C9C` | 混合 | 7.0m 远距离静态 / 折返 / 变速小陀螺，考核气动阻力补偿、小目标识别与远距相位预测 |
| `H1`–`H4` | 混合 | `harsh` 强噪声 + 强运动模糊 + 高丢帧率下的鲁棒性压力测试 |
| `H5`–`H6` | 混合 | 慢云台执行器（`KP=14.0`, `MAX_YAW_ACC=30.0`, `CMD_DELAY=22±4 ms`）下的防震荡与前馈匹配 |
| `H7` | `variable_spin` | 7.0m 远距离 + `harsh` 噪声 + 变速小陀螺平移综合极限 |
| `M1` | `csv_traj` | 斜坡 3D 垂向运动 + 车体 15° 倾角 + 己方高地平台 `0.60 m`（`match26_m1_slope_3d.csv`） |
| `M2` | `variable_spin` | 双蓝车近邻交叉干扰（3 号主靶 + 4 号对穿干扰车 `DecoyInfantry`），考核多目标关联与防误切 |
| `M3` | `sudden_stop` | 双侧掩体长遮挡（`0.55–0.70 s`）+ 边缘探头，考核遮挡重捕获首帧收敛与防误发 |
| `M4` | `variable_spin` | `1.55 m` 超近距贴脸 + 己方底盘 `10 rad/s` 高速自旋及耦合抖动 |
| `M5` | `csv_traj` | 小陀螺平移中的瞬时碰撞速度反向与角速度骤降（`match26_m5_collision_impulse.csv`） |
| `M6` | `variable_spin` | `10.5 m` 远距长焦（`25° FOV`）+ 气动阻力 + `0.75 m/s` 弹速扰动 |
| `D1` | `csv_traj` | 静止打 3.0 m 直线滑轨往复 + 6.4 rad/s 小陀螺（`dynamics_d1_rail_spin.csv`） |
| `D2` | `csv_traj` | 静止打 3.05 m/s 冲坡抛物线飞跃（`dynamics_d2_ramp_jump.csv`，`TRAJ_USE_Z=1`） |
| `D3` | `csv_traj` | 己方 7.85 rad/s 小陀螺打斜向滑轨 + 敌方 6.4 rad/s 小陀螺（`dynamics_d3_self_spin_rail.csv`） |
| `D4` | `csv_traj` | 己方轮腿 9.4 rad/s + 敌方 4.5 rad/s 近距双小陀螺对射（`dynamics_d4_dual_spin.csv`） |
| `D5` | `csv_traj` | 静止打轮腿高频横摆（±0.5 m）+ 垂向腿长起伏（0–0.22 m，`dynamics_d5_wheel_leg_jump.csv`，`TRAJ_USE_Z=1`） |

> 轨迹文件详细参数、来源视频与生成脚本见 [real2sim_trajs/README.md](../real2sim_trajs/README.md)。

---

### 5. 评测报告指标解读与验收底线

`daedalus_eval` 结束后会输出标准报告，迭代时重点核对以下四组指标：

1. **有效性校验（必须先看，不满足则整组成绩作废）**：
   - `gt_sync_mismatches == 0`：图像与真值帧必须严格同帧。
   - `tracker_reset_count`：应接近 `0`（除非目标被故意移出视场），高丢锁说明检测或关联退化。
   - `shots_per_sec` 与 `physics_eval_shots`：只提高发弹频率或无脑连发会拉低命中率并暴露空发问题；对比两个版本时需同时看 `physics_eval_hit_rate` 与 `hits_per_sec`。
2. **命中与弹道核心指标**：
   - `physics_eval_hit_rate`（`physics_eval_hits / physics_eval_shots`）：仅统计 `warmup` 结束后的严格正面物理命中率，**是最终核心指标**。
   - `center_pos_rmse_mm`、`vel_rmse_mps`、`z_rmse_mm`、`vz_rmse_mps`、`pnp_mean_radius_diff_mm`：定位前端视觉/PnP/EKF 水平与垂向估计误差。
   - `fire_gate_breakdown`：7 路火控门控（`snap / angle / brake / occl / track / armor_hit / gimbal`）拦截占比、独占拦截帧数，以及 `mean_hit_prob`、`mean_center_blend`。设置 `DAEDALUS_DEBUG_SHOTS=1` 可在 `stderr` 打印前 40 发逐发垂向/俯仰诊断。
3. **敏捷机动分项指标**：
   - 急停：`stop_settle_ms`（期望尽早收敛）、`stop_overshoot_rms_mm` / `peak_mm`、`stop_center_aim_rms_deg`、`reverse_settle_ms`。
   - 变速小陀螺：`vyaw_rmse`（rad/s）、`pred_140ms_phase_rmse_deg` / `p95_deg`（140ms 前推相位误差）、`mean_aim_lat_err_mm`。
4. **实车云台安全与平滑性护栏**：
   - `yaw_acc_sat_pct`（`>= 45 rad/s²` 占比）、`yaw_acc_over50`（越限次数）、`sign_flip_hz`（指令反向震荡频率）、`yaw_step_p99_deg`。禁止用牺牲云台机械寿命的高频抖动换取账面命中。

---

### 6. 200 Hz 实机帧率对齐配置

当实机相机检测全链路运行在 160–200 Hz（`DAEDALUS_FIXED_DT_MS=5.0` 或 `6.25`）时，需同步保证两点：

1. **仿真器物理步长不欠采样**：[src/main.rs](../src/main.rs) 在启用 `DAEDALUS_FIXED_DT_MS` 时会自动保证 `physics.fixed_hz >= 1000.0 / DAEDALUS_FIXED_DT_MS`（也可通过 `DAEDALUS_PHYSICS_FIXED_HZ` 显式指定），避免 120 Hz 默认物理步长在 200 Hz 渲染帧之间产生隔帧冻结；[run_eval.sh](../run_eval.sh) 会将 `DAEDALUS_FIXED_DT_MS` 透传至容器用于缩放锁步墙钟超时上限。
2. **评测端总触发延迟精确对齐**：在 60 Hz（`16.67 ms` 网格）下，`high_speed_delay_time=0.010` + `shoot_offset=2` 配合 `18 ms` 推理延迟恰好向上取整到 `50 ms` 实际发弹时刻；切换到 200 Hz（`5 ms` 网格）后，使用 [eval_client/configs/daedalus_200hz.yaml](../eval_client/configs/daedalus_200hz.yaml)（将 `high_speed_delay_time` / `low_speed_delay_time` 调至 `0.005`，对齐 `18 + 25 = 43 ms` 的 `realistic` 端到端击发延迟）：
```bash
cd /home/nesc/track_ws/daedalus_sim
DAEDALUS_LOCKSTEP=1 DAEDALUS_FIXED_DT_MS=5.0 DAEDALUS_INFER_DELAY_MS=18.0 \
DAEDALUS_NOISE_PROFILE=realistic DAEDALUS_NOISE_SEED=42 \
./run_eval.sh variable_spin 12 2 "--config /home/nesc/track_ws/daedalus_sim/eval_client/configs/daedalus_200hz.yaml"
```

---

### 7. 核心环境变量速查表

| 变量名 | 默认值（`run_eval.sh` / 场景） | 说明 |
|---|---|---|
| `DAEDALUS_LOCKSTEP` | `0`（套件推荐 `1`） | 开启 `Time<Virtual>` 确定性锁步握手 |
| `DAEDALUS_FIXED_DT_MS` | 不设（60Hz 填 `16.667`，200Hz 填 `5.0`） | 固定仿真物理/帧步长（ms） |
| `DAEDALUS_PHYSICS_FIXED_HZ` | `max(config.physics.fixed_hz, 1000/dt)` | 显式覆盖物理引擎 `Time<Fixed>` 频率（Hz） |
| `DAEDALUS_INFER_DELAY_MS` | `12.0`（高性能 NUC: `6.0`） | 锁步下注入的实测视觉推理延迟（ms） |
| `DAEDALUS_STRICT_ARMOR_HIT` | `1` | 严格正面装甲板击中判定开关（防做假账） |
| `DAEDALUS_ARMOR_MIN_NORMAL_SPEED` | `8.0` | 有效命中最小法向相对速度（m/s） |
| `DAEDALUS_ARMOR_MAX_INCIDENCE_DEG` | `60.0` | 有效命中最大入射角（deg） |
| `DAEDALUS_AERO_ENABLED` | `1` | 17mm 弹丸空气动力学阻力开关 |
| `DAEDALUS_BULLET_SPEED` / `STD` | `config` / `realistic: 0.35` | 覆盖弹丸初速均值（m/s）与随机初速标准差（m/s） |
| `DAEDALUS_NOISE_PROFILE` | `off`（套件默认 `realistic`） | 噪声档位：`off` / `realistic` / `harsh` |
| `DAEDALUS_NOISE_SEED` | `42` | 仿真器与客户端共享的确定性噪声种子 |
| `DAEDALUS_CAMERA_FOV_DEG` | `45.0` | 相机垂直 FOV（如实车标定可设为 `33.4904`，长焦 `25.0`） |
| `DAEDALUS_SELF_Z` | `0.0` | 己方高地平台高度（m，>0.01 时自动生成高地平台并抬高己方车体） |
| `DAEDALUS_SELF_VYAW` / `SELF_SPIN_WOBBLE_DEG` | `0.0` / 自旋时 `0.18` | 己方底盘自旋角速度（rad/s）及旋转耦合机械抖动幅值（deg） |
| `DAEDALUS_TRAJ_USE_Z` / `TRAJ_TILT` | `0` / `0` | `csv_traj` 启用 3D 垂向位置速度（关重力）与车体俯仰/横滚倾角（解 X/Z 旋转锁） |
| `DAEDALUS_DECOY_MODE` / `TEAM` | 空 / `blue` | 生成 4 号干扰车（`cross` 对穿，`blue` 敌方或 `red` 友军挡线），配套 `Z_OFFSET`/`RANGE`/`OMEGA`/`VYAW` |
| `DAEDALUS_OCCL_WALLS` / `OCCL_CENTER_PILLAR` | `0` / `0` | 启用双侧掩体墙（`WIDTH`/`HEIGHT`/`GAP`）或中央立柱遮挡（`PILLAR_WIDTH`/`HEIGHT`/`GAP`） |
| `DAEDALUS_GIMBAL_KP` / `KD` / `MAX_RATE` / `MAX_YAW_ACC` | 场景 `24.0` / `0.05` / `25.0` / `55.0` | 闭环云台执行器 PID 与动力学饱和限幅 |
| `DAEDALUS_CMD_DELAY_MS` / `FIRE_DELAY_MS` | `realistic`: `10.0` / `25.0` | 云台指令延迟与击发执行延迟均值（ms，按最近物理步长无偏取整） |
| `DAEDALUS_DEBUG_SHOTS` | `0` | 设为 `1` 时在 `daedalus_eval` `stderr` 输出前 40 发逐发垂向/俯仰诊断 |
| `TALOS_SHM_DIR` | `/home/nesc/track_ws/.talos_shm` | 共享内存目录（`run_eval.sh` 按 PID 自动隔离） |
| `DAEDALUS_JOBS` | `1` | `run_suite.sh` 并发评测进程数 |
