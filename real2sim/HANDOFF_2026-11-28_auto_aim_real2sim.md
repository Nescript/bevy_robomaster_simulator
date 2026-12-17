# 自瞄敏捷跟踪与 Real2Sim MVP 工作交接（Handoff）

**日期：** 2026-11-28  
**工作区：** `/home/nesc/track_ws`（容器环境 `ros1_noetic_dev`）  
**接手定位：** `feat/unified-agile-tracking` 已安全保持在基线 `6115e4a` 并推送远端；确定性锁步仿真与 Real2Sim MVP 已完整搭建，并成功拦截了 Round 4 EKF 候选改动的实车轨迹回退。下一阶段核心任务为解决“变速小陀螺+平移”工况下火控切向侧对装甲板导致空发的 **P0** 问题。

---

## 1. 当前目标与结论速览

1. **主线安全收敛：** `dx_track` 主开发分支 `feat/unified-agile-tracking` 处于已验证稳定基线 `6115e4a`，全量单测、L0 真实录包、L1 Real2Sim V2、60 Hz 确定性锁步仿真及 `superpower_track` 节点构建均已验证通过。
2. **Real2Sim + 确定性锁步已打通：**
   - 将 `daedalus_sim` 与 `daedalus_eval` 升级为基于 `Time<Virtual>::pause()` + `ManualDuration` 的**非阻塞确定性锁步闭环**（2× 重复测试 `59.999 Hz`、`66/66 = 100.000%` 逐比特一致，消除此前 ±5–7pp 实跑抖动）。
   - 完成 4 个真实海康相机 ROS1 录包（`3m_blue`, `3m_red`, `5m_blue`, `mix`）零丢帧提取、被动系统辨识（SysID）、Savitzky–Golay 零相位平滑轨迹重构，以及 **L0 未来帧自监督** + **L1 Real2Sim 闭环重放**。
3. **Round 4 优化结论与安全回退：**
   - `opt/sudden-stop`（`a8c5ad5`）在急停换向 `[C1, C8]` 提升 `+5.43pp`，但在同口径 L1 Real2Sim V2 实车轨迹上汇总回退 `-4.67pp`（`3m_red_nominal -8.33pp`、`5m_blue_nominal -7.78pp`）且 Daedalus `C4_var_spin_moving` 回退 `-8.00pp`（原因：近距离 `<= 5.25m` 触发 `soft_accel_only` 对 X/Y 双轴扩方差叠加 `trans_accel_gain=2.0` 前向强迫，在周期摆动下形成正反馈）。已将其从主线回退并独立归档在 `opt/sudden-stop` 分支。
   - `opt/variable-spin`（`7d551d3`）在 L0 真实录包上将 0.14s 预测与虚射命中率分别提升 `+3.68pp` / `+3.12pp`（多命中 20 发、少空发 31 发），但在 Daedalus 60 Hz 锁步 5 项小陀螺用例上汇总 `-0.80pp`（`C9C -5.54pp`、`C4 -2.26pp`）。未合入主线，独立归档于 `opt/variable-spin` 分支。

---

## 2. 仓库、分支与本地改动清单

### Git 仓库状态
| 仓库路径 | 当前分支 / 远端 | Commit | 状态说明 |
|---|---|---|---|
| `/home/nesc/track_ws/src/dx_track` | `feat/unified-agile-tracking` -> `origin/feat/unified-agile-tracking` (`git@github.com:Nescript/dx_track.git`) | `6115e4a` | 已推送远端；仅剩原有未跟踪文件 `sp_vision_25/configs/series_legged2.yaml` |
| `/home/nesc/track_ws/src/dx_track` (实验归档) | `opt/sudden-stop` -> `origin/opt/sudden-stop` | `a8c5ad5` | 已推送远端归档（未合入主线） |
| `/home/nesc/track_ws/src/dx_track` (实验归档) | `opt/variable-spin` -> `origin/opt/variable-spin` | `7d551d3` | 已推送远端归档（未合入主线） |
| `/home/nesc/track_ws/src/rm_controllers` | `feat/planner`（本地已提交） | `e2280c4` | 已同步 `gimbal_base` 护栏；配置的 `origin`（`xuncheng-001/rm_controllers.git`）当前账号无写权限未推送，另有底盘轮腿原有未提交改动保留原样 |

### `daedalus_sim`（独立于 `dx_track` 仓库，位于 `/home/nesc/track_ws/daedalus_sim`）本地修改文件
> 注：`/home/nesc/track_ws/.git` 为无提交、无远端的空仓库，`daedalus_sim` 及 `real2sim/` 均为工作区本地交付资产。

- `src/systems/input.rs`：新增 `CsvTrajectory`、`ros_traj_to_bevy`、`"csv_traj"` 场景及域随机化参数（`DAEDALUS_TRAJ_CSV`, `DAEDALUS_TRAJ_TIME_SCALE`, `DAEDALUS_TRAJ_LOOP`, `DAEDALUS_TRAJ_DIST_OFFSET`, `DAEDALUS_TRAJ_YAW_FLIP`, `DAEDALUS_TRAJ_YAW_OFFSET_DEG`），含单元测试（5/5 通过）。
- `src/main.rs`：支持由 `DAEDALUS_FIXED_DT_MS` 触发 `TimeUpdateStrategy::ManualDuration`。
- `src/talos/capture.rs`：新增 `LATEST_PUBLISHED_IMG_TS`、`LockstepCaptureGate`、确定性虚拟时间帧戳及启动重复回读过滤。
- `src/talos/plugin.rs`：实现非阻塞 `Time<Virtual>::pause()`/`unpause()` 锁步握手、`DAEDALUS_CAMERA_FOV_DEG` 及 `DAEDALUS_INFER_DELAY_MS` 注入指令/开火队列。
- `eval_client/daedalus_eval.cpp`：新增 `DAEDALUS_LOCKSTEP=1` 确定性帧戳、锁步启动跳过首帧丢弃、传入 `now_override` + `DAEDALUS_INFER_DELAY_MS` 及锁步墙钟超时缩放。
- `run_eval.sh`：向 `ros1_noetic_dev` 容器透传 `DAEDALUS_LOCKSTEP` 与 `DAEDALUS_INFER_DELAY_MS`。

---

## 3. Real2Sim MVP 架构、SysID 结果与一键复现命令

### 目录结构（`/home/nesc/track_ws/daedalus_sim/real2sim/`）
- `bags/`：`3m_blue.bag`, `3m_red.bag`, `5m_blue.bag`, `mix.bag` 本地副本（原始 `/run/media/nesc/SSKData/bag/` 未动）。
- `phase1/`：离线工具源码（`CMakeLists.txt`, `extract_cfg.yaml`, `bag_extract.cpp`, `l0_bag_eval.cpp`, `analyze_bags.py`）与提包日志 `extract_*.log`。
- `build_p1/`：已编译的 `bag_extract` 与 `l0_bag_eval`（对应基线 `6115e4a`）。
- `traces/`：零丢帧提取 CSV（`3m_blue` 3570 帧、`3m_red` 2919 帧、`5m_blue` 3231 帧、`mix` 1159 帧，`decode_failures=0`，`gamma=0.5` 下检测率均 `100.00%`；战斗 3 包 TF 覆盖率 `99.75%–100.00%`，`mix` 无 `/tf` 仅用于检测/光学统计）。
- `trajectories/`：`3m_blue_traj.csv`（3534 点）、`3m_red_traj.csv`（2885 点）、`5m_blue_traj.csv`（3193 点），通过 4× 相位跨板展开 + 零相位 SG 平滑 + 刚体旋正至 `+x_ros` 区间 `[3.76, 5.13]m`。
- `real_car_profile.env` & `sysid_report.md`：实车系统辨识报告与环境变量配置。
- `run_real2sim_suite.sh`：L1 Real2Sim 自动化闭环测试脚本（含标称轨迹 + 时间缩放/距离/翻转 DR）。
- `l0_baseline_6115e4a.txt` & `MILESTONE_SUMMARY.md`：基线 L0 完整日志与阶段汇总文档。

### 关键实车 SysID 参数与 Domain Gap
- **光学视场：** `fx=1797.80, fy=1794.77`（`1440×1080`），对应垂直 FOV `33.4904°`（水平 `43.6513°`），窄于仿真默认 `45°`。
- **有效帧率：** 均周期 `13.4703 ms`（`~74.2 Hz`，录包时间戳受 10 ms 离散化影响表现为 10/20 ms 交替，标准差 ~5 ms）。
- **云台激励限制：** 被动录包中己方云台几乎静止（`rate p95 = 0.010–0.050 rad/s`），PID 增益、端到端指令延迟及云台饱和限幅不可辨识；`real_car_profile.env` 已将速率/加速度限幅恢复为仿真器未限幅默认值（`DAEDALUS_GIMBAL_MAX_RATE=25.0`，`MAX_*_ACC=0.0`），避免误限幅拖累 DR。

### 一键复现命令
```bash
# 1. L0 真实录包未来帧自监督评测（容器内执行）
docker exec ros1_noetic_dev bash -c '
  CFG=/home/nesc/track_ws/daedalus_sim/real2sim/phase1/extract_cfg.yaml
  /home/nesc/track_ws/daedalus_sim/real2sim/build_p1/l0_bag_eval "$CFG" --infer-delay-ms 18.0 \
    /home/nesc/track_ws/daedalus_sim/real2sim/traces/{3m_blue,3m_red,5m_blue}.csv
'

# 2. L1 Real2Sim 实车轨迹 + DR 锁步闭环套装（宿主机执行，自动调容器客户端）
cd /home/nesc/track_ws/daedalus_sim
./real2sim/run_real2sim_suite.sh /home/nesc/track_ws/daedalus_sim/eval_client/build/daedalus_eval 18 2 42

# 3. Daedalus 60 Hz 确定性锁步敏捷用例集
cd /home/nesc/track_ws/daedalus_sim
DAEDALUS_LOCKSTEP=1 DAEDALUS_FIXED_DT_MS=16.667 DAEDALUS_INFER_DELAY_MS=18.0 \
  ./run_suite.sh /home/nesc/track_ws/daedalus_sim/eval_client/build/daedalus_eval realistic 42 12 2 "C0 C1 C8 C4 C6 C7 C9C H7"
```

> **重要限制：** `daedalus` 与 `daedalus_eval` 共用 `/home/nesc/track_ws/.talos_shm`，**切勿并发启动多个 Daedalus 实例**。

---

## 4. 已验证基准数据总表（均于最终状态 `6115e4a` 下复核）

### 4.1 L0 真实录包自监督对比（`9401` 评估帧，`infer_delay_ms=18.0`）
| 分支 / Commit | 0.14s 预测 (原/17mm) | 虚射命中 (原/17mm) | 命中 / 发弹 | `yaw_acc_rms` | `lateral_mean_m` |
|---|---:|---:|---:|---:|---:|
| **`feat/unified-agile-tracking` (`6115e4a`, 当前 HEAD)** | 27.38% / **42.90%** | 56.74% / **65.86%** | 874 / 1327 | 3.2334 | 0.0754 |
| `opt/sudden-stop` (`a8c5ad5`, 未合并) | 27.99% / 43.60% | 56.93% / 65.78% | 869 / 1321 | 3.2193 | 0.0749 |
| `opt/variable-spin` (`7d551d3`, 未合并) | 30.98% / **46.58%** (+3.68pp) | 60.03% / **68.98%** (+3.12pp) | **894 / 1296** | **2.8889** | **0.0689** |

### 4.2 L1 Real2Sim V2 实车轨迹闭环对比（`FOV=33.49°`, `dt=13.470ms`, `lockstep=1`, `dur=12s`, `seed=42`）
| 轨迹用例 | `6115e4a` (HEAD) 命中率 | `6115e4a` 位置/速度/`vyaw` RMSE | `a8c5ad5` (回退前实测) |
|---|---:|---:|---:|
| `3m_blue_nominal` | 73.49% (61/83) | 40.31 mm / 0.286 m/s / 0.859 rad/s | 75.90% (63/83, +2.41pp) |
| `3m_red_nominal` | **78.57% (66/84)** | 48.47 mm / 0.275 m/s / 1.260 rad/s | 70.24% (59/84, **-8.33pp**) |
| `5m_blue_nominal` | **75.56% (68/90)** | 159.19 mm / 0.269 m/s / 1.508 rad/s | 67.78% (61/90, **-7.78pp**) |
| **三包汇总** | **75.88% (195/257)** | `resets=0`, `gt_sync_mismatches=0` | 71.21% (183/257, **-4.67pp**) |

### 4.3 Daedalus 60 Hz 确定性锁步（`dur=12s`, `warmup=2s`, `seed=42`）
| 用例 | `6115e4a` (HEAD) | `opt/sudden-stop` (`a8c5ad5`) | `opt/variable-spin` (`7d551d3`) |
|---|---:|---:|---:|
| `C0_static_3.5m` | **100.00%** (133/133) | — | — |
| `C1_sudden_stop_trans` | 61.42% (78/127) | **64.57%** (+3.15pp) | — |
| `C8_reversal_no_dwell` | 40.60% (54/133) | **48.09%** (+7.49pp) | — |
| `C4_var_spin_moving` | **67.78%** (61/90) | 59.78% (**-8.00pp**) | 65.52% (-2.26pp) |
| `C6_var_spin_sin26` | 73.33% (66/90) | — | **74.42%** (+1.09pp) |
| `C7_const_spin_15` | 99.12% (113/114) | 99.12% (113/114) | 99.13% (114/115) |
| `C9C_far7m_var_spin` | **45.75%** (43/94) | — | 40.21% (**-5.54pp**) |
| `H7_harsh_far7m` | 35.05% (34/97) | **39.56%** (+4.51pp) | 35.96% (+0.90pp) |

### 4.4 构建与单元测试校验状态（回退至 `6115e4a` 后全部重测通过）
- **Rust 单测（宿主机需设置 `PKG_CONFIG_PATH` / `LIBRARY_PATH` 为 `/home/nesc/track_ws/daedalus_sim/.pkgconfig`）：**  
  `cargo test --bin daedalus systems::input::tests` -> **5 passed, 0 failed**。
- **C++ 单测（容器 `ros1_noetic_dev` GCC 9 下，基于轻量源文件列表与 OpenVINO 2024.6.0 编译；注：`sp_vision_25/CMakeLists.txt` 含面向 ROS2/GCC11+ 的 `recorder.cpp`/`codegen.cpp`，在 Noetic 容器下勿直接全量配置该文件）：**
  - `sudden_stop_test`: **ALL CHECKS PASSED**（急停收敛 `440 -> 50 ms`，换向收敛 `420 -> 50 ms`）
  - `variable_spin_test`: **ALL CHECKS PASSED**（S1 `26.24% -> 90.68%`、S2 `62.95% -> 88.69%`、S4 `28.31% -> 39.32%`）
  - `outpost_target_model_test`: **exit 0**
- **ROS / 评测端编译：**
  - `/home/nesc/track_ws/daedalus_sim/eval_client/build/daedalus_eval` 编译通过（exit 0）。
  - `/home/nesc/track_ws/daedalus_sim/real2sim/build_p1/l0_bag_eval` 编译通过（exit 0）。
  - `cmake --build /home/nesc/track_ws/build/superpower_track -j4` 全部节点及 `nodelets` 编译通过（exit 0）。
  - *注意：* 全工作区 `catkin build superpower_track` 会因无关目录 `/home/nesc/track_ws/src/rm_vision/vision_bringup/package.xml`（自 11-04 起为空文件）报 XML 解析错误中止；请继续使用 `cmake --build /home/nesc/track_ws/build/superpower_track -j4`（或处理该空包后重编）。

---

## 5. 下一阶段优先级与接手入口

### P0：解决“变速小陀螺 + 平移”火控切向侧对装甲板空发问题
- **已观测根因（对应 `C4_var_spin_moving`：`vyaw_rmse=2.290 rad/s`，140ms 相位 `RMSE=27.398°`、`p95=43.022°`）：**
  1. **EKF 相位过预测抢切侧板：** `sp_vision_25/tasks/auto_aim/planner/planner.cpp` 行 `341` 与行 `135` 累加 `dt_to_now + delay_time + fly_time` 前推状态；当小陀螺处于减速波谷、`vyaw` 尚未降下来时，`Planner::aim()`（行 `467-495`）在过旋转后的 `state_x` 上挑出“看似最正对”的下一块侧面板；实车真值此时转速更低，弹丸飞抵时该板仍处于大倾角侧面，造成空发。
  2. **减速波谷退出中心锁 + 倾角门限无不确定度裕量：** `daedalus_eval.yaml` 的 `decision_speed: 8.0` 在 `Planner::aim()`（行 `517-525`）对应的中心锁过渡带为 `4.4 ~ 6.8 rad/s`；变速减速掉入该区间时 `center_blend < 0.5`，云台放弃锁中心去追预测侧板；且 `angle_clear`（行 `232-234`，`planner.hpp` 行 `99` 默认 `spin_max_fire_angle=55°`）与 `armor_hit_clear`（行 `250-260`）均未按相位预测不确定度或 `|alpha|` 动态收紧开火角门限。
- **建议改动方向：**
  1. 在 `planner.cpp` 行 `232-260` 基于 EKF 相位协方差 `sqrt(P(6,6) + dt_pred^2 * P(7,7))` 或 `|alpha|` 动态收紧 `spin_max_fire_angle_rad_` / 扩大侧向击中裕度检验；
  2. 为 `center_blend`（行 `517-525`）与 `spin_lock` 增加基于 `mean_vyaw` 与状态滞回的向下保持，避免高速变速波谷短暂退出中心锁去追高速掠过的侧板；
  3. 同步关注 `opt/sudden-stop`（`a8c5ad5`）在平动+小陀螺叠加工况下与中心观测的耦合问题（如需继续推进急停增益，应先在 `w_abs > 1.5` 或双板期禁止 `soft_accel_only` 扩方差与 `trans_accel_` 正反馈）。

### P1：拆解验证 `opt/variable-spin`（`7d551d3`）真实录包收益与 7m 回退的解耦
- 以 L0（`+3.68pp` 预测 / `+3.12pp` 虚射 / `-10.7% yaw_acc_rms`）+ L1 Real2Sim + 全量 18 用例确定性锁步为基准，对 `7d551d3` 的三处改动（纯 Singer `harmonic_omega=0.0`、双板 `r_yaw` 紧缩、`planner.cpp` `0.85 * mean_vyaw` 中心锁支持）做单因素消融，保留实车收益同时消除 `C9C` `-5.54pp` 回退。

### P2：带指令/推理时间戳的主动实车录包
- 采集包含 `/gimbal_cmd` 设定值与检测推理时间戳的闭环实车 ROS1 bag，升级 `phase1/analyze_bags.py` 辨识真实云台闭环带宽、PID 参数及端到端通信延迟。
