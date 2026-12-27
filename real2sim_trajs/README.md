# Tracked Benchmark Trajectories (`real2sim_trajs/`)

本目录存放纳入 Git 版本控制的标准化 `csv_traj` 仿真轨迹（未列在 `.gitignore` 白名单中的临时/实车录包轨迹默认忽略）。

## CSV 列格式（ROS 坐标系）

- 基础 8 列：`t_s,x_ros,y_ros,z_ros,vx_ros,vy_ros,yaw_ros,vyaw_ros`
- 3D 垂向扩展（第 9 列）：`vz_ros`，需配合 `DAEDALUS_TRAJ_USE_Z=1`（关闭物理重力，严格按轨迹驱动 `z/vz`）
- 3D 倾角扩展（第 10–11 列）：`pitch_ros,roll_ros`（rad），需配合 `DAEDALUS_TRAJ_TILT=1`（解除 X/Z 旋转锁）

---

## 1. 动力学五工况套件（`D1–D5`）

- **来源视频**：`BV1J3bi6kE3S`（2026-12-26 提取）
- **生成脚本**：`python3 real2sim_trajs/gen_dynamics_trajs.py`（100 Hz 平滑采样，循环无缝衔接，`DAEDALUS_TRAJ_LOOP=1` 默认开启）
- **标准入口**：`dx_track` 侧 `./scripts/test_daedalus_hit_rate.sh --suite dynamics`，或本仓 `./run_suite.sh ./eval_client/build/daedalus_eval realistic 42 15 2 "D1 D2 D3 D4 D5"`

| Case | 文件名 | 运动学特征 | 配套环境变量 | 考核重点 |
|---|---|---|---|---|
| `D1` | `dynamics_d1_rail_spin.csv` | 3.2 m 垂直距，3.0 m 滑轨往复（均速 1.0–1.2 m/s，峰值 1.45 m/s）+ 6.4 rad/s 小陀螺 | 无额外开关 | 滑轨平移与中速小陀螺耦合下的跟踪与有效射速（惯量自适应 `spin_follow_bw_hz`） |
| `D2` | `dynamics_d2_ramp_jump.csv` | 2.0–3.3 m 斜向冲坡（3.05 m/s）+ 抛物线腾空（0.49 s，最高 0.48 m）+ 落地制动 | `DAEDALUS_TRAJ_USE_Z=1` | 飞坡离地高垂向动力学开火门控（`max_fire_vz` / `max_fire_az`）与落地快速恢复 |
| `D3` | `dynamics_d3_self_spin_rail.csv` | 2.2–4.5 m 斜向滑轨（峰值 1.50 m/s）+ 敌方 6.4 rad/s 小陀螺 | `DAEDALUS_SELF_VYAW=7.85` | 己方 75 RPM 小陀螺叠加机械抖动下打斜向移动旋转靶 |
| `D4` | `dynamics_d4_dual_spin.csv` | 2.0–2.8 m 轻微漂移 + 敌方 4.5 rad/s 小陀螺 | `DAEDALUS_SELF_VYAW=9.4` | 己方轮腿 90 RPM 高速自旋与敌方小陀螺近距对射 |
| `D5` | `dynamics_d5_wheel_leg_jump.csv` | 2.2–2.8 m 横向高频摆动（±0.5 m，1.4 m/s）+ 垂向腿长起伏（0–0.22 m） | `DAEDALUS_TRAJ_USE_Z=1` | 轮腿高频横摆与垂向起伏下的抗误拦与连发命中率 |

---

## 2. RM2026 赛场对抗套件（`M1`、`M5`；其余 `M2/M3/M4/M6` 为参数化场景）

- **来源视频**：`BV1SVum63E7c`（RM2026 Finals，2026-12-26 提取）
- **标准入口**：`dx_track` 侧 `./scripts/test_daedalus_hit_rate.sh --suite match`，或本仓 `./run_suite.sh ./eval_client/build/daedalus_eval realistic 42 12 2 "M1 M2 M3 M4 M5 M6"`

| Case | 文件名 | 运动学特征 | 配套环境变量 | 考核重点 |
|---|---|---|---|---|
| `M1` | `match26_m1_slope_3d.csv` | 3D 斜坡往返 + 15° 车体俯仰/横滚倾角 | `DAEDALUS_TRAJ_USE_Z=1` `DAEDALUS_TRAJ_TILT=1` `DAEDALUS_SELF_Z=0.60` | 高地打斜坡 3D PnP 姿态与高度预测 |
| `M5` | `match26_m5_collision_impulse.csv` | 小陀螺平移中的瞬时碰撞速度反向与角速度骤降 | 无额外开关 | 碰撞冲击下的速度/角速度突变收敛与防飞炮 |

---

## 3. 新增持久化轨迹规范

1. 从视频或实车录包提取的基准 CSV **不得只保存在会话 `scratch/` 目录**，必须放入本目录并以套件前缀命名（如 `dynamics_d*.csv`、`match26_*.csv`）。
2. 在仓库根目录 `.gitignore` 中加入对应白名单规则，并在本 `README.md` 登记来源、物理参数与必填环境变量。
3. 在 `run_suite.sh` 与 `dx_track/scripts/test_daedalus_hit_rate.sh` 中注册对应 Case/Suite，确保本地与 Windows 4070 Runner 均可一键复现。
