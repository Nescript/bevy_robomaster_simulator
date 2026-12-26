use bevy::prelude::*;
use std::sync::atomic::Ordering;

use crate::components::{
    ActiveSlapper, Controlled, DecoyInfantry, Infantry, InfantryChassis, InfantryGimbal,
    SlapperInfantry, SubscribeAutoAim,
};
use crate::config::SimulationConfig;
use crate::robomaster::vehicle::movement::VehicleDynamic;
use crate::systems::ControllerState;
use avian3d::prelude::*;

const CHASSIS_ROTATION_STOP_EPSILON: f32 = 1e-3;
const CHASSIS_TILT_LIMIT: f32 = 20.0 * std::f32::consts::PI / 180.0;

fn update_chassis_rotation(
    chassis_transform: &mut Transform,
    chassis_data: &mut InfantryChassis,
    yaw_input: f32,
    roll_input: f32,
    pitch_input: f32,
    yaw_rotation_speed: f32,
    yaw_acceleration: f32,
    tilt_rotation_speed: f32,
    dt: f32,
) {
    let target_yaw_velocity = yaw_input * yaw_rotation_speed;
    let max_velocity_delta = yaw_acceleration * dt;
    chassis_data.yaw_velocity = move_towards(
        chassis_data.yaw_velocity,
        target_yaw_velocity,
        max_velocity_delta,
    );

    if chassis_data.yaw_velocity.abs() < CHASSIS_ROTATION_STOP_EPSILON
        && target_yaw_velocity.abs() < CHASSIS_ROTATION_STOP_EPSILON
    {
        chassis_data.yaw_velocity = 0.0;
    }

    chassis_data.yaw += chassis_data.yaw_velocity * dt;
    chassis_data.roll = (chassis_data.roll + roll_input * tilt_rotation_speed * dt)
        .clamp(-CHASSIS_TILT_LIMIT, CHASSIS_TILT_LIMIT);
    chassis_data.pitch = (chassis_data.pitch + pitch_input * tilt_rotation_speed * dt)
        .clamp(-CHASSIS_TILT_LIMIT, CHASSIS_TILT_LIMIT);
    chassis_transform.rotation = Quat::from_euler(
        EulerRot::YXZ,
        chassis_data.yaw,
        chassis_data.pitch,
        chassis_data.roll,
    );
}

fn move_towards(current: f32, target: f32, max_delta: f32) -> f32 {
    current + (target - current).clamp(-max_delta, max_delta)
}

pub fn vehicle_controls(
    time: Res<Time>,
    controller: Res<ControllerState>,
    config: Res<SimulationConfig>,
    infantry: Single<(Forces, &Mass, &mut VehicleDynamic), (With<Infantry>, With<Controlled>)>,
    gimbal: Single<
        (&GlobalTransform, &InfantryGimbal),
        (With<Controlled>, Without<InfantryChassis>),
    >,
    chassis: Single<
        (&mut Transform, &mut InfantryChassis),
        (
            With<Controlled>,
            Without<InfantryGimbal>,
            With<InfantryChassis>,
            Without<Infantry>,
        ),
    >,
) {
    let controller = controller.controlled;
    let input = controller.movement;
    let boost = controller.boost_multiplier();

    let (mut forces, &Mass(mass), mut dynamic) = infantry.into_inner();

    let dt = time.delta_secs();
    dynamic.linear(
        &mut forces,
        mass,
        gimbal.into_inner().0,
        input,
        time.delta_secs(),
        boost,
    );

    let (mut chassis_transform, mut chassis_data) = chassis.into_inner();
    let self_vyaw = env_f32("DAEDALUS_SELF_VYAW", 0.0);
    if self_vyaw.abs() > 1e-4 {
        chassis_data.yaw_velocity = self_vyaw;
        chassis_data.yaw += self_vyaw * dt;
        chassis_transform.rotation = Quat::from_euler(
            EulerRot::YXZ,
            chassis_data.yaw,
            chassis_data.pitch,
            chassis_data.roll,
        );
    } else {
        update_chassis_rotation(
            &mut chassis_transform,
            &mut chassis_data,
            controller.chassis_yaw,
            controller.chassis_roll,
            controller.chassis_pitch,
            config.vehicle.rotation_speed,
            config.vehicle.yaw_acceleration,
            config.vehicle.tilt_rotation_speed,
            dt,
        );
    }
}

pub fn remote_vehicle_controls(
    time: Res<Time>,
    controller: Res<ControllerState>,
    config: Res<SimulationConfig>,
    infantry: Single<
        (&GlobalTransform, Forces, &Mass, &mut VehicleDynamic),
        (With<ActiveSlapper>, With<Infantry>, Without<Controlled>),
    >,
    chassis: Single<
        (&mut Transform, &mut InfantryChassis),
        (
            With<ActiveSlapper>,
            With<InfantryChassis>,
            Without<InfantryGimbal>,
            Without<Infantry>,
        ),
    >,
) {
    if std::env::var("DAEDALUS_SCENARIO")
        .ok()
        .is_some_and(|s| {
            matches!(
                s.as_str(),
                "baseline_static" | "sudden_stop" | "variable_spin" | "csv_traj"
            )
        })
    {
        return;
    }
    let controller = controller.remote;
    let input = controller.movement;
    let boost = controller.boost_multiplier();

    let (infantry_global_transform, mut forces, &Mass(mass), mut dynamic) = infantry.into_inner();

    let dt = time.delta_secs();
    dynamic.linear(
        &mut forces,
        mass,
        infantry_global_transform,
        input,
        time.delta_secs(),
        boost,
    );

    let (mut chassis_transform, mut chassis_data) = chassis.into_inner();
    let self_vyaw = env_f32("DAEDALUS_SELF_VYAW", 0.0);
    if self_vyaw.abs() > 1e-4 {
        chassis_data.yaw_velocity = self_vyaw;
        chassis_data.yaw += self_vyaw * dt;
        chassis_transform.rotation = Quat::from_euler(
            EulerRot::YXZ,
            chassis_data.yaw,
            chassis_data.pitch,
            chassis_data.roll,
        );
    } else {
        update_chassis_rotation(
            &mut chassis_transform,
            &mut chassis_data,
            controller.chassis_yaw,
            controller.chassis_roll,
            controller.chassis_pitch,
            config.vehicle.rotation_speed,
            config.vehicle.yaw_acceleration,
            config.vehicle.tilt_rotation_speed,
            dt,
        );
    }
}

fn env_f32(name: &str, default_val: f32) -> f32 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse::<f32>().ok())
        .unwrap_or(default_val)
}

#[derive(Clone, Debug)]
pub struct TrajSample {
    t_s: f32,
    x_ros: f32,
    y_ros: f32,
    z_ros: f32,
    vx_ros: f32,
    vy_ros: f32,
    vz_ros: Option<f32>,
    yaw_ros: f32,
    vyaw_ros: f32,
    pitch_ros: f32,
    roll_ros: f32,
}

#[derive(Clone, Debug)]
pub struct CsvTrajectory {
    samples: Vec<TrajSample>,
}

fn wrap_pi_f32(a: f32) -> f32 {
    let mut x = (a + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU);
    if x < 0.0 {
        x += std::f32::consts::TAU;
    }
    x - std::f32::consts::PI
}

impl CsvTrajectory {
    pub fn parse_str(text: &str) -> Result<Self, String> {
        let mut samples = Vec::new();
        for (line_idx, raw) in text.lines().enumerate() {
            let line = raw.trim();
            if line.is_empty() || line.starts_with('#') || line.starts_with("t_s") {
                continue;
            }
            let cols: Vec<&str> = line.split(',').map(|s| s.trim()).collect();
            if cols.len() < 8 {
                return Err(format!(
                    "line {} has {} cols, expected >= 8",
                    line_idx + 1,
                    cols.len()
                ));
            }
            let p = |i: usize| -> Result<f32, String> {
                cols[i]
                    .parse::<f32>()
                    .map_err(|e| format!("line {} col {}: {}", line_idx + 1, i, e))
            };
            let t_s = p(0)?;
            let x_ros = p(1)?;
            let y_ros = p(2)?;
            let z_ros = p(3)?;
            let vx_ros = p(4)?;
            let vy_ros = p(5)?;
            let yaw_ros = p(6)?;
            let vyaw_ros = p(7)?;
            let vz_ros = if cols.len() >= 9 && !cols[8].is_empty() {
                cols[8].parse::<f32>().ok().filter(|v| v.is_finite())
            } else {
                None
            };
            let pitch_ros = if cols.len() >= 10 && !cols[9].is_empty() {
                cols[9].parse::<f32>().ok().filter(|v| v.is_finite()).unwrap_or(0.0)
            } else {
                0.0
            };
            let roll_ros = if cols.len() >= 11 && !cols[10].is_empty() {
                cols[10].parse::<f32>().ok().filter(|v| v.is_finite()).unwrap_or(0.0)
            } else {
                0.0
            };
            if ![t_s, x_ros, y_ros, z_ros, vx_ros, vy_ros, yaw_ros, vyaw_ros]
                .into_iter()
                .all(f32::is_finite)
            {
                continue;
            }
            samples.push(TrajSample {
                t_s,
                x_ros,
                y_ros,
                z_ros,
                vx_ros,
                vy_ros,
                vz_ros,
                yaw_ros,
                vyaw_ros,
                pitch_ros,
                roll_ros,
            });
        }
        if samples.len() < 2 {
            return Err("CSV trajectory needs at least 2 valid samples".to_string());
        }
        samples.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
        Ok(Self { samples })
    }

    pub fn load_from_path(path: &str) -> Result<Self, String> {
        let content = std::fs::read_to_string(path)
            .map_err(|e| format!("failed to read trajectory CSV '{}': {}", path, e))?;
        Self::parse_str(&content)
    }

    pub fn sample_ros_with_tilt(
        &self,
        t_s: f32,
        time_scale: f32,
        loop_traj: bool,
        dist_offset: f32,
        yaw_flip: bool,
        yaw_offset_rad: f32,
    ) -> (f32, f32, f32, f32, f32, f32, f32, f32, f32, f32) {
        let t0 = self.samples.first().unwrap().t_s;
        let t1 = self.samples.last().unwrap().t_s;
        let dur = (t1 - t0).max(1e-3);
        let scaled = t_s.max(0.0) * time_scale.max(0.05);
        let t_query = if loop_traj {
            t0 + scaled.rem_euclid(dur)
        } else {
            (t0 + scaled).clamp(t0, t1)
        };

        let idx = self.samples.partition_point(|s| s.t_s <= t_query);
        let (s0, s1) = if idx == 0 {
            (&self.samples[0], &self.samples[0])
        } else if idx >= self.samples.len() {
            let last = &self.samples[self.samples.len() - 1];
            (last, last)
        } else {
            (&self.samples[idx - 1], &self.samples[idx])
        };

        let dt = s1.t_s - s0.t_s;
        let alpha = if dt > 1e-6 {
            ((t_query - s0.t_s) / dt).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let mut x = s0.x_ros + alpha * (s1.x_ros - s0.x_ros) + dist_offset;
        let mut y = s0.y_ros + alpha * (s1.y_ros - s0.y_ros);
        let z = s0.z_ros + alpha * (s1.z_ros - s0.z_ros);
        let ts = time_scale.max(0.05);
        let vx = (s0.vx_ros + alpha * (s1.vx_ros - s0.vx_ros)) * ts;
        let mut vy = (s0.vy_ros + alpha * (s1.vy_ros - s0.vy_ros)) * ts;
        let vz = match (s0.vz_ros, s1.vz_ros) {
            (Some(v0), Some(v1)) => (v0 + alpha * (v1 - v0)) * ts,
            _ if dt > 1e-6 => ((s1.z_ros - s0.z_ros) / dt) * ts,
            _ => 0.0,
        };
        let dyaw = wrap_pi_f32(s1.yaw_ros - s0.yaw_ros);
        let mut yaw = wrap_pi_f32(s0.yaw_ros + alpha * dyaw + yaw_offset_rad);
        let mut vyaw = (s0.vyaw_ros + alpha * (s1.vyaw_ros - s0.vyaw_ros)) * ts;
        let pitch = s0.pitch_ros + alpha * (s1.pitch_ros - s0.pitch_ros);
        let mut roll = s0.roll_ros + alpha * (s1.roll_ros - s0.roll_ros);
        if yaw_flip {
            y = -y;
            vy = -vy;
            yaw = -yaw;
            vyaw = -vyaw;
            roll = -roll;
        }
        x = x.clamp(0.8, 16.0);
        (x, y, z, vx, vy, vz, yaw, vyaw, pitch, roll)
    }

    /// Evaluate ROS-frame state `(x, y, z, vx, vy, vz, yaw, vyaw)` at elapsed sim time `t_s`,
    /// applying optional time scale, looping, distance offset, yaw mirror flip, and yaw offset.
    pub fn sample_ros(
        &self,
        t_s: f32,
        time_scale: f32,
        loop_traj: bool,
        dist_offset: f32,
        yaw_flip: bool,
        yaw_offset_rad: f32,
    ) -> (f32, f32, f32, f32, f32, f32, f32, f32) {
        let (x, y, z, vx, vy, vz, yaw, vyaw, _, _) = self.sample_ros_with_tilt(
            t_s,
            time_scale,
            loop_traj,
            dist_offset,
            yaw_flip,
            yaw_offset_rad,
        );
        (x, y, z, vx, vy, vz, yaw, vyaw)
    }
}

/// Convert ROS `odom` `(x, y, vx, vy, yaw, vyaw)` into Bevy `scenario_driver`
/// `(target_x, target_z, target_vx, target_vz, target_yaw, target_vyaw)` matching
/// `talos::plugin::M_ALIGN_MAT3` (`ros_x = -bevy_z`, `ros_y = -bevy_x`).
pub fn ros_traj_to_bevy(
    x_ros: f32,
    y_ros: f32,
    vx_ros: f32,
    vy_ros: f32,
    yaw_ros: f32,
    vyaw_ros: f32,
) -> (f32, f32, f32, f32, f32, f32) {
    (-y_ros, -x_ros, -vy_ros, -vx_ros, yaw_ros, vyaw_ros)
}

#[derive(Default)]
pub struct SuddenStopKinematics {
    initialized: bool,
    phase: u8,
    stop_timer: f32,
    cycle_idx: u32,
    s: f32,
    v_s: f32,
}

pub fn scenario_driver_system(
    time: Res<Time>,
    mut start_time: Local<Option<f32>>,
    mut accum_yaw: Local<f32>,
    mut stop_kin: Local<SuddenStopKinematics>,
    mut cached_traj: Local<Option<Result<CsvTrajectory, String>>>,
    mut infantry_q: Query<
        (&mut Transform, &mut LinearVelocity, &mut AngularVelocity),
        (With<ActiveSlapper>, With<Infantry>, Without<Controlled>),
    >,
    mut chassis_q: Query<
        (&mut Transform, &mut InfantryChassis),
        (
            With<ActiveSlapper>,
            With<InfantryChassis>,
            Without<InfantryGimbal>,
            Without<Infantry>,
        ),
    >,
) {
    let Ok(scenario) = std::env::var("DAEDALUS_SCENARIO") else {
        return;
    };
    if scenario.is_empty() {
        return;
    }
    let Ok((mut inf_tf, mut lin_vel, mut ang_vel)) = infantry_q.single_mut() else {
        return;
    };
    let dt = time.delta_secs();
    let t0 = *start_time.get_or_insert_with(|| time.elapsed_secs());
    let t = (time.elapsed_secs() - t0).max(0.0);

    let target_dist = env_f32("DAEDALUS_TARGET_DIST", 3.5);
    let v0 = env_f32("DAEDALUS_GYRO_V0", 0.6);
    let v1 = env_f32("DAEDALUS_GYRO_V1", 1.8).max(0.1);
    let v2 = env_f32("DAEDALUS_GYRO_V2", 1.0);
    let w_max = env_f32("DAEDALUS_SPIN_MAX", 15.0);
    let spin_wave = std::env::var("DAEDALUS_SPIN_WAVE").unwrap_or_else(|_| "abs_sin5".to_string());
    let spin_dir_flip = env_f32("DAEDALUS_SPIN_DIR_FLIP", 0.0) > 0.5;
    let eval_spin_wave = |time_s: f32| -> f32 {
        let base = match spin_wave.trim().to_ascii_lowercase().as_str() {
            "sin" => {
                let w_mean = env_f32("DAEDALUS_SPIN_MEAN", 8.0);
                let w_amp = env_f32("DAEDALUS_SPIN_AMP", 4.5);
                let w_mod = env_f32("DAEDALUS_SPIN_MOD_OMEGA", 2.6);
                w_mean + w_amp * (w_mod * time_s).sin()
            }
            "chirp" => {
                let f_inst = (1.0 / v1) * (1.0 + 0.28 * (0.45 * time_s).sin());
                let phase = std::f32::consts::TAU * f_inst * time_s;
                w_max * (-v0 * phase.sin().abs().powi(5) + v2)
            }
            _ => {
                let vel_scale =
                    -v0 * (std::f32::consts::TAU * time_s / v1).sin().abs().powi(5) + v2;
                w_max * vel_scale
            }
        };
        if spin_dir_flip {
            let flip_period = env_f32("DAEDALUS_SPIN_FLIP_PERIOD", 3.2).max(0.5);
            let sign = if ((time_s / flip_period).floor() as i32) % 2 == 0 {
                1.0
            } else {
                -1.0
            };
            let ramp = ((time_s.rem_euclid(flip_period) / 0.25).min(1.0)
                * ((flip_period - time_s.rem_euclid(flip_period)) / 0.25).min(1.0))
            .clamp(0.0, 1.0);
            base * sign * ramp
        } else {
            base
        }
    };

    let (target_x, target_z, target_vx, target_vz, target_vyaw) =
        match scenario.as_str() {
            "baseline_static" => {
                let vyaw = env_f32("DAEDALUS_STATIC_VYAW", 0.0);
                (0.0_f32, -target_dist, 0.0_f32, 0.0_f32, vyaw)
            }
            "sudden_stop" => {
                let speed = env_f32("DAEDALUS_STOP_SPEED", 4.0);
                let range = env_f32("DAEDALUS_STOP_RANGE", 1.20);
                let stop_dur = env_f32("DAEDALUS_STOP_DUR", 0.60);
                let stop_dur_alt = env_f32("DAEDALUS_STOP_DUR_ALT", stop_dur);
                let accel = env_f32("DAEDALUS_STOP_ACCEL", 18.0);
                let angle_rad = env_f32("DAEDALUS_STOP_ANGLE_DEG", 0.0).to_radians();
                let dir_x = angle_rad.cos();
                let dir_z = angle_rad.sin();

                let (s, v_s) = if accel <= 0.0 {
                    let move_dur = (2.0 * range / speed).max(0.2);
                    let cycle_period = 2.0 * (move_dur + stop_dur);
                    let cycle = t.rem_euclid(cycle_period);
                    if cycle < move_dur {
                        (-range + speed * cycle, speed)
                    } else if cycle < move_dur + stop_dur {
                        (range, 0.0)
                    } else if cycle < 2.0 * move_dur + stop_dur {
                        (range - speed * (cycle - (move_dur + stop_dur)), -speed)
                    } else {
                        (-range, 0.0)
                    }
                } else {
                    if !stop_kin.initialized {
                        stop_kin.initialized = true;
                        stop_kin.phase = 0;
                        stop_kin.s = -range;
                        stop_kin.v_s = 0.0;
                        stop_kin.cycle_idx = 0;
                    }
                    match stop_kin.phase {
                        0 => {
                            let rem = (range - stop_kin.s).max(0.0);
                            let d_brake = (stop_kin.v_s.max(0.0).powi(2)) / (2.0 * accel);
                            let desired_v = if d_brake + 0.01 >= rem { 0.0 } else { speed };
                            stop_kin.v_s = move_towards(stop_kin.v_s, desired_v, accel * dt);
                            stop_kin.s = (stop_kin.s + stop_kin.v_s * dt).min(range);
                            if (stop_kin.s >= range - 0.015 && stop_kin.v_s <= 0.05)
                                || (desired_v == 0.0 && stop_kin.v_s <= 1e-3)
                            {
                                stop_kin.v_s = 0.0;
                                stop_kin.phase = 1;
                                stop_kin.stop_timer = if stop_kin.cycle_idx % 2 == 0 {
                                    stop_dur
                                } else {
                                    stop_dur_alt
                                };
                            }
                        }
                        1 => {
                            stop_kin.v_s = 0.0;
                            stop_kin.stop_timer -= dt;
                            if stop_kin.stop_timer <= 0.0 {
                                stop_kin.phase = 2;
                                stop_kin.cycle_idx = stop_kin.cycle_idx.wrapping_add(1);
                            }
                        }
                        2 => {
                            let rem = (stop_kin.s + range).max(0.0);
                            let d_brake = (stop_kin.v_s.min(0.0).powi(2)) / (2.0 * accel);
                            let desired_v = if d_brake + 0.01 >= rem { 0.0 } else { -speed };
                            stop_kin.v_s = move_towards(stop_kin.v_s, desired_v, accel * dt);
                            stop_kin.s = (stop_kin.s + stop_kin.v_s * dt).max(-range);
                            if (stop_kin.s <= -range + 0.015 && stop_kin.v_s >= -0.05)
                                || (desired_v == 0.0 && stop_kin.v_s >= -1e-3)
                            {
                                stop_kin.v_s = 0.0;
                                stop_kin.phase = 3;
                                stop_kin.stop_timer = if stop_kin.cycle_idx % 2 == 0 {
                                    stop_dur
                                } else {
                                    stop_dur_alt
                                };
                            }
                        }
                        _ => {
                            stop_kin.v_s = 0.0;
                            stop_kin.stop_timer -= dt;
                            if stop_kin.stop_timer <= 0.0 {
                                stop_kin.phase = 0;
                                stop_kin.cycle_idx = stop_kin.cycle_idx.wrapping_add(1);
                            }
                        }
                    }
                    (stop_kin.s, stop_kin.v_s)
                };

                let vyaw = if env_f32("DAEDALUS_STOP_VAR_GYRO", 0.0) > 0.5 {
                    eval_spin_wave(t)
                } else {
                    env_f32("DAEDALUS_STOP_VYAW", 8.0)
                };
                (
                    dir_x * s,
                    -target_dist + dir_z * s,
                    dir_x * v_s,
                    dir_z * v_s,
                    vyaw,
                )
            }
            "variable_spin" => {
                let vyaw = eval_spin_wave(t);
                let move_amp = env_f32("DAEDALUS_SPIN_MOVE_AMP", 0.0);
                let move_omega = env_f32("DAEDALUS_SPIN_MOVE_OMEGA", 2.2);
                let angle_rad = env_f32("DAEDALUS_SPIN_MOVE_ANGLE_DEG", 0.0).to_radians();
                let dir_x = angle_rad.cos();
                let dir_z = angle_rad.sin();
                let s = move_amp * (move_omega * t).sin();
                let v_s = move_amp * move_omega * (move_omega * t).cos();
                (
                    dir_x * s,
                    -target_dist + dir_z * s,
                    dir_x * v_s,
                    dir_z * v_s,
                    vyaw,
                )
            }
            "csv_traj" => {
                let traj_res = cached_traj.get_or_insert_with(|| {
                    let path = std::env::var("DAEDALUS_TRAJ_CSV").map_err(|_| {
                        "DAEDALUS_TRAJ_CSV must be set for csv_traj scenario".to_string()
                    })?;
                    let res = CsvTrajectory::load_from_path(&path);
                    if let Err(ref err) = res {
                        error!("{}", err);
                    }
                    res
                });
                let Ok(traj) = traj_res else {
                    return;
                };
                let time_scale = env_f32("DAEDALUS_TRAJ_TIME_SCALE", 1.0);
                let loop_traj = env_f32("DAEDALUS_TRAJ_LOOP", 1.0) > 0.5;
                let dist_offset = env_f32("DAEDALUS_TRAJ_DIST_OFFSET", 0.0);
                let yaw_flip = env_f32("DAEDALUS_TRAJ_YAW_FLIP", 0.0) > 0.5;
                let yaw_offset_rad = env_f32("DAEDALUS_TRAJ_YAW_OFFSET_DEG", 0.0).to_radians();
                let use_z = env_f32("DAEDALUS_TRAJ_USE_Z", 0.0) > 0.5;
                let use_tilt = env_f32("DAEDALUS_TRAJ_TILT", 0.0) > 0.5;
                let (rx, ry, rz, rvx, rvy, rvz, ryaw, rvyaw, rpitch, rroll) = traj
                    .sample_ros_with_tilt(
                        t,
                        time_scale,
                        loop_traj,
                        dist_offset,
                        yaw_flip,
                        yaw_offset_rad,
                    );
                let (bx, bz, bvx, bvz, byaw, bvyaw) =
                    ros_traj_to_bevy(rx, ry, rvx, rvy, ryaw, rvyaw);
                *accum_yaw = byaw;
                inf_tf.translation.x = bx;
                inf_tf.translation.z = bz;
                if use_z {
                    const BASE_Y: f32 = 0.232;
                    inf_tf.translation.y = BASE_Y + rz.max(0.0);
                    lin_vel.0.y = rvz;
                }
                let world_tilt = if use_tilt && (rpitch.abs() > 1e-4 || rroll.abs() > 1e-4) {
                    Quat::from_euler(EulerRot::XYZ, -rpitch, 0.0, -rroll)
                } else {
                    Quat::IDENTITY
                };
                inf_tf.rotation = world_tilt * Quat::from_rotation_y(byaw);
                lin_vel.0.x = bvx;
                lin_vel.0.z = bvz;
                ang_vel.0 = world_tilt * Vec3::new(0.0, bvyaw, 0.0);
                if let Ok((mut chassis_tf, mut chassis_data)) = chassis_q.single_mut() {
                    chassis_tf.rotation = Quat::IDENTITY;
                    chassis_data.yaw = byaw;
                    chassis_data.yaw_velocity = bvyaw;
                }
                return;
            }
            _ => return,
        };

    *accum_yaw = (*accum_yaw + target_vyaw * dt).rem_euclid(std::f32::consts::TAU);
    let target_yaw = *accum_yaw;

    inf_tf.translation.x = target_x;
    inf_tf.translation.z = target_z;
    inf_tf.rotation = Quat::from_rotation_y(target_yaw);
    lin_vel.0.x = target_vx;
    lin_vel.0.z = target_vz;
    ang_vel.0 = Vec3::new(0.0, target_vyaw, 0.0);

    if let Ok((mut chassis_tf, mut chassis_data)) = chassis_q.single_mut() {
        chassis_tf.rotation = Quat::IDENTITY;
        chassis_data.yaw = target_yaw;
        chassis_data.yaw_velocity = target_vyaw;
    }
}

pub fn decoy_driver_system(
    time: Res<Time>,
    mut start_time: Local<Option<f32>>,
    mut accum_yaw: Local<f32>,
    mut infantry_q: Query<
        (&mut Transform, &mut LinearVelocity, &mut AngularVelocity),
        (With<DecoyInfantry>, With<Infantry>, Without<Controlled>, Without<ActiveSlapper>),
    >,
    mut chassis_q: Query<
        (&mut Transform, &mut InfantryChassis),
        (
            With<DecoyInfantry>,
            With<InfantryChassis>,
            Without<InfantryGimbal>,
            Without<Infantry>,
        ),
    >,
) {
    let Ok(mode) = std::env::var("DAEDALUS_DECOY_MODE") else {
        return;
    };
    if mode.is_empty() {
        return;
    }
    let Ok((mut inf_tf, mut lin_vel, mut ang_vel)) = infantry_q.single_mut() else {
        return;
    };
    let dt = time.delta_secs();
    let t0 = *start_time.get_or_insert_with(|| time.elapsed_secs());
    let t = (time.elapsed_secs() - t0).max(0.0);

    let target_dist = env_f32("DAEDALUS_TARGET_DIST", 4.0);
    let z_off = env_f32("DAEDALUS_DECOY_Z_OFFSET", -0.55);
    let range = env_f32("DAEDALUS_DECOY_RANGE", 1.4);
    let omega = env_f32("DAEDALUS_DECOY_OMEGA", 1.7);
    let vyaw = env_f32("DAEDALUS_DECOY_VYAW", -10.0);

    let x = range * (omega * t + std::f32::consts::FRAC_PI_2).sin();
    let vx = range * omega * (omega * t + std::f32::consts::FRAC_PI_2).cos();
    let z_wave = 0.25 * (0.9 * t).sin();
    let vz = 0.25 * 0.9 * (0.9 * t).cos();
    let z = -target_dist - z_off + z_wave;

    *accum_yaw = (*accum_yaw + vyaw * dt).rem_euclid(std::f32::consts::TAU);
    inf_tf.translation.x = x;
    inf_tf.translation.z = z;
    inf_tf.rotation = Quat::from_rotation_y(*accum_yaw);
    lin_vel.0.x = vx;
    lin_vel.0.z = vz;
    ang_vel.0 = Vec3::new(0.0, vyaw, 0.0);

    if let Ok((mut chassis_tf, mut chassis_data)) = chassis_q.single_mut() {
        chassis_tf.rotation = Quat::IDENTITY;
        chassis_data.yaw = *accum_yaw;
        chassis_data.yaw_velocity = vyaw;
    }
}

pub fn gimbal_controls(
    time: Res<Time>,
    controller: Res<ControllerState>,
    enabled: Res<SubscribeAutoAim>,
    config: Res<SimulationConfig>,
    gimbal: Single<
        (&mut Transform, &mut InfantryGimbal),
        (With<Controlled>, Without<InfantryChassis>),
    >,
) {
    if enabled.load(Ordering::Acquire) {
        return;
    }

    let dt = time.delta_secs();
    let (mut gimbal_transform, mut gimbal_data) = gimbal.into_inner();

    (gimbal_data.local_yaw, gimbal_data.pitch, _) =
        gimbal_transform.rotation.to_euler(EulerRot::YXZ);

    let controller = controller.controlled;
    let rotation_speed = config.vehicle.gimbal_rotation_speed * controller.gimbal_scale() * dt;
    gimbal_data.local_yaw += controller.gimbal.x * rotation_speed;
    gimbal_data.pitch += controller.gimbal.y * rotation_speed;

    gimbal_data.pitch = gimbal_data.pitch.clamp(
        -config.vehicle.gimbal_pitch_limit,
        config.vehicle.gimbal_pitch_limit,
    );

    let gimbal_rotation =
        Quat::from_euler(EulerRot::YXZ, gimbal_data.local_yaw, gimbal_data.pitch, 0.0);

    gimbal_transform.rotation = gimbal_rotation;
}

pub fn remote_gimbal_controls(
    time: Res<Time>,
    controller: Res<ControllerState>,
    config: Res<SimulationConfig>,
    gimbal: Single<
        (&mut Transform, &mut InfantryGimbal),
        (With<ActiveSlapper>, Without<InfantryChassis>),
    >,
) {
    let dt = time.delta_secs();
    let (mut gimbal_transform, mut gimbal_data) = gimbal.into_inner();

    (gimbal_data.local_yaw, gimbal_data.pitch, _) =
        gimbal_transform.rotation.to_euler(EulerRot::YXZ);

    let controller = controller.remote;
    let rotation_speed = config.vehicle.gimbal_rotation_speed * controller.gimbal_scale() * dt;
    gimbal_data.local_yaw += controller.gimbal.x * rotation_speed;
    gimbal_data.pitch += controller.gimbal.y * rotation_speed;
    gimbal_data.pitch = gimbal_data.pitch.clamp(
        -config.vehicle.gimbal_pitch_limit,
        config.vehicle.gimbal_pitch_limit,
    );

    let gimbal_rotation =
        Quat::from_euler(EulerRot::YXZ, gimbal_data.local_yaw, gimbal_data.pitch, 0.0);

    gimbal_transform.rotation = gimbal_rotation;
}

pub fn switch_slapper_control(
    mut commands: Commands,
    controller: Res<ControllerState>,
    children: Query<&Children>,
    slapper_roots: Query<Entity, (With<Infantry>, With<SlapperInfantry>)>,
    active_root: Query<Entity, (With<Infantry>, With<SlapperInfantry>, With<ActiveSlapper>)>,
) {
    if !controller.controlled.switch_slapper_just_pressed {
        return;
    }

    let roots: Vec<Entity> = slapper_roots.iter().collect();
    if roots.len() <= 1 {
        return;
    }

    let current = active_root.single().ok();
    let current_idx = current.and_then(|e| roots.iter().position(|&r| r == e));
    let next_idx = match current_idx {
        Some(idx) => (idx + 1) % roots.len(),
        None => 0,
    };

    // Remove ActiveSlapper from current
    if let Some(current_root) = current {
        commands.entity(current_root).remove::<ActiveSlapper>();
        for descendant in children.iter_descendants(current_root) {
            commands.entity(descendant).remove::<ActiveSlapper>();
        }
    }

    // Add ActiveSlapper to next
    let next_root = roots[next_idx];
    commands.entity(next_root).insert(ActiveSlapper);
    for descendant in children.iter_descendants(next_root) {
        commands.entity(descendant).insert(ActiveSlapper);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chassis_rotation_smoothly_ramps_towards_target_speed() {
        let mut transform = Transform::default();
        let mut chassis = InfantryChassis::default();

        update_chassis_rotation(
            &mut transform,
            &mut chassis,
            1.0,
            0.0,
            0.0,
            9.42,
            60.0,
            2.0,
            0.016,
        );

        assert!(chassis.yaw_velocity > 0.0);
        assert!(chassis.yaw_velocity < 9.42);
        assert!(chassis.yaw > 0.0);
    }

    #[test]
    fn chassis_rotation_uses_independent_yaw_and_tilt_speeds() {
        let mut transform = Transform::default();
        let mut chassis = InfantryChassis::default();

        update_chassis_rotation(
            &mut transform,
            &mut chassis,
            1.0,
            1.0,
            -1.0,
            8.0,
            1.0,
            0.25,
            1.0,
        );

        assert_eq!(chassis.yaw_velocity, 1.0);
        assert_eq!(chassis.roll, 0.25);
        assert_eq!(chassis.pitch, -0.25);
    }

    #[test]
    fn chassis_rotation_smoothly_brakes_to_stop() {
        let mut transform = Transform::default();
        let mut chassis = InfantryChassis {
            yaw: 0.0,
            yaw_velocity: 9.42,
            ..default()
        };

        for _ in 0..60 {
            update_chassis_rotation(
                &mut transform,
                &mut chassis,
                0.0,
                0.0,
                0.0,
                9.42,
                60.0,
                2.0,
                0.016,
            );
        }

        assert!(chassis.yaw_velocity.abs() < 1e-2);
    }

    #[test]
    fn chassis_rotation_bounds_roll_and_pitch_as_swing_angles() {
        let mut transform = Transform::default();
        let mut chassis = InfantryChassis::default();

        update_chassis_rotation(
            &mut transform,
            &mut chassis,
            0.0,
            1.0,
            -1.0,
            2.0,
            60.0,
            2.0,
            10.0,
        );
        assert_eq!(chassis.roll, CHASSIS_TILT_LIMIT);
        assert_eq!(chassis.pitch, -CHASSIS_TILT_LIMIT);

        update_chassis_rotation(
            &mut transform,
            &mut chassis,
            1.0,
            -1.0,
            1.0,
            2.0,
            60.0,
            2.0,
            10.0,
        );

        assert_eq!(chassis.roll, -CHASSIS_TILT_LIMIT);
        assert_eq!(chassis.pitch, CHASSIS_TILT_LIMIT);
        let (_, pitch, roll) = transform.rotation.to_euler(EulerRot::YXZ);
        assert!((roll + CHASSIS_TILT_LIMIT).abs() < 1e-5);
        assert!((pitch - CHASSIS_TILT_LIMIT).abs() < 1e-5);
    }

    #[test]
    fn csv_trajectory_interpolates_wraps_yaw_and_applies_domain_randomization() {
        let csv = "# real2sim test traj\nt_s,x,y,z,vx,vy,yaw,vyaw,segment\n0.0,3.5,0.0,0.23,1.0,0.5,3.10,4.0,spin\n1.0,4.5,1.0,0.23,1.0,1.5,-3.08,8.0,spin\n";
        let traj = CsvTrajectory::parse_str(csv).expect("valid csv");
        // Wrap delta from +3.10 to -3.08 is +0.103185 rad, midpoint is ~+3.1516 wrapped ~ -3.1316
        let (x, y, z, vx, vy, vz, yaw, vyaw) = traj.sample_ros(0.5, 1.0, false, 1.5, false, 0.0);
        assert!((x - 5.5).abs() < 1e-4);
        assert!((y - 0.5).abs() < 1e-4);
        assert!((z - 0.23).abs() < 1e-4);
        assert!((vx - 1.0).abs() < 1e-4);
        assert!((vy - 1.0).abs() < 1e-4);
        assert!(vz.abs() < 1e-4);
        assert!((vyaw - 6.0).abs() < 1e-4);
        assert!((yaw.abs() - std::f32::consts::PI).abs() < 0.06);

        // Domain randomization: flip y/vy/yaw/vyaw and scale time by 1.2x
        let (fx, fy, _fz, fvx, fvy, _fvz, fyaw, fvyaw) =
            traj.sample_ros(0.5, 1.2, false, 0.0, true, 0.0);
        assert!((fx - 4.1).abs() < 1e-4);
        assert!((fy + 0.6).abs() < 1e-4);
        assert!((fvx - 1.2).abs() < 1e-4);
        assert!((fvy + 1.32).abs() < 1e-4);
        assert!((fvyaw + 7.68).abs() < 1e-4);
        let (bx, bz, bvx, bvz, byaw, bvyaw) = ros_traj_to_bevy(fx, fy, fvx, fvy, fyaw, fvyaw);
        assert!((bx + fy).abs() < 1e-5);
        assert!((bz + fx).abs() < 1e-5);
        assert!((bvx + fvy).abs() < 1e-5);
        assert!((bvz + fvx).abs() < 1e-5);
        assert!((byaw - fyaw).abs() < 1e-5);
        assert!((bvyaw - fvyaw).abs() < 1e-5);
    }
}
