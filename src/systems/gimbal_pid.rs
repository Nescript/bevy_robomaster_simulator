use bevy::prelude::*;

use crate::components::{Controlled, InfantryChassis, InfantryGimbal, InfantryLaunchOffset};
use crate::config::{GimbalAxisPidConfig, SimulationConfig};
use crate::noise::{GimbalNoiseState, NoiseConfig};

fn env_f32_opt(name: &str) -> Option<f32> {
    std::env::var(name).ok().and_then(|v| v.parse::<f32>().ok())
}

/// Absolute muzzle-frame aim target produced by an external auto-aim solver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GimbalAimTarget {
    pub yaw: f32,
    pub pitch: f32,
    pub ff_yaw_rate: f32,
    pub ff_pitch_rate: f32,
}

impl GimbalAimTarget {
    /// Solver commands arrive in degrees with pitch measured from the vertical axis.
    pub fn from_solver_degrees(yaw_deg: f32, pitch_deg: f32) -> Self {
        Self {
            yaw: yaw_deg.to_radians(),
            pitch: (pitch_deg - 90.0).to_radians(),
            ff_yaw_rate: 0.0,
            ff_pitch_rate: 0.0,
        }
    }

    pub fn from_solver_degrees_with_ff(
        yaw_deg: f32,
        pitch_deg: f32,
        ff_yaw_rate: f32,
        ff_pitch_rate: f32,
    ) -> Self {
        Self {
            yaw: yaw_deg.to_radians(),
            pitch: (pitch_deg - 90.0).to_radians(),
            ff_yaw_rate,
            ff_pitch_rate,
        }
    }

    fn rotation(self) -> Quat {
        Quat::from_euler(EulerRot::YXZ, self.yaw, self.pitch, 0.0)
    }
}

/// One independent single-axis PID loop.
#[derive(Clone, Copy, Debug, Default)]
struct AxisPid {
    integral: f32,
    previous_error: f32,
    current_rate: f32,
}

impl AxisPid {
    /// Angular rate command (rad/s) for this axis given the current error, feedforward rate, and accel bound.
    fn step_with_dynamics(
        &mut self,
        error: f32,
        ff_rate: f32,
        config: &GimbalAxisPidConfig,
        max_accel: f32,
        dt: f32,
    ) -> f32 {
        self.integral =
            (self.integral + error * dt).clamp(-config.integral_limit, config.integral_limit);
        let derivative = (error - self.previous_error) / dt;
        self.previous_error = error;

        let desired_rate =
            (error * config.kp + self.integral * config.ki + derivative * config.kd + ff_rate)
                .clamp(-config.max_rate, config.max_rate);
        if max_accel > 0.0 {
            let max_delta = max_accel * dt;
            self.current_rate =
                self.current_rate + (desired_rate - self.current_rate).clamp(-max_delta, max_delta);
        } else {
            self.current_rate = desired_rate;
        }
        self.current_rate
    }

    fn step(&mut self, error: f32, config: &GimbalAxisPidConfig, dt: f32) -> f32 {
        self.step_with_dynamics(error, 0.0, config, 0.0, dt)
    }
}

/// Closed-loop state for tracking a solver target. Its presence on the gimbal *is*
/// the "auto-aim has a target" state: no tracker means no target and no PID output,
/// and a freshly inserted tracker starts from clean integrator/derivative state.
#[derive(Component, Clone, Copy, Debug)]
pub struct GimbalAimTracker {
    target: GimbalAimTarget,
    yaw: AxisPid,
    pitch: AxisPid,
}

impl GimbalAimTracker {
    pub fn new(target: GimbalAimTarget) -> Self {
        Self {
            target,
            yaw: AxisPid::default(),
            pitch: AxisPid::default(),
        }
    }

    pub fn target(&self) -> GimbalAimTarget {
        self.target
    }

    /// Update the setpoint while keeping the loop state, so a stream of commands
    /// drives one continuous controller instead of restarting every message.
    pub fn retarget(&mut self, target: GimbalAimTarget) {
        self.target = target;
    }
}

fn wrap_angle(angle: f32) -> f32 {
    let wrapped = (angle + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU);
    wrapped - std::f32::consts::PI
}

/// Tracking error as `(yaw, pitch)` in the gimbal's own local frame, i.e. in the same
/// coordinates as `InfantryGimbal`. The solver target aims the *muzzle* in world space,
/// so the muzzle's fixed mount offset and the chassis rotation are divided out first —
/// measuring the error in world space instead flips the pitch sign for any mount whose
/// local axes disagree with the world axes.
fn tracking_error(
    target_rotation: Quat,
    gimbal_local: Quat,
    gimbal_world: Quat,
    muzzle_world: Quat,
) -> Vec2 {
    // World-space correction that would put the muzzle on target right now.
    let correction = target_rotation * muzzle_world.inverse();
    // Same correction expressed as the gimbal's desired local rotation.
    let desired_local = gimbal_local * gimbal_world.inverse() * correction * gimbal_world;

    let (desired_yaw, desired_pitch, _) = desired_local.to_euler(EulerRot::YXZ);
    let (current_yaw, current_pitch, _) = gimbal_local.to_euler(EulerRot::YXZ);

    Vec2::new(
        wrap_angle(desired_yaw - current_yaw),
        wrap_angle(desired_pitch - current_pitch),
    )
}

/// Replaces the direct pose snap that auto-aim used to apply: the solver target is
/// tracked by a rate- and acceleration-limited PID+FF loop with mechanical jitter overlay.
pub fn gimbal_pid_controls(
    time: Res<Time>,
    config: Res<SimulationConfig>,
    noise_cfg: Res<NoiseConfig>,
    mut noise_state: ResMut<GimbalNoiseState>,
    gimbal: Option<
        Single<
            (
                &mut Transform,
                &GlobalTransform,
                &mut InfantryGimbal,
                &mut GimbalAimTracker,
            ),
            (
                With<Controlled>,
                Without<InfantryChassis>,
                Without<InfantryLaunchOffset>,
            ),
        >,
    >,
    muzzle: Option<Single<&GlobalTransform, (With<InfantryLaunchOffset>, With<Controlled>)>>,
) {
    let (Some(gimbal), Some(muzzle)) = (gimbal, muzzle) else {
        return;
    };
    let dt = time.delta_secs();
    if dt <= 0.0 {
        return;
    }

    let (mut gimbal_transform, gimbal_global, mut gimbal_data, mut tracker) = gimbal.into_inner();
    let nominal_local = Quat::from_euler(EulerRot::YXZ, gimbal_data.local_yaw, gimbal_data.pitch, 0.0);
    let chassis_world = gimbal_global.rotation() * gimbal_transform.rotation.inverse();
    let nominal_gimbal_world = chassis_world * nominal_local;
    let mount_rel = gimbal_global.rotation().inverse() * muzzle.rotation();
    let nominal_muzzle_world = nominal_gimbal_world * mount_rel;

    let error = tracking_error(
        tracker.target().rotation(),
        nominal_local,
        nominal_gimbal_world,
        nominal_muzzle_world,
    );
    let (yaw_error, pitch_error) = (error.x, error.y);
    let pid = &config.vehicle.gimbal_pid;

    let scenario_active = std::env::var("DAEDALUS_SCENARIO")
        .ok()
        .is_some_and(|s| !s.is_empty());
    let mut yaw_cfg = pid.yaw.clone();
    let mut pitch_cfg = pid.pitch.clone();
    let mut max_yaw_acc = env_f32_opt("DAEDALUS_GIMBAL_MAX_YAW_ACC").unwrap_or(0.0);
    let mut max_pitch_acc = env_f32_opt("DAEDALUS_GIMBAL_MAX_PITCH_ACC").unwrap_or(0.0);
    if scenario_active {
        yaw_cfg.kp = env_f32_opt("DAEDALUS_GIMBAL_KP").unwrap_or(24.0);
        yaw_cfg.ki = env_f32_opt("DAEDALUS_GIMBAL_KI").unwrap_or(0.0);
        yaw_cfg.kd = env_f32_opt("DAEDALUS_GIMBAL_KD").unwrap_or(0.05);
        yaw_cfg.max_rate = env_f32_opt("DAEDALUS_GIMBAL_MAX_RATE").unwrap_or(25.0);
        pitch_cfg.kp = env_f32_opt("DAEDALUS_GIMBAL_PITCH_KP").unwrap_or(24.0);
        pitch_cfg.ki = env_f32_opt("DAEDALUS_GIMBAL_PITCH_KI").unwrap_or(0.0);
        pitch_cfg.kd = env_f32_opt("DAEDALUS_GIMBAL_PITCH_KD").unwrap_or(0.05);
        pitch_cfg.max_rate = env_f32_opt("DAEDALUS_GIMBAL_MAX_RATE").unwrap_or(25.0);
        if max_yaw_acc <= 0.0 {
            max_yaw_acc = 55.0;
        }
        if max_pitch_acc <= 0.0 {
            max_pitch_acc = 90.0;
        }
    }

    let ff_yaw = tracker.target().ff_yaw_rate;
    let ff_pitch = tracker.target().ff_pitch_rate;
    let yaw_rate = tracker
        .yaw
        .step_with_dynamics(yaw_error, ff_yaw, &yaw_cfg, max_yaw_acc, dt);
    let pitch_rate = tracker
        .pitch
        .step_with_dynamics(pitch_error, ff_pitch, &pitch_cfg, max_pitch_acc, dt);

    let self_vyaw = env_f32_opt("DAEDALUS_SELF_VYAW").unwrap_or(0.0);
    let self_spin_wobble_deg = env_f32_opt("DAEDALUS_SELF_SPIN_WOBBLE_DEG")
        .unwrap_or(if self_vyaw.abs() > 0.1 { 0.18 } else { 0.0 });
    noise_state.step(dt, &noise_cfg, yaw_rate.hypot(pitch_rate) + self_vyaw.abs());

    gimbal_data.local_yaw += yaw_rate * dt;
    gimbal_data.pitch = (gimbal_data.pitch + pitch_rate * dt).clamp(
        -config.vehicle.gimbal_pitch_limit,
        config.vehicle.gimbal_pitch_limit,
    );

    let (jitter_yaw, jitter_pitch) = noise_state.total_mechanical_offset_rad(&noise_cfg);
    let (wobble_yaw, wobble_pitch) = if self_vyaw.abs() > 0.1 && noise_cfg.enabled() {
        let w_rad = self_spin_wobble_deg.to_radians();
        let phase = self_vyaw * noise_state.phase_t;
        (
            w_rad * (0.70 * phase.sin() + 0.30 * (2.0 * phase + 0.6).sin()),
            w_rad * 0.80 * (0.65 * (phase + 1.1).sin() + 0.35 * (2.0 * phase + 0.2).sin()),
        )
    } else {
        (0.0, 0.0)
    };
    let phys_yaw = gimbal_data.local_yaw + jitter_yaw + wobble_yaw;
    let phys_pitch = (gimbal_data.pitch + jitter_pitch + wobble_pitch).clamp(
        -config.vehicle.gimbal_pitch_limit,
        config.vehicle.gimbal_pitch_limit,
    );

    gimbal_transform.rotation = Quat::from_euler(EulerRot::YXZ, phys_yaw, phys_pitch, 0.0);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axis(kp: f32, max_rate: f32) -> GimbalAxisPidConfig {
        GimbalAxisPidConfig {
            kp,
            ki: 0.0,
            kd: 0.0,
            integral_limit: 1.0,
            max_rate,
        }
    }

    #[test]
    fn proportional_rate_follows_error_sign_and_magnitude() {
        let mut pid = AxisPid::default();

        assert!((pid.step(0.2, &axis(10.0, 20.0), 0.01) - 2.0).abs() < 1e-5);
        assert!((pid.step(-0.1, &axis(10.0, 20.0), 0.01) + 1.0).abs() < 1e-5);
    }

    #[test]
    fn each_axis_uses_its_own_gains_and_rate_limit() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 0.0,
            pitch: 0.0,
            ff_yaw_rate: 0.0,
            ff_pitch_rate: 0.0,
        });
        let yaw_config = axis(10.0, 20.0);
        let pitch_config = axis(4.0, 1.0);

        let yaw_rate = tracker.yaw.step(0.5, &yaw_config, 0.01);
        let pitch_rate = tracker.pitch.step(0.5, &pitch_config, 0.01);

        assert!((yaw_rate - 5.0).abs() < 1e-5);
        assert_eq!(pitch_rate, 1.0);
    }

    #[test]
    fn axis_loop_state_is_not_shared_between_yaw_and_pitch() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 0.0,
            pitch: 0.0,
            ff_yaw_rate: 0.0,
            ff_pitch_rate: 0.0,
        });
        let config = axis(0.0, 20.0);

        tracker.yaw.step(1.0, &config, 0.5);

        assert_eq!(tracker.yaw.integral, 0.5);
        assert_eq!(tracker.pitch.integral, 0.0);
        assert_eq!(tracker.pitch.previous_error, 0.0);
    }

    #[test]
    fn integral_term_is_bounded_against_windup() {
        let mut config = axis(0.0, 20.0);
        config.ki = 1.0;
        let mut pid = AxisPid::default();

        for _ in 0..1000 {
            pid.step(1.0, &config, 0.01);
        }

        assert_eq!(pid.integral, config.integral_limit);
    }

    #[test]
    fn retarget_keeps_loop_state_so_command_stream_is_continuous() {
        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 0.0,
            pitch: 0.0,
            ff_yaw_rate: 0.0,
            ff_pitch_rate: 0.0,
        });
        tracker.yaw.step(0.1, &axis(10.0, 20.0), 0.01);
        let integral = tracker.yaw.integral;

        tracker.retarget(GimbalAimTarget {
            yaw: 0.5,
            pitch: 0.1,
            ff_yaw_rate: 0.0,
            ff_pitch_rate: 0.0,
        });

        assert_eq!(tracker.yaw.integral, integral);
        assert_eq!(tracker.target().yaw, 0.5);
    }

    #[test]
    fn error_points_the_same_way_as_the_local_angles_on_a_bare_gimbal() {
        let target = Quat::from_euler(EulerRot::YXZ, 0.3, -0.2, 0.0);
        let error = tracking_error(target, Quat::IDENTITY, Quat::IDENTITY, Quat::IDENTITY);

        assert!((error.x - 0.3).abs() < 1e-5);
        assert!((error.y + 0.2).abs() < 1e-5);
    }

    /// Guards the pitch sign. The gimbal's pitch axis is its *local* X, which points
    /// against world X once the gimbal has yawed past 90 degrees; an error read off the
    /// world-space correction is inverted there and drives pitch away from the target.
    #[test]
    fn pitch_error_keeps_its_sign_when_the_gimbal_faces_backwards() {
        let local = Quat::from_rotation_y(std::f32::consts::PI);
        let target = local * Quat::from_rotation_x(0.1);
        let error = tracking_error(target, local, local, local);

        assert!(error.x.abs() < 1e-5, "yaw leaked {}", error.x);
        assert!((error.y - 0.1).abs() < 1e-5, "pitch error was {}", error.y);
    }

    #[test]
    fn closed_loop_converges_through_a_mount_offset_and_chassis_yaw() {
        let chassis = Quat::from_rotation_y(2.8);
        let mount = Quat::from_euler(EulerRot::YXZ, 0.4, 0.25, 0.15);
        let goal = Quat::from_euler(EulerRot::YXZ, 0.3, -0.2, 0.0);
        let target = chassis * goal * mount;

        let mut tracker = GimbalAimTracker::new(GimbalAimTarget {
            yaw: 0.0,
            pitch: 0.0,
            ff_yaw_rate: 0.0,
            ff_pitch_rate: 0.0,
        });
        let yaw_config = axis(10.0, 20.0);
        let pitch_config = axis(6.0, 20.0);
        let mut local = Quat::IDENTITY;
        let dt = 1.0 / 120.0;

        for _ in 0..600 {
            let gimbal_world = chassis * local;
            let error = tracking_error(target, local, gimbal_world, gimbal_world * mount);
            let (mut yaw, mut pitch, _) = local.to_euler(EulerRot::YXZ);
            yaw += tracker.yaw.step(error.x, &yaw_config, dt) * dt;
            pitch += tracker.pitch.step(error.y, &pitch_config, dt) * dt;
            local = Quat::from_euler(EulerRot::YXZ, yaw, pitch, 0.0);
        }

        let (yaw, pitch, _) = local.to_euler(EulerRot::YXZ);
        assert!((yaw - 0.3).abs() < 1e-3, "yaw settled at {yaw}");
        assert!((pitch + 0.2).abs() < 1e-3, "pitch settled at {pitch}");
    }

    #[test]
    fn wrap_angle_takes_the_short_way_around() {
        assert!((wrap_angle(std::f32::consts::TAU + 0.2) - 0.2).abs() < 1e-5);
        assert!((wrap_angle(std::f32::consts::PI + 0.1) + std::f32::consts::PI - 0.1).abs() < 1e-5);
    }
}
