use bevy::prelude::*;
use std::f32::consts::TAU;
use talos_ipc::{GimbalCmd, GroundTruthTarget};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoiseProfile {
    Off,
    Realistic,
    Harsh,
}

impl NoiseProfile {
    pub fn from_env() -> Self {
        match std::env::var("DAEDALUS_NOISE_PROFILE")
            .unwrap_or_else(|_| "off".to_string())
            .trim()
            .to_ascii_lowercase()
            .as_str()
        {
            "realistic" | "real" | "on" | "1" => Self::Realistic,
            "harsh" | "hard" | "extreme" => Self::Harsh,
            _ => Self::Off,
        }
    }

    pub fn is_enabled(self) -> bool {
        self != Self::Off
    }
}

fn env_f32(name: &str, default_val: f32) -> f32 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse::<f32>().ok())
        .unwrap_or(default_val)
}

fn env_u64(name: &str, default_val: u64) -> u64 {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse::<u64>().ok())
        .unwrap_or(default_val)
}

#[derive(Clone, Debug)]
pub struct DeterministicRng {
    state: u64,
}

impl DeterministicRng {
    pub fn new(seed: u64) -> Self {
        Self {
            state: seed ^ 0x9E37_79B9_7F4A_7C15,
        }
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    pub fn next_f32(&mut self) -> f32 {
        let top = (self.next_u64() >> 40) as u32;
        (top as f32) / ((1u32 << 24) as f32)
    }

    pub fn next_normal(&mut self, mean: f32, std_dev: f32) -> f32 {
        if std_dev <= 0.0 {
            return mean;
        }
        let u1 = self.next_f32().clamp(1e-7, 1.0 - 1e-7);
        let u2 = self.next_f32();
        let mag = (-2.0 * u1.ln()).sqrt();
        let z0 = mag * (TAU * u2).cos();
        mean + std_dev * z0
    }
}

#[derive(Resource, Clone, Debug)]
pub struct NoiseConfig {
    pub profile: NoiseProfile,
    pub seed: u64,
    pub gimbal_jitter_yaw_deg: f32,
    pub gimbal_jitter_pitch_deg: f32,
    pub recoil_pitch_deg: f32,
    pub recoil_yaw_deg: f32,
    pub imu_noise_yaw_deg: f32,
    pub imu_noise_pitch_deg: f32,
    pub imu_noise_roll_deg: f32,
    pub imu_bias_sigma_deg: f32,
    pub sync_jitter_ms: f32,
    pub cmd_delay_ms: f32,
    pub cmd_delay_jitter_ms: f32,
    pub fire_delay_ms: f32,
    pub fire_delay_jitter_ms: f32,
    pub bullet_speed_std: f32,
    pub muzzle_spread_deg: f32,
}

impl NoiseConfig {
    pub fn from_env() -> Self {
        let profile = NoiseProfile::from_env();
        let scale = match profile {
            NoiseProfile::Off => 0.0,
            NoiseProfile::Realistic => 1.0,
            NoiseProfile::Harsh => 1.6,
        };
        let (base_cmd_delay, base_fire_delay) = match profile {
            NoiseProfile::Off => (8.0, 20.0),
            NoiseProfile::Realistic => (10.0, 25.0),
            NoiseProfile::Harsh => (13.0, 30.0),
        };

        Self {
            profile,
            seed: env_u64("DAEDALUS_NOISE_SEED", 42),
            gimbal_jitter_yaw_deg: env_f32("DAEDALUS_GIMBAL_JITTER_YAW_DEG", 0.045 * scale),
            gimbal_jitter_pitch_deg: env_f32("DAEDALUS_GIMBAL_JITTER_PITCH_DEG", 0.035 * scale),
            recoil_pitch_deg: env_f32("DAEDALUS_RECOIL_PITCH_DEG", 0.035 * scale),
            recoil_yaw_deg: env_f32("DAEDALUS_RECOIL_YAW_DEG", 0.015 * scale),
            imu_noise_yaw_deg: env_f32("DAEDALUS_IMU_NOISE_YAW_DEG", 0.05 * scale),
            imu_noise_pitch_deg: env_f32("DAEDALUS_IMU_NOISE_PITCH_DEG", 0.05 * scale),
            imu_noise_roll_deg: env_f32("DAEDALUS_IMU_NOISE_ROLL_DEG", 0.08 * scale),
            imu_bias_sigma_deg: env_f32("DAEDALUS_IMU_BIAS_DEG", 0.03 * scale),
            sync_jitter_ms: env_f32("DAEDALUS_SYNC_JITTER_MS", 1.2 * scale),
            cmd_delay_ms: env_f32("DAEDALUS_CMD_DELAY_MS", base_cmd_delay),
            cmd_delay_jitter_ms: env_f32("DAEDALUS_CMD_DELAY_JITTER_MS", 1.5 * scale),
            fire_delay_ms: env_f32("DAEDALUS_FIRE_DELAY_MS", base_fire_delay),
            fire_delay_jitter_ms: env_f32("DAEDALUS_FIRE_DELAY_JITTER_MS", 3.0 * scale),
            bullet_speed_std: env_f32("DAEDALUS_BULLET_SPEED_STD", 0.35 * scale),
            muzzle_spread_deg: env_f32("DAEDALUS_MUZZLE_SPREAD_DEG", 0.10 * scale),
        }
    }

    pub fn enabled(&self) -> bool {
        self.profile.is_enabled()
    }
}

#[derive(Resource, Clone, Debug)]
pub struct GimbalNoiseState {
    pub rng: DeterministicRng,
    pub imu_rng: DeterministicRng,
    pub delay_rng: DeterministicRng,
    pub proj_rng: DeterministicRng,
    pub jitter_ou_yaw_rad: f32,
    pub jitter_ou_pitch_rad: f32,
    pub recoil_yaw_rad: f32,
    pub recoil_pitch_rad: f32,
    pub imu_bias_rad: [f32; 3],
    pub gimbal_speed_radps: f32,
    pub phase_t: f32,
}

impl GimbalNoiseState {
    pub fn from_config(cfg: &NoiseConfig) -> Self {
        Self {
            rng: DeterministicRng::new(cfg.seed ^ 0x1111_2222_3333_4444),
            imu_rng: DeterministicRng::new(cfg.seed ^ 0x5555_6666_7777_8888),
            delay_rng: DeterministicRng::new(cfg.seed ^ 0x9999_AAAA_BBBB_CCCC),
            proj_rng: DeterministicRng::new(cfg.seed ^ 0xDDDD_EEEE_FFFF_0001),
            jitter_ou_yaw_rad: 0.0,
            jitter_ou_pitch_rad: 0.0,
            recoil_yaw_rad: 0.0,
            recoil_pitch_rad: 0.0,
            imu_bias_rad: [0.0; 3],
            gimbal_speed_radps: 0.0,
            phase_t: 0.0,
        }
    }

    pub fn step(&mut self, dt: f32, cfg: &NoiseConfig, gimbal_speed_radps: f32) {
        if !cfg.enabled() || dt <= 0.0 {
            self.jitter_ou_yaw_rad = 0.0;
            self.jitter_ou_pitch_rad = 0.0;
            self.recoil_yaw_rad = 0.0;
            self.recoil_pitch_rad = 0.0;
            self.imu_bias_rad = [0.0; 3];
            self.gimbal_speed_radps = 0.0;
            return;
        }

        self.phase_t += dt;
        self.gimbal_speed_radps = gimbal_speed_radps;

        let dyn_extra_deg = (gimbal_speed_radps * 0.012).min(0.08);
        let scale = match cfg.profile {
            NoiseProfile::Harsh => 1.6,
            _ => 1.0,
        };

        // Colored OU jitter (tau = 0.04s)
        let tau_jitter = 0.04_f32;
        let phi_j = (-dt / tau_jitter).exp();
        let ou_scale = (1.0 - phi_j * phi_j).max(0.0).sqrt();
        let sigma_yaw = ((cfg.gimbal_jitter_yaw_deg + dyn_extra_deg * scale) * 0.7).to_radians();
        let sigma_pitch =
            ((cfg.gimbal_jitter_pitch_deg + 0.7 * dyn_extra_deg * scale) * 0.7).to_radians();
        self.jitter_ou_yaw_rad =
            phi_j * self.jitter_ou_yaw_rad + ou_scale * self.rng.next_normal(0.0, sigma_yaw);
        self.jitter_ou_pitch_rad =
            phi_j * self.jitter_ou_pitch_rad + ou_scale * self.rng.next_normal(0.0, sigma_pitch);

        // Recoil exponential decay (tau = 0.03s)
        let phi_r = (-dt / 0.03_f32).exp();
        self.recoil_yaw_rad *= phi_r;
        self.recoil_pitch_rad *= phi_r;

        // IMU slow bias random walk (tau = 3.0s)
        let tau_imu = 3.0_f32;
        let phi_i = (-dt / tau_imu).exp();
        let imu_scale = (1.0 - phi_i * phi_i).max(0.0).sqrt();
        let sigma_bias = cfg.imu_bias_sigma_deg.to_radians();
        for b in &mut self.imu_bias_rad {
            *b = phi_i * (*b) + imu_scale * self.imu_rng.next_normal(0.0, sigma_bias);
        }
    }

    pub fn total_mechanical_offset_rad(&self, cfg: &NoiseConfig) -> (f32, f32) {
        if !cfg.enabled() {
            return (0.0, 0.0);
        }
        let scale = match cfg.profile {
            NoiseProfile::Harsh => 1.6,
            _ => 1.0,
        };
        let dyn_extra_deg = (self.gimbal_speed_radps * 0.012).min(0.08) * scale;
        let vib_yaw = ((cfg.gimbal_jitter_yaw_deg + dyn_extra_deg) * 0.45).to_radians()
            * ((TAU * 18.0 * self.phase_t).sin() * 0.65
                + (TAU * 31.0 * self.phase_t + 0.7).sin() * 0.35);
        let vib_pitch = ((cfg.gimbal_jitter_pitch_deg + 0.7 * dyn_extra_deg) * 0.45).to_radians()
            * ((TAU * 21.0 * self.phase_t + 0.4).sin() * 0.65
                + (TAU * 35.0 * self.phase_t + 1.3).sin() * 0.35);
        (
            self.jitter_ou_yaw_rad + vib_yaw + self.recoil_yaw_rad,
            self.jitter_ou_pitch_rad + vib_pitch + self.recoil_pitch_rad,
        )
    }

    pub fn trigger_recoil(&mut self, cfg: &NoiseConfig) {
        if !cfg.enabled() {
            return;
        }
        let pitch_kick = cfg.recoil_pitch_deg.to_radians()
            * (1.0 + self.proj_rng.next_normal(0.0, 0.20)).clamp(0.4, 1.8);
        let yaw_kick = self.proj_rng.next_normal(0.0, cfg.recoil_yaw_deg.to_radians());
        self.recoil_pitch_rad = (self.recoil_pitch_rad + pitch_kick).clamp(-0.04, 0.04);
        self.recoil_yaw_rad = (self.recoil_yaw_rad + yaw_kick).clamp(-0.03, 0.03);
    }

    pub fn sample_cmd_delay_s(&mut self, cfg: &NoiseConfig) -> f64 {
        let jitter = if cfg.enabled() && cfg.cmd_delay_jitter_ms > 0.0 {
            self.delay_rng
                .next_normal(0.0, cfg.cmd_delay_jitter_ms)
                .clamp(-2.5 * cfg.cmd_delay_jitter_ms, 2.5 * cfg.cmd_delay_jitter_ms)
        } else {
            0.0
        };
        ((cfg.cmd_delay_ms + jitter).max(0.0) * 1e-3) as f64
    }

    pub fn sample_fire_delay_s(&mut self, cfg: &NoiseConfig) -> f64 {
        let jitter = if cfg.enabled() && cfg.fire_delay_jitter_ms > 0.0 {
            self.delay_rng
                .next_normal(0.0, cfg.fire_delay_jitter_ms)
                .clamp(-2.5 * cfg.fire_delay_jitter_ms, 2.5 * cfg.fire_delay_jitter_ms)
        } else {
            0.0
        };
        ((cfg.fire_delay_ms + jitter).max(0.0) * 1e-3) as f64
    }

    pub fn sample_projectile_perturbation(&mut self, cfg: &NoiseConfig) -> (f32, f32, f32) {
        if !cfg.enabled() {
            return (0.0, 0.0, 0.0);
        }
        let speed_delta = self
            .proj_rng
            .next_normal(0.0, cfg.bullet_speed_std)
            .clamp(-1.2, 1.2);
        let spread_rad = cfg.muzzle_spread_deg.to_radians();
        let yaw_spread = self
            .proj_rng
            .next_normal(0.0, spread_rad)
            .clamp(-3.0 * spread_rad, 3.0 * spread_rad);
        let pitch_spread = self
            .proj_rng
            .next_normal(0.0, spread_rad)
            .clamp(-3.0 * spread_rad, 3.0 * spread_rad);
        (speed_delta, yaw_spread, pitch_spread)
    }

    pub fn sample_imu_noise_quat_ros(
        &mut self,
        cfg: &NoiseConfig,
        ang_vel_ros: [f32; 3],
    ) -> Quat {
        if !cfg.enabled() {
            return Quat::IDENTITY;
        }
        let dt_sync = self
            .imu_rng
            .next_normal(0.0, cfg.sync_jitter_ms * 1e-3)
            .clamp(-0.005, 0.005);
        let dyaw = self.imu_bias_rad[2]
            + self.imu_rng.next_normal(0.0, cfg.imu_noise_yaw_deg.to_radians())
            + ang_vel_ros[2] * dt_sync;
        let dpitch = self.imu_bias_rad[1]
            + self.imu_rng.next_normal(0.0, cfg.imu_noise_pitch_deg.to_radians())
            + ang_vel_ros[1] * dt_sync;
        let droll = self.imu_bias_rad[0]
            + self.imu_rng.next_normal(0.0, cfg.imu_noise_roll_deg.to_radians())
            + ang_vel_ros[0] * dt_sync;
        Quat::from_euler(EulerRot::ZYX, dyaw, dpitch, droll)
    }
}

pub fn decode_gimbal_feedforward(cmd: &GimbalCmd) -> Option<(f32, f32)> {
    if (cmd._pad[0] & 0x01) == 0 {
        return None;
    }
    let yaw_vel = f32::from_le_bytes(cmd._pad[3..7].try_into().ok()?);
    let pitch_vel = f32::from_le_bytes(cmd._pad[7..11].try_into().ok()?);
    if !yaw_vel.is_finite() || !pitch_vel.is_finite() {
        return None;
    }
    Some((yaw_vel, -pitch_vel))
}

pub fn empty_ground_truth_target() -> GroundTruthTarget {
    GroundTruthTarget::default()
}
