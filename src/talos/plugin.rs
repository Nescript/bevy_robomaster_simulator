use crate::capture::driver::{CaptureConfig, CapturedFrameKind};
use crate::capture::{IMAGE_HEIGHT, IMAGE_WIDTH};
use crate::components::{
    Controlled, InfantryChassis, InfantryGimbal, InfantryLaunchOffset, SubscribeAutoAim,
};
use crate::config::SimulationConfig;
use crate::noise::{GimbalNoiseState, NoiseConfig, decode_gimbal_feedforward};
use crate::systems::{GimbalAimTarget, GimbalAimTracker, projectile_launch};
use crate::talos::capture::{
    LATEST_PUBLISHED_IMG_TS, LockstepCaptureGate, TalosCaptureContext, TalosCapturePlugin,
    TalosFrameStamp, advance_talos_frame_stamp, publish_talos_runtime_state_system,
};
use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::render::render_resource::TextureFormat;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};
use talos_ipc::*;

#[derive(Resource, Default)]
pub struct PendingGimbalCmdQueue(pub VecDeque<(f64, GimbalCmd)>);

#[derive(Resource, Default)]
pub struct PendingFireQueue(pub VecDeque<f64>);

#[derive(Resource)]
pub struct ShmSubscriberRes(pub Arc<Mutex<ShmSubscriber>>);

#[derive(Resource, Deref, DerefMut)]
pub struct TalosEnabled(pub AtomicBool);

pub struct TalosPluginConfig {
    pub width: u32,
    pub height: u32,
    pub fov_y: f32,
    pub texture_format: TextureFormat,
}

pub(crate) fn lockstep_enabled() -> bool {
    static LOCKSTEP: OnceLock<bool> = OnceLock::new();
    *LOCKSTEP.get_or_init(|| {
        std::env::var("DAEDALUS_LOCKSTEP")
            .ok()
            .is_some_and(|v| matches!(v.trim().to_ascii_lowercase().as_str(), "1" | "true"))
    })
}

fn lockstep_infer_delay_s() -> f64 {
    static INFER_DELAY_S: OnceLock<f64> = OnceLock::new();
    *INFER_DELAY_S.get_or_init(|| {
        std::env::var("DAEDALUS_INFER_DELAY_MS")
            .ok()
            .and_then(|v| v.parse::<f64>().ok())
            .filter(|v| v.is_finite())
            .map(|ms| ms.clamp(0.0, 100.0) * 1e-3)
            .unwrap_or(0.018)
    })
}

impl Default for TalosPluginConfig {
    fn default() -> Self {
        let config = SimulationConfig::default();
        let fov_deg = std::env::var("DAEDALUS_CAMERA_FOV_DEG")
            .ok()
            .and_then(|v| v.parse::<f32>().ok())
            .map(|v| v.clamp(15.0, 120.0))
            .unwrap_or(config.camera.fov);
        Self {
            width: IMAGE_WIDTH,
            height: IMAGE_HEIGHT,
            fov_y: fov_deg.to_radians(),
            texture_format: TextureFormat::Rgba8UnormSrgb,
        }
    }
}

#[derive(Default)]
pub struct TalosPlugin {
    pub config: TalosPluginConfig,
}

impl Plugin for TalosPlugin {
    fn build(&self, app: &mut App) {
        let publisher = match ShmPublisher::create() {
            Ok(p) => {
                info!("talos shm created");
                p
            }
            Err(e) => {
                error!("cannot create talos shm: {}", e);
                return;
            }
        };

        let publisher = Arc::new(Mutex::new(publisher));

        let capture_config = CaptureConfig {
            width: self.config.width,
            height: self.config.height,
            texture_format: self.config.texture_format,
            frame_kind: CapturedFrameKind::Rgb8,
        };

        let capture_context = TalosCaptureContext {
            publisher: publisher.clone(),
            fov_y: self.config.fov_y,
        };

        app.init_resource::<TalosFrameStamp>()
            .init_resource::<PendingGimbalCmdQueue>()
            .init_resource::<PendingFireQueue>()
            .init_resource::<LockstepCaptureGate>();

        app.add_plugins(TalosCapturePlugin {
            config: capture_config,
            context: capture_context,
        });

        match ShmSubscriber::connect() {
            Ok(subscriber) => {
                info!("connected to talos-cpp");
                app.insert_resource(ShmSubscriberRes(Arc::new(Mutex::new(subscriber))));
            }
            Err(_) => {
                info!("could not connect to talos-cpp");
            }
        }

        app.insert_resource(TalosEnabled(AtomicBool::new(true)));
        app.add_systems(Last, (advance_talos_frame_stamp, heartbeat_system));
        app.add_systems(
            Last,
            publish_talos_runtime_state_system.after(advance_talos_frame_stamp),
        );
        app.add_systems(
            Last,
            process_subscription
                .after(advance_talos_frame_stamp)
                .run_if(|enabled: Res<SubscribeAutoAim>| enabled.load(Ordering::Acquire)),
        );
    }
}

fn process_subscription(
    time: Res<Time>,
    mut time_virtual: ResMut<Time<Virtual>>,
    frame_stamp: Res<TalosFrameStamp>,
    mut capture_gate: ResMut<LockstepCaptureGate>,
    context: Option<Res<ShmSubscriberRes>>,
    noise_cfg: Res<NoiseConfig>,
    mut noise_state: ResMut<GimbalNoiseState>,
    mut cmd_queue: ResMut<PendingGimbalCmdQueue>,
    mut fire_queue: ResMut<PendingFireQueue>,
    mut commands: Commands,
    mut saw_client: Local<bool>,
    mut last_acked_ts: Local<u64>,
    mut waiting_ack: Local<bool>,
    mut expected_ts: Local<u64>,
    mut wait_started: Local<Option<Instant>>,
    gimbal: Single<
        (Entity, Option<&mut GimbalAimTracker>),
        (
            With<Controlled>,
            With<InfantryGimbal>,
            Without<InfantryChassis>,
            Without<InfantryLaunchOffset>,
        ),
    >,
) {
    let Some(ctx) = context else {
        return;
    };
    let (gimbal_entity, mut tracker) = gimbal.into_inner();
    let now_s = time.elapsed_secs_f64();

    let mut latest_recv: Option<GimbalCmd> = None;
    while let Some(c) = recv_gimbal_cmd(&ctx) {
        *saw_client = true;
        *last_acked_ts = (*last_acked_ts).max(c.timestamp_ns);
        latest_recv = Some(c);
    }
    let is_lockstep = lockstep_enabled();
    if is_lockstep {
        if !*saw_client {
            if !time_virtual.is_paused() {
                time_virtual.pause();
            }
            let published_ts = LATEST_PUBLISHED_IMG_TS.load(Ordering::Acquire);
            capture_gate.allow_capture = published_ts == 0;
            *expected_ts = frame_stamp.timestamp_ns;
            *waiting_ack = true;
            *wait_started = None;
            if published_ts != 0 {
                std::thread::sleep(Duration::from_millis(1));
            }
            return;
        } else if *waiting_ack {
            let acked = *last_acked_ts >= *expected_ts;
            let timed_out = wait_started.is_some_and(|t| t.elapsed() >= Duration::from_secs(2));
            if !acked && !timed_out {
                capture_gate.allow_capture = false;
                std::thread::sleep(Duration::from_millis(1));
                return;
            }
            *waiting_ack = false;
            *wait_started = None;
            capture_gate.allow_capture = false;
            time_virtual.unpause();
        } else {
            capture_gate.allow_capture = true;
            *expected_ts = frame_stamp.timestamp_ns;
            *waiting_ack = true;
            *wait_started = Some(Instant::now());
            time_virtual.pause();
        }
    }

    if let Some(cmd) = latest_recv {
        let extra_delay_s = if is_lockstep {
            lockstep_infer_delay_s()
        } else {
            0.0
        };
        let cmd_delay_s = noise_state.sample_cmd_delay_s(&noise_cfg) + extra_delay_s;
        cmd_queue.0.push_back((now_s + cmd_delay_s, cmd));
        while cmd_queue.0.len() > 32 {
            cmd_queue.0.pop_front();
        }
        if cmd.distance_m != -1.0 && cmd.fire_advice == 1 {
            let fire_delay_s = noise_state.sample_fire_delay_s(&noise_cfg) + extra_delay_s;
            let fire_at = now_s + fire_delay_s;
            if fire_queue
                .0
                .back()
                .is_none_or(|&prev| fire_at - prev >= 0.035)
            {
                fire_queue.0.push_back(fire_at);
                while fire_queue.0.len() > 16 {
                    fire_queue.0.pop_front();
                }
            }
        }
    }

    let step_dt_s = time.delta_secs_f64();
    let half_dt_s = if step_dt_s > 1e-6 { 0.5 * step_dt_s } else { 0.0 };

    let mut latest_due_cmd: Option<GimbalCmd> = None;
    while let Some(&(apply_at, _)) = cmd_queue.0.front() {
        if apply_at <= now_s + half_dt_s {
            latest_due_cmd = cmd_queue.0.pop_front().map(|(_, c)| c);
        } else {
            break;
        }
    }

    let mut has_target = tracker.is_some();
    if let Some(cmd) = latest_due_cmd {
        if cmd.distance_m == -1.0 {
            commands.entity(gimbal_entity).remove::<GimbalAimTracker>();
            fire_queue.0.clear();
            has_target = false;
        } else {
            let (ff_yaw, ff_pitch) = decode_gimbal_feedforward(&cmd).unwrap_or((0.0, 0.0));
            let target = GimbalAimTarget::from_solver_degrees_with_ff(
                cmd.yaw_deg,
                -cmd.pitch_deg,
                ff_yaw,
                ff_pitch,
            );
            match tracker.as_deref_mut() {
                Some(t) => t.retarget(target),
                None => {
                    commands
                        .entity(gimbal_entity)
                        .insert(GimbalAimTracker::new(target));
                }
            }
            has_target = true;
        }
    }

    let mut fire_due = false;
    while let Some(&fire_at) = fire_queue.0.front() {
        if fire_at <= now_s + half_dt_s {
            fire_queue.0.pop_front();
            fire_due = true;
        } else {
            break;
        }
    }

    if fire_due && has_target {
        commands.queue(|w: &mut World| {
            w.run_system_once(projectile_launch).unwrap();
        });
    }
}

fn heartbeat_system(context: Option<Res<TalosCaptureContext>>) {
    if let Some(ctx) = context {
        if let Ok(mut publisher) = ctx.publisher.lock() {
            publisher.update_heartbeat();
        }
    }
}

pub fn publish_pose(
    context: &TalosCaptureContext,
    index: PoseIndex,
    position: [f32; 3],
    quaternion: [f32; 4],
    frame_seq: u64,
    timestamp_ns: u64,
) {
    if let Ok(mut publisher) = context.publisher.lock() {
        publisher.publish_pose(index, position, quaternion, frame_seq, timestamp_ns);
    }
}

pub fn recv_gimbal_cmd(subscriber: &ShmSubscriberRes) -> Option<GimbalCmd> {
    subscriber.0.lock().ok()?.recv_gimbal_cmd()
}

pub const M_ALIGN_MAT3: Mat3 = Mat3::from_cols(
    Vec3::new(0.0, -1.0, 0.0), // M[0,0], M[1,0], M[2,0]
    Vec3::new(0.0, 0.0, 1.0),  // M[0,1], M[1,1], M[2,1]
    Vec3::new(-1.0, 0.0, 0.0), // M[0,2], M[1,2], M[2,2]
);

#[inline]
pub fn to_ros(bevy_transform: Transform) -> Transform {
    let new_rotation = to_ros_quat(bevy_transform.rotation);
    let new_translation = to_ros_translation(bevy_transform.translation);
    Transform::from_translation(new_translation).with_rotation(new_rotation)
}

pub fn to_ros_translation(vec3: Vec3) -> Vec3 {
    let align_rot_mat = M_ALIGN_MAT3;
    let new_translation = align_rot_mat * vec3;
    new_translation
}

pub fn to_ros_quat(quat: Quat) -> Quat {
    let align_rot_mat = M_ALIGN_MAT3;
    let align_quat = Quat::from_mat3(&align_rot_mat);
    let new_rotation = align_quat * quat * align_quat.inverse();
    new_rotation
}
