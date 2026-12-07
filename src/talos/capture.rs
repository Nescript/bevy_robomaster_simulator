use crate::capture::{
    CameraFov, CaptureBundle, CaptureSource, ImageHandle, compute_camera_intrinsics,
    driver::{
        CaptureConfig, CaptureFrameId, CapturedFrame, CapturedFrameKind, GpuCaptureHandler,
        SnapshotAsync, SnapshotSync,
    },
    setup_capture_camera, setup_preview_window, sync_capture_camera,
};
use crate::components::{Controlled, Infantry, InfantryGimbal, InfantryLaunchOffset, SubscribeAutoAim};
use crate::noise::{DeterministicRng, GimbalNoiseState, NoiseConfig};
use crate::robomaster::prelude::{
    PowerRune, PowerRuneMechanism, PowerRuneRotation,
};
use crate::systems::{ChassisObservationFrame, GameplaySystems};
use crate::talos::ground_truth::build_ground_truth_batch;
use crate::talos::plugin::{to_ros_quat, to_ros_translation};
use avian3d::prelude::{AngularVelocity, LinearVelocity};
use bevy::ecs::world::DeferredWorld;
use bevy::prelude::*;
use bevy::render::{Extract, ExtractSchedule, RenderApp, RenderSystems};
use std::f32::consts::PI;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{SystemTime, UNIX_EPOCH};
use talos_ipc::*;

static FRAME_SEQ: AtomicU64 = AtomicU64::new(0);
pub static LATEST_PUBLISHED_IMG_TS: AtomicU64 = AtomicU64::new(0);
static LOCKSTEP_BASE_NS: OnceLock<u64> = OnceLock::new();

#[derive(Resource, Clone, Copy, Debug)]
pub struct LockstepCaptureGate {
    pub allow_capture: bool,
}

impl Default for LockstepCaptureGate {
    fn default() -> Self {
        Self {
            allow_capture: true,
        }
    }
}

#[derive(Resource, Debug, Clone, Copy, Default)]
pub struct TalosFrameStamp {
    pub frame_seq: u64,
    pub timestamp_ns: u64,
}

pub fn advance_talos_frame_stamp(
    mut stamp: ResMut<TalosFrameStamp>,
    time_virtual: Res<Time<Virtual>>,
) {
    if crate::talos::plugin::lockstep_enabled() {
        let base = *LOCKSTEP_BASE_NS.get_or_init(|| now_ns().max(1_000_000_000));
        if stamp.timestamp_ns == 0 || !time_virtual.is_paused() {
            stamp.frame_seq = FRAME_SEQ.fetch_add(1, Ordering::Relaxed);
            let elapsed_ns = time_virtual.elapsed().as_nanos().min(u64::MAX as u128) as u64;
            stamp.timestamp_ns = base.saturating_add(elapsed_ns);
        }
        return;
    }
    stamp.frame_seq = FRAME_SEQ.fetch_add(1, Ordering::Relaxed);
    stamp.timestamp_ns = now_ns();
}

/// Extracted pose data from MainApp to RenderApp for synchronized publishing
#[derive(Resource, Clone, Default)]
pub struct ExtractedPoseData {
    pub frame_seq: u64,
    pub timestamp_ns: u64,
    pose: Option<CapturedPoseData>,
    ground_truth: GroundTruthBatch,
    pub valid: bool,
}

/// Pose data captured at frame snapshot time
#[derive(Clone)]
struct CapturedPoseData {
    gimbal_ros: [f32; 3],
    gimbal_quat: [f32; 4],
    muzzle_rel: [f32; 3],
    camera_rel: [f32; 3],
    chassis_observation: ChassisObservation,
}

fn now_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

struct TalosSnapshotSync {
    frame_seq: u64,
    timestamp_ns: u64,
    pose: CapturedPoseData,
    ground_truth: GroundTruthBatch,
}

impl SnapshotSync for TalosSnapshotSync {
    fn captured(
        self: Box<Self>,
        world: &mut DeferredWorld,
        _config: &CaptureConfig,
    ) -> Box<dyn SnapshotAsync> {
        let ctx = world.resource::<TalosCaptureContextShared>().0.clone();

        Box::new(TalosSnapshot {
            ctx,
            frame_seq: self.frame_seq,
            timestamp_ns: self.timestamp_ns,
            pose: self.pose,
            ground_truth: self.ground_truth,
        })
    }
}

struct TalosSnapshot {
    ctx: Arc<Mutex<ShmPublisher>>,
    frame_seq: u64,
    timestamp_ns: u64,
    pose: CapturedPoseData,
    ground_truth: GroundTruthBatch,
}

impl SnapshotAsync for TalosSnapshot {
    fn captured(&mut self, frame: CapturedFrame<'_>) {
        if frame.kind != CapturedFrameKind::Rgb8 {
            return;
        }

        let expected_size = (frame.width * frame.height * 3) as usize;
        if frame.data.len() != expected_size {
            warn!(
                "图像大小不匹配: expected {} bytes, got {} bytes",
                expected_size,
                frame.data.len()
            );
            return;
        }

        if frame.width != IMAGE_WIDTH || frame.height != IMAGE_HEIGHT {
            warn!(
                "image reesolution mismatched: expected {}x{}, got {}x{}",
                IMAGE_WIDTH, IMAGE_HEIGHT, frame.width, frame.height
            );
            return;
        }

        if crate::talos::plugin::lockstep_enabled()
            && self.timestamp_ns <= LATEST_PUBLISHED_IMG_TS.load(Ordering::Acquire)
        {
            return;
        }

        if let Ok(mut publisher) = self.ctx.lock() {
            if publisher.try_publish_synchronized_image(
                frame.data,
                self.frame_seq,
                self.timestamp_ns,
                |publisher| {
                    publish_pose_data(publisher, self.frame_seq, self.timestamp_ns, &self.pose);
                    publisher.publish_ground_truth(&self.ground_truth);
                },
            ) {
                LATEST_PUBLISHED_IMG_TS.store(self.timestamp_ns, Ordering::Release);
            }
        }
    }
}

#[derive(Default)]
struct TalosSnapshotCreator {}

impl GpuCaptureHandler for TalosSnapshotCreator {
    fn captured(
        &self,
        world: &World,
        _frame_id: Option<CaptureFrameId>,
    ) -> Option<Box<dyn SnapshotSync>> {
        // Timestamp, frame sequence, pose and ground truth must come from the same ExtractSchedule snapshot.
        let extracted = world.get_resource::<ExtractedPoseData>()?;
        if !extracted.valid {
            return None;
        }
        let pose = extracted.pose.clone()?;

        Some(Box::new(TalosSnapshotSync {
            frame_seq: extracted.frame_seq,
            timestamp_ns: extracted.timestamp_ns,
            pose,
            ground_truth: extracted.ground_truth,
        }))
    }
}

#[derive(Resource, Clone, Deref, DerefMut)]
pub struct TalosCaptureContextShared(pub Arc<Mutex<ShmPublisher>>);

#[derive(Resource, Clone)]
pub struct TalosCaptureContext {
    pub publisher: Arc<Mutex<ShmPublisher>>,
    pub fov_y: f32,
}

pub struct TalosCapturePlugin {
    pub config: CaptureConfig,
    pub context: TalosCaptureContext,
}

pub fn publish_talos_runtime_state_system(
    context: Option<Res<TalosCaptureContext>>,
    frame_stamp: Res<TalosFrameStamp>,
    following: Res<SubscribeAutoAim>,
    stats: Res<crate::statistic::ProjectileStatistics>,
) {
    let Some(ctx) = context else {
        return;
    };

    if let Ok(mut publisher) = ctx.publisher.lock() {
        let mut pad = [0u8; 55];
        pad[0..4].copy_from_slice(&stats.launch_count.to_le_bytes());
        pad[4..8].copy_from_slice(&stats.accurate_count.to_le_bytes());
        publisher.publish_runtime_state(RuntimeState {
            timestamp_ns: frame_stamp.timestamp_ns,
            following: u8::from(following.load(Ordering::Acquire)),
            _pad: pad,
        });
    }
}

impl Plugin for TalosCapturePlugin {
    fn build(&self, app: &mut App) {
        let capture = CaptureBundle::color(
            app,
            self.config.clone(),
            vec![Box::new(TalosSnapshotCreator::default())],
        );
        let render_target_handle = capture.color_target().unwrap().clone();

        {
            let mut publisher = self.context.publisher.lock().unwrap();
            let intrinsics = compute_camera_intrinsics(
                self.config.width,
                self.config.height,
                self.context.fov_y,
            );

            publisher.set_camera_info(CameraInfo {
                timestamp_ns: now_ns(),
                fx: intrinsics.fx,
                fy: intrinsics.fy,
                cx: intrinsics.cx,
                cy: intrinsics.cy,
                distortion: [0.0; 5],
                width: intrinsics.width,
                height: intrinsics.height,
                _pad: [0; 24],
            });
        }

        app.add_plugins(capture)
            .insert_resource(ImageHandle(render_target_handle))
            .insert_resource(CameraFov(self.context.fov_y))
            .insert_resource(self.context.clone())
            .add_systems(Startup, setup_capture_camera)
            .add_systems(Startup, setup_preview_window)
            .add_systems(
                Update,
                sync_capture_camera
                    .after(GameplaySystems::Camera)
                    .before(RenderSystems::Render),
            );

        app.sub_app_mut(RenderApp)
            .insert_resource(TalosCaptureContextShared(self.context.publisher.clone()))
            .insert_resource(self.context.clone())
            .insert_resource(ExtractedPoseData::default())
            .add_systems(ExtractSchedule, extract_pose_data);
    }
}

/// Extract pose and ground-truth data from MainApp to RenderApp
fn extract_pose_data(
    mut pose_data: ResMut<ExtractedPoseData>,
    lockstep_gate: Extract<Option<Res<LockstepCaptureGate>>>,
    frame_stamp: Extract<Res<TalosFrameStamp>>,
    noise_cfg: Extract<Res<NoiseConfig>>,
    noise_state: Extract<Res<GimbalNoiseState>>,
    camera: Extract<Query<&GlobalTransform, With<CaptureSource>>>,
    gimbal: Extract<
        Query<
            (&GlobalTransform, Option<&AngularVelocity>),
            (With<Controlled>, With<InfantryGimbal>),
        >,
    >,
    muzzle_offset: Extract<
        Query<(&GlobalTransform, &Transform), (With<InfantryLaunchOffset>, With<Controlled>)>,
    >,
    chassis_obs: Extract<Res<ChassisObservationFrame>>,
    infantry_query: Extract<
        Query<
            (
                &GlobalTransform,
                Option<&LinearVelocity>,
                Option<&AngularVelocity>,
                &Infantry,
            ),
            Without<Controlled>,
        >,
    >,
    controlled_query: Extract<
        Query<
            (
                &GlobalTransform,
                Option<&LinearVelocity>,
                Option<&AngularVelocity>,
                &Infantry,
            ),
            With<Controlled>,
        >,
    >,
    rune_query: Extract<
        Query<(
            &GlobalTransform,
            &Transform,
            &PowerRune,
            &PowerRuneMechanism,
            &PowerRuneRotation,
        )>,
    >,
) {
    pose_data.frame_seq = frame_stamp.frame_seq;
    pose_data.timestamp_ns = frame_stamp.timestamp_ns;

    if lockstep_gate.as_ref().is_some_and(|g| !g.allow_capture) {
        pose_data.pose = None;
        pose_data.valid = false;
        return;
    }

    let Ok(cam_transform) = camera.single() else {
        pose_data.pose = None;
        pose_data.valid = false;
        return;
    };
    let Ok((gimbal_transform, gimbal_ang_vel)) = gimbal.single() else {
        pose_data.pose = None;
        pose_data.valid = false;
        return;
    };
    let Ok((muzzle_global, muzzle_local)) = muzzle_offset.single() else {
        pose_data.pose = None;
        pose_data.valid = false;
        return;
    };

    let ang_vel_ros = gimbal_ang_vel
        .map(|av| {
            let v = to_ros_translation(av.0);
            [v.x, v.y, v.z]
        })
        .unwrap_or([0.0, 0.0, chassis_obs.wz_radps]);

    pose_data.pose = Some(captured_pose_data(
        cam_transform,
        gimbal_transform,
        muzzle_global,
        muzzle_local,
        &chassis_obs,
        &noise_cfg,
        &noise_state,
        ang_vel_ros,
        pose_data.frame_seq,
        pose_data.timestamp_ns,
    ));
    let all_robots = infantry_query.iter().chain(controlled_query.iter());
    pose_data.ground_truth = build_ground_truth_batch(
        pose_data.frame_seq,
        pose_data.timestamp_ns,
        all_robots,
        rune_query.iter(),
    );
    pose_data.valid = true;
}

fn captured_pose_data(
    cam_transform: &GlobalTransform,
    gimbal_transform: &GlobalTransform,
    muzzle_global: &GlobalTransform,
    muzzle_local: &Transform,
    chassis_obs: &ChassisObservationFrame,
    noise_cfg: &NoiseConfig,
    noise_state: &GimbalNoiseState,
    ang_vel_ros: [f32; 3],
    frame_seq: u64,
    timestamp_ns: u64,
) -> CapturedPoseData {
    let gimbal_rot_bevy = gimbal_transform.rotation()
        * muzzle_local.rotation
        * Quat::from_euler(EulerRot::ZYX, 0.0, 0.0, PI / 2.0);
    let cam_rel_bevy =
        gimbal_rot_bevy.inverse() * (cam_transform.translation() - gimbal_transform.translation());
    let muzzle_rel_bevy = gimbal_rot_bevy.inverse()
        * (muzzle_global.translation() - gimbal_transform.translation());

    let gimbal_ros = to_ros_translation(gimbal_transform.translation());
    let mut gimbal_rot = to_ros_quat(gimbal_rot_bevy);
    if noise_cfg.enabled() {
        let mut imu_rng = DeterministicRng::new(
            noise_cfg
                .seed
                .wrapping_add(frame_seq.wrapping_mul(0x9E37_79B9_7F4A_7C15)),
        );
        let dt_sync = imu_rng
            .next_normal(0.0, noise_cfg.sync_jitter_ms * 1e-3)
            .clamp(-0.005, 0.005);
        let dyaw = noise_state.imu_bias_rad[2]
            + imu_rng.next_normal(0.0, noise_cfg.imu_noise_yaw_deg.to_radians())
            + ang_vel_ros[2] * dt_sync;
        let dpitch = noise_state.imu_bias_rad[1]
            + imu_rng.next_normal(0.0, noise_cfg.imu_noise_pitch_deg.to_radians())
            + ang_vel_ros[1] * dt_sync;
        let droll = noise_state.imu_bias_rad[0]
            + imu_rng.next_normal(0.0, noise_cfg.imu_noise_roll_deg.to_radians())
            + ang_vel_ros[0] * dt_sync;
        let noise_q = Quat::from_euler(EulerRot::ZYX, dyaw, dpitch, droll);
        gimbal_rot = (noise_q * gimbal_rot).normalize();
    }
    let muzzle = to_ros_translation(muzzle_rel_bevy);
    let camera = to_ros_translation(cam_rel_bevy);

    CapturedPoseData {
        gimbal_ros: [gimbal_ros.x, gimbal_ros.y, gimbal_ros.z],
        gimbal_quat: [gimbal_rot.w, gimbal_rot.x, gimbal_rot.y, gimbal_rot.z],
        muzzle_rel: [muzzle.x, muzzle.y, muzzle.z],
        camera_rel: [camera.x, camera.y, camera.z],
        chassis_observation: ChassisObservation {
            frame_seq,
            timestamp_ns,
            dt_s: chassis_obs.dt_s,
            v_body: [chassis_obs.v_body.x, chassis_obs.v_body.y],
            wz_radps: chassis_obs.wz_radps,
            wheel_linear_mps: chassis_obs.wheel_linear_mps,
            wheel_angular_radps: chassis_obs.wheel_angular_radps,
            a_body: [chassis_obs.a_body.x, chassis_obs.a_body.y],
            alpha_z_radps2: chassis_obs.alpha_z_radps2,
            rpy_rad: [
                chassis_obs.rpy_rad.x,
                chassis_obs.rpy_rad.y,
                chassis_obs.rpy_rad.z,
            ],
            gyro_xyz_radps: [
                chassis_obs.gyro_xyz_radps.x,
                chassis_obs.gyro_xyz_radps.y,
                chassis_obs.gyro_xyz_radps.z,
            ],
            accel_xyz_mps2: [
                chassis_obs.accel_xyz_mps2.x,
                chassis_obs.accel_xyz_mps2.y,
                chassis_obs.accel_xyz_mps2.z,
            ],
            _pad: [0; 16],
        },
    }
}

fn publish_pose_data(
    publisher: &mut ShmPublisher,
    frame_seq: u64,
    timestamp_ns: u64,
    pose: &CapturedPoseData,
) {
    publisher.publish_pose(
        PoseIndex::Odom,
        pose.gimbal_ros,
        [1.0, 0.0, 0.0, 0.0],
        frame_seq,
        timestamp_ns,
    );

    publisher.publish_pose(
        PoseIndex::Gimbal,
        [0.0, 0.0, 0.0],
        pose.gimbal_quat,
        frame_seq,
        timestamp_ns,
    );

    publisher.publish_pose(
        PoseIndex::Muzzle,
        pose.muzzle_rel,
        [1.0, 0.0, 0.0, 0.0],
        frame_seq,
        timestamp_ns,
    );

    publisher.publish_pose(
        PoseIndex::Camera,
        pose.camera_rel,
        [1.0, 0.0, 0.0, 0.0],
        frame_seq,
        timestamp_ns,
    );

    let mut observation = pose.chassis_observation;
    observation.frame_seq = frame_seq;
    observation.timestamp_ns = timestamp_ns;
    publisher.publish_chassis_observation(observation);

    // Legacy compatibility path for consumers still reading pose slot 4.
    publisher.publish_pose_with_aux(
        PoseIndex::ChassisObservation,
        [
            observation.v_body[0],
            observation.v_body[1],
            observation.wz_radps,
        ],
        observation.wheel_angular_radps,
        [
            observation.a_body[0],
            observation.a_body[1],
            observation.alpha_z_radps2,
            observation.dt_s,
        ],
        frame_seq,
        timestamp_ns,
    );
}
