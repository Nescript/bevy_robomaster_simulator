use bevy::input::mouse::MouseMotion;
use bevy::prelude::*;
use std::f32::consts::PI;

use crate::components::{
    CameraMode, Controlled, FollowingType, Infantry, InfantryGimbal, InfantryLaunchOffset,
    InfantryViewOffset, MainCamera,
};
use crate::config::SimulationConfig;
use crate::systems::ControllerState;

pub fn following_controls(mut mode: ResMut<CameraMode>, controller: Res<ControllerState>) {
    if controller.controlled.switch_camera_just_pressed {
        mode.0 = match mode.0 {
            FollowingType::Free => FollowingType::Robot,
            FollowingType::Robot => FollowingType::ThirdPerson,
            FollowingType::ThirdPerson => FollowingType::Free,
        };
    }
}

pub fn update_camera_follow(
    camera_query: Single<
        (&mut Transform, &mut Camera, &MainCamera),
        (Without<Controlled>, Without<crate::capture::CaptureSource>),
    >,
    #[cfg(any(feature = "ros2", feature = "talos"))] mut capture_source_query: Query<
        &mut Transform,
        (
            With<crate::capture::CaptureSource>,
            Without<MainCamera>,
            Without<Controlled>,
        ),
    >,
    #[cfg(any(feature = "ros2", feature = "talos"))] mut preview_cam_query: Query<
        &mut Camera,
        (With<crate::capture::PreviewCamera>, Without<MainCamera>),
    >,
    infantry: Single<&Transform, (With<Infantry>, With<Controlled>)>,
    gimbal: Single<&Transform, (With<Controlled>, With<InfantryGimbal>)>,
    view_offset: Single<&Transform, (With<Controlled>, With<InfantryViewOffset>)>,
    launch_offset: Single<&Transform, (With<Controlled>, With<InfantryLaunchOffset>)>,
    mode: Res<CameraMode>,
    config: Res<SimulationConfig>,
) {
    let gimbal_transform = gimbal.into_inner();
    let (mut camera_transform, mut main_cam, camera_offset) = camera_query.into_inner();

    let view_offset_transform = view_offset.into_inner();
    let gimbal_world_rotation = infantry.rotation * gimbal_transform.rotation;
    let view_offset_world = gimbal_world_rotation * view_offset_transform.translation;
    let robot_cam_translation = infantry.translation + view_offset_world;
    let robot_cam_rotation = (gimbal_world_rotation
        * launch_offset.rotation
        * Quat::from_euler(EulerRot::ZYX, 0.0, 0.0, PI / 2.0))
    .normalize();

    // Always keep off-screen capture camera locked to the robot gimbal regardless of spectator view.
    #[cfg(any(feature = "ros2", feature = "talos"))]
    {
        if let Ok(mut cap_tf) = capture_source_query.single_mut() {
            cap_tf.translation = robot_cam_translation;
            cap_tf.rotation = robot_cam_rotation;
        }
        let spectating = mode.0 != FollowingType::Robot;
        main_cam.is_active = config.preview.enabled && spectating;
        for mut preview_cam in &mut preview_cam_query {
            preview_cam.is_active = config.preview.enabled && !spectating;
        }
    }
    #[cfg(not(any(feature = "ros2", feature = "talos")))]
    {
        let _ = (&mut main_cam, &config);
    }

    match mode.0 {
        FollowingType::Robot => {
            camera_transform.translation = robot_cam_translation;
            camera_transform.rotation = robot_cam_rotation;
        }
        FollowingType::ThirdPerson => {
            let base_transform = infantry.into_inner();
            let offset = base_transform.rotation * camera_offset.follow_offset;
            camera_transform.translation = base_transform.translation + offset;
            camera_transform.look_at(base_transform.translation, Vec3::Y);
        }
        FollowingType::Free => {}
    }
}

pub fn freecam_controls(
    time: Res<Time>,
    mode: Res<CameraMode>,
    config: Res<SimulationConfig>,
    mut mouse_motion_events: MessageReader<MouseMotion>,
    keyboard: Res<ButtonInput<KeyCode>>,
    camera_query: Single<&mut Transform, (With<MainCamera>, Without<Infantry>)>,
) {
    if mode.0 != FollowingType::Free {
        return;
    }

    let delta = time.delta_secs();
    let mut camera_transform = camera_query.into_inner();

    let mut mouse_delta = Vec2::ZERO;
    for event in mouse_motion_events.read() {
        mouse_delta += event.delta;
    }

    if mouse_delta != Vec2::ZERO {
        let (yaw, pitch, roll) = camera_transform.rotation.to_euler(EulerRot::YXZ);

        let new_yaw = yaw - mouse_delta.x * config.camera.mouse_sensitivity;
        let new_pitch = (pitch - mouse_delta.y * config.camera.mouse_sensitivity).clamp(-1.4, 1.4);

        camera_transform.rotation = Quat::from_euler(EulerRot::YXZ, new_yaw, new_pitch, roll);
    }

    let speed = config.camera.free_move_speed * delta;
    let forward = camera_transform.forward();
    let right = camera_transform.right();
    let up = camera_transform.up();

    if keyboard.pressed(KeyCode::KeyW) {
        camera_transform.translation += forward * speed;
    }
    if keyboard.pressed(KeyCode::KeyS) {
        camera_transform.translation -= forward * speed;
    }
    if keyboard.pressed(KeyCode::KeyA) {
        camera_transform.translation -= right * speed;
    }
    if keyboard.pressed(KeyCode::KeyD) {
        camera_transform.translation += right * speed;
    }
    if keyboard.pressed(KeyCode::KeyN) {
        camera_transform.translation += up * speed;
    }
    if keyboard.pressed(KeyCode::KeyJ) {
        camera_transform.translation -= up * speed;
    }
}
