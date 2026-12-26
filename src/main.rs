#![allow(dead_code)]
mod capture;
mod components;
mod config;
mod handler;
mod noise;
mod robomaster;
mod scene;
mod setup;
mod statistic;
mod systems;
mod telemetry;
mod util;

#[cfg(feature = "ros2")]
mod ros2;
#[cfg(feature = "talos")]
mod talos;

use avian3d::prelude::*;
use bevy::diagnostic::{FrameTimeDiagnosticsPlugin, LogDiagnosticsPlugin};
use bevy::prelude::*;
use bevy::render::settings::{InstanceFlags, RenderCreation, WgpuSettings, WgpuSettingsPriority};
use bevy::render::{RenderPlugin, RenderSystems};
use bevy::time::TimeUpdateStrategy;
use bevy::window::PresentMode;
use bevy::winit::WinitSettings;
use bevy_inspector_egui::bevy_egui::EguiPlugin;
use bevy_inspector_egui::quick::WorldInspectorPlugin;
use std::sync::atomic::AtomicBool;

use crate::components::{CameraMode, FollowingType, ProjectileCooldown, SubscribeAutoAim};
use crate::config::{ConfigPlugin, SimulationConfig};
use crate::handler::{on_activate, on_hit};
use crate::noise::{GimbalNoiseState, NoiseConfig};
use crate::robomaster::prelude::RoboMasterPlugins;
use crate::setup::setup;
use crate::statistic::ProjectileStatistics;
use crate::systems::{
    ChassisObservationFrame, ControllerState, GameplaySystems, PreviousKinematicState,
    change_appearance, cleanup_projectiles, clear_controller_input, controller_dart_just_pressed,
    controller_shoot_pressed, dart_launch, following_controls, freecam_controls, gimbal_controls,
    gimbal_pid_controls, projectile_aerodynamics, projectile_launch, remote_gimbal_controls,
    remote_vehicle_controls, sample_gamepad_controller, sample_keyboard_controller,
    decoy_driver_system, scenario_driver_system, screenshot_on_f2, screenshot_saving,
    setup_projectile,
    switch_slapper_control, tick_projectile_cooldown, uav_launch, update_auto_aim_subscription,
    update_chassis_observation, update_help_text, vehicle_controls,
};
use bevy_metalfx::MetalFxPlugin;

#[cfg(feature = "ros2")]
use crate::ros2::plugin::ROS2Plugin;
#[cfg(feature = "talos")]
use talos::TalosPlugin;

fn present_mode_from_config(value: &str) -> Option<PresentMode> {
    match value.trim().to_ascii_lowercase().as_str() {
        "auto_vsync" | "vsync" => Some(PresentMode::AutoVsync),
        "auto_no_vsync" | "no_vsync" | "novsync" => Some(PresentMode::AutoNoVsync),
        "fifo" => Some(PresentMode::Fifo),
        "fifo_relaxed" | "fifo-relaxed" => Some(PresentMode::FifoRelaxed),
        "mailbox" => Some(PresentMode::Mailbox),
        "immediate" => Some(PresentMode::Immediate),
        _ => None,
    }
}

fn is_wsl() -> bool {
    std::env::var_os("WSL_DISTRO_NAME").is_some()
        || std::env::var_os("WSL_INTEROP").is_some()
        || std::fs::read_to_string("/proc/sys/kernel/osrelease")
            .map(|release| release.to_ascii_lowercase().contains("microsoft"))
            .unwrap_or(false)
}

fn render_plugin_for_platform() -> RenderPlugin {
    if cfg!(target_os = "linux") && is_wsl() {
        return RenderPlugin {
            render_creation: RenderCreation::Automatic(Box::new(WgpuSettings {
                instance_flags: InstanceFlags::default()
                    | InstanceFlags::ALLOW_UNDERLYING_NONCOMPLIANT_ADAPTER,
                priority: WgpuSettingsPriority::Functionality,
                ..default()
            })),
            ..default()
        };
    }

    RenderPlugin::default()
}

fn resolve_physics_fixed_hz(config: &SimulationConfig, fixed_dt_ms: Option<f64>) -> f64 {
    if let Some(hz) = std::env::var("DAEDALUS_PHYSICS_FIXED_HZ")
        .ok()
        .and_then(|v| v.parse::<f64>().ok())
        .filter(|&v| v.is_finite() && v >= 1.0)
    {
        return hz.clamp(1.0, 1000.0);
    }
    let min_hz = fixed_dt_ms.map_or(1.0, |ms| 1000.0 / ms.clamp(1.0, 100.0));
    config.physics.fixed_hz.max(min_hz).max(1.0)
}

#[cfg(feature = "talos")]
fn should_enable_talos_plugin(_app: &App) -> bool {
    #[cfg(feature = "ros2")]
    let ros_capture_active = app
        .world()
        .contains_resource::<crate::ros2::capture::RosCaptureContext>();
    #[cfg(not(feature = "ros2"))]
    let ros_capture_active = false;

    let force_talos_capture = std::env::var("DAEDALUS_FORCE_TALOS_CAPTURE")
        .map(|v| v == "1")
        .unwrap_or(false);

    !ros_capture_active || force_talos_capture
}

fn main() {
    let config = SimulationConfig::default();
    let present_mode = present_mode_from_config(&config.window.present_mode).unwrap_or_else(|| {
        warn!(
            "Unknown window.present_mode {:?}, falling back to auto_no_vsync",
            config.window.present_mode
        );
        PresentMode::AutoNoVsync
    });
    let mut app = App::new();
    app.add_plugins((
        DefaultPlugins
            .set(WindowPlugin {
                primary_window: Some(Window {
                    present_mode,
                    fit_canvas_to_parent: true,
                    ..default()
                }),
                ..default()
            })
            .set(render_plugin_for_platform()),
        PhysicsPlugins::default(),
    ));
    app.insert_resource(WinitSettings::continuous());

    if config.debug.egui {
        app.add_plugins(EguiPlugin::default());
        if config.debug.inspector {
            app.add_plugins(WorldInspectorPlugin::new());
        }
    }

    let noise_cfg = NoiseConfig::from_env();
    let noise_state = GimbalNoiseState::from_config(&noise_cfg);
    let scenario_cooldown = std::env::var("DAEDALUS_FIRE_COOLDOWN")
        .ok()
        .and_then(|v| v.parse::<f32>().ok())
        .unwrap_or_else(|| {
            if std::env::var("DAEDALUS_SCENARIO")
                .ok()
                .is_some_and(|s| !s.is_empty())
            {
                0.08
            } else {
                config.projectile.cooldown
            }
        })
        .max(0.01);

    let fixed_dt_ms = std::env::var("DAEDALUS_FIXED_DT_MS")
        .ok()
        .and_then(|v| v.parse::<f64>().ok())
        .filter(|&v| v.is_finite() && v > 0.0)
        .map(|ms| ms.clamp(1.0, 100.0));
    let physics_hz = resolve_physics_fixed_hz(&config, fixed_dt_ms);

    app.add_plugins(RoboMasterPlugins)
        .add_plugins(MetalFxPlugin)
        .add_plugins(crate::scene::ScenePlugin)
        .add_plugins(ConfigPlugin)
        .insert_resource(noise_cfg)
        .insert_resource(noise_state)
        .init_resource::<CameraMode>()
        .init_resource::<ProjectileStatistics>()
        .init_resource::<ChassisObservationFrame>()
        .init_resource::<PreviousKinematicState>()
        .init_resource::<ControllerState>()
        .register_type::<ProjectileStatistics>()
        .insert_resource(Gravity(Vec3::NEG_Y * 9.81))
        .insert_resource(SubstepCount(config.physics.substep_count))
        .insert_resource(Time::<Fixed>::from_hz(physics_hz))
        .insert_resource(SubscribeAutoAim(AtomicBool::new(false)))
        .insert_resource(ProjectileCooldown(Timer::from_seconds(
            scenario_cooldown,
            TimerMode::Once,
        )));

    if let Some(clamped_ms) = fixed_dt_ms {
        app.insert_resource(TimeUpdateStrategy::ManualDuration(
            std::time::Duration::from_secs_f64(clamped_ms * 1e-3),
        ));
        info!(
            "Using deterministic ManualDuration frame step: {:.3} ms ({:.1} Hz), physics fixed_hz={:.1}",
            clamped_ms,
            1000.0 / clamped_ms,
            physics_hz
        );
    }

    app.add_systems(Startup, (setup, setup_projectile))
        .add_observer(on_hit)
        .add_observer(on_activate)
        .configure_sets(
            Update,
            (
                GameplaySystems::Input,
                GameplaySystems::GameLogic,
                GameplaySystems::Camera,
                GameplaySystems::Cleanup,
            )
                .chain(),
        )
        .add_systems(
            Update,
            (
                // Input phase
                (
                    clear_controller_input,
                    sample_keyboard_controller,
                    sample_gamepad_controller,
                    update_auto_aim_subscription,
                    following_controls,
                    switch_slapper_control,
                    vehicle_controls.run_if(|mode: Res<CameraMode>| mode.0 != FollowingType::Free),
                    remote_vehicle_controls,
                    scenario_driver_system,
                    decoy_driver_system,
                    gimbal_controls,
                    gimbal_pid_controls.run_if(|enabled: Res<SubscribeAutoAim>| {
                        enabled.load(std::sync::atomic::Ordering::Acquire)
                    }),
                    remote_gimbal_controls,
                )
                    .chain()
                    .in_set(GameplaySystems::Input),
                // GameLogic phase
                (tick_projectile_cooldown, change_appearance, update_help_text)
                    .in_set(GameplaySystems::GameLogic),
                // Camera phase
                (
                    freecam_controls.run_if(|mode: Res<CameraMode>| mode.0 == FollowingType::Free),
                    systems::update_camera_follow,
                )
                    .in_set(GameplaySystems::Camera)
                    .before(RenderSystems::Render),
                // Cleanup phase
                (
                    cleanup_projectiles,
                    screenshot_on_f2
                        .run_if(|input: Res<ButtonInput<KeyCode>>| input.just_pressed(KeyCode::F2)),
                    screenshot_saving,
                )
                    .in_set(GameplaySystems::Cleanup),
            ),
        )
        .add_systems(
            PostUpdate,
            update_chassis_observation.after(TransformSystems::Propagate),
        )
        .add_systems(
            PostUpdate,
            projectile_launch
                .after(TransformSystems::Propagate)
                .run_if(controller_shoot_pressed),
        )
        .add_systems(
            PostUpdate,
            dart_launch
                .after(TransformSystems::Propagate)
                .run_if(controller_dart_just_pressed),
        )
        .add_systems(PostUpdate, uav_launch.after(TransformSystems::Propagate))
        .add_systems(FixedUpdate, projectile_aerodynamics);

    if config.debug.diagnostics {
        app.add_plugins((
            FrameTimeDiagnosticsPlugin::default(),
            LogDiagnosticsPlugin::default(),
        ));
    }

    #[cfg(feature = "ros2")]
    {
        app.add_plugins(ROS2Plugin::default());
        info!("ROS2 integration enabled");
    }
    #[cfg(not(feature = "ros2"))]
    {
        info!("ROS2 integration disabled");
    }

    #[cfg(feature = "talos")]
    {
        if should_enable_talos_plugin(&app) {
            app.add_plugins(TalosPlugin::default());
            info!("talos integration enabled");
        } else {
            info!(
                "talos integration skipped: ROS2 capture already active \
                 (set DAEDALUS_FORCE_TALOS_CAPTURE=1 to override)"
            );
        }
    }

    app.run();
}
