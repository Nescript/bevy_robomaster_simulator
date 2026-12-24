use bevy::prelude::*;
use bevy::render::view::screenshot::{Capturing, Screenshot, save_to_disk};
use bevy::window::{CursorIcon, SystemCursorIcon, Window};

use crate::components::{SlapperInfantry, SubscribeAutoAim};
use crate::robomaster::prelude::{Armor, ArmorStickerSelection};
use crate::statistic::ProjectileStatistics;
use crate::systems::ControllerState;

#[derive(Component)]
pub struct HelpText;

#[derive(Component)]
pub struct OcclusionBanner;

#[derive(Component)]
pub struct OcclusionBannerText;

fn occlusion_flag_path() -> std::path::PathBuf {
    let dir = std::env::var("TALOS_SHM_DIR").unwrap_or_else(|_| "/tmp".to_string());
    std::path::PathBuf::from(dir).join("talos_ipc_occl_flag")
}

fn create_help_text(
    auto_aim: bool,
    stats: &ProjectileStatistics,
    controller: &ControllerState,
) -> Text {
    format!(
        "auto-aim={} total={} accurate={} pct={:.2}\ncontroller={} mode={} gyro={} remote-gyro={}\n{}",
        if auto_aim { "ON " } else { "OFF" },
        stats.launch_count,
        stats.accurate_count,
        stats.accurate_pct(),
        controller.help_source(),
        controller.help_mode(),
        if controller.controlled_chassis_spin() {
            "ON"
        } else {
            "OFF"
        },
        if controller.remote_chassis_spin() {
            "ON"
        } else {
            "OFF"
        },
        controller.help_controls()
    )
    .into()
}

pub fn spawn_text(commands: &mut Commands) {
    commands.spawn((
        HelpText,
        Text::new(""),
        Node {
            position_type: PositionType::Absolute,
            bottom: Val::Px(12.0),
            left: Val::Px(12.0),
            ..default()
        },
    ));
    commands
        .spawn((
            OcclusionBanner,
            Node {
                position_type: PositionType::Absolute,
                top: Val::Px(18.0),
                left: Val::Percent(50.0),
                margin: UiRect {
                    left: Val::Px(-260.0),
                    ..default()
                },
                width: Val::Px(520.0),
                padding: UiRect::axes(Val::Px(18.0), Val::Px(10.0)),
                justify_content: JustifyContent::Center,
                align_items: AlignItems::Center,
                ..default()
            },
            BackgroundColor(Color::srgba(0.85, 0.08, 0.08, 0.88)),
            GlobalZIndex(100),
            Visibility::Hidden,
        ))
        .with_children(|parent| {
            parent.spawn((
                OcclusionBannerText,
                Text::new(""),
                TextFont {
                    font_size: FontSize::Px(24.0),
                    ..default()
                },
                TextColor(Color::WHITE),
            ));
        });
}

pub fn update_help_text(
    mut text: Query<&mut Text, (With<HelpText>, Without<OcclusionBannerText>)>,
    mut banner: Query<&mut Visibility, With<OcclusionBanner>>,
    mut banner_text: Query<&mut Text, (With<OcclusionBannerText>, Without<HelpText>)>,
    slappers: Query<&Transform, With<SlapperInfantry>>,
    auto_aim: Res<SubscribeAutoAim>,
    stats: Res<ProjectileStatistics>,
    controller: Res<ControllerState>,
    mut flag_path: Local<Option<std::path::PathBuf>>,
    mut wall_cfg: Local<Option<Option<(f32, f32)>>>,
) {
    let next = create_help_text(
        auto_aim.load(std::sync::atomic::Ordering::Acquire),
        &stats,
        &controller,
    );
    for mut text in &mut text {
        text.set_if_neq(next.clone());
    }
    let walls = wall_cfg.get_or_insert_with(|| {
        let on = std::env::var("DAEDALUS_OCCL_WALLS")
            .ok()
            .is_some_and(|v| v == "1" || v.eq_ignore_ascii_case("true"));
        if !on {
            return None;
        }
        let range = std::env::var("DAEDALUS_STOP_RANGE")
            .ok()
            .and_then(|v| v.parse::<f32>().ok())
            .unwrap_or(2.5);
        let wall_w = std::env::var("DAEDALUS_OCCL_WALL_WIDTH")
            .ok()
            .and_then(|v| v.parse::<f32>().ok())
            .unwrap_or(0.80);
        Some((range - wall_w, range))
    });
    if let Some((inner_x, outer_x)) = *walls {
        let mut hit_side: Option<(&str, f32)> = None;
        for tf in &slappers {
            let ax = tf.translation.x.abs();
            if ax >= inner_x && ax <= outer_x + 0.10 {
                let side = if tf.translation.x < 0.0 { "LEFT" } else { "RIGHT" };
                hit_side = Some((side, tf.translation.x));
                break;
            }
        }
        if let Some((side, tx)) = hit_side {
            let msg = format!("OCCLUDED BEHIND {} WALL  x={:+.2}m", side, tx);
            for mut vis in &mut banner {
                vis.set_if_neq(Visibility::Visible);
            }
            for mut bt in &mut banner_text {
                bt.set_if_neq(msg.clone().into());
            }
            return;
        }
    }
    let path = flag_path.get_or_insert_with(occlusion_flag_path);
    match std::fs::read_to_string(path) {
        Ok(msg) if !msg.trim().is_empty() => {
            let trimmed = msg.trim().to_string();
            for mut vis in &mut banner {
                vis.set_if_neq(Visibility::Visible);
            }
            for mut bt in &mut banner_text {
                bt.set_if_neq(trimmed.clone().into());
            }
        }
        _ => {
            for mut vis in &mut banner {
                vis.set_if_neq(Visibility::Hidden);
            }
        }
    }
}

pub fn change_appearance(
    keyboard: Res<ButtonInput<KeyCode>>,
    selections: Query<&mut ArmorStickerSelection, With<SlapperInfantry>>,
    owned: Query<&mut Armor, With<SlapperInfantry>>,
) {
    if keyboard.pressed(KeyCode::ShiftLeft) && keyboard.just_pressed(KeyCode::KeyC) {
        let mut n_type = None;
        for mut selection in selections {
            let new_typ = selection.advance_debug_sequence();
            n_type = Some(new_typ);
        }
        if let Some(n_type) = n_type {
            for mut own in owned {
                own.label = n_type;
            }
        }
    }
}

pub fn screenshot_on_f2(mut commands: Commands, mut counter: Local<u32>) {
    let path = format!("./screenshot-{}.png", *counter);
    *counter += 1;
    commands
        .spawn(Screenshot::primary_window())
        .observe(save_to_disk(path));
}

pub fn screenshot_saving(
    mut commands: Commands,
    screenshot_saving: Query<Entity, With<Capturing>>,
    window: Single<Entity, With<Window>>,
) {
    match screenshot_saving.iter().count() {
        0 => {
            commands.entity(*window).remove::<CursorIcon>();
        }
        x if x > 0 => {
            commands
                .entity(*window)
                .insert(CursorIcon::from(SystemCursorIcon::Progress));
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::ecs::system::RunSystemOnce;
    use std::sync::atomic::AtomicBool;

    #[test]
    fn help_text_only_invalidates_layout_when_its_content_changes() {
        let mut world = World::new();
        world.insert_resource(SubscribeAutoAim(AtomicBool::new(false)));
        world.init_resource::<ProjectileStatistics>();
        world.init_resource::<ControllerState>();
        let help = world.spawn((HelpText, Text::new(""))).id();
        let unrelated = world.spawn(Text::new("other UI")).id();

        world.run_system_once(update_help_text).unwrap();
        world.clear_trackers();
        world.run_system_once(update_help_text).unwrap();
        assert!(!world.entity(help).get_ref::<Text>().unwrap().is_changed());
        assert_eq!(world.get::<Text>(unrelated).unwrap().0, "other UI");

        world
            .resource_mut::<ProjectileStatistics>()
            .increase_launch();
        world.run_system_once(update_help_text).unwrap();
        assert!(world.entity(help).get_ref::<Text>().unwrap().is_changed());
        assert!(world.get::<Text>(help).unwrap().0.contains("total=1"));
    }
}
