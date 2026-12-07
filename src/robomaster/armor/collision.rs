use avian3d::prelude::{
    AngularVelocity, CollisionEventsEnabled, CollisionStart, Collisions, LinearVelocity,
    PhysicsSchedule, PhysicsStepSystems, RigidBody,
};
use bevy::prelude::{
    ChildOf, Commands, Component, Entity, GlobalTransform, IntoScheduleConfigs, On, Plugin, Query,
    Res, ResMut, Resource, Vec3, With,
};

use super::construct::{Armor, ArmorParts};
use super::marker::MarkerData;
use crate::robomaster::common::Team;
use crate::robomaster::power_rune::prelude::Projectile;
use crate::statistic::ProjectileStatistics;

const DEFAULT_MIN_NORMAL_SPEED_MPS: f32 = 8.0;
const DEFAULT_MAX_INCIDENCE_DEG: f32 = 60.0;
// The contact midpoint can be separated from the actual surface by up to half the
// projectile radius. This also covers Avian's default contact tolerance.
const FACE_CONTACT_TOLERANCE_M: f32 = 0.02;
// A bracket/edge is not the armor face merely because its contact point projects
// into the marker rectangle. Its contact normal must approximately agree too.
const MIN_FRONT_FACE_ALIGNMENT: f32 = 0.866_025_4; // cos(30 degrees)
const INCIDENCE_COSINE_TOLERANCE: f32 = 1e-6;

#[derive(Resource, Debug, Clone, Copy)]
struct ArmorHitPolicy {
    strict: bool,
    min_normal_speed_mps: f32,
    max_incidence_deg: f32,
}

impl Default for ArmorHitPolicy {
    fn default() -> Self {
        Self {
            strict: true,
            // A distant 18 m/s shot at 60 degrees still has a 9 m/s normal component.
            min_normal_speed_mps: DEFAULT_MIN_NORMAL_SPEED_MPS,
            max_incidence_deg: DEFAULT_MAX_INCIDENCE_DEG,
        }
    }
}

impl ArmorHitPolicy {
    fn from_env() -> Self {
        let mut policy = Self::default();
        if let Ok(value) = std::env::var("DAEDALUS_STRICT_ARMOR_HIT") {
            policy.strict = parse_env_bool(&value).unwrap_or(policy.strict);
        }
        if let Some(value) = env_f32_in_range("DAEDALUS_ARMOR_MIN_NORMAL_SPEED", 0.0, 100.0) {
            policy.min_normal_speed_mps = value;
        }
        if let Some(value) = env_f32_in_range("DAEDALUS_ARMOR_MAX_INCIDENCE_DEG", 0.0, 90.0) {
            policy.max_incidence_deg = value;
        }
        policy
    }
}

fn parse_env_bool(value: &str) -> Option<bool> {
    match value.trim().to_ascii_lowercase().as_str() {
        "1" | "true" => Some(true),
        "0" | "false" => Some(false),
        _ => None,
    }
}

fn env_f32_in_range(name: &str, min: f32, max: f32) -> Option<f32> {
    std::env::var(name)
        .ok()?
        .parse::<f32>()
        .ok()
        .filter(|value| value.is_finite() && *value >= min && *value <= max)
}

/// Velocities sampled before Avian's solver. CollisionStart is emitted in Finalize,
/// after restitution may already have reversed the projectile's current velocity.
#[derive(Component, Default, Debug, Clone, Copy)]
struct PreImpactMotion {
    linear: Vec3,
    angular: Vec3,
}

fn cache_preimpact_motion(
    mut bodies: Query<(&LinearVelocity, &AngularVelocity, &mut PreImpactMotion)>,
) {
    for (linear, angular, mut previous) in &mut bodies {
        previous.linear = linear.0;
        previous.angular = angular.0;
    }
}

#[derive(Debug, Clone, Copy)]
struct ArmorFace {
    origin: Vec3,
    edge_u: Vec3,
    edge_v: Vec3,
    outward_normal: Vec3,
    gram_determinant: f32,
}

impl ArmorFace {
    fn from_marker(marker: &MarkerData, transform: &GlobalTransform) -> Option<Self> {
        let points = marker.0.map(|point| transform.transform_point(point));
        Self::from_world_points(points)
    }

    fn from_world_points(points: [Vec3; 4]) -> Option<Self> {
        // The GLB marker order is two adjacent edges 0->1 and 0->2, with
        // 3 = 1 + 2 - 0. In vehicle.glb and HERO.glb, 01 x 02 agrees with
        // ArmorRoot's local -Y and points out of every armor face.
        let edge_v = points[1] - points[0];
        let edge_u = points[2] - points[0];
        let outward_normal = edge_v.cross(edge_u).try_normalize()?;
        let uu = edge_u.length_squared();
        let vv = edge_v.length_squared();
        let uv = edge_u.dot(edge_v);
        let gram_determinant = uu * vv - uv * uv;
        if !gram_determinant.is_finite() || gram_determinant <= 1e-12 {
            return None;
        }
        Some(Self {
            origin: points[0],
            edge_u,
            edge_v,
            outward_normal,
            gram_determinant,
        })
    }

    fn contains_contact(&self, point: Vec3) -> bool {
        let offset = point - self.origin;
        if !offset.is_finite() {
            return false;
        }
        let plane_distance = offset.dot(self.outward_normal);
        if plane_distance.abs() > FACE_CONTACT_TOLERANCE_M {
            return false;
        }

        // Solve offset = u * edge_u + v * edge_v using the 2D Gram matrix.
        // This handles scale and non-orthogonal marker edges without assuming
        // that the armor normal is a world-space coordinate axis.
        let in_plane = offset - plane_distance * self.outward_normal;
        let uu = self.edge_u.length_squared();
        let vv = self.edge_v.length_squared();
        let uv = self.edge_u.dot(self.edge_v);
        let du = in_plane.dot(self.edge_u);
        let dv = in_plane.dot(self.edge_v);
        let u = (du * vv - dv * uv) / self.gram_determinant;
        let v = (dv * uu - du * uv) / self.gram_determinant;
        let u_tolerance = FACE_CONTACT_TOLERANCE_M / self.edge_u.length();
        let v_tolerance = FACE_CONTACT_TOLERANCE_M / self.edge_v.length();
        u >= -u_tolerance
            && u <= 1.0 + u_tolerance
            && v >= -v_tolerance
            && v <= 1.0 + v_tolerance
    }
}

/// Recovers the closest point on the armor surface from Avian's contact midpoint.
/// For separated contacts (`penetration < 0.0`, e.g. post-`SweptCcd` TOI on a
/// spinning/moving target), `contact_point` is the midpoint between the two
/// shapes, shifted by `-0.5 * penetration` along `contact_normal`.
fn armor_surface_point(contact_point: Vec3, contact_normal: Vec3, penetration: f32) -> Vec3 {
    if penetration < 0.0 {
        if let Some(normal) = contact_normal.try_normalize() {
            return contact_point + 0.5 * penetration * normal;
        }
    }
    contact_point
}

/// Pure referee-style impact test. `contact_normal` points from the armor
/// toward the projectile; `outward_normal` is the marker plane's front normal.
///
/// When `penetration < 0.0` (a separated contact generated after `SweptCcd`
/// clamped a fast projectile against a moving/spinning armor), `contact_normal`
/// reflects the post-rotation separated edge vector rather than the TOI face
/// normal, so we skip `MIN_FRONT_FACE_ALIGNMENT` and rely on `outward_normal`
/// (normal impact speed and incidence angle) plus the armor surface projection.
fn is_effective_armor_hit(
    projectile_velocity: Vec3,
    armor_point_velocity: Vec3,
    outward_normal: Vec3,
    contact_normal: Vec3,
    penetration: f32,
    policy: &ArmorHitPolicy,
) -> bool {
    if !policy.strict {
        return true;
    }
    let Some(outward_normal) = outward_normal.try_normalize() else {
        return false;
    };
    if penetration >= 0.0 {
        let Some(contact_normal) = contact_normal.try_normalize() else {
            return false;
        };
        if outward_normal.dot(contact_normal) < MIN_FRONT_FACE_ALIGNMENT {
            return false;
        }
    }

    let relative_velocity = projectile_velocity - armor_point_velocity;
    if !relative_velocity.is_finite() {
        return false;
    }
    let speed = relative_velocity.length();
    if speed <= f32::EPSILON {
        return false;
    }
    let normal_speed = -relative_velocity.dot(outward_normal);
    if normal_speed <= 0.0 || normal_speed < policy.min_normal_speed_mps {
        return false;
    }
    let incidence_cosine = normal_speed / speed;
    // Do not let f32 vector-length rounding reject an otherwise exact boundary hit.
    incidence_cosine + INCIDENCE_COSINE_TOLERANCE >= policy.max_incidence_deg.to_radians().cos()
}

fn handle_armor_collision(
    event: On<CollisionStart>,
    mut commands: Commands,
    mut stats: ResMut<ProjectileStatistics>,
    policy: Res<ArmorHitPolicy>,
    collisions: Collisions,
    projectiles: Query<Entity, With<Projectile>>,
    body_motions: Query<&PreImpactMotion>,
    armor_roots: Query<(&Armor, &ArmorParts)>,
    markers: Query<(&MarkerData, &GlobalTransform)>,
    child_of: Query<&ChildOf>,
) {
    let projectile_body1 = event.body1.and_then(|body| projectiles.get(body).ok());
    let projectile_body2 = event.body2.and_then(|body| projectiles.get(body).ok());

    let projectile_entity = match (projectile_body1, projectile_body2) {
        (Some(e), _) => e,
        (_, Some(e)) => e,
        _ => return,
    };

    // Consume every first impact, including environment/body impacts and rejected
    // armor hits, so a bounce or penetration cannot produce a later phantom hit.
    commands
        .entity(projectile_entity)
        .remove::<CollisionEventsEnabled>();

    let other_collider = if projectile_body1.is_some() {
        event.collider2
    } else {
        event.collider1
    };

    let hit_armor = std::iter::once(other_collider)
        .chain(child_of.iter_ancestors(other_collider))
        .find_map(|entity| armor_roots.get(entity).ok());
    let Some((armor, parts)) = hit_armor else {
        return;
    };
    if armor.team != Team::Blue {
        return;
    }
    if !policy.strict {
        stats.increase_accurate();
        return;
    }

    let Ok((marker, marker_transform)) = markers.get(parts.marker()) else {
        return;
    };
    let Some(face) = ArmorFace::from_marker(marker, marker_transform) else {
        return;
    };
    let Some(pair) = collisions.get(event.collider1, event.collider2) else {
        return;
    };
    let Ok(projectile_motion) = body_motions.get(projectile_entity) else {
        return;
    };

    let armor_is_collider1 = pair.collider1 == other_collider;
    let target_body = if armor_is_collider1 {
        pair.body1
    } else {
        pair.body2
    };
    let target_motion = target_body
        .and_then(|body| body_motions.get(body).ok())
        .copied()
        .unwrap_or_default();

    let mut valid_hit = false;
    for manifold in &pair.manifolds {
        let contact_normal = if armor_is_collider1 {
            manifold.normal
        } else {
            -manifold.normal
        };
        for contact in &manifold.points {
            let surface_point =
                armor_surface_point(contact.point, contact_normal, contact.penetration);
            if !face.contains_contact(surface_point) {
                continue;
            }
            let target_anchor = if armor_is_collider1 {
                contact.anchor1
            } else {
                contact.anchor2
            };
            let armor_point_velocity =
                target_motion.linear + target_motion.angular.cross(target_anchor);
            if is_effective_armor_hit(
                projectile_motion.linear,
                armor_point_velocity,
                face.outward_normal,
                contact_normal,
                contact.penetration,
                &policy,
            ) {
                valid_hit = true;
                break;
            }
        }
        if valid_hit {
            break;
        }
    }

    if valid_hit {
        stats.increase_accurate();
    }
}

#[derive(Default)]
pub(super) struct ArmorCollisionPlugin;

impl Plugin for ArmorCollisionPlugin {
    fn build(&self, app: &mut bevy::app::App) {
        app.register_required_components::<RigidBody, PreImpactMotion>();
        app.insert_resource(ArmorHitPolicy::from_env());
        app.add_systems(
            PhysicsSchedule,
            cache_preimpact_motion.in_set(PhysicsStepSystems::First),
        );
        app.add_observer(handle_armor_collision);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::prelude::{Quat, Transform};

    fn square_face() -> ArmorFace {
        ArmorFace::from_world_points([
            Vec3::new(-1.0, -1.0, 0.0),
            Vec3::new(1.0, -1.0, 0.0),
            Vec3::new(-1.0, 1.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        ])
        .unwrap()
    }

    #[test]
    fn frontal_high_speed_impact_is_valid() {
        assert!(is_effective_armor_hit(
            Vec3::new(0.0, 0.0, -25.0),
            Vec3::ZERO,
            Vec3::Z,
            Vec3::Z,
            0.002,
            &ArmorHitPolicy::default(),
        ));
    }

    #[test]
    fn distant_sixty_degree_impact_retains_enough_normal_speed() {
        let angle = 60.0_f32.to_radians();
        let projectile_velocity =
            Vec3::new(18.0 * angle.sin(), 0.0, -18.0 * angle.cos());
        assert!(is_effective_armor_hit(
            projectile_velocity,
            Vec3::ZERO,
            Vec3::Z,
            Vec3::Z,
            0.002,
            &ArmorHitPolicy::default(),
        ));
    }

    #[test]
    fn grazing_impact_above_max_incidence_is_rejected() {
        let angle = 61.0_f32.to_radians();
        let projectile_velocity =
            Vec3::new(25.0 * angle.sin(), 0.0, -25.0 * angle.cos());
        assert!(-projectile_velocity.dot(Vec3::Z) > DEFAULT_MIN_NORMAL_SPEED_MPS);
        assert!(!is_effective_armor_hit(
            projectile_velocity,
            Vec3::ZERO,
            Vec3::Z,
            Vec3::Z,
            0.002,
            &ArmorHitPolicy::default(),
        ));
    }

    #[test]
    fn rear_impact_is_rejected() {
        // Keep the contact normal front-facing so this isolates v_rel dot n > 0.
        assert!(!is_effective_armor_hit(
            Vec3::new(0.0, 0.0, 25.0),
            Vec3::ZERO,
            Vec3::Z,
            Vec3::Z,
            0.002,
            &ArmorHitPolicy::default(),
        ));
    }

    #[test]
    fn low_normal_speed_impact_is_rejected() {
        assert!(!is_effective_armor_hit(
            Vec3::new(0.0, 0.0, -7.9),
            Vec3::ZERO,
            Vec3::Z,
            Vec3::Z,
            0.002,
            &ArmorHitPolicy::default(),
        ));
    }

    #[test]
    fn target_motion_uses_relative_normal_speed() {
        let projectile_velocity = Vec3::new(0.0, 0.0, -10.0);
        assert!(!is_effective_armor_hit(
            projectile_velocity,
            Vec3::new(0.0, 0.0, -3.0),
            Vec3::Z,
            Vec3::Z,
            0.002,
            &ArmorHitPolicy::default(),
        ));
        assert!(is_effective_armor_hit(
            projectile_velocity,
            Vec3::new(0.0, 0.0, 3.0),
            Vec3::Z,
            Vec3::Z,
            0.002,
            &ArmorHitPolicy::default(),
        ));
    }

    #[test]
    fn side_bracket_and_back_face_contact_normals_are_rejected() {
        for contact_normal in [Vec3::X, Vec3::NEG_Z] {
            assert!(!is_effective_armor_hit(
                Vec3::new(0.0, 0.0, -25.0),
                Vec3::ZERO,
                Vec3::Z,
                contact_normal,
                0.002,
                &ArmorHitPolicy::default(),
            ));
        }
    }

    #[test]
    fn swept_ccd_separated_frontal_impact_is_not_swallowed_by_edge_normal() {
        // Post-SweptCcd separated contact (penetration < 0) on a spinning armor
        // can produce a sideways closest-edge normal even for a clean frontal hit.
        assert!(is_effective_armor_hit(
            Vec3::new(5.0, 0.0, -22.0),
            Vec3::ZERO,
            Vec3::Z,
            Vec3::X,
            -0.11,
            &ArmorHitPolicy::default(),
        ));
        // Rear impacts remain rejected even when separated.
        assert!(!is_effective_armor_hit(
            Vec3::new(0.0, 0.0, 22.0),
            Vec3::ZERO,
            Vec3::Z,
            Vec3::X,
            -0.11,
            &ArmorHitPolicy::default(),
        ));
    }

    #[test]
    fn armor_surface_point_recovers_surface_from_separated_midpoint() {
        let surface = armor_surface_point(Vec3::new(0.0, 0.05, 0.0), Vec3::Y, -0.10);
        assert!(surface.abs_diff_eq(Vec3::ZERO, 1e-5));
        let touching = armor_surface_point(Vec3::new(0.0, 0.05, 0.0), Vec3::Y, 0.004);
        assert!(touching.abs_diff_eq(Vec3::new(0.0, 0.05, 0.0), 1e-5));
    }

    #[test]
    fn non_strict_mode_restores_legacy_hit_behavior() {
        let policy = ArmorHitPolicy {
            strict: false,
            ..ArmorHitPolicy::default()
        };
        assert!(is_effective_armor_hit(
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
            0.0,
            &policy,
        ));
    }

    #[test]
    fn invalid_strict_mode_inputs_are_rejected() {
        assert!(!is_effective_armor_hit(
            Vec3::new(0.0, 0.0, -25.0),
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::Z,
            0.002,
            &ArmorHitPolicy::default(),
        ));
        assert!(!is_effective_armor_hit(
            Vec3::new(f32::NAN, 0.0, -25.0),
            Vec3::ZERO,
            Vec3::Z,
            Vec3::Z,
            0.002,
            &ArmorHitPolicy::default(),
        ));
        assert!(ArmorFace::from_world_points([Vec3::ZERO; 4]).is_none());
    }

    #[test]
    fn marker_winding_gives_outward_normal_after_world_transform() {
        let marker = MarkerData([
            Vec3::new(-1.0, -1.0, 0.0),
            Vec3::new(1.0, -1.0, 0.0),
            Vec3::new(-1.0, 1.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        ]);
        let transform = GlobalTransform::from(Transform::from_rotation(
            Quat::from_rotation_y(core::f32::consts::FRAC_PI_2),
        ));
        let face = ArmorFace::from_marker(&marker, &transform).unwrap();
        assert!(face.outward_normal.abs_diff_eq(Vec3::X, 1e-5));
    }

    #[test]
    fn marker_region_rejects_outside_and_distant_contacts() {
        let face = square_face();
        assert!(face.contains_contact(Vec3::new(0.0, 0.0, 0.004)));
        assert!(!face.contains_contact(Vec3::new(1.2, 0.0, 0.0)));
        assert!(!face.contains_contact(Vec3::new(0.0, 0.0, 0.03)));
    }

    #[test]
    fn strict_mode_environment_values_support_ab_switch() {
        assert_eq!(parse_env_bool("1"), Some(true));
        assert_eq!(parse_env_bool("true"), Some(true));
        assert_eq!(parse_env_bool("0"), Some(false));
        assert_eq!(parse_env_bool("false"), Some(false));
        assert_eq!(parse_env_bool("invalid"), None);
    }
}
