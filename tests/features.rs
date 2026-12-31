use rime::{Quat, Vec3, World};
use rime::body::BodyKind;

fn sphere_at(w: &mut World, pos: Vec3, kind: BodyKind) -> u32 {
    w.add_sphere(0.5, 1.0, pos, kind)
}

#[test]
fn aabb_is_fresh_after_step() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    let h = sphere_at(&mut w, Vec3::new(0.0, 1.0, 0.0), BodyKind::Dynamic);
    let i = w.body_index(h).unwrap();
    w.bodies[i].set_velocity(Vec3::new(0.0, -2.0, 0.0));
    w.step(0.1);
    let i = w.body_index(h).unwrap();
    let b = &w.bodies[i];
    assert!((b.pos.y - 0.8).abs() < 5e-3, "pos.y = {}", b.pos.y);
    assert!((b.aabb_min.y - (b.pos.y - 0.5)).abs() < 1e-4, "aabb_min.y = {}", b.aabb_min.y);
    assert!((b.aabb_max.y - (b.pos.y + 0.5)).abs() < 1e-4, "aabb_max.y = {}", b.aabb_max.y);
}

#[test]
fn begin_event_fires_again_after_slot_reuse() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    let a = sphere_at(&mut w, Vec3::new(0.0, 0.0, 0.0), BodyKind::Static);
    let b = sphere_at(&mut w, Vec3::new(0.95, 0.0, 0.0), BodyKind::Dynamic);
    let bi = w.body_index(b).unwrap();
    w.bodies[bi].set_velocity(Vec3::new(-1.0, 0.0, 0.0));
    let mut first_events = 0;
    for _ in 0..30 {
        w.step(1.0 / 60.0);
        first_events += w.event_count();
    }
    assert!(first_events > 0, "first approach should fire begin-contact events");

    assert!(w.remove_body(a), "remove static sphere");
    let c = sphere_at(&mut w, Vec3::new(0.0, 0.0, 0.0), BodyKind::Static);
    assert!(w.body_index(c).is_some(), "re-created static body exists");
    let d = sphere_at(&mut w, Vec3::new(0.95, 0.0, 0.0), BodyKind::Dynamic);
    let di = w.body_index(d).unwrap();
    w.bodies[di].set_velocity(Vec3::new(-1.0, 0.0, 0.0));
    let mut second_events = 0;
    for _ in 0..30 {
        w.step(1.0 / 60.0);
        second_events += w.event_count();
    }
    assert!(second_events > 0, "second approach must fire begin-contact events after slot reuse");
}

#[test]
fn sensor_body_does_not_block_or_push() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    let s = sphere_at(&mut w, Vec3::new(0.0, 0.0, 0.0), BodyKind::Static);
    let si = w.body_index(s).unwrap();
    w.bodies[si].sensor = true;
    let d = sphere_at(&mut w, Vec3::new(0.95, 0.0, 0.0), BodyKind::Dynamic);
    let di = w.body_index(d).unwrap();
    w.bodies[di].set_velocity(Vec3::new(-2.0, 0.0, 0.0));
    let mut passed = false;
    let mut sensor_events = 0;
    let mut min_vx = f32::MAX;
    for _ in 0..90 {
        w.step(1.0 / 60.0);
        for i in 0..w.event_count() {
            let e = w.event(i).unwrap();
            if (e.body_a == s && e.body_b == d) || (e.body_a == d && e.body_b == s) {
                sensor_events += 1;
            }
        }
        let b = &w.bodies[w.body_index(d).unwrap()];
        min_vx = min_vx.min(b.vel.x);
        if b.pos.x < -1.0 {
            passed = true;
            break;
        }
    }
    assert!(passed, "dynamic sphere should pass through the sensor");
    assert!(min_vx > -2.5, "velocity roughly preserved, min vel.x = {}", min_vx);
    assert_eq!(sensor_events, 1, "exactly one begin event per overlap, got {}", sensor_events);
}

#[test]
fn collision_filter_disables_contact() {
    let mut w = World::new();
    w.sleep_enabled = false;
    let floor = w.add_box(Vec3::new(5.0, 0.25, 5.0), 0.0, Vec3::new(0.0, -0.25, 0.0), Quat::IDENTITY, BodyKind::Static);
    {
        let fi = w.body_index(floor).unwrap();
        w.bodies[fi].filter_group = 2;
    }
    let ball = sphere_at(&mut w, Vec3::new(0.0, 1.0, 0.0), BodyKind::Dynamic);
    {
        let bi = w.body_index(ball).unwrap();
        w.bodies[bi].filter_group = 1;
        w.bodies[bi].filter_mask = 0xFFFF & !2;
    }
    for _ in 0..90 {
        w.step(1.0 / 60.0);
    }
    let bi = w.body_index(ball).unwrap();
    let b = &w.bodies[bi];
    assert!(b.pos.y < -3.0, "ball must fall through the filtered floor, y = {}", b.pos.y);
}

#[test]
fn collision_filter_restored_when_masks_overlap() {
    let mut w = World::new();
    w.sleep_enabled = false;
    let floor = w.add_box(Vec3::new(5.0, 0.25, 5.0), 0.0, Vec3::new(0.0, -0.25, 0.0), Quat::IDENTITY, BodyKind::Static);
    {
        let fi = w.body_index(floor).unwrap();
        w.bodies[fi].filter_group = 2;
    }
    let ball = sphere_at(&mut w, Vec3::new(0.0, 1.0, 0.0), BodyKind::Dynamic);
    {
        let bi = w.body_index(ball).unwrap();
        w.bodies[bi].filter_group = 1;
        w.bodies[bi].filter_mask = 0xFFFF | 2;
    }
    for _ in 0..120 {
        w.step(1.0 / 60.0);
    }
    let bi = w.body_index(ball).unwrap();
    let b = &w.bodies[bi];
    assert!(b.pos.y > 0.3, "ball must rest on the floor when masks overlap, y = {}", b.pos.y);
    assert!(b.sleeping || b.vel.len_sq() < 0.01, "ball settles");
}

#[test]
fn raycast_hits_sphere_and_box() {
    let mut w = World::new();
    let s = sphere_at(&mut w, Vec3::new(0.0, 0.0, -5.0), BodyKind::Static);
    let s_handle = w.bodies[w.body_index(s).unwrap()].handle;
    let hit = w.raycast(Vec3::new(0.0, 0.0, 5.0), Vec3::new(0.0, 0.0, -1.0), 100.0).expect("must hit the sphere");
    assert_eq!(hit.handle, s_handle);
    assert!((hit.t - 9.5).abs() < 1e-3, "t = {}", hit.t);
    assert!((hit.point.z - (-4.5)).abs() < 1e-3, "point.z = {}", hit.point.z);
    assert!((hit.normal.z - 1.0).abs() < 1e-3, "normal.z = {}", hit.normal.z);

    let q = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), std::f32::consts::FRAC_PI_4);
    let bx = w.add_box(Vec3::new(0.5, 0.5, 0.5), 0.0, Vec3::new(3.0, 0.0, 0.0), q, BodyKind::Static);
    let bx_handle = w.bodies[w.body_index(bx).unwrap()].handle;
    let hit2 = w.raycast(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), 100.0).expect("must hit the box");
    assert_eq!(hit2.handle, bx_handle);
    let face = std::f32::consts::FRAC_1_SQRT_2;
    assert!((hit2.t - (3.0 - face)).abs() < 2e-3, "box t = {} face = {}", hit2.t, face);
    // 45° 旋转盒沿 +x 的进入面是局部 -x 面，世界法线为 R·(-x̂)。
    let inv2 = std::f32::consts::FRAC_1_SQRT_2;
    let dot = hit2.normal.dot(Vec3::new(-inv2, -inv2, 0.0));
    assert!(dot > 0.99, "normal = {:?}", hit2.normal);
}

#[test]
fn raycast_respects_max_distance_and_miss() {
    let mut w = World::new();
    sphere_at(&mut w, Vec3::new(0.0, 0.0, -5.0), BodyKind::Static);
    assert!(w.raycast(Vec3::new(0.0, 0.0, 5.0), Vec3::new(0.0, 0.0, -1.0), 3.0).is_none(), "too far");
    assert!(w.raycast(Vec3::new(0.0, 0.0, 5.0), Vec3::new(1.0, 0.0, 0.0), 100.0).is_none(), "parallel miss");
    assert!(w.raycast(Vec3::new(0.0, 0.0, 5.0), Vec3::new(0.0, 0.0, -1.0), 0.0).is_none(), "zero range");
    assert!(w.raycast(Vec3::new(0.0, 0.0, 5.0), Vec3::ZERO, 10.0).is_none(), "zero direction");
    let hit = w.raycast(Vec3::new(0.0, 0.0, 5.0), Vec3::new(0.0, 0.0, -10.0), 9.6).expect("non-unit dir: t is real distance");
    assert!((hit.t - 9.5).abs() < 1e-3, "t with non-unit dir = {}", hit.t);
}

#[test]
fn raycast_inside_volume_starts_at_zero() {
    let mut w = World::new();
    let s = sphere_at(&mut w, Vec3::new(0.0, 0.0, 0.0), BodyKind::Static);
    let s_handle = w.bodies[w.body_index(s).unwrap()].handle;
    let hit = w.raycast(Vec3::new(0.1, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), 10.0).expect("inside sphere");
    assert_eq!(hit.handle, s_handle);
    assert!(hit.t <= 1e-6, "t = {}", hit.t);
    assert!(hit.normal.dot(Vec3::new(1.0, 0.0, 0.0)) > 0.99, "normal points outward: {:?}", hit.normal);
}

#[test]
fn point_query_finds_closest_body() {
    let mut w = World::new();
    let s = sphere_at(&mut w, Vec3::new(0.0, 0.0, 0.0), BodyKind::Static);
    let s_handle = w.bodies[w.body_index(s).unwrap()].handle;
    let hit = w.point_query(Vec3::new(2.0, 0.0, 0.0)).expect("sphere is 1.5 away");
    assert_eq!(hit.handle, s_handle);
    assert!((hit.distance - 1.5).abs() < 1e-4, "distance = {}", hit.distance);
    assert!(hit.normal.dot(Vec3::new(1.0, 0.0, 0.0)) > 0.99);

    let b = w.add_box(Vec3::new(1.0, 1.0, 1.0), 0.0, Vec3::new(0.0, 10.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let b_handle = w.bodies[w.body_index(b).unwrap()].handle;
    let inside = w.point_query(Vec3::new(0.5, 10.5, 0.0)).expect("inside box");
    assert_eq!(inside.handle, b_handle);
    assert!(inside.distance < 0.0, "negative distance inside, {}", inside.distance);

    let empty = World::new();
    assert!(empty.point_query(Vec3::ZERO).is_none());
}

#[test]
fn ccd_ball_still_stops_on_thin_walls() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    let _wall = w.add_box(Vec3::new(0.025, 2.0, 2.0), 0.0, Vec3::new(0.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let ball = sphere_at(&mut w, Vec3::new(-3.0, 0.0, 0.0), BodyKind::Dynamic);
    {
        let bi = w.body_index(ball).unwrap();
        w.bodies[bi].set_velocity(Vec3::new(120.0, 0.0, 0.0));
        w.bodies[bi].ccd_enabled = true;
        w.bodies[bi].restitution = 1.0;
    }
    for _ in 0..120 {
        w.step(1.0 / 120.0);
        let px = w.bodies[w.body_index(ball).unwrap()].pos.x;
        assert!(px < 0.9, "ball must not tunnel through the thin wall, x = {}", px);
    }
}

#[test]
fn ccd_with_joint_stays_finite() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    let a = sphere_at(&mut w, Vec3::new(-2.0, 0.0, 0.0), BodyKind::Dynamic);
    let b = sphere_at(&mut w, Vec3::new(-1.0, 0.0, 0.0), BodyKind::Dynamic);
    let j = w.add_distance_joint(a, b, Vec3::ZERO, Vec3::ZERO, 1.0, 0.01, 0.1);
    assert!(j != 0);
    {
        let ai = w.body_index(a).unwrap();
        w.bodies[ai].set_velocity(Vec3::new(80.0, 0.0, 0.0));
        w.bodies[ai].ccd_enabled = true;
    }
    let _wall = w.add_box(Vec3::new(0.025, 2.0, 2.0), 0.0, Vec3::new(4.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    for _ in 0..180 {
        w.step(1.0 / 120.0);
        for body in &w.bodies {
            assert!(body.vel.x.is_finite() && body.pos.x.is_finite(), "NaN after CCD + joint");
        }
    }
}

#[test]
fn sensor_and_filter_do_not_break_existing_contacts() {
    let mut w = World::new();
    w.sleep_enabled = false;
    let ground = w.add_box(Vec3::new(5.0, 0.25, 5.0), 0.0, Vec3::new(0.0, -0.25, 0.0), Quat::IDENTITY, BodyKind::Static);
    let ball = sphere_at(&mut w, Vec3::new(0.0, 1.0, 0.0), BodyKind::Dynamic);
    {
        let gi = w.body_index(ground).unwrap();
        w.bodies[gi].sensor = false;
        w.bodies[gi].filter_group = 1;
        w.bodies[gi].filter_mask = 0xFFFF;
    }
    for _ in 0..120 {
        w.step(1.0 / 60.0);
    }
    let bi = w.body_index(ball).unwrap();
    let b = &w.bodies[bi];
    assert!((b.pos.y - 0.5).abs() < 0.05, "ball rests on ground, y = {}", b.pos.y);
}

#[test]
fn body_defaults_for_new_fields() {
    let mut w = World::new();
    let h = sphere_at(&mut w, Vec3::ZERO, BodyKind::Dynamic);
    let bi = w.body_index(h).unwrap();
    let b = &w.bodies[bi];
    assert!(!b.sensor);
    assert_eq!(b.filter_group, 1);
    assert_eq!(b.filter_mask, 0xFFFF);
}
