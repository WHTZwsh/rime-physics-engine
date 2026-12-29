use rime::{BodyKind, Quat, Vec3, World};

fn thin_wall(w: &mut World) -> u32 {
    let id = w.add_box(
        Vec3::new(0.1, 5.0, 5.0),
        1000.0,
        Vec3::ZERO,
        Quat::IDENTITY,
        BodyKind::Static,
    );
    let i = w.body_index(id).unwrap();
    w.bodies[i].friction = 0.0;
    w.bodies[i].restitution = 1.0;
    id
}

#[test]
fn ccd_prevents_high_speed_tunneling_through_thin_wall() {
    let mut discrete = World::new();
    discrete.gravity = Vec3::ZERO;
    discrete.sleep_enabled = false;
    thin_wall(&mut discrete);
    let db = discrete.add_sphere(0.2, 1.0, Vec3::new(-1.0, 0.5, 0.0), BodyKind::Dynamic);
    let di = discrete.body_index(db).unwrap();
    discrete.bodies[di].restitution = 1.0;
    discrete.bodies[di].linear_damping = 0.0;
    discrete.bodies[di].set_velocity(Vec3::new(200.0, 0.0, 0.0));

    let mut ccd = World::new();
    ccd.gravity = Vec3::ZERO;
    ccd.sleep_enabled = false;
    thin_wall(&mut ccd);
    let cb = ccd.add_sphere(0.2, 1.0, Vec3::new(-1.0, 0.5, 0.0), BodyKind::Dynamic);
    let ci = ccd.body_index(cb).unwrap();
    ccd.bodies[ci].restitution = 1.0;
    ccd.bodies[ci].linear_damping = 0.0;
    ccd.bodies[ci].ccd_enabled = true;
    ccd.bodies[ci].set_velocity(Vec3::new(200.0, 0.0, 0.0));

    let mut total_events = 0;
    for _ in 0..4 {
        discrete.step(1.0 / 60.0);
        ccd.step(1.0 / 60.0);
        total_events += ccd.event_count();
    }
    assert!(discrete.bodies[di].pos.x > 0.5, "discrete should tunnel: x={}", discrete.bodies[di].pos.x);
    assert!(ccd.bodies[ci].pos.x < -0.15, "CCD should stop before wall: x={}", ccd.bodies[ci].pos.x);
    assert!(ccd.bodies[ci].vel.x < 0.0, "CCD should bounce back: vx={}", ccd.bodies[ci].vel.x);
    assert!(total_events > 0, "CCD should emit a contact event");
}

#[test]
fn ccd_sweeps_against_target_sphere_and_rotated_box() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    let target = w.add_sphere(0.3, 0.0, Vec3::new(0.0, 0.0, 0.0), BodyKind::Static);
    let ti = w.body_index(target).unwrap();
    w.bodies[ti].restitution = 1.0;
    let b = w.add_sphere(0.2, 1.0, Vec3::new(-1.0, 0.0, 0.0), BodyKind::Dynamic);
    let bi = w.body_index(b).unwrap();
    w.bodies[bi].restitution = 1.0;
    w.bodies[bi].linear_damping = 0.0;
    w.bodies[bi].ccd_enabled = true;
    w.bodies[bi].set_velocity(Vec3::new(150.0, 0.0, 0.0));
    for _ in 0..3 {
        w.step(1.0 / 60.0);
    }
    assert!(w.bodies[bi].pos.x < -0.3, "sphere CCD: x={}", w.bodies[bi].pos.x);
    assert!(w.bodies[bi].vel.x < 0.0, "sphere CCD bounce: vx={}", w.bodies[bi].vel.x);

    // 旋转 45° 的薄板同样不能穿透
    let mut w2 = World::new();
    w2.gravity = Vec3::ZERO;
    w2.sleep_enabled = false;
    let q = Quat::new((std::f32::consts::PI / 8.0).cos(), 0.0, 0.0, (std::f32::consts::PI / 8.0).sin());
    let wall = w2.add_box(Vec3::new(0.1, 5.0, 5.0), 1000.0, Vec3::ZERO, q, BodyKind::Static);
    let wi = w2.body_index(wall).unwrap();
    w2.bodies[wi].restitution = 1.0;
    let b2 = w2.add_sphere(0.2, 1.0, Vec3::new(-1.0, 0.0, 0.0), BodyKind::Dynamic);
    let b2i = w2.body_index(b2).unwrap();
    w2.bodies[b2i].restitution = 1.0;
    w2.bodies[b2i].linear_damping = 0.0;
    w2.bodies[b2i].ccd_enabled = true;
    w2.bodies[b2i].set_velocity(Vec3::new(150.0, 0.0, 0.0));
    for _ in 0..3 {
        w2.step(1.0 / 60.0);
    }
    assert!(w2.bodies[b2i].pos.x < -0.15, "rotated box CCD: x={}", w2.bodies[b2i].pos.x);
}

#[test]
fn rolling_resistance_dissipates_rolling_energy() {
    fn run(crr: f32) -> (f32, f32) {
        let mut w = World::new();
        w.sleep_enabled = false;
        let fl = w.add_box(Vec3::new(50.0, 0.5, 50.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
        let fi = w.body_index(fl).unwrap();
        w.bodies[fi].friction = 0.8;
        w.bodies[fi].restitution = 0.0;
        let r = 0.5;
        let b = w.add_sphere(r, 4.0, Vec3::new(0.0, r, 0.0), BodyKind::Dynamic);
        let bi = w.body_index(b).unwrap();
        w.bodies[bi].friction = 0.8;
        w.bodies[bi].restitution = 0.0;
        w.bodies[bi].rolling_friction = crr;
        // 纯滚动初态：omega_z = -vx / r
        w.bodies[bi].set_velocity(Vec3::new(6.0, 0.0, 0.0));
        w.bodies[bi].set_angular_velocity(Vec3::new(0.0, 0.0, -6.0 / r));
        for _ in 0..360 {
            w.step(1.0 / 120.0);
        }
        assert!(w.bodies[bi].pos.x.is_finite() && w.bodies[bi].vel.len_sq().is_finite());
        (w.bodies[bi].pos.x, w.bodies[bi].vel.x)
    }
    let (free_x, free_v) = run(0.0);
    let (res_x, res_v) = run(0.15);
    assert!(free_v > 4.0, "baseline rolling should persist: vx={}", free_v);
    assert!(res_v < free_v * 0.5, "rolling resistance should slow sphere: {} vs {}", res_v, free_v);
    assert!(res_x < free_x * 0.8, "rolling resistance should shorten travel: {} vs {}", res_x, free_x);
}

#[test]
fn static_friction_locks_low_speed_sliding() {
    fn run(static_f: f32) -> f32 {
        let mut w = World::new();
        w.sleep_enabled = false;
        let fl = w.add_box(Vec3::new(50.0, 0.5, 50.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
        let fi = w.body_index(fl).unwrap();
        w.bodies[fi].friction = 0.02;
        w.bodies[fi].restitution = 0.0;
        let b = w.add_box(Vec3::new(0.5, 0.5, 0.5), 1.0, Vec3::new(0.0, 0.5, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
        let bi = w.body_index(b).unwrap();
        w.bodies[bi].friction = 0.02;
        w.bodies[bi].static_friction = static_f;
        w.bodies[bi].restitution = 0.0;
        w.bodies[bi].set_velocity(Vec3::new(0.02, 0.0, 0.0));
        for _ in 0..120 {
            w.step(1.0 / 120.0);
        }
        w.bodies[bi].pos.x
    }
    let low = run(0.0);
    let high = run(0.8);
    assert!(high.abs() < low * 0.4, "static friction should arrest slide: high={} low={}", high, low);
}

#[test]
fn distance_joint_maintains_separation_and_is_removable() {
    fn build(compliance: f32) -> (World, u32) {
        let mut w = World::new();
        w.sleep_enabled = false;
        let a = w.add_sphere(0.3, 1.0, Vec3::new(-1.0, 4.0, 0.0), BodyKind::Dynamic);
        let b = w.add_sphere(0.3, 1.0, Vec3::new(1.0, 4.0, 0.0), BodyKind::Dynamic);
        let j = w.add_distance_joint(a, b, Vec3::ZERO, Vec3::ZERO, 2.0, compliance, 0.05);
        assert_ne!(j, 0);
        assert_eq!(w.joint_count(), 1);
        let ai = w.body_index(a).unwrap();
        let bi = w.body_index(b).unwrap();
        w.bodies[ai].set_velocity(Vec3::new(-3.0, 0.0, 0.0));
        w.bodies[bi].set_velocity(Vec3::new(3.0, 0.0, 0.0));
        (w, j)
    }
    let (mut rigid, jh) = build(0.0);
    let (mut soft, _) = build(0.002);
    let mut max_err = 0.0f32;
    let mut soft_max = 0.0f32;
    for _ in 0..240 {
        rigid.step(1.0 / 120.0);
        soft.step(1.0 / 120.0);
        let ri = rigid.joint_info(0).unwrap();
        let si = soft.joint_info(0).unwrap();
        max_err = max_err.max((ri.distance - 2.0).abs());
        soft_max = soft_max.max(si.distance);
    }
    assert!(max_err < 0.08, "rigid joint drifted: err={}", max_err);
    assert!(soft_max > 2.05, "compliant joint should stretch under load: max={}", soft_max);
    assert!(rigid.joint_info(0).unwrap().distance < soft.joint_info(0).unwrap().distance);

    let info = rigid.joint_info(0).unwrap();
    assert_eq!(info.length, 2.0);
    assert!(rigid.remove_distance_joint(jh));
    assert_eq!(rigid.joint_count(), 0);

    let (mut w, _) = build(0.0);
    let a = w.joint_info(0).unwrap().body_a;
    assert!(w.remove_body(a));
    assert_eq!(w.joint_count(), 0);
}

#[test]
fn new_algorithms_are_deterministic() {
    fn simulate() -> Vec<(f32, f32, f32)> {
        let mut w = World::new();
        w.gravity = Vec3::new(0.0, -9.81, 0.0);
        w.sleep_enabled = false;
        let fl = w.add_box(Vec3::new(50.0, 0.5, 50.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
        let fi = w.body_index(fl).unwrap();
        w.bodies[fi].friction = 0.6;
        let wall = w.add_box(Vec3::new(0.1, 5.0, 5.0), 1000.0, Vec3::new(4.0, 2.0, 0.0), Quat::IDENTITY, BodyKind::Static);
        let wi = w.body_index(wall).unwrap();
        w.bodies[wi].restitution = 1.0;
        let a = w.add_sphere(0.3, 2.0, Vec3::new(-1.0, 2.0, 0.0), BodyKind::Dynamic);
        let b = w.add_sphere(0.3, 2.0, Vec3::new(0.0, 2.0, 0.0), BodyKind::Dynamic);
        let ai = w.body_index(a).unwrap();
        let bi = w.body_index(b).unwrap();
        w.bodies[ai].ccd_enabled = true;
        w.bodies[ai].rolling_friction = 0.01;
        w.bodies[ai].static_friction = 0.9;
        w.bodies[bi].rolling_friction = 0.015;
        w.bodies[bi].static_friction = 0.8;
        w.bodies[ai].set_velocity(Vec3::new(30.0, 0.0, 0.0));
        w.bodies[bi].set_velocity(Vec3::new(20.0, 0.0, 0.0));
        let j = w.add_distance_joint(a, b, Vec3::ZERO, Vec3::ZERO, 1.0, 0.0, 0.1);
        assert_ne!(j, 0);
        let mut out = Vec::new();
        for _ in 0..180 {
            w.step(1.0 / 120.0);
            out.push((w.bodies[ai].pos.x, w.bodies[bi].pos.y, w.joint_info(0).unwrap().distance));
        }
        out
    }
    assert_eq!(simulate(), simulate());
}


#[test]
fn c_abi_toggles_sleep_and_warm_start() {
    use rime::ffi::*;
    unsafe {
        let w = rime_world_create();
        assert!(!w.is_null());
        assert_eq!(rime_world_get_sleep_enabled(w), 1);
        assert_eq!(rime_world_get_warm_start_enabled(w), 1);
        rime_world_set_sleep_enabled(w, 0);
        assert_eq!(rime_world_get_sleep_enabled(w), 0);
        rime_world_set_sleep_enabled(w, 1);
        assert_eq!(rime_world_get_sleep_enabled(w), 1);
        rime_world_set_warm_start_enabled(w, 0);
        assert_eq!(rime_world_get_warm_start_enabled(w), 0);
        rime_world_set_warm_start_enabled(w, 1);
        assert_eq!(rime_world_get_warm_start_enabled(w), 1);
        let version = std::ffi::CStr::from_ptr(rime_version()).to_string_lossy().into_owned();
        assert_eq!(version, env!("CARGO_PKG_VERSION"));
        rime_world_destroy(w);
    }
}
