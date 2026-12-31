use rime::{BodyKind, Vec3, World};

fn unit_sphere(w: &mut World, radius: f32, mass: f32, pos: Vec3) -> u32 {
    let vol = 4.0 / 3.0 * core::f32::consts::PI * radius * radius * radius;
    let id = w.add_sphere(radius, mass / vol, pos, BodyKind::Dynamic);
    let i = w.body_index(id).unwrap();
    w.bodies[i].linear_damping = 0.0;
    w.bodies[i].angular_damping = 0.0;
    id
}

#[test]
fn newtonian_gravity_matches_inverse_square_law() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    w.set_newtonian_gravity_enabled(true);
    let a = unit_sphere(&mut w, 1.0, 1.0e12, Vec3::new(-5.0, 0.0, 0.0));
    let b = unit_sphere(&mut w, 1.0, 1.0e12, Vec3::new(5.0, 0.0, 0.0));
    let dt = 1.0 / 120.0;
    w.step(dt);
    let ai = w.body_index(a).unwrap();
    let bi = w.body_index(b).unwrap();
    let expect = 6.67430e-11 * 1.0e12 / 100.0 * dt;
    assert!((w.bodies[ai].vel.x - expect).abs() < 1e-5, "va={}", w.bodies[ai].vel.x);
    assert!((w.bodies[bi].vel.x + expect).abs() < 1e-5, "vb={}", w.bodies[bi].vel.x);
    assert!((w.bodies[ai].vel.x + w.bodies[bi].vel.x).abs() < 1e-6, "momentum not conserved");
    assert!(w.bodies[ai].vel.y.abs() < 1e-7 && w.bodies[ai].vel.z.abs() < 1e-7);
}

#[test]
fn newtonian_gravity_obeys_newtons_third_law() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    w.set_newtonian_gravity_enabled(true);
    let a = unit_sphere(&mut w, 1.0, 1.0e12, Vec3::new(-5.0, 0.0, 0.0));
    let b = unit_sphere(&mut w, 1.0, 3.0e12, Vec3::new(5.0, 0.0, 0.0));
    let dt = 1.0 / 120.0;
    w.step(dt);
    let ai = w.body_index(a).unwrap();
    let bi = w.body_index(b).unwrap();
    let p = w.bodies[ai].mass * w.bodies[ai].vel.x + w.bodies[bi].mass * w.bodies[bi].vel.x;
    assert!(p.abs() < 1e-2, "total momentum={}", p);
    assert!((w.bodies[bi].vel.x * 3.0 + w.bodies[ai].vel.x).abs() < 1e-5);
}

#[test]
fn coulomb_law_repels_and_attracts() {
    let dt = 1.0 / 120.0;
    let expect = 8.9875517923e9 * 1.0e-12 * dt;
    let mut rep = World::new();
    rep.gravity = Vec3::ZERO;
    rep.sleep_enabled = false;
    rep.set_electromagnetic_enabled(true);
    let a = unit_sphere(&mut rep, 0.1, 1.0, Vec3::new(-0.5, 0.0, 0.0));
    let b = unit_sphere(&mut rep, 0.1, 1.0, Vec3::new(0.5, 0.0, 0.0));
    for id in [a, b] {
        let i = rep.body_index(id).unwrap();
        rep.bodies[i].charge = 1.0e-6;
    }
    rep.step(dt);
    let ai = rep.body_index(a).unwrap();
    let bi = rep.body_index(b).unwrap();
    assert!((rep.bodies[ai].vel.x + expect).abs() < 1e-5, "va={}", rep.bodies[ai].vel.x);
    assert!((rep.bodies[bi].vel.x - expect).abs() < 1e-5, "vb={}", rep.bodies[bi].vel.x);
    assert!((rep.bodies[ai].vel.x + rep.bodies[bi].vel.x).abs() < 1e-6);

    let mut att = World::new();
    att.gravity = Vec3::ZERO;
    att.sleep_enabled = false;
    att.set_electromagnetic_enabled(true);
    let c = unit_sphere(&mut att, 0.1, 1.0, Vec3::new(-0.5, 0.0, 0.0));
    let d = unit_sphere(&mut att, 0.1, 1.0, Vec3::new(0.5, 0.0, 0.0));
    let cidx = att.body_index(c).unwrap();
    let didx = att.body_index(d).unwrap();
    att.bodies[cidx].charge = 1.0e-6;
    att.bodies[didx].charge = -1.0e-6;
    att.step(dt);
    let ci = att.body_index(c).unwrap();
    let di = att.body_index(d).unwrap();
    assert!((att.bodies[ci].vel.x - expect).abs() < 1e-5, "vc={}", att.bodies[ci].vel.x);
    assert!((att.bodies[di].vel.x + expect).abs() < 1e-5, "vd={}", att.bodies[di].vel.x);
}

#[test]
fn lorentz_force_is_q_v_cross_b() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    w.set_electromagnetic_enabled(true);
    w.set_magnetic_field(Vec3::new(0.0, 0.0, 1.0));
    let a = unit_sphere(&mut w, 0.5, 1.0, Vec3::ZERO);
    let ai = w.body_index(a).unwrap();
    w.bodies[ai].charge = 1.0;
    w.bodies[ai].set_velocity(Vec3::new(1.0, 0.0, 0.0));
    let dt = 1.0 / 120.0;
    w.step(dt);
    let b = &w.bodies[ai];
    assert!((b.vel.x - 1.0).abs() < 1e-5, "vx={}", b.vel.x);
    assert!((b.vel.y + dt).abs() < 1e-5, "vy={}", b.vel.y);
    assert!(b.vel.z.abs() < 1e-6, "vz={}", b.vel.z);
}

#[test]
fn quadratic_drag_matches_newton_drag_force() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    w.set_air_density(1.225);
    let a = unit_sphere(&mut w, 0.5, 1.0, Vec3::ZERO);
    let ai = w.body_index(a).unwrap();
    let area = core::f32::consts::PI * 0.5 * 0.5;
    w.bodies[ai].drag_coefficient = 0.47;
    w.bodies[ai].drag_area = area;
    w.bodies[ai].set_velocity(Vec3::new(10.0, 0.0, 0.0));
    let dt = 1.0 / 120.0;
    let drag = 0.5 * 1.225 * 0.47 * area * 100.0;
    w.step(dt);
    assert!((w.bodies[ai].vel.x - (10.0 - drag * dt)).abs() < 1e-4, "vx={}", w.bodies[ai].vel.x);
}

#[test]
fn archimedes_buoyancy_uses_submerged_volume() {
    let mut w = World::new();
    w.sleep_enabled = false;
    w.set_fluid(1000.0, 0.0);
    let heavy = unit_sphere(&mut w, 0.5, 1000.0 * 4.0 / 3.0 * core::f32::consts::PI * 0.125, Vec3::new(0.0, -1.0, 0.0));
    let light = unit_sphere(&mut w, 0.5, 500.0 * 4.0 / 3.0 * core::f32::consts::PI * 0.125, Vec3::new(10.0, -1.0, 0.0));
    let half = unit_sphere(&mut w, 0.5, 1000.0 * 4.0 / 3.0 * core::f32::consts::PI * 0.125, Vec3::new(20.0, 0.0, 0.0));
    let dt = 1.0 / 120.0;
    w.step(dt);
    let vi = w.body_index(heavy).unwrap();
    let li = w.body_index(light).unwrap();
    let hi = w.body_index(half).unwrap();
    assert!(w.bodies[vi].vel.y.abs() < 1e-4, "neutral buoyancy vy={}", w.bodies[vi].vel.y);
    assert!((w.bodies[li].vel.y - 9.81 * dt).abs() < 1e-4, "light vy={}", w.bodies[li].vel.y);
    assert!((w.bodies[hi].vel.y + 4.905 * dt).abs() < 1e-4, "half vy={}", w.bodies[hi].vel.y);
}
