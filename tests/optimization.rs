//! 0.8.0 回归：移动实体动作优化 + 5 个新增物理定律
//! 欧拉刚体旋转方程、伯努利原理、理想气体状态方程、牛顿冷却定律、斯特藩-玻尔兹曼定律。

use rime::math::{Mat3, Vec3};
use rime::optimizer;
use rime::thermal;
use rime::{Body, BodyKind, Quat, World};

fn body(w: &World, id: u32) -> &Body {
    let i = w.body_index(id).unwrap();
    &w.bodies[i]
}

fn body_mut(w: &mut World, id: u32) -> &mut Body {
    let i = w.body_index(id).unwrap();
    &mut w.bodies[i]
}

fn free_body(w: &mut World) -> u32 {
    w.set_sleep_enabled(false);
    w.gravity = Vec3::ZERO;
    let id = w.add_sphere(1.0, 1000.0, Vec3::ZERO, BodyKind::Dynamic);
    let b = body_mut(w, id);
    b.linear_damping = 0.0;
    b.angular_damping = 0.0;
    b.drag_coefficient = 0.0;
    b.drag_area = 0.0;
    id
}

fn angular_momentum(w: &World, id: u32) -> Vec3 {
    let b = body(w, id);
    let inv = b.inv_inertia_local;
    let diag = Vec3::new(1.0 / inv.x, 1.0 / inv.y, 1.0 / inv.z);
    Mat3::from_rot_diag(&b.rot.to_mat3(), diag).mul_vec(b.ang_vel)
}

#[test]
fn euler_equation_conserves_angular_momentum_and_precesses() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.set_sleep_enabled(false);
    w.set_air_viscosity(0.0);
    w.set_air_density(0.0);
    let id = w.add_box(Vec3::new(0.6, 0.2, 0.05), 1000.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic);
    body_mut(&mut w, id).angular_damping = 0.0;
    body_mut(&mut w, id).linear_damping = 0.0;
    body_mut(&mut w, id).set_angular_velocity(Vec3::new(1.0, 2.0, 3.0));
    let l0 = angular_momentum(&w, id);
    let l0_norm = l0.len();

    let mut w_plain = World::new();
    w_plain.gravity = Vec3::ZERO;
    w_plain.set_sleep_enabled(false);
    w_plain.set_air_viscosity(0.0);
    w_plain.set_air_density(0.0);
    let id_p = w_plain.add_box(Vec3::new(0.6, 0.2, 0.05), 1000.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic);
    body_mut(&mut w_plain, id_p).angular_damping = 0.0;
    body_mut(&mut w_plain, id_p).set_angular_velocity(Vec3::new(1.0, 2.0, 3.0));

    w.set_gyroscopic_enabled(true);
    for _ in 0..120 {
        w.step(1.0 / 60.0);
        w_plain.step(1.0 / 60.0);
    }
    let l1 = angular_momentum(&w, id);
    let lp = angular_momentum(&w_plain, id_p);
    // 无外力矩时角动量向量 L 守恒（模长与方向均不变），角速度 ω 随姿态进动。
    assert!((l1.len() - l0_norm).abs() / l0_norm < 0.002, "L magnitude should be conserved: {} vs {}", l1.len(), l0_norm);
    assert!(l0.normalized().dot(l1.normalized()) > 0.995, "L direction should be conserved (no external torque), cos={}", l0.normalized().dot(l1.normalized()));
    assert!((body(&w, id).ang_vel - Vec3::new(1.0, 2.0, 3.0)).len() > 0.05, "omega must precess");
    // 未开启欧拉项时 ω 被错误地固定，导致 L 方向随姿态旋转漂移。
    assert!((body(&w_plain, id_p).ang_vel - Vec3::new(1.0, 2.0, 3.0)).len() < 1e-6);
    let cos_plain = lp.normalized().dot(l0.normalized());
    assert!(cos_plain < 0.99, "without Euler term L should drift in direction, cos={}", cos_plain);
}

#[test]
fn bernoulli_pressure_gradient_produces_lift() {
    let mut w = World::new();
    let id = free_body(&mut w);
    w.set_air_density(1.225);
    w.set_bernoulli_enabled(true);
    w.set_flow_gradient(0.0, 4.0, 0.0);
    let vol = body(&w, id).shape.volume();
    let mass = body(&w, id).mass;
    w.step(0.1);
    let vy = body(&w, id).vel.y;
    let expected = 0.5 * 1.225 * vol * 4.0 / mass * 0.1;
    assert!(vy > 0.0, "Bernoulli gradient should lift the body");
    assert!((vy - expected).abs() < expected * 0.05, "vy={} expected={}", vy, expected);

    let mut w2 = World::new();
    let id2 = free_body(&mut w2);
    w2.set_air_density(1.225);
    w2.set_bernoulli_enabled(true);
    w2.set_flow_gradient(0.0, 8.0, 0.0);
    w2.step(0.1);
    assert!((body(&w2, id2).vel.y - vy * 2.0).abs() < expected * 0.1);
}

#[test]
fn ideal_gas_temperature_scales_air_density_and_drag() {
    let mut cold = World::new();
    let mut hot = World::new();
    let id_c = free_body(&mut cold);
    let id_h = free_body(&mut hot);
    for (w, id) in [(&mut cold, id_c), (&mut hot, id_h)] {
        let b = body_mut(w, id);
        b.drag_coefficient = 0.5;
        b.drag_area = std::f32::consts::PI;
        b.set_velocity(Vec3::new(20.0, 0.0, 0.0));
        w.set_air_density(1.225);
    }
    cold.set_gas_temperature(288.15);
    hot.set_gas_temperature(576.30);
    cold.step(0.02);
    hot.step(0.02);
    let dv_cold = 20.0 - body(&cold, id_c).vel.x;
    let dv_hot = 20.0 - body(&hot, id_h).vel.x;
    assert!(dv_cold > dv_hot && dv_hot > 0.0, "hot air is thinner -> less drag");
    assert!((dv_cold / dv_hot - 2.0).abs() < 0.05, "density ratio should equal T_hot/T_cold, got {}", dv_cold / dv_hot);
    assert!((thermal::ideal_gas_density(1.225, 576.30) - 1.225 * 0.5).abs() < 1e-5);
}

#[test]
fn newton_cooling_follows_exponential_decay() {
    let mut w = World::new();
    let id = free_body(&mut w);
    let b = body_mut(&mut w, id);
    b.temperature = 500.0;
    b.heat_capacity = 1000.0;
    b.heat_transfer = 25.0;
    w.set_thermal_enabled(true);
    w.set_ambient_temperature(300.0);
    let area = thermal::surface_area(body(&w, id).shape);
    let mass = body(&w, id).mass;
    let rate = 25.0 * area / (mass * 1000.0);
    w.step(0.5);
    let t1 = body(&w, id).temperature;
    let exact = 300.0 + 200.0 * (-rate * 0.5).exp();
    assert!((t1 - exact).abs() < 0.05, "t1={} exact={}", t1, exact);
    w.step(0.5);
    let t2 = body(&w, id).temperature;
    assert!(t2 < t1 && t2 > 300.0);
    assert!((t2 - (300.0 + 200.0 * (-rate).exp())).abs() < 0.1);
}

#[test]
fn stefan_boltzmann_radiation_follows_t4_law() {
    let mut w = World::new();
    let id = free_body(&mut w);
    let b = body_mut(&mut w, id);
    b.temperature = 1000.0;
    b.heat_capacity = 1000.0;
    b.emissivity = 0.9;
    w.set_radiation_enabled(true);
    w.set_ambient_temperature(300.0);
    let p1 = thermal::radiated_power(body(&w, id), 300.0);
    let expected = 0.9 * thermal::STEFAN_BOLTZMANN * thermal::surface_area(body(&w, id).shape)
        * (1000.0f32.powi(4) - 300.0f32.powi(4));
    assert!((p1 - expected).abs() < expected * 1e-4);
    w.step(0.05);
    let t1 = body(&w, id).temperature;
    assert!(t1 < 1000.0);

    let mut w2 = World::new();
    let id2 = free_body(&mut w2);
    let b2 = body_mut(&mut w2, id2);
    b2.temperature = 600.0;
    b2.heat_capacity = 1000.0;
    b2.emissivity = 0.9;
    w2.set_radiation_enabled(true);
    w2.set_ambient_temperature(300.0);
    let p2 = thermal::radiated_power(body(&w2, id2), 300.0);
    assert!(p1 / p2 > 4.0, "T4 law: power ratio should be > 4, got {}", p1 / p2);
    w2.step(0.05);
    assert!(1000.0 - t1 > 600.0 - body(&w2, id2).temperature);
}

#[test]
fn motion_optimizer_adapts_substeps_to_velocity() {
    let mut w = World::new();
    w.set_sleep_enabled(false);
    let id = w.add_sphere(0.5, 1000.0, Vec3::ZERO, BodyKind::Dynamic);
    let still = optimizer::safe_substeps(&w.bodies, 1.0 / 60.0, 1.0 / 120.0, 8, 1, true);
    body_mut(&mut w, id).set_velocity(Vec3::new(30.0, 0.0, 0.0));
    let fast = optimizer::safe_substeps(&w.bodies, 1.0 / 60.0, 1.0 / 120.0, 8, 1, true);
    let fast_off = optimizer::safe_substeps(&w.bodies, 1.0 / 60.0, 1.0 / 120.0, 8, 1, false);
    assert_eq!(still, 2);
    assert!(fast > still, "fast body needs more substeps ({} vs {})", fast, still);
    assert_eq!(fast_off, 2, "disabled optimizer should not add substeps");
}

#[test]
fn motion_optimizer_prevents_terminal_speed_overshoot() {
    let mut w = World::new();
    w.set_sleep_enabled(false);
    w.gravity = Vec3::new(0.0, -10.0, 0.0);
    w.set_air_density(0.0);
    w.set_motion_optimization_enabled(true);
    let id = w.add_sphere(0.1, 1000.0, Vec3::ZERO, BodyKind::Dynamic);
    let b = body_mut(&mut w, id);
    b.linear_damping = 5.0;
    b.angular_damping = 0.0;
    let exact = -10.0f32 / 5.0 * (1.0 - (-5.0f32 * 0.5f32).exp());
    w.step(0.5);
    let vy = body(&w, id).vel.y;
    assert!(vy <= 0.0);
    assert!((vy - exact).abs() < 0.02, "analytic viscous integral: vy={} exact={}", vy, exact);
    assert!(vy > -2.0, "terminal speed should never be overshot: {}", vy);
}

#[test]
fn motion_optimizer_keeps_fast_body_from_tunneling() {
    let mut w = World::new();
    w.set_sleep_enabled(false);
    w.gravity = Vec3::ZERO;
    w.set_motion_optimization_enabled(true);
    w.set_max_speed(200.0);
    w.add_box(Vec3::new(0.05, 2.0, 2.0), 1000.0, Vec3::new(5.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let id = w.add_sphere(0.2, 1000.0, Vec3::ZERO, BodyKind::Dynamic);
    body_mut(&mut w, id).set_velocity(Vec3::new(120.0, 0.0, 0.0));
    for _ in 0..8 {
        w.step(1.0 / 60.0);
    }
    let x = body(&w, id).pos.x;
    assert!(x < 5.0, "fast body must not tunnel through thin wall, x={}", x);
}

#[test]
fn motion_optimizer_sanitizes_nonfinite_and_speed_limit() {
    let mut w = World::new();
    w.set_sleep_enabled(false);
    w.gravity = Vec3::ZERO;
    w.set_motion_optimization_enabled(true);
    w.set_max_speed(10.0);
    let id = w.add_sphere(0.2, 1000.0, Vec3::ZERO, BodyKind::Dynamic);
    body_mut(&mut w, id).set_velocity(Vec3::new(f32::NAN, 0.0, 0.0));
    w.step(1.0 / 60.0);
    assert!(body(&w, id).vel.len().is_finite() && body(&w, id).vel.len() <= 10.001);
    body_mut(&mut w, id).set_velocity(Vec3::new(500.0, 0.0, 0.0));
    w.step(1.0 / 60.0);
    let vx = body(&w, id).vel.x;
    assert!(vx <= 10.001 && vx > 9.9, "speed cap should hold with damping, vx={}", vx);
    assert!(optimizer::kinetic_energy(body(&w, id)).is_finite());
}

#[test]
fn combined_laws_and_optimizer_remain_stable() {
    let mut w = World::new();
    w.set_sleep_enabled(false);
    w.gravity = Vec3::new(0.0, -9.81, 0.0);
    w.set_motion_optimization_enabled(true);
    w.set_max_speed(300.0);
    w.set_gyroscopic_enabled(true);
    w.set_bernoulli_enabled(true);
    w.set_flow_gradient(0.5, 2.0, 0.0);
    w.set_gas_temperature(310.0);
    w.set_air_density(1.225);
    w.set_wind(Vec3::new(2.0, 0.0, 0.0));
    w.set_thermal_enabled(true);
    w.set_radiation_enabled(true);
    let id = w.add_box(Vec3::new(0.4, 0.1, 0.05), 800.0, Vec3::new(0.0, 10.0, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let b = body_mut(&mut w, id);
    b.temperature = 800.0;
    b.heat_capacity = 900.0;
    b.heat_transfer = 15.0;
    b.emissivity = 0.85;
    b.drag_coefficient = 0.5;
    b.drag_area = 0.2;
    b.set_velocity(Vec3::new(12.0, -5.0, 3.0));
    b.set_angular_velocity(Vec3::new(2.0, 1.0, 4.0));
    for _ in 0..300 {
        w.step(1.0 / 60.0);
    }
    let b = body(&w, id);
    assert!(b.pos.x.is_finite() && b.pos.y.is_finite() && b.pos.z.is_finite());
    assert!(b.vel.len() <= 300.01);
    assert!(b.temperature >= 293.0 && b.temperature <= 800.01);
    assert!(optimizer::kinetic_energy(b).is_finite());
}
