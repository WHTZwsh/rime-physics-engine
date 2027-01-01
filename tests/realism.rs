use rime::{Body, BodyKind, MaterialPreset, Quat, Vec3, World};

fn body(w: &World, id: u32) -> &Body {
    &w.bodies[w.body_index(id).unwrap()]
}

fn body_mut(w: &mut World, id: u32) -> &mut Body {
    let i = w.body_index(id).unwrap();
    &mut w.bodies[i]
}

fn step_n(w: &mut World, n: usize, dt: f32) {
    for _ in 0..n {
        w.step(dt);
    }
}

#[test]
fn magnus_effect_curves_a_spinning_ball() {
    let mut plain = World::new();
    let mut magnus = World::new();
    for (enable, w) in [(false, &mut plain), (true, &mut magnus)] {
        w.gravity = Vec3::ZERO;
        w.sleep_enabled = false;
        w.set_magnus_enabled(enable);
        w.set_magnus_coefficient(0.5);
        let ball = w.add_sphere(0.034, 362.0, Vec3::ZERO, BodyKind::Dynamic);
        assert!(w.set_body_material(ball, MaterialPreset::TennisBall));
        body_mut(w, ball).set_velocity(Vec3::new(20.0, 0.0, 0.0));
        body_mut(w, ball).set_angular_velocity(Vec3::new(0.0, 0.0, -60.0));
    }
    step_n(&mut plain, 60, 1.0 / 120.0);
    step_n(&mut magnus, 60, 1.0 / 120.0);
    assert!(body(&plain, 1).pos.y.abs() < 1e-5, "no-magnus y={}", body(&plain, 1).pos.y);
    assert!(body(&magnus, 1).pos.y < -0.02, "magnus should curve downward, y={}", body(&magnus, 1).pos.y);
    assert!(body(&magnus, 1).vel.y < -0.2, "magnus vy={}", body(&magnus, 1).vel.y);
}

#[test]
fn wind_and_spin_viscosity_affect_motion() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    w.set_wind(Vec3::new(8.0, 0.0, 0.0));
    let ball = w.add_sphere(0.1, 500.0, Vec3::ZERO, BodyKind::Dynamic);
    assert!(w.set_body_material(ball, MaterialPreset::Rubber));
    body_mut(&mut w, ball).set_angular_velocity(Vec3::new(0.0, 0.0, 40.0));
    let w0 = body(&w, ball).ang_vel.z;
    step_n(&mut w, 60, 1.0 / 120.0);
    assert!(body(&w, ball).vel.x > 0.01, "wind should push ball");
    assert!(body(&w, ball).ang_vel.z < w0, "viscous spin damping");
}

#[test]
fn exponential_atmosphere_thins_drag_at_altitude() {
    let mut low = World::new();
    let mut high = World::new();
    for (w, y) in [(&mut low, 0.0f32), (&mut high, 10000.0f32)] {
        w.gravity = Vec3::ZERO;
        w.sleep_enabled = false;
        w.set_atmosphere_enabled(true);
        let id = w.add_sphere(0.2, 500.0, Vec3::new(0.0, y, 0.0), BodyKind::Dynamic);
        assert!(w.set_body_material(id, MaterialPreset::Steel));
        body_mut(w, id).set_velocity(Vec3::new(40.0, 0.0, 0.0));
    }
    step_n(&mut low, 120, 1.0 / 120.0);
    step_n(&mut high, 120, 1.0 / 120.0);
    let v_low = body(&low, 1).vel.x;
    let v_high = body(&high, 1).vel.x;
    assert!(v_high > v_low, "upper atmosphere should have less drag: high={v_high} low={v_low}");
}

#[test]
fn fluid_flow_viscosity_and_added_mass() {
    let mut plain = World::new();
    let mut rich = World::new();
    for w in [&mut plain, &mut rich] {
        w.sleep_enabled = false;
        w.set_fluid(1000.0, 1.0);
        let id = w.add_sphere(0.2, 500.0, Vec3::new(0.0, 0.9, 0.0), BodyKind::Dynamic);
        assert!(w.set_body_material(id, MaterialPreset::Steel));
    }
    rich.set_fluid_flow(Vec3::new(2.0, 0.0, 0.0));
    rich.set_fluid_viscosity(1.002e-3);
    rich.set_added_mass_enabled(true);
    step_n(&mut plain, 30, 1.0 / 120.0);
    step_n(&mut rich, 30, 1.0 / 120.0);
    let vx_plain = body(&plain, 1).vel.x;
    let vx_rich = body(&rich, 1).vel.x;
    assert!(vx_rich > vx_plain + 0.01, "fluid flow should drag sphere: {vx_rich} vs {vx_plain}");
    assert!(body(&plain, 1).vel.y < 0.0);
}

#[test]
fn plastic_restitution_threshold_and_velocity_decay() {
    let mut soft = World::new();
    soft.sleep_enabled = false;
    soft.add_box(Vec3::new(4.0, 0.2, 4.0), 1000.0, Vec3::new(0.0, -0.2, 0.0), Quat::IDENTITY, BodyKind::Static);
    let ball = soft.add_sphere(0.1, 1000.0, Vec3::new(0.0, 0.35, 0.0), BodyKind::Dynamic);
    body_mut(&mut soft, ball).restitution = 0.9;
    body_mut(&mut soft, ball).restitution_threshold = 3.0;
    body_mut(&mut soft, ball).restitution_decay = 0.1;
    let mut max_y = 0.0f32;
    for _ in 0..240 {
        soft.step(1.0 / 120.0);
        max_y = max_y.max(body(&soft, ball).pos.y);
    }
    assert!(max_y < 0.8, "low-speed impact below threshold should not bounce: max_y={max_y}");

    let mut plain = World::new();
    let mut decay = World::new();
    for w in [&mut plain, &mut decay] {
        w.sleep_enabled = false;
        w.add_box(Vec3::new(4.0, 0.2, 4.0), 1000.0, Vec3::new(0.0, -0.2, 0.0), Quat::IDENTITY, BodyKind::Static);
        let id = w.add_sphere(0.1, 1000.0, Vec3::new(0.0, 3.0, 0.0), BodyKind::Dynamic);
        body_mut(w, id).restitution = 0.9;
        body_mut(w, id).set_velocity(Vec3::new(0.0, -12.0, 0.0));
    }
    body_mut(&mut decay, 2).restitution_decay = 0.2;
    let mut apex_plain = 0.0f32;
    let mut apex_decay = 0.0f32;
    for _ in 0..120 {
        plain.step(1.0 / 120.0);
        decay.step(1.0 / 120.0);
        apex_plain = apex_plain.max(body(&plain, 2).pos.y);
        apex_decay = apex_decay.max(body(&decay, 2).pos.y);
    }
    assert!(apex_decay < apex_plain, "restitution decay should reduce bounce: {apex_decay} vs {apex_plain}");
}

#[test]
fn stribeck_friction_increases_low_speed_resistance() {
    fn slide(stribeck: f32) -> f32 {
        let mut w = World::new();
        w.sleep_enabled = false;
        w.add_box(Vec3::new(10.0, 0.2, 10.0), 1000.0, Vec3::new(0.0, -0.2, 0.0), Quat::IDENTITY, BodyKind::Static);
        let id = w.add_box(Vec3::new(0.2, 0.2, 0.2), 1000.0, Vec3::new(0.0, 0.2, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
        body_mut(&mut w, id).friction = 0.20;
        body_mut(&mut w, id).static_friction = 0.80;
        body_mut(&mut w, id).stribeck_velocity = stribeck;
        body_mut(&mut w, id).set_velocity(Vec3::new(0.5, 0.0, 0.0));
        step_n(&mut w, 60, 1.0 / 120.0);
        body(&w, id).pos.x
    }
    let with_s = slide(0.4);
    let without_s = slide(0.0);
    assert!(with_s < without_s, "Stribeck should resist low-speed slide: {with_s} vs {without_s}");
}

#[test]
fn spring_joint_oscillates_damps_and_breaks() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    let anchor = w.add_sphere(0.05, 1000.0, Vec3::new(-1.0, 0.0, 0.0), BodyKind::Static);
    let bob = w.add_sphere(0.1, 1.0, Vec3::ZERO, BodyKind::Dynamic);
    let h = w.add_spring_joint(anchor, bob, Vec3::ZERO, Vec3::ZERO, 0.5, 20.0, 0.4, 0.0, 0.0);
    assert!(h != 0);
    assert_eq!(w.spring_count(), 1);
    let mut min_f = 0.0f32;
    let mut max_f = 0.0f32;
    for _ in 0..240 {
        w.step(1.0 / 120.0);
        if let Some(info) = w.spring_info(0) {
            min_f = min_f.min(info.force);
            max_f = max_f.max(info.force);
        }
    }
    assert!(min_f < -1.0 && max_f > 1.0, "spring should pull and push: [{min_f}, {max_f}]");
    assert!(w.spring_info(0).unwrap().force.abs() < 1.0, "damping should settle oscillation");

    let mut w2 = World::new();
    w2.gravity = Vec3::ZERO;
    w2.sleep_enabled = false;
    let a = w2.add_sphere(0.05, 1000.0, Vec3::new(-1.0, 0.0, 0.0), BodyKind::Static);
    let b = w2.add_sphere(0.1, 1.0, Vec3::ZERO, BodyKind::Dynamic);
    w2.add_spring_joint(a, b, Vec3::ZERO, Vec3::ZERO, 0.5, 10.0, 0.0, 0.0, 1.0);
    body_mut(&mut w2, b).set_velocity(Vec3::new(10.0, 0.0, 0.0));
    step_n(&mut w2, 60, 1.0 / 120.0);
    assert_eq!(w2.spring_count(), 0, "spring should break beyond break_distance");
}

#[test]
fn material_presets_set_physical_properties() {
    let mut w = World::new();
    let id = w.add_sphere(0.034, 1000.0, Vec3::ZERO, BodyKind::Dynamic);
    assert!(w.set_body_material(id, MaterialPreset::TennisBall));
    let b = body(&w, id);
    assert!((b.mass - 362.0 * (4.0 / 3.0) * std::f32::consts::PI * 0.034_f32.powi(3)).abs() < 1e-3);
    assert_eq!(b.material, MaterialPreset::TennisBall);
    assert!(b.restitution > 0.7);
    assert!(b.magnus_factor > 0.5);
    assert!(b.drag_area > 0.0);
    assert!(b.static_friction > b.friction);
    assert!(b.stribeck_velocity > 0.0);
}

#[test]
fn rotating_frame_produces_coriolis_deflection() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    w.set_frame_omega(Vec3::new(0.0, 0.0, 2.0));
    let id = w.add_sphere(0.05, 1.0, Vec3::ZERO, BodyKind::Dynamic);
    body_mut(&mut w, id).set_velocity(Vec3::new(1.0, 0.0, 0.0));
    step_n(&mut w, 60, 1.0 / 120.0);
    let p = body(&w, id).pos;
    assert!(p.y < -0.1, "Coriolis should deflect southward, y={}", p.y);
    assert!(p.x > 0.15, "centrifugal should push outward, x={}", p.x);
}

#[test]
fn fixed_substeps_stabilize_stiff_springs() {
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    w.set_fixed_substeps(8);
    let a = w.add_sphere(0.05, 1000.0, Vec3::new(-1.0, 0.0, 0.0), BodyKind::Static);
    // 半径 0.1 m 密度 238.7 kg/m³ → 质量约 1 kg
    let b = w.add_sphere(0.1, 238.7, Vec3::ZERO, BodyKind::Dynamic);
    w.add_spring_joint(a, b, Vec3::ZERO, Vec3::ZERO, 0.5, 800.0, 8.0, 200.0, 0.0);
    step_n(&mut w, 240, 1.0 / 120.0);
    let p = body(&w, b).pos;
    assert!(p.x.is_finite() && p.y.is_finite() && p.z.is_finite(), "stiff spring went NaN");
    assert!((p.x - (-0.5)).abs() < 0.05, "stiff spring did not settle near rest length: x={}", p.x);
}
