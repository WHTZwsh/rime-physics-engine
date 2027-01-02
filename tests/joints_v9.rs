use rime::body::BodyKind;
use rime::joint::RigidKind;
use rime::math::{Quat, Vec3};
use rime::world::World;

fn floor(w: &mut World) {
    w.add_box(Vec3::new(50.0, 0.5, 50.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
}

#[test]
fn ball_socket_keeps_anchors_aligned_under_gravity() {
    // 两个球用球窝关节相连，上方球悬空拉动下方球，锚点误差应保持很小。
    let mut w = World::new();
    floor(&mut w);
    let a = w.add_sphere(0.4, 8.0, Vec3::new(0.0, 3.0, 0.0), BodyKind::Dynamic);
    let b = w.add_sphere(0.3, 8.0, Vec3::new(1.0, 3.0, 0.0), BodyKind::Dynamic);
    // 锚点在两球接触点附近：a 局部 (0.7,0,0)，b 局部 (-0.3,0,0)
    let j = w.add_ball_socket_joint(a, b, Vec3::new(0.7, 0.0, 0.0), Vec3::new(-0.3, 0.0, 0.0));
    assert_ne!(j, 0);
    for _ in 0..120 {
        w.step(1.0 / 60.0);
    }
    let info = w.rigid_joint_info(0).unwrap();
    assert_eq!(info.kind, RigidKind::BallSocket as u32);
    assert_eq!(info.body_a, a);
    assert_eq!(info.body_b, b);
    assert!(
        info.position_error < 0.01,
        "ball socket drift {}",
        info.position_error
    );
    for body in [a, b] {
        let i = w.body_index(body).unwrap();
        assert!(w.bodies[i].pos.y > -1.0, "fell through floor");
        assert!(w.bodies[i].vel.len().is_finite());
    }
}

#[test]
fn fixed_joint_locks_relative_pose() {
    // 两盒刚性固定成一体，落到地面后相对旋转与锚点距离都应保持。
    let rot_b = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), 0.6);
    let mut w = World::new();
    floor(&mut w);
    let a = w.add_box(Vec3::new(0.3, 0.3, 0.3), 10.0, Vec3::new(0.0, 2.5, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let b = w.add_box(Vec3::new(0.25, 0.25, 0.25), 10.0, Vec3::new(1.0, 2.5, 0.0), rot_b, BodyKind::Dynamic);
    let j = w.add_fixed_joint(a, b, Vec3::new(0.4, 0.0, 0.0), Vec3::new(-0.6, 0.0, 0.0));
    assert_ne!(j, 0);
    // 初始相对旋转
    let ia = w.body_index(a).unwrap();
    let ib = w.body_index(b).unwrap();
    let rel0 = w.bodies[ia].rot.conjugate().mul(w.bodies[ib].rot);
    for _ in 0..240 {
        w.step(1.0 / 60.0);
    }
    let info = w.rigid_joint_info(0).unwrap();
    assert_eq!(info.kind, RigidKind::Fixed as u32);
    assert!(info.position_error < 0.02, "fixed anchor drift {}", info.position_error);
    assert!(info.rotation_error < 0.05, "fixed rotation drift {}", info.rotation_error);
    let ia = w.body_index(a).unwrap();
    let ib = w.body_index(b).unwrap();
    let rel = w.bodies[ia].rot.conjugate().mul(w.bodies[ib].rot);
    let err = rel0.conjugate().mul(rel).to_axis_angle().1;
    assert!(err < 0.06, "relative pose drift {}", err);
}

#[test]
fn fixed_joint_resists_external_torque() {
    // 固定体被外力扭转后仍应回到锁定姿态（Baumgarte 修正）。
    let mut w = World::new();
    floor(&mut w);
    let a = w.add_box(Vec3::new(0.3, 0.3, 0.3), 10.0, Vec3::new(0.0, 3.0, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let b = w.add_box(Vec3::new(0.25, 0.25, 0.25), 10.0, Vec3::new(0.8, 3.0, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    w.add_fixed_joint(a, b, Vec3::new(0.3, 0.0, 0.0), Vec3::new(-0.55, 0.0, 0.0));
    // 对 b 施加角速度扰动
    let ib = w.body_index(b).unwrap();
    w.bodies[ib].ang_vel = Vec3::new(0.0, 6.0, 0.0);
    for _ in 0..180 {
        w.step(1.0 / 60.0);
    }
    let info = w.rigid_joint_info(0).unwrap();
    assert!(info.rotation_error < 0.08, "rotation recovered to {}", info.rotation_error);
    assert!(info.position_error < 0.02, "anchor recovered to {}", info.position_error);
}

#[test]
fn ball_socket_chain_swings() {
    // 三节球链：重力下摆动，锚点误差有界且系统不发散。
    let mut w = World::new();
    floor(&mut w);
    let anchor = w.add_box(Vec3::new(2.0, 0.2, 2.0), 0.0, Vec3::new(0.0, 5.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let mut prev = anchor;
    let mut ids = Vec::new();
    for k in 0..3 {
        let id = w.add_sphere(0.2, 5.0, Vec3::new(0.0, 4.5 - k as f32 * 0.8, 0.0), BodyKind::Dynamic);
        let la = Vec3::new(0.0, 0.5, 0.0);
        let lb = Vec3::new(0.0, -0.2, 0.0);
        assert_ne!(w.add_ball_socket_joint(prev, id, la, lb), 0);
        ids.push(id);
        prev = id;
    }
    for _ in 0..300 {
        w.step(1.0 / 60.0);
    }
    for i in 0..w.rigid_joint_count() {
        let info = w.rigid_joint_info(i).unwrap();
        assert!(info.position_error < 0.02, "chain link {} drift {}", i, info.position_error);
    }
    for id in ids {
        let bi = w.body_index(id).unwrap();
        let b = &w.bodies[bi];
        assert!(b.vel.len() < 4.0, "chain body speed {}", b.vel.len());
        assert!(b.pos.x.is_finite() && b.pos.y.is_finite() && b.pos.z.is_finite());
    }
}

#[test]
fn fixed_capsule_with_counterweight_lands_stably() {
    // 胶囊 + 固定配重（Java 冒烟同款场景）：落地翻滚后相对位姿保持。
    let rot_b = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), 0.3);
    let mut w = World::new();
    floor(&mut w);
    let a = w.add_capsule(0.3, 0.4, 8.0, Vec3::new(0.0, 2.0, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let b = w.add_box(Vec3::new(0.2, 0.2, 0.2), 8.0, Vec3::new(0.0, 2.9, 0.0), rot_b, BodyKind::Dynamic);
    w.add_fixed_joint(a, b, Vec3::new(0.0, 0.5, 0.0), Vec3::new(0.0, -0.5, 0.0));
    for _ in 0..120 {
        w.step(1.0 / 60.0);
    }
    let info = w.rigid_joint_info(0).unwrap();
    assert!(info.position_error < 0.05, "capsule+weight anchor drift {}", info.position_error);
    assert!(info.rotation_error < 0.10, "capsule+weight rot drift {}", info.rotation_error);
}

#[test]
fn rigid_joint_validation_and_removal() {
    let mut w = World::new();
    let a = w.add_sphere(0.4, 1.0, Vec3::ZERO, BodyKind::Dynamic);
    assert_eq!(w.add_fixed_joint(a, a, Vec3::ZERO, Vec3::ZERO), 0, "self joint rejected");
    assert_eq!(w.add_fixed_joint(a, 0x0001_0000, Vec3::ZERO, Vec3::ZERO), 0, "missing body rejected");
    assert_eq!(w.add_ball_socket_joint(a, 0x0001_0000, Vec3::new(f32::NAN, 0.0, 0.0), Vec3::ZERO), 0);
    let b = w.add_sphere(0.4, 1.0, Vec3::new(1.0, 0.0, 0.0), BodyKind::Dynamic);
    let j = w.add_ball_socket_joint(a, b, Vec3::ZERO, Vec3::ZERO);
    assert_eq!(w.rigid_joint_count(), 1);
    assert!(w.remove_rigid_joint(j));
    assert!(!w.remove_rigid_joint(j));
    assert_eq!(w.rigid_joint_count(), 0);
    // 移除刚体会使相关关节失效
    let j2 = w.add_fixed_joint(a, b, Vec3::ZERO, Vec3::ZERO);
    assert!(w.remove_body(b));
    assert_eq!(w.rigid_joint_count(), 0);
    assert!(w.rigid_joint_info(0).is_none());
    let _ = j2;
}
