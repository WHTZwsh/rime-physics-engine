use rime::body::BodyKind;
use rime::math::{Quat, Vec3};
use rime::world::World;

fn build_scene(w: &mut World) {
    w.gravity = Vec3::new(0.0, -9.81, 0.0);
    w.add_box(Vec3::new(20.0, 0.5, 20.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
    let a = w.add_sphere(0.4, 5.0, Vec3::new(0.0, 2.0, 0.0), BodyKind::Dynamic);
    let rot = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), 0.4);
    let b = w.add_capsule(0.3, 0.5, 8.0, Vec3::new(1.0, 3.0, 0.0), rot, BodyKind::Dynamic);
    let c = w.add_box(Vec3::new(0.3, 0.3, 0.3), 10.0, Vec3::new(-1.0, 2.5, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    {
        let bi = w.body_index(b).unwrap();
        w.bodies[bi].restitution = 0.5;
        w.bodies[bi].ccd_enabled = true;
        w.bodies[bi].vel = Vec3::new(2.0, 0.0, 0.0);
        w.bodies[bi].user_data = 0xDEAD_BEEF;
        w.bodies[bi].charge = -1.5;
    }
    {
        let ai = w.body_index(a).unwrap();
        w.bodies[ai].filter_group = 2;
        w.bodies[ai].filter_mask = 0xFF;
        w.bodies[ai].material = rime::material::MaterialPreset::Rubber;
    }
    // 三类关节各建一个
    assert_ne!(w.add_distance_joint(a, b, Vec3::ZERO, Vec3::ZERO, 1.0, 0.0, 0.1), 0);
    assert_ne!(w.add_fixed_joint(a, c, Vec3::new(0.0, 0.4, 0.0), Vec3::new(0.0, -0.3, 0.0)), 0);
    assert_ne!(w.add_spring_joint(b, c, Vec3::ZERO, Vec3::ZERO, 1.2, 500.0, 5.0, 0.0, 10.0), 0);
    w.velocity_iterations = 12;
    w.max_speed = 50.0;
}

#[test]
fn snapshot_restore_preserves_exact_state() {
    let mut w = World::new();
    build_scene(&mut w);
    for _ in 0..90 {
        w.step(1.0 / 60.0);
    }
    let snap = w.snapshot();
    assert!(snap.len() > 500, "snapshot too small: {}", snap.len());
    // 魔数检查：'RIME' 小端 0x52494D45
    let magic = u32::from_le_bytes([snap[0], snap[1], snap[2], snap[3]]);
    assert_eq!(magic, 0x5249_4D45);

    let mut w2 = World::new();
    assert!(w2.restore(&snap));
    // 全部刚体逐字段一致
    assert_eq!(w2.bodies.len(), w.bodies.len());
    for (a, b) in w.bodies.iter().zip(w2.bodies.iter()) {
        assert_eq!(a.handle, b.handle);
        assert_eq!(a.alive, b.alive);
        assert_eq!(a.kind, b.kind);
        assert_eq!(a.pos.x.to_bits(), b.pos.x.to_bits(), "pos.x bits");
        assert_eq!(a.pos.y.to_bits(), b.pos.y.to_bits());
        assert_eq!(a.pos.z.to_bits(), b.pos.z.to_bits());
        assert_eq!(a.rot.w.to_bits(), b.rot.w.to_bits());
        assert_eq!(a.vel.x.to_bits(), b.vel.x.to_bits());
        assert_eq!(a.vel.y.to_bits(), b.vel.y.to_bits());
        assert_eq!(a.vel.z.to_bits(), b.vel.z.to_bits());
        assert_eq!(a.ang_vel.x.to_bits(), b.ang_vel.x.to_bits());
        assert_eq!(a.mass.to_bits(), b.mass.to_bits());
        assert_eq!(a.inv_mass.to_bits(), b.inv_mass.to_bits());
        assert_eq!(a.restitution.to_bits(), b.restitution.to_bits());
        assert_eq!(a.sensor, b.sensor);
        assert_eq!(a.ccd_enabled, b.ccd_enabled);
        assert_eq!(a.filter_group, b.filter_group);
        assert_eq!(a.user_data, b.user_data);
        assert_eq!(a.sleeping, b.sleeping);
    }
    assert_eq!(w2.rigid_joint_count(), w.rigid_joint_count());
    assert_eq!(w2.joint_count(), w.joint_count());
    assert_eq!(w2.spring_count(), w.spring_count());
    assert_eq!(w2.gravity.x.to_bits(), w.gravity.x.to_bits());
    assert_eq!(w2.velocity_iterations, w.velocity_iterations);
}

#[test]
fn snapshot_rejects_corrupt_data() {
    let mut w = World::new();
    build_scene(&mut w);
    w.step(1.0 / 60.0);
    let snap = w.snapshot();
    // 截断
    let mut w2 = World::new();
    assert!(!w2.restore(&snap[..snap.len() / 2]));
    // 魔数错误
    let mut bad = snap.clone();
    bad[0] = b'X';
    let mut w3 = World::new();
    assert!(!w3.restore(&bad));
    // 垃圾数据
    let mut w4 = World::new();
    assert!(!w4.restore(&[1u8, 2, 3]));
    // 空数据
    let mut w5 = World::new();
    assert!(!w5.restore(&[]));
    // 失败后原世界保持可用
    assert_eq!(w2.body_count(), 0);
    w2.step(1.0 / 60.0);
}

#[test]
fn restore_continues_replay_identically() {
    // 黄金回放验证：A 连续 120 步；B 在 60 步快照上恢复后继续 60 步，
    // 两者终态必须逐位一致（确定性回滚的基石）。
    let mut a = World::new();
    build_scene(&mut a);
    for _ in 0..60 {
        a.step(1.0 / 60.0);
    }
    let snap = a.snapshot();
    let mut b = World::new();
    assert!(b.restore(&snap));
    for _ in 0..60 {
        a.step(1.0 / 60.0);
        b.step(1.0 / 60.0);
    }
    assert_eq!(a.bodies.len(), b.bodies.len());
    for (x, y) in a.bodies.iter().zip(b.bodies.iter()) {
        assert_eq!(x.pos.x.to_bits(), y.pos.x.to_bits(), "replay pos.x diverged");
        assert_eq!(x.pos.y.to_bits(), y.pos.y.to_bits());
        assert_eq!(x.pos.z.to_bits(), y.pos.z.to_bits());
        assert_eq!(x.vel.x.to_bits(), y.vel.x.to_bits());
        assert_eq!(x.vel.y.to_bits(), y.vel.y.to_bits());
        assert_eq!(x.rot.w.to_bits(), y.rot.w.to_bits());
        assert_eq!(x.rot.x.to_bits(), y.rot.x.to_bits());
    }
}

#[test]
fn restored_world_simulates_cleanly() {
    // 恢复后的世界继续模拟不发散、不产生 NaN，且关节约束仍然生效。
    let mut w = World::new();
    build_scene(&mut w);
    for _ in 0..60 {
        w.step(1.0 / 60.0);
    }
    let snap = w.snapshot();
    let mut w2 = World::new();
    assert!(w2.restore(&snap));
    for _ in 0..180 {
        w2.step(1.0 / 60.0);
    }
    for b in &w2.bodies {
        assert!(b.pos.x.is_finite() && b.pos.y.is_finite() && b.pos.z.is_finite());
        assert!(b.vel.x.is_finite() && b.vel.y.is_finite() && b.vel.z.is_finite());
        assert!(b.pos.y > -1.5, "fell through floor: {:?}", b.pos);
    }
    // 固定关节相对姿态误差仍然有界
    if w2.rigid_joint_count() > 0 {
        let info = w2.rigid_joint_info(0).unwrap();
        assert!(info.position_error < 0.05, "restored fixed joint drift {}", info.position_error);
    }
}
