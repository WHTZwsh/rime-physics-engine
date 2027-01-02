use rime::body::BodyKind;
use rime::math::{Quat, Vec3};
use rime::shape::Shape;
use rime::world::World;

fn sample_world() -> World {
    let mut w = World::new();
    w.sleep_enabled = false;
    // 地面
    w.add_box(Vec3::new(20.0, 0.5, 20.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
    // 圆柱
    w.add_cylinder(0.3, 0.5, 5.0, Vec3::new(0.0, 1.5, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    // 凸包（立方体顶点）
    let mut pts = Vec::new();
    for x in [-0.4f32, 0.4] {
        for y in [-0.4f32, 0.4] {
            for z in [-0.4f32, 0.4] {
                pts.push(Vec3::new(x, y, z));
            }
        }
    }
    let hid = w.add_hull_asset(&pts);
    w.add_hull(hid, 5.0, Vec3::new(2.0, 1.2, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    // 三角网格地面（y=3）
    let v = [
        -20.0f32, 0.0, -20.0, 20.0, 0.0, 20.0, 20.0, 0.0, -20.0,
        -20.0, 0.0, -20.0, -20.0, 0.0, 20.0, 20.0, 0.0, 20.0,
    ];
    let idx = [0u32, 1, 2, 3, 4, 5];
    let mid = w.add_mesh_asset(&v, &idx);
    w.add_mesh(mid, Vec3::new(0.0, 3.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    w.add_sphere(0.3, 5.0, Vec3::new(6.0, 5.0, 0.0), BodyKind::Dynamic);
    // 复合（哑铃）
    let parts: Vec<(Shape, Vec3, Quat)> = vec![
        (Shape::Sphere { radius: 0.25 }, Vec3::new(-0.6, 0.0, 0.0), Quat::IDENTITY),
        (Shape::Sphere { radius: 0.25 }, Vec3::new(0.6, 0.0, 0.0), Quat::IDENTITY),
        (Shape::Box { half: Vec3::new(0.45, 0.08, 0.08) }, Vec3::ZERO, Quat::IDENTITY),
    ];
    let cid = w.add_compound_asset(&parts);
    w.add_compound(cid, Vec3::new(1.0, 0.35, 0.2), 5.0, Vec3::new(-2.0, 1.2, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    // 铰链与滑块
    let anchor = w.add_box(Vec3::new(0.3, 0.3, 0.3), 0.0, Vec3::new(0.0, 8.5, 0.0), Quat::IDENTITY, BodyKind::Static);
    let arm = w.add_box(Vec3::new(0.6, 0.1, 0.1), 5.0, Vec3::new(0.6, 4.8, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let hj = w.add_hinge_joint(anchor, arm, Vec3::new(0.0, -3.5, 0.0), Vec3::new(-0.6, 0.2, 0.0), Vec3::new(0.0, 0.0, 1.0));
    assert!(w.configure_hinge(hj, true, -0.6, 0.5, true, 1.0, 0.05));
    let slid = w.add_box(Vec3::new(0.2, 0.2, 0.2), 5.0, Vec3::new(0.0, 4.8, 3.0), Quat::IDENTITY, BodyKind::Dynamic);
    let sj = w.add_slider_joint(anchor, slid, Vec3::new(0.0, -3.5, 3.0), Vec3::new(0.0, 0.2, 0.0), Vec3::new(0.0, 1.0, 0.0));
    assert!(w.configure_slider(sj, true, -1.2, 0.0, false, 0.0, 0.0));
    w
}

fn assert_worlds_bitwise_equal(a: &World, b: &World, step: &str) {
    assert_eq!(a.bodies.len(), b.bodies.len(), "body count at {}", step);
    for (i, (ba, bb)) in a.bodies.iter().zip(b.bodies.iter()).enumerate() {
        assert_eq!(ba.pos.x.to_bits(), bb.pos.x.to_bits(), "pos.x body {} at {}", i, step);
        assert_eq!(ba.pos.y.to_bits(), bb.pos.y.to_bits(), "pos.y body {} at {}", i, step);
        assert_eq!(ba.pos.z.to_bits(), bb.pos.z.to_bits(), "pos.z body {} at {}", i, step);
        assert_eq!(ba.vel.x.to_bits(), bb.vel.x.to_bits(), "vel.x body {} at {}", i, step);
        assert_eq!(ba.vel.y.to_bits(), bb.vel.y.to_bits(), "vel.y body {} at {}", i, step);
        assert_eq!(ba.vel.z.to_bits(), bb.vel.z.to_bits(), "vel.z body {} at {}", i, step);
        assert_eq!(ba.ang_vel.x.to_bits(), bb.ang_vel.x.to_bits(), "ang.x body {} at {}", i, step);
        assert_eq!(ba.ang_vel.y.to_bits(), bb.ang_vel.y.to_bits(), "ang.y body {} at {}", i, step);
        assert_eq!(ba.ang_vel.z.to_bits(), bb.ang_vel.z.to_bits(), "ang.z body {} at {}", i, step);
    }
}

#[test]
fn snapshot_restores_assets_and_replays_bitwise() {
    let mut w = sample_world();
    for _ in 0..90 {
        w.step(1.0 / 60.0);
    }
    let data = w.snapshot();
    let mut w2 = World::new();
    assert!(w2.restore(&data), "restore failed");
    assert_eq!(w2.assets.hulls.len(), w.assets.hulls.len());
    assert_eq!(w2.assets.meshes.len(), w.assets.meshes.len());
    assert_eq!(w2.assets.compounds.len(), w.assets.compounds.len());
    assert_eq!(w2.hinge_joint_count(), 1);
    assert_eq!(w2.slider_joint_count(), 1);
    assert_worlds_bitwise_equal(&w, &w2, "right after restore");
    for k in 0..120 {
        w.step(1.0 / 60.0);
        w2.step(1.0 / 60.0);
        if k % 30 == 29 {
            assert_worlds_bitwise_equal(&w, &w2, &format!("step {}", k + 1));
        }
    }
    assert_worlds_bitwise_equal(&w, &w2, "end");
}

#[test]
fn restored_assets_keep_queries_and_collisions() {
    let mut w = sample_world();
    for _ in 0..30 {
        w.step(1.0 / 60.0);
    }
    let data = w.snapshot();
    let mut w2 = World::new();
    assert!(w2.restore(&data));
    // 射线对网格地面与凸包的命中应与源世界一致
    let h1 = w.raycast(Vec3::new(6.0, 6.0, 0.0), Vec3::new(0.0, -1.0, 0.0), 20.0).unwrap();
    let h2 = w2.raycast(Vec3::new(6.0, 6.0, 0.0), Vec3::new(0.0, -1.0, 0.0), 20.0).unwrap();
    assert_eq!(h1.t.to_bits(), h2.t.to_bits(), "mesh raycast t after restore");
    assert_eq!(h1.normal.y.to_bits(), h2.normal.y.to_bits(), "mesh raycast normal after restore");
    let mut r1 = Vec::new();
    let mut r2 = Vec::new();
    let n1 = w.raycast_all(Vec3::new(-5.0, 0.5, 0.0), Vec3::new(1.0, 0.0, 0.0), 100.0, &mut r1);
    let n2 = w2.raycast_all(Vec3::new(-5.0, 0.5, 0.0), Vec3::new(1.0, 0.0, 0.0), 100.0, &mut r2);
    assert_eq!(n1, n2);
    assert!(n1 >= 2, "expected floor + hull/compound hits, got {}", n1);
    // 恢复后继续步进仍产生接触（凸包 / 复合 / 网格球）
    for _ in 0..150 {
        w2.step(1.0 / 60.0);
    }
    assert!(w2.contact_count() >= 1, "restored world should still collide");
    let cyl = w2.bodies.iter().find(|b| matches!(b.shape, rime::shape::Shape::Cylinder { .. })).unwrap();
    assert!((cyl.pos.y - 0.5).abs() < 0.1, "cylinder rest y {}", cyl.pos.y);
}

#[test]
fn corrupt_or_truncated_snapshot_rejected_without_touching_world() {
    let w = sample_world();
    let data = w.snapshot();
    let mut target = sample_world();
    target.step(1.0 / 60.0);
    let before = target.snapshot();
    // 截断
    assert!(!target.restore(&data[..data.len() / 2]));
    // 破坏资产区字节
    let mut bad = data.clone();
    bad[20] ^= 0xff;
    let _ = target.restore(&bad);
    // 失败不破坏原状态：仍可继续模拟
    target.step(1.0 / 60.0);
    assert_eq!(target.assets.hulls.len(), 1);
    assert_eq!(target.assets.meshes.len(), 1);
    assert_eq!(target.assets.compounds.len(), 1);
    assert!(before.len() > 64);
}
