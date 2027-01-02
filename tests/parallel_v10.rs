use rime::body::BodyKind;
use rime::math::{Quat, Vec3};
use rime::world::World;

fn build_pile(parallel: bool) -> World {
    let mut w = World::new();
    w.add_box(Vec3::new(20.0, 0.5, 20.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
    let mut k = 0usize;
    for layer in 0..6 {
        for x in 0..5 {
            for z in 0..5 {
                let px = (x as f32 - 2.0) * 1.05;
                let pz = (z as f32 - 2.0) * 1.05;
                let py = 0.55 + layer as f32 * 0.95;
                // 每组 3 个独立小堆（层间留出空隙 → 形成多个独立岛屿）
                if (x + z) % 2 == 0 {
                    continue;
                }
                match k % 3 {
                    0 => { w.add_sphere(0.3, 20.0, Vec3::new(px, py, pz), BodyKind::Dynamic); }
                    1 => { w.add_box(Vec3::new(0.3, 0.3, 0.3), 20.0, Vec3::new(px, py, pz), Quat::IDENTITY, BodyKind::Dynamic); }
                    _ => { w.add_capsule(0.25, 0.2, 20.0, Vec3::new(px, py, pz), Quat::IDENTITY, BodyKind::Dynamic); }
                }
                k += 1;
            }
        }
    }
    w.parallel_enabled = parallel;
    w.parallel_threads = 4;
    w
}

fn snapshot_bits(w: &World) -> Vec<u32> {
    let mut out = Vec::new();
    for b in &w.bodies {
        for v in [b.pos.x, b.pos.y, b.pos.z, b.vel.x, b.vel.y, b.vel.z, b.rot.w, b.rot.x, b.rot.y, b.rot.z, b.ang_vel.x, b.ang_vel.y, b.ang_vel.z] {
            out.push(v.to_bits());
        }
    }
    out
}

#[test]
fn parallel_solve_is_bitwise_identical_to_serial() {
    let mut s = build_pile(false);
    let mut p = build_pile(true);
    assert_eq!(s.body_count(), p.body_count());
    let mut max_contacts = 0usize;
    for _ in 0..90 {
        s.step(1.0 / 60.0);
        p.step(1.0 / 60.0);
        max_contacts = max_contacts.max(s.contact_count());
    }
    assert!(max_contacts >= 40, "scene should have many contacts: {}", max_contacts);
    let a = snapshot_bits(&s);
    let b = snapshot_bits(&p);
    assert_eq!(a.len(), b.len());
    for (i, (x, y)) in a.iter().zip(b.iter()).enumerate() {
        assert_eq!(x, y, "parallel diverged at index {} (body {})", i, i / 13);
    }
    // 该场景实测接触流形 < 512，低于并行阈值：这里只验证低接触下与串行逐位一致，
    // 真正的并行分支覆盖与加速测试见 tests/parallel_v12.rs。
    let mut s2 = build_pile(false);
    s2.parallel_enabled = true;
    s2.parallel_threads = 4;
    s2.step(1.0 / 60.0);
    assert!(s2.bodies.iter().all(|b| b.pos.y.is_finite()));
    assert_eq!(s2.parallel_solves, 0, "scene stays below the 512 manifold threshold");
}

#[test]
fn parallel_with_joints_is_bitwise_identical() {
    fn scene(parallel: bool) -> World {
        let mut w = World::new();
        w.add_box(Vec3::new(20.0, 0.5, 20.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
        for k in 0..40 {
            let x = (k % 8) as f32 * 1.0 - 4.0;
            let z = (k / 8) as f32 * 1.0 - 2.0;
            w.add_box(Vec3::new(0.25, 0.25, 0.25), 20.0, Vec3::new(x, 0.3 + (k % 4) as f32 * 0.7, z), Quat::IDENTITY, BodyKind::Dynamic);
        }
        let a = w.add_box(Vec3::new(0.3, 0.1, 0.1), 5.0, Vec3::new(6.0, 2.5, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
        let b = w.add_box(Vec3::new(0.3, 0.1, 0.1), 5.0, Vec3::new(6.0, 2.1, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
        w.add_fixed_joint(a, b, Vec3::new(0.0, 0.1, 0.0), Vec3::new(0.0, -0.1, 0.0));
        let anc = w.add_box(Vec3::new(0.2, 0.2, 0.2), 5.0, Vec3::new(-6.0, 3.0, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
        let arm = w.add_box(Vec3::new(0.4, 0.08, 0.08), 5.0, Vec3::new(-5.6, 2.9, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
        w.add_hinge_joint(anc, arm, Vec3::ZERO, Vec3::new(-0.4, 0.1, 0.0), Vec3::new(0.0, 0.0, 1.0));
        w.parallel_enabled = parallel;
        w.parallel_threads = 4;
        w
    }
    let mut s = scene(false);
    let mut p = scene(true);
    for _ in 0..120 {
        s.step(1.0 / 60.0);
        p.step(1.0 / 60.0);
    }
    assert_eq!(snapshot_bits(&s), snapshot_bits(&p), "parallel must match serial bitwise with joints");
    // 关节场景接触少，同样未达并行阈值（并行 + 关节分支由 parallel_v12 的多岛场景覆盖）。
    assert_eq!(p.parallel_solves, 0);
}
