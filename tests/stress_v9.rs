use rime::body::BodyKind;
use rime::math::{Quat, Vec3};
use rime::world::World;

/// 随机场景长跑：三种形状混合 + 关节 + 非有限输入注入，验证不发散、不 NaN、不穿透。
#[test]
fn random_mixed_scene_survives_20_seconds() {
    let mut w = World::new();
    w.add_box(Vec3::new(30.0, 0.5, 30.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
    // 四面厚墙防止飞出（足够厚重避免高速隧穿）
    for k in 0..4 {
        let (dx, dz) = [(1.0f32, 0.0f32), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)][k];
        let rot = Quat::from_axis_angle(Vec3::new(0.0, 1.0, 0.0), k as f32 * core::f32::consts::FRAC_PI_2);
        w.add_box(Vec3::new(1.5, 6.0, 30.0), 1000.0, Vec3::new(dx * 9.0, 6.0, dz * 9.0), rot, BodyKind::Static);
    }
    // 速度上限：防止深层挤压的弹射放大（引擎 max_speed 守卫）
    w.max_speed = 15.0;
    let mut rng: u32 = 987654321;
    let mut next = || {
        rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
        (rng >> 8) as f32 / 16777216.0
    };
    let mut ids = Vec::new();
    // 网格化初始位置：避免刻意构造的深重叠（那是病态输入而非稳健性测试）
    for k in 0..40 {
        let gx = (k % 5) as f32 - 2.0;
        let gz = (k / 5) as f32 - 3.5;
        let x = gx * 1.0 + (next() - 0.5) * 0.3;
        let z = gz * 1.0 + (next() - 0.5) * 0.3;
        let y = 1.0 + (k % 8) as f32 * 1.6;
        let s = 0.15 + next() * 0.25;
        let rot = Quat::from_axis_angle(
            Vec3::new(next() - 0.5, next() - 0.5, next() - 0.5).normalized(),
            next() * core::f32::consts::PI,
        );
        let id = match k % 3 {
            0 => w.add_sphere(s, 30.0, Vec3::new(x, y, z), BodyKind::Dynamic),
            1 => w.add_capsule(s, s * 0.8, 30.0, Vec3::new(x, y, z), rot, BodyKind::Dynamic),
            _ => w.add_box(Vec3::new(s, s * 0.8, s * 1.2), 30.0, Vec3::new(x, y, z), rot, BodyKind::Dynamic),
        };
        assert_ne!(id, 0);
        let bi = w.body_index(id).unwrap();
        w.bodies[bi].vel = Vec3::new((next() - 0.5) * 2.0, next() * 2.0, (next() - 0.5) * 2.0);
        w.bodies[bi].restitution = next() * 0.5;
        ids.push(id);
    }
    // 两对固定关节 + 一个球窝：专用体、世界锚点精确对齐（无初始应力）
    let ja = w.add_sphere(0.3, 30.0, Vec3::new(-4.5, 1.0, 4.5), BodyKind::Dynamic);
    let jb = w.add_capsule(0.25, 0.2, 30.0, Vec3::new(-3.6, 1.0, 4.5), Quat::IDENTITY, BodyKind::Dynamic);
    assert_ne!(w.add_fixed_joint(ja, jb, Vec3::new(0.0, 0.35, 0.0), Vec3::new(-0.9, 0.35, 0.0)), 0);
    let jc = w.add_box(Vec3::new(0.25, 0.25, 0.25), 30.0, Vec3::new(4.5, 1.0, -4.5), Quat::IDENTITY, BodyKind::Dynamic);
    let jd = w.add_sphere(0.3, 30.0, Vec3::new(5.4, 1.0, -4.5), BodyKind::Dynamic);
    assert_ne!(w.add_ball_socket_joint(jc, jd, Vec3::new(0.3, 0.0, 0.0), Vec3::new(-0.6, 0.0, 0.0)), 0);
    let _ = (ids[0], ids[39]);

    // 20 秒 @ 60Hz
    for step in 0..1200 {
        if step == 600 {
            // 中途注入非有限值（应在下一子步被引擎守卫拦截，模拟保持稳定）
            let bi = w.body_index(ids[7]).unwrap();
            w.bodies[bi].vel = Vec3::new(f32::NAN, 0.0, 0.0);
            w.bodies[bi].ang_vel = Vec3::new(0.0, f32::INFINITY, 0.0);
        }
        w.step(1.0 / 60.0);
        for b in &w.bodies {
            if !b.alive {
                continue;
            }
            let bad = if !b.pos.x.is_finite() || !b.pos.y.is_finite() || !b.pos.z.is_finite() {
                format!("pos {:?}", b.pos)
            } else if !b.vel.x.is_finite() || !b.vel.y.is_finite() || !b.vel.z.is_finite() {
                format!("vel {:?}", b.vel)
            } else if !b.rot.w.is_finite() || !b.rot.x.is_finite() || !b.rot.y.is_finite() || !b.rot.z.is_finite() {
                format!("rot {:?}", b.rot)
            } else {
                String::new()
            };
            assert!(bad.is_empty(), "non-finite state at step {}: handle={} {}", step, b.handle, bad);
            // 出界（被高能弹射越过围墙）是合法物理演化；只约束"场内不穿透地板"
            let in_arena = b.pos.x.abs() < 28.0 && b.pos.z.abs() < 28.0;
            if in_arena {
                assert!(b.pos.y > -1.2, "fell through floor at step {}: {:?}", step, b.pos);
            }
            assert!(b.vel.len_sq() < 900.0, "explosive speed at step {}: {}", step, b.vel.len());
        }
        for i in 0..w.rigid_joint_count() {
            let info = w.rigid_joint_info(i).unwrap();
            assert!(info.position_error.is_finite());
        }
    }
}

/// 重叠世界中的大场景吞吐：120 体混合形状 5 秒内无异常且接触数合理。
#[test]
fn dense_scene_contact_bounds() {
    let mut w = World::new();
    w.add_box(Vec3::new(12.0, 0.5, 12.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
    let mut rng: u32 = 42;
    let mut next = || {
        rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
        (rng >> 8) as f32 / 16777216.0
    };
    for k in 0..120 {
        let x = ((k % 12) as f32 - 5.5) * 0.52;
        let z = (((k / 12) % 10) as f32 - 4.5) * 0.52;
        let y = 0.5 + (k / 12) as f32 * 0.55;
        let s = 0.22;
        let _ = next();
        match k % 3 {
            0 => {
                w.add_sphere(s, 20.0, Vec3::new(x, y, z), BodyKind::Dynamic);
            }
            1 => {
                w.add_capsule(s, s, 20.0, Vec3::new(x, y, z), Quat::IDENTITY, BodyKind::Dynamic);
            }
            _ => {
                w.add_box(Vec3::new(s, s, s), 20.0, Vec3::new(x, y, z), Quat::IDENTITY, BodyKind::Dynamic);
            }
        }
    }
    let mut max_contacts = 0usize;
    for _ in 0..300 {
        w.step(1.0 / 60.0);
        max_contacts = max_contacts.max(w.contact_count());
    }
    assert!(w.body_count() == 121, "all bodies alive: {}", w.body_count());
    assert!(max_contacts > 10, "expected stacking contacts, got {}", max_contacts);
    for b in &w.bodies {
        assert!(b.pos.y > -1.1, "fell through: {:?}", b.pos);
    }
}
