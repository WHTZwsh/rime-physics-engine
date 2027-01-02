use rime::body::BodyKind;
use rime::math::{Quat, Vec3};
use rime::world::World;

fn anchor(w: &mut World) -> u32 {
    // 锚块放在远处（y=8.5），通过远距离局部锚点 (0,-3.5,0) 把世界枢轴定在 y=5.0：
    // 避免摆动 / 旋转的刚体扫到锚块本身。
    w.add_box(Vec3::new(0.3, 0.3, 0.3), 0.0, Vec3::new(0.0, 8.5, 0.0), Quat::IDENTITY, BodyKind::Static)
}

#[test]
fn hinge_swings_as_pendulum() {
    // 静态锚 + 摆臂：铰链绕 Z 轴，摆臂从水平释放后应绕锚点摆动（锚点误差小）
    let mut w = World::new();
    let a = anchor(&mut w);
    let arm = w.add_box(Vec3::new(0.6, 0.1, 0.1), 5.0, Vec3::new(0.6, 4.8, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    // 锚点在静态体底部 (0,4.5,0)，arm 局部 (-0.6,0,0) → 世界 (0,4.9,0)?? arm 中心(0.6,4.9,0) + (-0.6,0,0) = (0,4.9,0) 而锚点世界 (0,5,0)+ (0,0.5,0)=(0,5.5,0)？对齐:静态体 center (0,5,0) local (0,-0.5,0) → (0,4.5,0); arm local (-0.6,0,0) → (0,4.9,0)。不齐 — 调 arm 中心 (0.6,4.5,0)。
    let _ = arm;
    let arm = w.add_box(Vec3::new(0.6, 0.1, 0.1), 5.0, Vec3::new(0.6, 4.8, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let j = w.add_hinge_joint(a, arm, Vec3::new(0.0, -3.5, 0.0), Vec3::new(-0.6, 0.2, 0.0), Vec3::new(0.0, 0.0, 1.0));
    assert_ne!(j, 0);
    assert_eq!(w.hinge_joint_count(), 1);
    let mut min_y = f32::MAX;
    for _ in 0..120 {
        w.step(1.0 / 60.0);
        let bi = w.body_index(arm).unwrap();
        min_y = min_y.min(w.bodies[bi].pos.y);
    }
    let bi = w.body_index(arm).unwrap();
    let b = &w.bodies[bi];
    assert!(min_y < 4.7, "pendulum should swing down, min_y={}", min_y);
    // 摆臂中心应保持在以锚点 (0,5,0) 为圆心、半径 0.6 的圆上
    let bpos = b.pos;
    let approx = (bpos.x * bpos.x + (bpos.y - 5.0) * (bpos.y - 5.0) + bpos.z * bpos.z).sqrt();
    assert!((approx - 0.6).abs() < 0.12, "arm center should stay on 0.6 radius circle: {}", approx);
}

#[test]
fn hinge_limit_blocks_rotation() {
    let mut w = World::new();
    let a = anchor(&mut w);
    let arm = w.add_box(Vec3::new(0.5, 0.1, 0.1), 5.0, Vec3::new(0.5, 4.8, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let j = w.add_hinge_joint(a, arm, Vec3::new(0.0, -3.5, 0.0), Vec3::new(-0.5, 0.2, 0.0), Vec3::new(0.0, 0.0, 1.0));
    assert!(w.configure_hinge(j, true, -0.6, 0.5, false, 0.0, 0.0));
    {
        let bi = w.body_index(arm).unwrap();
        w.bodies[bi].ang_vel = Vec3::new(0.0, 0.0, 3.0);
    }
    for _ in 0..180 {
        w.step(1.0 / 60.0);
    }
    let bi = w.body_index(arm).unwrap();
    let b = &w.bodies[bi];
    // 摆臂绕 Z 的角度 = atan2(dy, dx)：初始在 +X 方向（arm 相对锚点位移 +x）
    let rel = b.pos - Vec3::new(0.0, 5.0, 0.0);
    let angle = rel.y.atan2(rel.x);
    // 限位以创建姿态为基准相对旋转（与主流引擎一致）：初始几何角约 -0.32
    let initial = (-0.2f32).atan2(0.6);
    let turned = angle - initial;
    // 无限位时 3 rad/s 持续半秒会转过约 1.5 rad；限位 0.5 应把它拦在 0.8 以内
    assert!(turned < 0.85, "hinge upper limit should stop rotation, turned={}", turned);
    assert!(turned > -0.75, "should stay within lower limit: turned={}", turned);
}

#[test]
fn hinge_motor_spins_to_target() {
    let mut w = World::new();
    let a = anchor(&mut w);
    let arm = w.add_box(Vec3::new(0.5, 0.1, 0.1), 5.0, Vec3::new(0.5, 4.8, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let j = w.add_hinge_joint(a, arm, Vec3::new(0.0, -3.5, 0.0), Vec3::new(-0.5, 0.2, 0.0), Vec3::new(0.0, 0.0, 1.0));
    assert!(w.configure_hinge(j, false, 0.0, 0.0, true, 2.0, 0.05));
    w.gravity = Vec3::ZERO;
    for _ in 0..120 {
        w.step(1.0 / 60.0);
    }
    let bi = w.body_index(arm).unwrap();
    let wz = w.bodies[bi].ang_vel.z;
    assert!((wz - 2.0).abs() < 0.5, "motor should spin to 2 rad/s: {}", wz);
}

#[test]
fn slider_falls_and_limits() {
    let mut w = World::new();
    let a = anchor(&mut w);
    // 滑块沿竖直轴（Y）自由下落，行程 [-1.2, 0]
    let s = w.add_box(Vec3::new(0.2, 0.2, 0.2), 5.0, Vec3::new(0.0, 4.8, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    // 锚点：anchor 底部 (0,5,0)，s 顶部 local (0,0.2,0) → 世界 (0,5,0)，初始 slide=0
    let j = w.add_slider_joint(a, s, Vec3::new(0.0, -3.5, 0.0), Vec3::new(0.0, 0.2, 0.0), Vec3::new(0.0, 1.0, 0.0));
    assert_ne!(j, 0);
    assert!(w.configure_slider(j, true, -1.2, 0.0, false, 0.0, 0.0));
    for _ in 0..150 {
        w.step(1.0 / 60.0);
    }
    let bi = w.body_index(s).unwrap();
    let b = &w.bodies[bi];
    // slide 限位 -1.2 → s.pos.y = 4.8-1.2 = 3.6
    assert!((b.pos.y - 3.6).abs() < 0.12, "slider should stop at lower limit: {}", b.pos.y);
    assert!(b.pos.x.abs() < 0.05 && b.pos.z.abs() < 0.05, "slider lateral drift: {:?}", b.pos);
    // 旋转被锁：姿态保持
    assert!(b.rot.w.abs() > 0.999, "slider should lock rotation: {:?}", b.rot);
}

#[test]
fn slider_motor_moves_at_speed() {
    let mut w = World::new();
    let a = anchor(&mut w);
    let s = w.add_box(Vec3::new(0.2, 0.2, 0.2), 5.0, Vec3::new(0.0, 4.8, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let j = w.add_slider_joint(a, s, Vec3::new(0.0, -3.5, 0.0), Vec3::new(0.0, 0.2, 0.0), Vec3::new(1.0, 0.0, 0.0));
    assert!(w.configure_slider(j, false, 0.0, 0.0, true, 1.5, 30.0));
    w.gravity = Vec3::ZERO;
    for _ in 0..90 {
        w.step(1.0 / 60.0);
    }
    let bi = w.body_index(s).unwrap();
    let vx = w.bodies[bi].vel.x;
    assert!((vx - 1.5).abs() < 0.5, "slider motor speed: {}", vx);
    assert!(w.bodies[bi].pos.x > 0.3, "slider moved along +X: {}", w.bodies[bi].pos.x);
}

#[test]
fn hinge_slider_validation_and_cleanup() {
    let mut w = World::new();
    let a = anchor(&mut w);
    let b = w.add_sphere(0.2, 1.0, Vec3::new(0.0, 4.8, 0.0), BodyKind::Dynamic);
    assert_eq!(w.add_hinge_joint(a, a, Vec3::ZERO, Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0)), 0);
    assert_eq!(w.add_hinge_joint(a, b, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO), 0, "zero axis rejected");
    assert_eq!(w.add_slider_joint(a, 0x9999, Vec3::ZERO, Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0)), 0);
    let h = w.add_hinge_joint(a, b, Vec3::ZERO, Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0));
    let s = w.add_slider_joint(a, b, Vec3::ZERO, Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0));
    assert_ne!(h, 0);
    assert_ne!(s, 0);
    assert_eq!(w.hinge_joint_count(), 1);
    assert_eq!(w.slider_joint_count(), 1);
    assert!(!w.configure_hinge(h, true, 2.0, 1.0, false, 0.0, 0.0), "min>max rejected");
    assert!(!w.configure_slider(s, true, 0.0, 1.0, false, 0.0, -1.0), "negative force rejected");
    assert!(w.remove_hinge_joint(h));
    assert!(!w.remove_hinge_joint(h));
    assert_eq!(w.hinge_joint_count(), 0);
    // 移除刚体使关节失效
    assert!(w.remove_body(b));
    assert_eq!(w.slider_joint_count(), 0);
}
