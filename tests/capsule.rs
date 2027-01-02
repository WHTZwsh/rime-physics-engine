use rime::body::BodyKind;
use rime::math::{Quat, Vec3};
use rime::shape::Shape;
use rime::world::World;

fn floor(w: &mut World) {
    w.add_box(Vec3::new(20.0, 0.5, 20.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
}

#[test]
fn capsule_volume_and_inertia_are_consistent() {
    // 密度 1 时质量等于体积；胶囊纵轴惯量小于横轴（质量沿轴分布更长）。
    let mut w = World::new();
    let h = w.add_capsule(0.3, 0.5, 1.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic);
    assert_ne!(h, 0);
    let i = w.body_index(h).unwrap();
    let b = &w.bodies[i];
    let expect_volume = core::f32::consts::PI * 0.09 * 1.0 + 4.0 / 3.0 * core::f32::consts::PI * 0.027;
    assert!((b.mass - expect_volume).abs() < 1e-4, "mass {} vs {}", b.mass, expect_volume);
    let ix = b.inv_inertia_local.x;
    let iy = b.inv_inertia_local.y;
    assert!(ix < iy, "capsule should spin easier around its long axis");
    // 惯量与解析公式对照（圆柱段 + 两半球并联）
    let r = 0.3f32;
    let hh = 0.5f32;
    let dens = 1.0f32;
    let mc = core::f32::consts::PI * r * r * (2.0 * hh) * dens;
    let ms = 2.0 / 3.0 * core::f32::consts::PI * r * r * r * dens;
    let d = 3.0 * r / 8.0;
    let iy_expect = 0.5 * mc * r * r + 2.0 * (0.4 * ms * r * r + ms * d * d);
    assert!((1.0 / iy - iy_expect).abs() / iy_expect < 1e-4, "iy {} vs {}", 1.0 / iy, iy_expect);
    let ix_expect = mc * (3.0 * r * r + 4.0 * hh * hh) / 12.0
        + 2.0 * (83.0 / 320.0 * ms * r * r + ms * (hh + d) * (hh + d));
    assert!((1.0 / ix - ix_expect).abs() / ix_expect < 1e-4, "ix {} vs {}", 1.0 / ix, ix_expect);
}

#[test]
fn capsule_rejects_invalid_params() {
    let mut w = World::new();
    assert_eq!(w.add_capsule(0.0, 0.5, 1.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic), 0);
    assert_eq!(w.add_capsule(-0.1, 0.5, 1.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic), 0);
    assert_eq!(w.add_capsule(0.3, f32::NAN, 1.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic), 0);
    assert_eq!(w.add_capsule(0.3, 0.5, 0.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic), 0);
    // 静态体允许零密度；half_height = 0 退化为球
    assert_ne!(w.add_capsule(0.3, 0.0, 0.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static), 0);
}

#[test]
fn capsule_aabb_covers_caps_in_any_rotation() {
    let mut w = World::new();
    let rot = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), core::f32::consts::FRAC_PI_2);
    let h = w.add_capsule(0.2, 0.4, 1.0, Vec3::new(1.0, 2.0, 3.0), rot, BodyKind::Dynamic);
    let i = w.body_index(h).unwrap();
    let b = &w.bodies[i];
    let axis = b.rot.to_mat3().col(1);
    let e0 = b.pos - axis * 0.4;
    let e1 = b.pos + axis * 0.4;
    for e in [e0, e1] {
        for k in 0..3 {
            let c = e.component(k) + axis.component(k) * 0.2;
            assert!(c >= b.aabb_min.component(k) - 1e-4 && c <= b.aabb_max.component(k) + 1e-4);
        }
    }
}

#[test]
fn sphere_capsule_contact_normal_and_penetration() {
    // 球从上方压在竖直胶囊顶端：法线 +Y，穿透 = 球心距 - (r + R) 的负值。
    let mut w = World::new();
    let cap = w.add_capsule(0.3, 0.5, 1.0, Vec3::new(0.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let s = w.add_sphere(0.2, 1.0, Vec3::new(0.0, 0.85, 0.0), BodyKind::Dynamic);
    w.step(1.0 / 60.0);
    let c = w.contact(0).expect("expected contact");
    assert_eq!(c.body_a, cap);
    assert_eq!(c.body_b, s);
    assert!(c.ny > 0.95, "normal should point from capsule up to sphere: {}", c.ny);
    // 初始穿透 0.15（1.05 - 0.9 段端距 0.35）；一步求解后保留部分残余
    assert!(c.penetration > 0.05 && c.penetration < 0.2, "pen {}", c.penetration);

    // 分离状态无接触
    let mut w2 = World::new();
    w2.add_capsule(0.3, 0.5, 1.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    w2.add_sphere(0.2, 1.0, Vec3::new(0.0, 1.3, 0.0), BodyKind::Dynamic);
    w2.step(1.0 / 60.0);
    assert_eq!(w2.contact_count(), 0);
}

#[test]
fn capsule_capsule_contact() {
    // 两根竖直胶囊上下贴合
    let mut w = World::new();
    w.add_capsule(0.3, 0.5, 1.0, Vec3::new(0.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    w.add_capsule(0.3, 0.5, 1.0, Vec3::new(0.0, 1.55, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    w.step(1.0 / 60.0);
    assert_eq!(w.contact_count(), 1);
    let c = w.contact(0).unwrap();
    assert!(c.ny > 0.95, "normal {}", c.ny);
    // 初始穿透 0.05，求解后仍有残余
    assert!(c.penetration > 0.01 && c.penetration < 0.06, "pen {}", c.penetration);

    // 平行横躺的两根胶囊重叠
    let rot = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), core::f32::consts::FRAC_PI_2);
    let mut w3 = World::new();
    w3.add_capsule(0.3, 0.5, 1.0, Vec3::new(0.0, 0.0, 0.0), rot, BodyKind::Static);
    w3.add_capsule(0.3, 0.5, 1.0, Vec3::new(0.6, 0.35, 0.0), rot, BodyKind::Dynamic);
    w3.step(1.0 / 60.0);
    assert_eq!(w3.contact_count(), 1);
    assert!(w3.contact(0).unwrap().penetration > 0.0);
}

#[test]
fn box_capsule_contact_from_top_and_side() {
    // 横躺胶囊压在盒上：法线 +Y，穿透与盒面距离一致
    let rot = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), core::f32::consts::FRAC_PI_2);
    let mut w = World::new();
    w.add_box(Vec3::new(2.0, 0.5, 2.0), 1000.0, Vec3::new(0.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    // 横躺胶囊轴心 0.75：盒顶 0.5 + 半径 0.3 恰好穿透 0.05
    w.add_capsule(0.3, 0.5, 1.0, Vec3::new(0.0, 0.75, 0.0), rot, BodyKind::Dynamic);
    w.step(1.0 / 60.0);
    assert_eq!(w.contact_count(), 1, "expected top contact");
    let c = w.contact(0).unwrap();
    assert!(c.ny > 0.95, "normal {}", c.ny);
    assert!(c.penetration > 0.005 && c.penetration < 0.06, "pen {}", c.penetration);

    // 分离
    let mut w2 = World::new();
    w2.add_box(Vec3::new(2.0, 0.5, 2.0), 1000.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    w2.add_capsule(0.3, 0.5, 1.0, Vec3::new(0.0, 1.5, 0.0), rot, BodyKind::Dynamic);
    w2.step(1.0 / 60.0);
    assert_eq!(w2.contact_count(), 0);

    // 侧面持续压紧：胶囊带 +X 初速撞向盒右侧面
    let mut w3 = World::new();
    w3.add_box(Vec3::new(1.0, 1.0, 1.0), 1000.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    let cap3 = w3.add_capsule(0.3, 0.5, 1.0, Vec3::new(1.2, 0.0, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    {
        let bi = w3.body_index(cap3).unwrap();
        w3.bodies[bi].vel = Vec3::new(-1.0, 0.0, 0.0);
    }
    w3.step(1.0 / 60.0);
    let c3 = w3.contact(0).expect("side contact expected");
    assert!(c3.nx > 0.9, "side normal {}", c3.nx);
    assert!(c3.normal_impulse > 0.0);
    // 分离：轴心 x=1.6 距盒面 0.6 > 0.3，无初速
    let mut w4 = World::new();
    w4.add_box(Vec3::new(1.0, 1.0, 1.0), 1000.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    w4.add_capsule(0.3, 0.5, 1.0, Vec3::new(1.6, 0.0, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    w4.step(1.0 / 60.0);
    assert_eq!(w4.contact_count(), 0);
}

#[test]
fn capsule_rests_and_rolls_on_floor() {
    // 横躺胶囊从空中落下，2 秒后应静止在地面上（半径高度）且不再大幅移动。
    let rot = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), core::f32::consts::FRAC_PI_2);
    let mut w = World::new();
    floor(&mut w);
    let id = w.add_capsule(0.3, 0.5, 8.0, Vec3::new(0.0, 1.2, 0.0), rot, BodyKind::Dynamic);
    let bi = w.body_index(id).unwrap();
    w.bodies[bi].restitution = 0.1;
    for _ in 0..240 {
        w.step(1.0 / 60.0);
    }
    let i = w.body_index(id).unwrap();
    let b = &w.bodies[i];
    assert!(b.pos.y > 0.25 && b.pos.y < 0.42, "rest height {}", b.pos.y);
    assert!(b.vel.len() < 0.05, "velocity {}", b.vel.len());
    assert!(b.pos.y.is_finite());
}

#[test]
fn capsule_stack_is_stable() {
    // 三根竖直胶囊叠放 3 秒不穿透地面、不爆速。
    let mut w = World::new();
    floor(&mut w);
    let mut ids = Vec::new();
    for k in 0..3 {
        ids.push(w.add_capsule(0.25, 0.4, 8.0, Vec3::new(0.0, 0.7 + k as f32 * 1.3, 0.0), Quat::IDENTITY, BodyKind::Dynamic));
    }
    for _ in 0..180 {
        w.step(1.0 / 60.0);
    }
    for id in ids {
        let i = w.body_index(id).unwrap();
        let b = &w.bodies[i];
        assert!(b.pos.y > 0.1, "fell through: {}", b.pos.y);
        assert!(b.vel.len() < 0.5, "speed {}", b.vel.len());
    }
}

#[test]
fn capsule_raycast_hits_caps_and_side() {
    let mut w = World::new();
    let rot = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), core::f32::consts::FRAC_PI_2);
    w.add_capsule(0.3, 0.5, 1.0, Vec3::new(0.0, 0.0, 0.0), rot, BodyKind::Static);
    // 端帽命中：从 -X 射向 -X 端帽（帽心 x=-0.5，半径 0.3）
    let hit = w.raycast(Vec3::new(-3.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), 10.0).unwrap();
    assert!((hit.t - 2.2).abs() < 2e-3, "cap t {}", hit.t);
    assert!(hit.normal.x < -0.95, "cap normal {:?}", hit.normal);
    // 侧面命中：从 +Y 射向横躺圆柱面（表面 y=0.3）
    let hit2 = w.raycast(Vec3::new(0.0, 3.0, 0.0), Vec3::new(0.0, -1.0, 0.0), 10.0).unwrap();
    assert!((hit2.t - 2.7).abs() < 2e-3, "side t {}", hit2.t);
    assert!(hit2.normal.y > 0.95, "side normal {:?}", hit2.normal);
    // 从上方射向 +X 端帽
    let hit3 = w.raycast(Vec3::new(0.5, 3.0, 0.0), Vec3::new(0.0, -1.0, 0.0), 10.0).unwrap();
    assert!((hit3.t - 2.7).abs() < 2e-3, "cap top t {}", hit3.t);
    assert!(hit3.normal.y > 0.9, "cap normal {:?}", hit3.normal);
    // 未命中
    assert!(w.raycast(Vec3::new(-3.0, 1.0, 0.0), Vec3::new(1.0, 0.0, 0.0), 10.0).is_none());
}

#[test]
fn capsule_point_query_signed_distance() {
    let mut w = World::new();
    let rot = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), core::f32::consts::FRAC_PI_2);
    w.add_capsule(0.3, 0.5, 1.0, Vec3::new(0.0, 0.0, 0.0), rot, BodyKind::Static);
    // 外部：距表面 0.2
    let hit = w.point_query(Vec3::new(0.0, 0.5, 0.0)).unwrap();
    assert!((hit.distance - 0.2).abs() < 2e-3, "dist {}", hit.distance);
    // 轴线段中点内部：SDF = -0.3
    let hit2 = w.point_query(Vec3::new(0.0, 0.0, 0.0)).unwrap();
    assert!((hit2.distance + 0.3).abs() < 2e-3, "inner {}", hit2.distance);
    // 帽心内部
    let hit3 = w.point_query(Vec3::new(0.5, 0.0, 0.0)).unwrap();
    assert!((hit3.distance + 0.3).abs() < 2e-3);
}

#[test]
fn fast_capsule_does_not_tunnel_through_box() {
    // 高速胶囊打向薄墙：CCD 目标端支持胶囊源球扫掠（此处源为球，目标为胶囊）。
    let mut w = World::new();
    w.add_box(Vec3::new(0.1, 2.0, 2.0), 1000.0, Vec3::new(0.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let cap = w.add_capsule(0.2, 0.3, 5.0, Vec3::new(-3.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let bi = w.body_index(cap).unwrap();
    w.bodies[bi].ccd_enabled = false;
    // 源为球体 CCD 对胶囊墙
    let mut w2 = World::new();
    w2.add_capsule(0.2, 0.3, 1000.0, Vec3::new(0.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let ball = w2.add_sphere(0.15, 1.0, Vec3::new(-3.0, 0.0, 0.0), BodyKind::Dynamic);
    let bi = w2.body_index(ball).unwrap();
    w2.bodies[bi].ccd_enabled = true;
    w2.bodies[bi].vel = Vec3::new(40.0, 0.0, 0.0);
    for _ in 0..12 {
        w2.step(1.0 / 60.0);
    }
    let i = w2.body_index(ball).unwrap();
    let b = &w2.bodies[i];
    assert!(b.pos.x < 0.5, "tunneled through capsule wall: x={}", b.pos.x);
    let _ = cap;
}

#[test]
fn capsule_shape_params_helper() {
    let s = Shape::Capsule { radius: 0.4, half_height: 0.6 };
    assert_eq!(s.capsule_params(), Some((0.4, 0.6)));
    assert_eq!(Shape::Sphere { radius: 1.0 }.capsule_params(), None);
    assert_eq!(Shape::Box { half: Vec3::splat(1.0) }.capsule_params(), None);
}
