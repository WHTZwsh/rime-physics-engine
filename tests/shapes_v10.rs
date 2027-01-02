use rime::body::BodyKind;
use rime::math::{Quat, Vec3};
use rime::shape::Shape;
use rime::world::World;

fn flat_mesh_floor(w: &mut World, half: f32) -> u32 {
    // 两个大三角形拼一个方形地面（y=0，法线朝上）
    let v = [
        -half, 0.0, -half, half, 0.0, half, half, 0.0, -half, // tri 0
        -half, 0.0, -half, -half, 0.0, half, half, 0.0, half, // tri 1
    ];
    let idx = [0u32, 1, 2, 3, 4, 5];
    let id = w.add_mesh_asset(&v, &idx);
    assert_ne!(id, 0);
    let body = w.add_mesh(id, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    assert_ne!(body, 0);
    body
}

#[test]
fn cylinder_rests_on_box_floor() {
    let mut w = World::new();
    w.add_box(Vec3::new(20.0, 0.5, 20.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
    let c = w.add_cylinder(0.3, 0.5, 5.0, Vec3::new(0.0, 1.5, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    assert_ne!(c, 0);
    {
        let bi = w.body_index(c).unwrap();
        w.bodies[bi].restitution = 0.0;
    }
    for _ in 0..240 {
        w.step(1.0 / 60.0);
    }
    let i = w.body_index(c).unwrap();
    let b = &w.bodies[i];
    // 圆柱半高 0.5 → 落地中心 y≈0.5
    assert!(b.pos.y > 0.45 && b.pos.y < 0.58, "cylinder rest y {}", b.pos.y);
    assert!(b.vel.len() < 0.05, "residual velocity {}", b.vel.len());
}

#[test]
fn cylinder_side_contact_normal() {
    // 圆柱横躺（绕 Z 转 90°）压在盒面上：法线 +Y
    let mut w = World::new();
    w.add_box(Vec3::new(2.0, 0.5, 2.0), 1000.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    let rot = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), core::f32::consts::FRAC_PI_2);
    // 盒顶 0.5，圆柱半径 0.3 → 轴心 0.75 时穿透 0.05
    let c = w.add_cylinder(0.3, 0.5, 5.0, Vec3::new(0.0, 0.75, 0.0), rot, BodyKind::Dynamic);
    w.step(1.0 / 60.0);
    assert!(w.contact_count() >= 1, "expected cylinder-box contact");
    let ct = w.contact(0).unwrap();
    let b = w.contact(0).unwrap();
    let _ = b;
    assert!(ct.ny.abs() > 0.9, "normal {:?}", (ct.nx, ct.ny, ct.nz));
    let _ = c;
}

#[test]
fn convex_hull_box_points_behaves_like_box() {
    let mut w = World::new();
    w.add_box(Vec3::new(20.0, 0.5, 20.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
    // 用立方体 8 顶点建凸包
    let mut pts = Vec::new();
    for x in [-0.4f32, 0.4] {
        for y in [-0.4f32, 0.4] {
            for z in [-0.4f32, 0.4] {
                pts.push(Vec3::new(x, y, z));
            }
        }
    }
    let hid = w.add_hull_asset(&pts);
    assert_ne!(hid, 0);
    let h = w.add_hull(hid, 5.0, Vec3::new(0.0, 1.0, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    assert_ne!(h, 0);
    {
        let bi = w.body_index(h).unwrap();
        w.bodies[bi].restitution = 0.0;
    }
    for _ in 0..240 {
        w.step(1.0 / 60.0);
    }
    let i = w.body_index(h).unwrap();
    let b = &w.bodies[i];
    // 立方体半边长 0.4 → 静止中心 y≈0.4
    assert!(b.pos.y > 0.35 && b.pos.y < 0.48, "hull rest y {}", b.pos.y);
    assert!(b.vel.len() < 0.05);
}

#[test]
fn hull_raycast_and_point_query() {
    let mut w = World::new();
    let pts = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ];
    let hid = w.add_hull_asset(&pts);
    // 静态 hull 放在 (0,0,0)，取点集为非对称四面体；放在原点
    let body = w.add_hull(hid, 0.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    assert_ne!(body, 0);
    // 射线从 -X 沿 +X 打向四面体
    let hit = w.raycast(Vec3::new(-3.0, 0.1, 0.1), Vec3::new(1.0, 0.0, 0.0), 10.0);
    assert!(hit.is_some(), "hull raycast should hit");
    let hit = hit.unwrap();
    assert!(hit.t > 2.5 && hit.t < 3.1, "hull hit t {}", hit.t);
    // 点查询：外部距离
    let q = w.point_query(Vec3::new(-0.5, 0.1, 0.1)).unwrap();
    assert!(q.distance > 0.0, "outside point distance {}", q.distance);
}

#[test]
fn triangle_mesh_floor_holds_sphere() {
    let mut w = World::new();
    flat_mesh_floor(&mut w, 20.0);
    let s = w.add_sphere(0.3, 5.0, Vec3::new(0.0, 1.0, 0.0), BodyKind::Dynamic);
    {
        let bi = w.body_index(s).unwrap();
        w.bodies[bi].restitution = 0.0;
    }
    for _ in 0..240 {
        w.step(1.0 / 60.0);
    }
    let i = w.body_index(s).unwrap();
    let b = &w.bodies[i];
    assert!(b.pos.y > 0.26 && b.pos.y < 0.36, "sphere on mesh floor y {}", b.pos.y);
    assert!(b.vel.len() < 0.05, "velocity {}", b.vel.len());
    // mesh raycast：从上往下打命中 y=0，距离 1.0
    let hit = w.raycast(Vec3::new(0.3, 1.0, 0.2), Vec3::new(0.0, -1.0, 0.0), 10.0).unwrap();
    assert!((hit.t - 1.0).abs() < 1e-3, "mesh raycast t {}", hit.t);
    assert!(hit.normal.y > 0.9, "mesh normal {:?}", hit.normal);
}

#[test]
fn mesh_capsule_and_cylinder_rest() {
    let mut w = World::new();
    flat_mesh_floor(&mut w, 20.0);
    let rot = Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), core::f32::consts::FRAC_PI_2);
    let cap = w.add_capsule(0.25, 0.5, 5.0, Vec3::new(1.5, 1.0, 0.0), rot, BodyKind::Dynamic);
    let cyl = w.add_cylinder(0.3, 0.6, 5.0, Vec3::new(-1.5, 1.0, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    {
        let bi = w.body_index(cap).unwrap();
        w.bodies[bi].restitution = 0.0;
        let bi = w.body_index(cyl).unwrap();
        w.bodies[bi].restitution = 0.0;
    }
    for _ in 0..240 {
        w.step(1.0 / 60.0);
    }
    let bi = w.body_index(cap).unwrap();
    assert!(w.bodies[bi].pos.y > 0.18 && w.bodies[bi].pos.y < 0.36, "capsule y {}", w.bodies[bi].pos.y);
    let bi = w.body_index(cyl).unwrap();
    assert!(w.bodies[bi].pos.y > 0.5 && w.bodies[bi].pos.y < 0.72, "cylinder y {}", w.bodies[bi].pos.y);
}

#[test]
fn compound_dumbbell_rests_and_collides() {
    let mut w = World::new();
    w.add_box(Vec3::new(20.0, 0.5, 20.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
    // 哑铃：两个半径 0.25 的球，中心 x=±0.6，加中间小盒
    let parts: Vec<(Shape, Vec3, Quat)> = vec![
        (Shape::Sphere { radius: 0.25 }, Vec3::new(-0.6, 0.0, 0.0), Quat::IDENTITY),
        (Shape::Sphere { radius: 0.25 }, Vec3::new(0.6, 0.0, 0.0), Quat::IDENTITY),
        (Shape::Box { half: Vec3::new(0.45, 0.08, 0.08) }, Vec3::ZERO, Quat::IDENTITY),
    ];
    let cid = w.add_compound_asset(&parts);
    assert_ne!(cid, 0);
    let c = w.add_compound(cid, Vec3::new(1.0, 0.35, 0.2), 5.0, Vec3::new(0.0, 1.2, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    assert_ne!(c, 0);
    {
        let bi = w.body_index(c).unwrap();
        w.bodies[bi].restitution = 0.0;
    }
    for _ in 0..240 {
        w.step(1.0 / 60.0);
    }
    let bi = w.body_index(c).unwrap();
    let b = &w.bodies[bi];
    // 球半径 0.25 → 哑铃躺平中心 y≈0.25
    assert!(b.pos.y > 0.18 && b.pos.y < 0.4, "compound rest y {}", b.pos.y);
    assert!(b.vel.len() < 0.1, "compound velocity {}", b.vel.len());
    // 与球碰撞：热区
    let s = w.add_sphere(0.2, 5.0, Vec3::new(0.0, 0.25, 0.0), BodyKind::Dynamic);
    w.step(1.0 / 60.0);
    assert!(w.contact_count() >= 1, "compound vs sphere contact expected");
    let _ = s;
}

#[test]
fn mixed_new_shapes_scene_no_panic_and_stable() {
    let mut w = World::new();
    flat_mesh_floor(&mut w, 20.0);
    let mut rng: u32 = 13579;
    let mut next = || {
        rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
        (rng >> 8) as f32 / 16777216.0
    };
    let hid = {
        let pts = vec![
            Vec3::new(0.0, 0.3, 0.0),
            Vec3::new(0.3, -0.2, 0.0),
            Vec3::new(-0.3, -0.2, 0.0),
            Vec3::new(0.0, -0.2, 0.3),
            Vec3::new(0.0, -0.2, -0.3),
        ];
        w.add_hull_asset(&pts)
    };
    let cid = {
        let parts: Vec<(Shape, Vec3, Quat)> = vec![
            (Shape::Cylinder { radius: 0.2, half_height: 0.3 }, Vec3::ZERO, Quat::IDENTITY),
            (Shape::Sphere { radius: 0.2 }, Vec3::new(0.35, 0.0, 0.0), Quat::IDENTITY),
        ];
        w.add_compound_asset(&parts)
    };
    let mut ids = Vec::new();
    for k in 0..20 {
        let x = ((k % 5) as f32 - 2.0) * 1.1 + (next() - 0.5) * 0.1;
        let z = ((k / 5) as f32 - 1.5) * 1.1;
        let y = 0.8 + (k % 4) as f32 * 1.2;
        let rot = Quat::from_axis_angle(
            Vec3::new(next() - 0.5, next() - 0.5, next() - 0.5).normalized(),
            next() * core::f32::consts::PI,
        );
        let id = match k % 4 {
            0 => w.add_cylinder(0.22, 0.32, 20.0, Vec3::new(x, y, z), rot, BodyKind::Dynamic),
            1 => w.add_hull(hid, 20.0, Vec3::new(x, y, z), rot, BodyKind::Dynamic),
            2 => w.add_compound(cid, Vec3::new(0.6, 0.35, 0.25), 20.0, Vec3::new(x, y, z), rot, BodyKind::Dynamic),
            _ => w.add_capsule(0.22, 0.28, 20.0, Vec3::new(x, y, z), rot, BodyKind::Dynamic),
        };
        assert_ne!(id, 0);
        ids.push(id);
    }
    w.max_speed = 20.0;
    for _ in 0..240 {
        w.step(1.0 / 60.0);
    }
    for id in &ids {
        let bi = w.body_index(*id).unwrap();
        let b = &w.bodies[bi];
        assert!(b.pos.x.is_finite() && b.pos.y.is_finite() && b.pos.z.is_finite());
        assert!(b.pos.y > -0.6, "tunneled through mesh floor: {:?}", b.pos);
        assert!(b.vel.len() < 50.0, "exploded: {}", b.vel.len());
    }
}

#[test]
fn overlap_sphere_on_new_shapes() {
    let mut w = World::new();
    let c = w.add_cylinder(0.3, 0.5, 5.0, Vec3::new(0.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let hid = w.add_hull_asset(&[
        Vec3::new(-0.3, -0.3, -0.3),
        Vec3::new(0.3, -0.3, -0.3),
        Vec3::new(0.0, 0.4, -0.3),
        Vec3::new(0.0, -0.3, 0.4),
    ]);
    let h = w.add_hull(hid, 0.0, Vec3::new(3.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let mut out = Vec::new();
    // 球覆盖圆柱
    assert_eq!(w.overlap_sphere(Vec3::new(0.0, 0.3, 0.0), 0.15, &mut out), 1);
    assert_eq!(out[0], c);
    // 球覆盖凸包
    assert_eq!(w.overlap_sphere(Vec3::new(3.0, 0.0, 0.0), 0.1, &mut out), 1);
    assert_eq!(out[0], h);
    // 分离
    assert_eq!(w.overlap_sphere(Vec3::new(1.5, 5.0, 0.0), 0.2, &mut out), 0);
}

#[test]
fn cylinder_invalid_params_rejected() {
    let mut w = World::new();
    assert_eq!(w.add_cylinder(0.0, 1.0, 1.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic), 0);
    assert_eq!(w.add_cylinder(0.3, -1.0, 1.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic), 0);
    assert_eq!(w.add_hull(99, 1.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic), 0);
    assert_eq!(w.add_mesh_asset(&[0.0, 0.0, 0.0], &[0, 1, 2]), 0);
    assert_eq!(w.add_compound_asset(&[]), 0);
    // 动态体不允许 mesh
    let id = w.add_mesh_asset(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0], &[0, 1, 2]);
    assert_ne!(id, 0);
    assert_eq!(w.add_mesh(id, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic), 0);
    // Shape 尺寸检查：shape 体积 / 惯量对 cylinder 解析
    let s = Shape::Cylinder { radius: 0.5, half_height: 1.0 };
    let vol = s.volume();
    assert!((vol - core::f32::consts::PI * 0.25 * 2.0).abs() < 1e-4);
    let i = s.inertia_diag(2.0);
    assert!((i.y - 0.5 * 2.0 * 0.25).abs() < 1e-4);
    assert!((i.x - 2.0 * (3.0 * 0.25 + 4.0) / 12.0).abs() < 1e-4);
}
