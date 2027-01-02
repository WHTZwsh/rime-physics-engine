use rime::gjk::{epa, gjk};
use rime::math::Vec3;

fn sphere(c: Vec3, r: f32) -> impl Fn(Vec3) -> Vec3 {
    move |d: Vec3| {
        let l = d.len();
        if l > 1e-12 { c + d * (r / l) } else { c }
    }
}
fn box_sup(c: Vec3, h: Vec3) -> impl Fn(Vec3) -> Vec3 {
    move |d: Vec3| {
        Vec3::new(
            c.x + if d.x >= 0.0 { h.x } else { -h.x },
            c.y + if d.y >= 0.0 { h.y } else { -h.y },
            c.z + if d.z >= 0.0 { h.z } else { -h.z },
        )
    }
}

#[test]
fn gjk_distance_sphere_sphere() {
    let a = sphere(Vec3::new(0.0, 0.0, 0.0), 1.0);
    let b = sphere(Vec3::new(3.0, 0.0, 0.0), 1.0);
    let r = gjk(&a, &b);
    assert!(!r.intersect);
    assert!((r.distance - 1.0).abs() < 1e-3, "dist {}", r.distance);
    // 重叠
    let c = sphere(Vec3::new(1.5, 0.0, 0.0), 1.0);
    let r2 = gjk(&a, &c);
    assert!(r2.intersect, "should intersect");
}

#[test]
fn gjk_distance_box_box_axis_aligned() {
    let a = box_sup(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
    let b = box_sup(Vec3::new(3.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0));
    let r = gjk(&a, &b);
    assert!(!r.intersect);
    assert!((r.distance - 1.0).abs() < 1e-3, "gap {}", r.distance);
    // y 方向错开
    let b2 = box_sup(Vec3::new(0.0, 2.5, 0.0), Vec3::new(1.0, 1.0, 1.0));
    let r2 = gjk(&a, &b2);
    assert!((r2.distance - 0.5).abs() < 1e-3, "gap {}", r2.distance);
}

#[test]
fn gjk_box_sphere_distance() {
    // 球在盒右上方角落外
    let a = box_sup(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
    let b = sphere(Vec3::new(2.0, 2.0, 0.0), 0.5);
    let r = gjk(&a, &b);
    // 角点(1,1,0) 到球心(2,2,0) = sqrt2 ≈ 1.4142，减去半径 0.5
    let expect = 2.0f32.sqrt() - 0.5;
    assert!((r.distance - expect).abs() < 5e-3, "dist {} vs {}", r.distance, expect);
}

#[test]
fn epa_sphere_sphere_penetration() {
    let a = sphere(Vec3::new(0.0, 0.0, 0.0), 1.0);
    let b = sphere(Vec3::new(1.5, 0.0, 0.0), 1.0);
    let r = epa(&a, &b).expect("epa result");
    assert!((r.depth - 0.5).abs() < 1e-3, "depth {} vs 0.5", r.depth);
    // EPA 法线为 A→B 分离方向：这里沿 +X
    assert!(r.normal.x.abs() > 0.95, "normal {:?}", r.normal);
}

#[test]
fn epa_box_box_penetration() {
    let a = box_sup(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
    let b = box_sup(Vec3::new(1.8, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0));
    let r = epa(&a, &b).expect("epa result");
    assert!((r.depth - 0.2).abs() < 1e-2, "depth {}", r.depth);
    assert!(r.normal.x > 0.95, "normal {:?}", r.normal);
}

#[test]
fn epa_rotated_box_deep_penetration() {
    // 球心在盒内部：深度应为到最近面的距离
    let a = box_sup(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
    let b = sphere(Vec3::new(0.6, 0.0, 0.0), 0.2);
    let r = epa(&a, &b).expect("epa");
    // 球半径 0.2，球心距 +X 面 0.4 → 穿透深度 0.6
    assert!((r.depth - 0.6).abs() < 2e-2, "depth {}", r.depth);
    assert!(r.normal.x > 0.9, "normal {:?}", r.normal);
}
