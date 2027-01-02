use rime::body::{Body, BodyKind};
use rime::ccd::sweep_sphere_assets;
use rime::math::{Quat, Vec3};
use rime::shape::Shape;
use rime::world::World;

fn mesh_floor_verts() -> [f32; 18] {
    [
        -4.6, 0.0, -4.6, 4.6, 0.0, 4.6, 4.6, 0.0, -4.6,
        -4.6, 0.0, -4.6, -4.6, 0.0, 4.6, 4.6, 0.0, 4.6,
    ]
}

#[test]
fn fast_sphere_ccd_mesh_floor_prevents_tunneling() {
    let idx: [u32; 6] = [0, 1, 2, 3, 4, 5];
    let mut discrete = World::new();
    let mut ccd = World::new();
    for w in [&mut discrete, &mut ccd] {
        w.gravity = Vec3::ZERO;
        w.sleep_enabled = false;
        let mid = w.add_mesh_asset(&mesh_floor_verts(), &idx);
        assert_ne!(mid, 0);
        w.add_mesh(mid, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    }
    let sb = discrete.add_sphere(0.2, 1.0, Vec3::new(0.0, 2.4, 0.0), BodyKind::Dynamic);
    let cb = ccd.add_sphere(0.2, 1.0, Vec3::new(0.0, 2.4, 0.0), BodyKind::Dynamic);
    let si = discrete.body_index(sb).unwrap();
    let ci = ccd.body_index(cb).unwrap();
    for (w, i) in [(&mut discrete, si), (&mut ccd, ci)] {
        w.bodies[i].restitution = 1.0;
        w.bodies[i].linear_damping = 0.0;
        w.bodies[i].set_velocity(Vec3::new(0.0, -200.0, 0.0));
    }
    ccd.bodies[ci].ccd_enabled = true;
    let mut events = 0;
    for _ in 0..4 {
        discrete.step(1.0 / 60.0);
        ccd.step(1.0 / 60.0);
        events += ccd.event_count();
    }
    assert!(discrete.bodies[si].pos.y < -2.0, "discrete should tunnel: y={}", discrete.bodies[si].pos.y);
    assert!(ccd.bodies[ci].pos.y > 0.0, "CCD should stay above mesh floor: y={}", ccd.bodies[ci].pos.y);
    assert!(ccd.bodies[ci].vel.y > 0.0, "CCD should bounce: vy={}", ccd.bodies[ci].vel.y);
    assert!(events > 0, "CCD should emit contact event against mesh");
}

#[test]
fn fast_sphere_ccd_convex_hull_wall_prevents_tunneling() {
    let pts = [
        Vec3::new(-0.05, -5.0, -5.0), Vec3::new(0.05, -5.0, -5.0),
        Vec3::new(-0.05, 5.0, -5.0), Vec3::new(0.05, 5.0, -5.0),
        Vec3::new(-0.05, -5.0, 5.0), Vec3::new(0.05, -5.0, 5.0),
        Vec3::new(-0.05, 5.0, 5.0), Vec3::new(0.05, 5.0, 5.0),
    ];
    let mut discrete = World::new();
    let mut ccd = World::new();
    for w in [&mut discrete, &mut ccd] {
        w.gravity = Vec3::ZERO;
        w.sleep_enabled = false;
        let hid = w.add_hull_asset(&pts);
        assert_ne!(hid, 0);
        w.add_hull(hid, 1000.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    }
    let sb = discrete.add_sphere(0.2, 1.0, Vec3::new(-3.0, 0.0, 0.0), BodyKind::Dynamic);
    let cb = ccd.add_sphere(0.2, 1.0, Vec3::new(-3.0, 0.0, 0.0), BodyKind::Dynamic);
    let si = discrete.body_index(sb).unwrap();
    let ci = ccd.body_index(cb).unwrap();
    discrete.bodies[si].restitution = 1.0;
    discrete.bodies[si].linear_damping = 0.0;
    discrete.bodies[si].set_velocity(Vec3::new(200.0, 0.0, 0.0));
    ccd.bodies[ci].restitution = 1.0;
    ccd.bodies[ci].linear_damping = 0.0;
    ccd.bodies[ci].ccd_enabled = true;
    ccd.bodies[ci].set_velocity(Vec3::new(200.0, 0.0, 0.0));
    for _ in 0..4 {
        discrete.step(1.0 / 60.0);
        ccd.step(1.0 / 60.0);
    }
    assert!(discrete.bodies[si].pos.x > 1.0, "discrete should tunnel: x={}", discrete.bodies[si].pos.x);
    assert!(ccd.bodies[ci].pos.x < -0.1, "CCD should stop before hull wall: x={}", ccd.bodies[ci].pos.x);
    assert!(ccd.bodies[ci].vel.x < 0.0, "CCD should bounce: vx={}", ccd.bodies[ci].vel.x);
}

#[test]
fn fast_sphere_ccd_compound_wall_prevents_tunneling() {
    let parts: [(Shape, Vec3, Quat); 3] = [
        (Shape::Box { half: Vec3::new(0.05, 2.0, 5.0) }, Vec3::new(0.0, -4.0, 0.0), Quat::IDENTITY),
        (Shape::Box { half: Vec3::new(0.05, 2.0, 5.0) }, Vec3::new(0.0, 0.0, 0.0), Quat::IDENTITY),
        (Shape::Box { half: Vec3::new(0.05, 2.0, 5.0) }, Vec3::new(0.0, 4.0, 0.0), Quat::IDENTITY),
    ];
    let mut discrete = World::new();
    let mut ccd = World::new();
    for w in [&mut discrete, &mut ccd] {
        w.gravity = Vec3::ZERO;
        w.sleep_enabled = false;
        let cid = w.add_compound_asset(&parts);
        assert_ne!(cid, 0);
        w.add_compound(cid, Vec3::new(0.05, 6.0, 5.0), 1000.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    }
    let sb = discrete.add_sphere(0.2, 1.0, Vec3::new(-3.0, 0.0, 0.0), BodyKind::Dynamic);
    let cb = ccd.add_sphere(0.2, 1.0, Vec3::new(-3.0, 0.0, 0.0), BodyKind::Dynamic);
    let si = discrete.body_index(sb).unwrap();
    let ci = ccd.body_index(cb).unwrap();
    discrete.bodies[si].restitution = 1.0;
    discrete.bodies[si].linear_damping = 0.0;
    discrete.bodies[si].set_velocity(Vec3::new(200.0, 0.0, 0.0));
    ccd.bodies[ci].restitution = 1.0;
    ccd.bodies[ci].linear_damping = 0.0;
    ccd.bodies[ci].ccd_enabled = true;
    ccd.bodies[ci].set_velocity(Vec3::new(200.0, 0.0, 0.0));
    for _ in 0..4 {
        discrete.step(1.0 / 60.0);
        ccd.step(1.0 / 60.0);
    }
    assert!(discrete.bodies[si].pos.x > 1.0, "discrete should tunnel: x={}", discrete.bodies[si].pos.x);
    assert!(ccd.bodies[ci].pos.x < -0.1, "CCD should stop before compound wall: x={}", ccd.bodies[ci].pos.x);
    assert!(ccd.bodies[ci].vel.x < 0.0, "CCD should bounce: vx={}", ccd.bodies[ci].vel.x);
}

#[test]
fn sweep_sphere_assets_toi_and_normal_are_accurate() {
    let idx: [u32; 6] = [0, 1, 2, 3, 4, 5];
    let mut w = World::new();
    let mid = w.add_mesh_asset(&mesh_floor_verts(), &idx);
    let mesh_body = Body::new(
        Shape::TriangleMesh { id: mid, half: Vec3::new(4.6, 0.0001, 4.6) },
        1000.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static, 1, 0,
    );
    let hit = sweep_sphere_assets(Vec3::new(0.0, 2.0, 0.0), 0.1, Vec3::new(0.0, -3.0, 0.0), &mesh_body, &w.assets);
    let (t, n) = hit.expect("mesh sweep should hit");
    assert!((t - 1.9 / 3.0).abs() < 0.005, "mesh TOI t={}", t);
    assert!((n.y + 1.0).abs() < 0.02, "mesh normal n={:?}", n);

    let hid = w.add_hull_asset(&[
        Vec3::new(-0.05, -5.0, -5.0), Vec3::new(0.05, -5.0, -5.0),
        Vec3::new(-0.05, 5.0, -5.0), Vec3::new(0.05, 5.0, -5.0),
        Vec3::new(-0.05, -5.0, 5.0), Vec3::new(0.05, -5.0, 5.0),
        Vec3::new(-0.05, 5.0, 5.0), Vec3::new(0.05, 5.0, 5.0),
    ]);
    let hull_body = Body::new(
        Shape::ConvexHull { id: hid, half: Vec3::new(0.05, 5.0, 5.0) },
        1000.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static, 2, 0,
    );
    let hit = sweep_sphere_assets(Vec3::new(-2.0, 0.0, 0.0), 0.1, Vec3::new(3.0, 0.0, 0.0), &hull_body, &w.assets);
    let (t, n) = hit.expect("hull sweep should hit");
    assert!((t - 1.85 / 3.0).abs() < 0.005, "hull TOI t={}", t);
    assert!((n.x - 1.0).abs() < 0.02, "hull normal n={:?}", n);

    let cid = w.add_compound_asset(&[(
        Shape::Box { half: Vec3::new(0.05, 5.0, 5.0) },
        Vec3::ZERO,
        Quat::IDENTITY,
    )]);
    let comp_body = Body::new(
        Shape::Compound { id: cid, half: Vec3::new(0.05, 5.0, 5.0) },
        1000.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static, 3, 0,
    );
    let hit = sweep_sphere_assets(Vec3::new(-2.0, 0.0, 0.0), 0.1, Vec3::new(3.0, 0.0, 0.0), &comp_body, &w.assets);
    let (t, n) = hit.expect("compound sweep should hit");
    assert!((t - 1.85 / 3.0).abs() < 0.005, "compound TOI t={}", t);
    assert!((n.x - 1.0).abs() < 0.02, "compound normal n={:?}", n);
}

#[test]
fn ccd_assets_respects_collision_filter() {
    let idx: [u32; 6] = [0, 1, 2, 3, 4, 5];
    let mut w = World::new();
    w.gravity = Vec3::ZERO;
    w.sleep_enabled = false;
    let mid = w.add_mesh_asset(&mesh_floor_verts(), &idx);
    w.add_mesh(mid, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    let b = w.add_sphere(0.2, 1.0, Vec3::new(0.0, 3.0, 0.0), BodyKind::Dynamic);
    let bi = w.body_index(b).unwrap();
    w.bodies[bi].ccd_enabled = true;
    w.bodies[bi].filter_mask = 0;
    w.bodies[bi].set_velocity(Vec3::new(0.0, -120.0, 0.0));
    for _ in 0..4 {
        w.step(1.0 / 60.0);
    }
    assert!(w.bodies[bi].pos.y < -2.0, "filtered CCD target should not block: y={}", w.bodies[bi].pos.y);
}

#[test]
fn ccd_assets_deterministic_replay() {
    let idx: [u32; 6] = [0, 1, 2, 3, 4, 5];
    let run = || -> Vec<(f32, f32, f32)> {
        let mut w = World::new();
        w.gravity = Vec3::new(0.0, -9.81, 0.0);
        w.sleep_enabled = false;
        let mid = w.add_mesh_asset(&mesh_floor_verts(), &idx);
        w.add_mesh(mid, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
        let hid = w.add_hull_asset(&[
            Vec3::new(-0.2, -1.0, -1.0), Vec3::new(0.2, -1.0, -1.0),
            Vec3::new(-0.2, 1.0, -1.0), Vec3::new(0.2, 1.0, -1.0),
            Vec3::new(-0.2, -1.0, 1.0), Vec3::new(0.2, -1.0, 1.0),
            Vec3::new(-0.2, 1.0, 1.0), Vec3::new(0.2, 1.0, 1.0),
        ]);
        w.add_hull(hid, 1000.0, Vec3::new(3.0, 1.0, 0.0), Quat::IDENTITY, BodyKind::Static);
        let cid = w.add_compound_asset(&[(
            Shape::Box { half: Vec3::new(0.2, 1.0, 1.0) },
            Vec3::ZERO, Quat::IDENTITY,
        )]);
        w.add_compound(cid, Vec3::new(0.2, 1.0, 1.0), 1000.0, Vec3::new(-3.0, 1.0, 0.0), Quat::IDENTITY, BodyKind::Static);
        let b = w.add_sphere(0.15, 1.0, Vec3::new(0.0, 4.0, 0.0), BodyKind::Dynamic);
        let bi = w.body_index(b).unwrap();
        w.bodies[bi].ccd_enabled = true;
        w.bodies[bi].restitution = 0.8;
        w.bodies[bi].set_velocity(Vec3::new(60.0, -90.0, 25.0));
        let mut trace = Vec::new();
        for _ in 0..90 {
            w.step(1.0 / 60.0);
            let p = w.bodies[bi].pos;
            trace.push((p.x, p.y, p.z));
        }
        trace
    };
    assert_eq!(run(), run());
}
