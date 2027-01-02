use rime::body::BodyKind;
use rime::math::{Quat, Vec3};
use rime::shape::Shape;
use rime::world::World;

#[test]
fn compound_sphere_ring_rests_on_mesh_floor() {
    let mut w = World::new();
    let verts: [f32; 18] = [
        -4.6, 0.0, -4.6, 4.6, 0.0, 4.6, 4.6, 0.0, -4.6,
        -4.6, 0.0, -4.6, -4.6, 0.0, 4.6, 4.6, 0.0, 4.6,
    ];
    let idx: [u32; 6] = [0, 1, 2, 3, 4, 5];
    let mid = w.add_mesh_asset(&verts, &idx);
    w.add_mesh(mid, Vec3::ZERO, Quat::IDENTITY, BodyKind::Static);
    let parts: Vec<(Shape, Vec3, Quat)> = (0..8).map(|i| {
        let a = i as f32 / 8.0 * std::f32::consts::TAU;
        (Shape::Sphere { radius: 0.1 }, Vec3::new(0.15 * a.cos(), 0.0, 0.15 * a.sin()), Quat::IDENTITY)
    }).collect();
    let cid = w.add_compound_asset(&parts);
    let body = w.add_compound(cid, Vec3::new(0.25, 0.1, 0.25), 1000.0, Vec3::new(0.0, 0.8, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let mut min_y = 10.0f32;
    for _ in 0..180 {
        w.step(1.0 / 60.0);
        let y = w.bodies[w.body_index(body).unwrap()].pos.y;
        if y < min_y { min_y = y; }
    }
    let y = w.bodies[w.body_index(body).unwrap()].pos.y;
    assert!(y > 0.05 && y < 0.16, "compound ring should rest on mesh floor, y={} min={}", y, min_y);
}
