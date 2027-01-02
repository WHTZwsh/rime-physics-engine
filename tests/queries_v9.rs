use rime::body::BodyKind;
use rime::math::{Quat, Vec3};
use rime::world::{EVENT_KIND_BEGIN, EVENT_KIND_END, World};

#[test]
fn raycast_all_returns_sorted_hits() {
    let mut w = World::new();
    let far = w.add_sphere(0.5, 1.0, Vec3::new(5.0, 0.0, 0.0), BodyKind::Static);
    let near = w.add_sphere(0.5, 1.0, Vec3::new(2.0, 0.0, 0.0), BodyKind::Static);
    let mut hits = Vec::new();
    let n = w.raycast_all(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), 100.0, &mut hits);
    assert_eq!(n, 2);
    assert_eq!(hits[0].handle, near);
    assert_eq!(hits[1].handle, far);
    assert!(hits[0].t < hits[1].t);
    // 单命中版本与多命中首个一致
    let first = w.raycast(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), 100.0).unwrap();
    assert_eq!(first.handle, hits[0].handle);
    assert!((first.t - hits[0].t).abs() < 1e-5);
    // 限制 max_t 只命中近处
    let n2 = w.raycast_all(Vec3::new(-5.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), 7.0, &mut hits);
    assert_eq!(n2, 1);
    assert_eq!(hits[0].handle, near);
    // 无命中
    assert_eq!(w.raycast_all(Vec3::new(0.0, 10.0, 0.0), Vec3::new(0.0, 1.0, 0.0), 5.0, &mut hits), 0);
    // 非法输入
    assert_eq!(w.raycast_all(Vec3::ZERO, Vec3::ZERO, 1.0, &mut hits), 0);
    assert_eq!(w.raycast_all(Vec3::new(f32::NAN, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), 1.0, &mut hits), 0);
}

#[test]
fn overlap_sphere_finds_exact_shapes() {
    let mut w = World::new();
    let sph = w.add_sphere(0.5, 1.0, Vec3::new(0.0, 0.0, 0.0), BodyKind::Static);
    let cap = w.add_capsule(0.3, 0.4, 1.0, Vec3::new(2.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let bx = w.add_box(Vec3::new(0.5, 0.5, 0.5), 1.0, Vec3::new(4.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let mut out = Vec::new();

    // 与球相交
    assert_eq!(w.overlap_sphere(Vec3::new(0.4, 0.0, 0.0), 0.2, &mut out), 1);
    assert_eq!(out[0], sph);
    // 球心在形状内部（SDF<0 <= r）
    assert_eq!(w.overlap_sphere(Vec3::new(0.0, 0.0, 0.0), 0.0, &mut out), 1);
    // 与胶囊端帽相切
    assert_eq!(w.overlap_sphere(Vec3::new(2.0, 0.65, 0.0), 0.05, &mut out), 1);
    assert_eq!(out[0], cap);
    // 分离
    assert_eq!(w.overlap_sphere(Vec3::new(2.0, 1.2, 0.0), 0.3, &mut out), 0);
    // 盒面相接
    assert_eq!(w.overlap_sphere(Vec3::new(3.35, 0.0, 0.0), 0.2, &mut out), 1);
    assert_eq!(out[0], bx);
    // 多命中：同时覆盖球体（表面 0.5）与胶囊体（段 x=2.0 距 1.1，减半径 0.3 = 0.8）
    assert_eq!(w.overlap_sphere(Vec3::new(0.9, 0.0, 0.0), 0.8, &mut out), 2);
    // 非法输入
    assert_eq!(w.overlap_sphere(Vec3::new(f32::NAN, 0.0, 0.0), 1.0, &mut out), 0);
    assert_eq!(w.overlap_sphere(Vec3::ZERO, -1.0, &mut out), 0);
}

#[test]
fn overlap_aabb_is_broadphase_level() {
    let mut w = World::new();
    let a = w.add_sphere(0.5, 1.0, Vec3::new(0.0, 0.0, 0.0), BodyKind::Static);
    let b = w.add_box(Vec3::new(0.5, 0.5, 0.5), 1.0, Vec3::new(3.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let mut out = Vec::new();
    assert_eq!(w.overlap_aabb(Vec3::new(-1.0, -1.0, -1.0), Vec3::new(0.2, 0.2, 0.2), &mut out), 1);
    assert_eq!(out[0], a);
    assert_eq!(w.overlap_aabb(Vec3::new(2.2, -1.0, -1.0), Vec3::new(4.0, 1.0, 1.0), &mut out), 1);
    assert_eq!(out[0], b);
    assert_eq!(w.overlap_aabb(Vec3::new(-1.0, -1.0, -1.0), Vec3::new(4.0, 1.0, 1.0), &mut out), 2);
    assert_eq!(w.overlap_aabb(Vec3::new(10.0, 10.0, 10.0), Vec3::new(11.0, 11.0, 11.0), &mut out), 0);
    // min > max 视为空
    assert_eq!(w.overlap_aabb(Vec3::new(5.0, 0.0, 0.0), Vec3::new(4.0, 1.0, 1.0), &mut out), 0);
}

#[test]
fn sensor_reports_begin_and_end() {
    let mut w = World::new();
    w.add_box(Vec3::new(0.2, 2.0, 2.0), 1000.0, Vec3::new(3.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let s = w.add_sphere(0.3, 1.0, Vec3::new(0.0, 0.0, 0.0), BodyKind::Dynamic);
    let bi = w.body_index(s).unwrap();
    w.bodies[bi].sensor = true;
    w.bodies[bi].vel = Vec3::new(4.0, 0.0, 0.0);

    let mut saw_begin = false;
    let mut saw_end = false;
    for step in 0..90 {
        w.step(1.0 / 60.0);
        for i in 0..w.event_info_count() {
            let e = w.event_info(i).unwrap();
            if e.body_a == s || e.body_b == s {
                if e.kind == EVENT_KIND_BEGIN && !saw_begin {
                    saw_begin = true;
                    assert!(e.nx.abs() > 0.9, "begin normal along travel: {:?}", (e.nx, e.ny, e.nz));
                }
                if e.kind == EVENT_KIND_END {
                    saw_end = true;
                    // end 事件只标识分离对，冲量为 0
                    assert_eq!(e.normal_impulse, 0.0);
                }
            }
        }
        let _ = step;
        if saw_end {
            break;
        }
    }
    assert!(saw_begin, "begin event expected");
    assert!(saw_end, "end event expected after sensor passes through");
}

#[test]
fn contact_begin_only_emitted_once_per_pair() {
    // 持续接触不重复触发 begin
    let mut w = World::new();
    w.add_box(Vec3::new(20.0, 0.5, 20.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY, BodyKind::Static);
    let b = w.add_sphere(0.5, 1.0, Vec3::new(0.0, 1.0, 0.0), BodyKind::Dynamic);
    {
        let bi = w.body_index(b).unwrap();
        w.bodies[bi].restitution = 0.0;
    }
    let mut begins = 0;
    for _ in 0..30 {
        w.step(1.0 / 60.0);
        for i in 0..w.event_info_count() {
            let e = w.event_info(i).unwrap();
            if e.kind == EVENT_KIND_BEGIN && (e.body_a == b || e.body_b == b) {
                begins += 1;
            }
        }
    }
    assert!(begins >= 1);
    // 落地瞬间可能有一次位置校正导致的短暂重接触，但不应持续 spam
    assert!(begins <= 3, "begin should not spam: {}", begins);
}
