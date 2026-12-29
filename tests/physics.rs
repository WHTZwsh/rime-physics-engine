use rime::{BodyKind, Quat, Vec3, World};

fn floor(w: &mut World) -> u32 {
    let id = w.add_box(
        Vec3::new(50.0, 0.5, 50.0),
        1000.0,
        Vec3::new(0.0, -0.5, 0.0),
        Quat::IDENTITY,
        BodyKind::Static,
    );
    let i = w.body_index(id).unwrap();
    w.bodies[i].friction = 0.5;
    w.bodies[i].restitution = 0.0;
    id
}

#[test]
fn free_fall_matches_gravity() {
    let mut w = World::new();
    w.sleep_enabled = false;
    let b = w.add_sphere(0.5, 1.0, Vec3::new(0.0, 100.0, 0.0), BodyKind::Dynamic);
    let i = w.body_index(b).unwrap();
    w.bodies[i].linear_damping = 0.0;
    for _ in 0..120 {
        w.step(1.0 / 120.0);
    }
    let body = &w.bodies[i];
    assert!((body.vel.y - (-9.81)).abs() < 0.02, "vy={}", body.vel.y);
    let expect = 100.0 - 0.5 * 9.81 * 1.0 * (1.0 + 1.0 / 120.0);
    assert!((body.pos.y - expect).abs() < 0.02, "y={} expect={}", body.pos.y, expect);
    assert!(body.pos.x.abs() < 1e-6 && body.pos.z.abs() < 1e-6);
}

#[test]
fn bounce_restitution_and_energy() {
    let mut w = World::new();
    w.sleep_enabled = false;
    floor(&mut w);
    let b = w.add_sphere(0.5, 1.0, Vec3::new(0.0, 3.0, 0.0), BodyKind::Dynamic);
    let i = w.body_index(b).unwrap();
    w.bodies[i].linear_damping = 0.0;
    w.bodies[i].angular_damping = 0.0;
    w.bodies[i].restitution = 0.9;
    w.bodies[i].friction = 0.0;
    let mut max_after = 0.0f32;
    let mut hit = false;
    let mut events = 0;
    for _ in 0..600 {
        w.step(1.0 / 240.0);
        for e in 0..w.event_count() {
            let ev = w.event(e).unwrap();
            if ev.body_a == b || ev.body_b == b {
                events += 1;
                if (ev.body_a == b && ev.body_b != b) || (ev.body_b == b && ev.body_a != b) {
                    hit = true;
                }
            }
        }
        if hit {
            max_after = max_after.max(w.bodies[i].pos.y);
        }
    }
    assert!(events >= 1, "no contact event");
    let expect_peak = 0.5 + 0.9 * 0.9 * 2.5;
    assert!((max_after - expect_peak).abs() < 0.2, "peak={} expect={}", max_after, expect_peak);
}

#[test]
fn elastic_bounce_conserves_energy() {
    let mut w = World::new();
    w.sleep_enabled = false;
    floor(&mut w);
    let b = w.add_sphere(0.25, 2.0, Vec3::new(0.0, 4.0, 0.0), BodyKind::Dynamic);
    let i = w.body_index(b).unwrap();
    w.bodies[i].linear_damping = 0.0;
    w.bodies[i].angular_damping = 0.0;
    w.bodies[i].restitution = 1.0;
    w.bodies[i].friction = 0.0;
    let mut peaks = Vec::new();
    let mut cur_max = w.bodies[i].pos.y;
    let mut hits = 0usize;
    for _ in 0..2400 {
        w.step(1.0 / 240.0);
        cur_max = cur_max.max(w.bodies[i].pos.y);
        let mut touched = false;
        for e in 0..w.event_count() {
            let ev = w.event(e).unwrap();
            if ev.body_a == b || ev.body_b == b {
                touched = true;
            }
        }
        if touched {
            hits += 1;
            peaks.push(cur_max);
            cur_max = w.bodies[i].pos.y;
        }
    }
    assert!(hits >= 2, "hits={} peaks={:?}", hits, peaks);
    let h0 = 4.0 - 0.25;
    for p in peaks.iter().skip(1) {
        let ratio = (*p - 0.25) / h0;
        assert!((ratio - 1.0).abs() < 0.08, "peak={} ratio={}", p, ratio);
    }
}

#[test]
fn sliding_sphere_reaches_rolling_without_slipping() {
    let mut w = World::new();
    w.sleep_enabled = false;
    floor(&mut w);
    let fi = w.body_index(1).unwrap();
    w.bodies[fi].friction = 0.6;
    let b = w.add_sphere(0.5, 800.0, Vec3::new(0.0, 0.5, 0.0), BodyKind::Dynamic);
    let i = w.body_index(b).unwrap();
    w.bodies[i].friction = 0.6;
    w.bodies[i].linear_damping = 0.0;
    w.bodies[i].angular_damping = 0.0;
    w.bodies[i].restitution = 0.0;
    for _ in 0..60 {
        w.step(1.0 / 120.0);
    }
    w.bodies[i].set_velocity(Vec3::new(5.0, 0.0, 0.0));
    for _ in 0..480 {
        w.step(1.0 / 120.0);
    }
    let vx = w.bodies[i].vel.x;
    let wz = w.bodies[i].ang_vel.z;
    let expect = 5.0 * 5.0 / 7.0;
    assert!((vx - expect).abs() < 0.35, "vx={} expect={}", vx, expect);
    assert!((wz + vx / 0.5).abs() < 0.6, "wz={} vx={}", wz, vx);
    assert!(w.bodies[i].pos.y > 0.45 && w.bodies[i].pos.y < 0.56, "y={}", w.bodies[i].pos.y);
}

#[test]
fn stack_of_boxes_is_stable() {
    let mut w = World::new();
    floor(&mut w);
    let mut ids = Vec::new();
    for k in 0..3 {
        let id = w.add_box(
            Vec3::new(0.5, 0.5, 0.5),
            50.0,
            Vec3::new(0.0, 0.5 + k as f32 * 1.0, 0.0),
            Quat::IDENTITY,
            BodyKind::Dynamic,
        );
        ids.push(id);
    }
    for _ in 0..600 {
        w.step(1.0 / 120.0);
    }
    let top = w.body_index(*ids.last().unwrap()).unwrap();
    let y = w.bodies[top].pos.y;
    assert!((y - 2.5).abs() < 0.05, "top y={}", y);
    assert!(w.bodies[top].pos.x.abs() < 0.05 && w.bodies[top].pos.z.abs() < 0.05, "drift {:?}", w.bodies[top].pos);
    for _ in 0..120 {
        w.step(1.0 / 120.0);
    }
    let top = w.body_index(*ids.last().unwrap()).unwrap();
    assert!(w.bodies[top].pos.y > 2.44, "collapsed y={}", w.bodies[top].pos.y);
}

#[test]
fn sphere_box_side_collision_impulse() {
    let mut w = World::new();
    w.sleep_enabled = false;
    w.gravity = Vec3::ZERO;
    let bx = w.add_box(Vec3::new(0.5, 2.0, 2.0), 1000.0, Vec3::new(3.0, 0.0, 0.0), Quat::IDENTITY, BodyKind::Static);
    let i = w.body_index(bx).unwrap();
    w.bodies[i].restitution = 0.5;
    w.bodies[i].friction = 0.0;
    let sp = w.add_sphere(0.5, 1.0, Vec3::new(0.0, 0.0, 0.0), BodyKind::Dynamic);
    let si = w.body_index(sp).unwrap();
    w.bodies[si].linear_damping = 0.0;
    w.bodies[si].restitution = 0.5;
    w.bodies[si].friction = 0.0;
    w.bodies[si].set_velocity(Vec3::new(4.0, 0.0, 0.0));
    for _ in 0..120 {
        w.step(1.0 / 120.0);
    }
    let b = &w.bodies[si];
    assert!(b.vel.x < -1.0, "vx={}", b.vel.x);
    assert!(b.pos.x < 2.0, "x={}", b.pos.x);
    assert!(b.vel.y.abs() < 0.1 && b.vel.z.abs() < 0.1);
}

#[test]
fn box_slides_down_frictionless_ramp() {
    let mut w = World::new();
    w.sleep_enabled = false;
    let ang = 30.0f32.to_radians();
    let q = Quat::new((ang * 0.5).cos(), 0.0, 0.0, (ang * 0.5).sin());
    let n = q.rotate(Vec3::new(0.0, 1.0, 0.0));
    let t = q.rotate(Vec3::new(1.0, 0.0, 0.0));
    let ramp = w.add_box(Vec3::new(12.0, 0.5, 4.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), q, BodyKind::Static);
    let ri = w.body_index(ramp).unwrap();
    w.bodies[ri].friction = 0.0;
    w.bodies[ri].restitution = 0.0;
    let pos = Vec3::new(0.0, -0.5, 0.0) + n * 0.75;
    let bx = w.add_box(Vec3::new(0.25, 0.25, 0.25), 50.0, pos, q, BodyKind::Dynamic);
    let bi = w.body_index(bx).unwrap();
    w.bodies[bi].friction = 0.0;
    w.bodies[bi].restitution = 0.0;
    w.bodies[bi].linear_damping = 0.0;
    w.bodies[bi].angular_damping = 0.0;
    for _ in 0..120 {
        w.step(1.0 / 120.0);
    }
    let b = &w.bodies[bi];
    let speed = b.vel.len();
    let along = b.vel.dot(t);
    assert!((speed - 4.9).abs() < 0.45, "speed={} along={} t={:?} v={:?}", speed, along, t, b.vel);
    assert!(along < -0.99 * speed, "not sliding down along -tangent: v={:?}", b.vel);
    let nv = b.vel.dot(n);
    assert!(nv.abs() < 0.15, "lifted off plane: vn={} v={:?}", nv, b.vel);
}

#[test]
fn box_rests_on_inclined_plane_with_friction() {
    let mut w = World::new();
    let ang = 25.0f32.to_radians();
    let q = Quat::new((ang * 0.5).cos(), 0.0, 0.0, (ang * 0.5).sin());
    let n = q.rotate(Vec3::new(0.0, 1.0, 0.0));
    let ramp = w.add_box(Vec3::new(12.0, 0.5, 4.0), 1000.0, Vec3::new(0.0, -0.5, 0.0), q, BodyKind::Static);
    let ri = w.body_index(ramp).unwrap();
    w.bodies[ri].friction = 0.9;
    let pos = Vec3::new(0.0, -0.5, 0.0) + n * 0.75;
    let bx = w.add_box(Vec3::new(0.25, 0.25, 0.25), 50.0, pos, q, BodyKind::Dynamic);
    let bi = w.body_index(bx).unwrap();
    w.bodies[bi].friction = 0.9;
    w.bodies[bi].restitution = 0.0;
    let start = w.bodies[bi].pos;
    for _ in 0..240 {
        w.step(1.0 / 120.0);
    }
    let end = w.bodies[bi].pos;
    let moved = (end - start).len();
    assert!(moved < 0.06, "crept {:.4} m, pos={:?}", moved, end);
}

#[test]
fn sleep_and_wake() {
    let mut w = World::new();
    floor(&mut w);
    let b = w.add_sphere(0.5, 1000.0, Vec3::new(0.0, 0.5, 0.0), BodyKind::Dynamic);
    let i = w.body_index(b).unwrap();
    for _ in 0..600 {
        w.step(1.0 / 120.0);
    }
    assert!(w.bodies[i].sleeping, "should be sleeping");
    assert!(w.bodies[i].vel.len() < 1e-6);
    w.bodies[i].set_velocity(Vec3::new(1.0, 0.0, 0.0));
    assert!(!w.bodies[i].sleeping, "should wake on velocity set");
}

#[test]
fn removed_handle_is_invalid_and_slots_reuse() {
    let mut w = World::new();
    let a = w.add_sphere(0.5, 1.0, Vec3::new(0.0, 0.0, 0.0), BodyKind::Dynamic);
    assert!(w.remove_body(a));
    assert!(w.body_index(a).is_none());
    assert!(!w.remove_body(a));
    let b = w.add_sphere(0.5, 1.0, Vec3::new(0.0, 0.0, 0.0), BodyKind::Dynamic);
    assert_ne!(a, b);
    assert!(w.body_index(b).is_some());
    assert_eq!(w.body_count(), 1);
}

#[test]
fn no_nan_under_stress() {
    let mut w = World::new();
    floor(&mut w);
    let mut rng: u32 = 12345;
    let mut next = || {
        rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
        (rng >> 8) as f32 / 16777216.0
    };
    for k in 0..60 {
        let x = (next() - 0.5) * 4.0;
        let z = (next() - 0.5) * 4.0;
        let s = 0.15 + next() * 0.35;
        let id = if k % 3 == 0 {
            w.add_sphere(s, 50.0, Vec3::new(x, 1.0 + k as f32 * 0.6, z), BodyKind::Dynamic)
        } else {
            let q = Quat::new(next() - 0.5, next() - 0.5, next() - 0.5, next() - 0.5);
            w.add_box(Vec3::new(s, s * 0.7, s * 0.9), 50.0, Vec3::new(x, 1.0 + k as f32 * 0.6, z), q, BodyKind::Dynamic)
        };
        assert_ne!(id, 0);
    }
    for _ in 0..600 {
        w.step(1.0 / 60.0);
    }
    for b in &w.bodies {
        assert!(b.alive);
        assert!(b.pos.x.is_finite() && b.pos.y.is_finite() && b.pos.z.is_finite(), "{:?}", b.pos);
        assert!(b.vel.x.is_finite() && b.vel.y.is_finite() && b.vel.z.is_finite(), "{:?}", b.vel);
        assert!(b.pos.y > -1.0, "fell through floor: {:?}", b.pos);
    }
}

#[test]
fn warm_starting_stabilizes_tall_stack() {
    let build = |warm: bool| {
        let mut w = World::new();
        w.warm_start_enabled = warm;
        floor(&mut w);
        let mut ids = Vec::new();
        for k in 0..8 {
            ids.push(w.add_box(
                Vec3::new(0.5, 0.5, 0.5),
                50.0,
                Vec3::new(0.0, 0.5 + k as f32, 0.0),
                Quat::IDENTITY,
                BodyKind::Dynamic,
            ));
        }
        for _ in 0..600 {
            w.step(1.0 / 120.0);
        }
        let top = w.body_index(*ids.last().unwrap()).unwrap();
        (w.bodies[top].pos.y, w.bodies[top].pos.x.abs() + w.bodies[top].pos.z.abs())
    };
    let (cold_y, cold_drift) = build(false);
    let (warm_y, warm_drift) = build(true);
    assert!(warm_y > 7.0, "warm stack collapsed: y={}", warm_y);
    assert!(warm_drift < 0.5, "warm stack drifted: {}", warm_drift);
    assert!(cold_y < warm_y - 1.0, "cold stack unexpectedly stable: cold_y={} warm_y={}", cold_y, warm_y);
    assert!(cold_drift > warm_drift * 2.0, "cold drift unexpectedly small: cold={} warm={}", cold_drift, warm_drift);
}

#[test]
fn warm_start_can_be_disabled() {
    let mut w = World::new();
    w.warm_start_enabled = false;
    floor(&mut w);
    let b = w.add_sphere(0.5, 100.0, Vec3::new(0.0, 0.5, 0.0), BodyKind::Dynamic);
    for _ in 0..240 {
        w.step(1.0 / 120.0);
    }
    let i = w.body_index(b).unwrap();
    assert!(w.bodies[i].pos.y > 0.45 && w.bodies[i].pos.y < 0.60, "y={}", w.bodies[i].pos.y);
    assert!(w.bodies[i].vel.len() < 0.05, "vel={:?}", w.bodies[i].vel);
}

#[test]
fn sleeping_body_wakes_with_fresh_aabb() {
    let mut w = World::new();
    floor(&mut w);
    let a = w.add_box(Vec3::new(0.5, 0.5, 0.5), 50.0, Vec3::new(0.0, 0.5, 0.0), Quat::IDENTITY, BodyKind::Dynamic);
    let ai = w.body_index(a).unwrap();
    for _ in 0..600 {
        w.step(1.0 / 120.0);
    }
    assert!(w.bodies[ai].sleeping, "body should be sleeping");
    w.bodies[ai].set_position(Vec3::new(10.0, 0.5, 0.0));
    w.bodies[ai].wake();
    for _ in 0..60 {
        w.step(1.0 / 120.0);
    }
    assert!(w.bodies[ai].aabb_min.x > 9.0 && w.bodies[ai].aabb_max.x < 11.0, "stale aabb {:?} {:?}", w.bodies[ai].aabb_min, w.bodies[ai].aabb_max);
}

#[test]
fn non_positive_density_is_rejected() {
    let mut w = World::new();
    assert_eq!(w.add_sphere(0.5, 0.0, Vec3::ZERO, BodyKind::Dynamic), 0);
    assert_eq!(w.add_sphere(0.5, -1.0, Vec3::ZERO, BodyKind::Dynamic), 0);
    assert_eq!(w.add_sphere(0.5, f32::NAN, Vec3::ZERO, BodyKind::Dynamic), 0);
    assert_eq!(w.add_box(Vec3::new(0.5, 0.5, 0.5), 0.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic), 0);
    assert_eq!(w.add_box(Vec3::new(0.5, 0.5, 0.5), -3.0, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic), 0);
    assert_eq!(w.add_box(Vec3::new(0.5, 0.5, 0.5), f32::INFINITY, Vec3::ZERO, Quat::IDENTITY, BodyKind::Dynamic), 0);
    assert_eq!(w.body_count(), 0);
    assert_ne!(w.add_sphere(0.5, 1.0, Vec3::ZERO, BodyKind::Dynamic), 0);
    assert_ne!(w.add_sphere(0.5, 0.0, Vec3::ZERO, BodyKind::Static), 0);
}

#[test]
fn disabling_sleep_wakes_sleeping_bodies() {
    let mut w = World::new();
    floor(&mut w);
    let b = w.add_sphere(0.5, 1000.0, Vec3::new(0.0, 0.5, 0.0), BodyKind::Dynamic);
    let i = w.body_index(b).unwrap();
    for _ in 0..600 {
        w.step(1.0 / 120.0);
    }
    assert!(w.bodies[i].sleeping, "body should sleep first");
    w.set_sleep_enabled(false);
    assert!(!w.sleep_enabled);
    assert!(!w.bodies[i].sleeping, "disabling sleep must wake resting bodies");
    for _ in 0..60 {
        w.step(1.0 / 120.0);
    }
    assert!(!w.bodies[i].sleeping, "body must stay awake while sleep is disabled");
    assert!((w.bodies[i].pos.y - 0.5).abs() < 0.05, "y={}", w.bodies[i].pos.y);
}

#[test]
fn warm_start_runtime_switch_controls_stack_stability() {
    let mut w = World::new();
    assert!(w.warm_start_enabled);
    w.set_warm_start_enabled(false);
    assert!(!w.warm_start_enabled);
    floor(&mut w);
    let mut ids = Vec::new();
    for k in 0..8 {
        ids.push(w.add_box(
            Vec3::new(0.5, 0.5, 0.5),
            50.0,
            Vec3::new(0.0, 0.5 + k as f32, 0.0),
            Quat::IDENTITY,
            BodyKind::Dynamic,
        ));
    }
    for _ in 0..600 {
        w.step(1.0 / 120.0);
    }
    let top = w.body_index(*ids.last().unwrap()).unwrap();
    assert!(w.bodies[top].pos.y < 3.0, "ruined stack y={}", w.bodies[top].pos.y);
}
