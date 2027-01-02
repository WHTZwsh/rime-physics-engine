use rime::body::BodyKind;
use rime::math::{Quat, Vec3};
use rime::world::World;
use std::time::Instant;

/// 多岛场景：每组含独立静态底板 + 5×5×5 盒堆。
/// 8 组互不相连，接触流形约 1000（≥ 512 阈值），应进入真正的岛屿并行。
fn multi_island(parallel: bool, threads: u32) -> World {
    let mut w = World::new();
    for g in 0..8 {
        let gx = (g % 4) as f32 * 9.0 - 13.5;
        let gz = (g / 4) as f32 * 9.0 - 4.5;
        w.add_box(
            Vec3::new(2.8, 0.25, 2.8),
            1000.0,
            Vec3::new(gx, -0.25, gz),
            Quat::IDENTITY,
            BodyKind::Static,
        );
        for layer in 0..5 {
            for x in 0..5 {
                for z in 0..5 {
                    let p = Vec3::new(
                        gx + (x as f32 - 2.0) * 1.05,
                        0.49 + layer as f32 * 0.99,
                        gz + (z as f32 - 2.0) * 1.05,
                    );
                    w.add_box(Vec3::new(0.5, 0.5, 0.5), 50.0, p, Quat::IDENTITY, BodyKind::Dynamic);
                }
            }
        }
    }
    w.parallel_enabled = parallel;
    w.parallel_threads = threads;
    w
}

/// 单岛场景：同一块大底板上 10×10×6 盒堆（接触流形 ≥ 512 但只有 1 个连通分量）。
fn single_island(parallel: bool) -> World {
    let mut w = World::new();
    w.add_box(
        Vec3::new(6.0, 0.25, 6.0),
        1000.0,
        Vec3::new(0.0, -0.25, 0.0),
        Quat::IDENTITY,
        BodyKind::Static,
    );
    for layer in 0..6 {
        for x in 0..10 {
            for z in 0..10 {
                let p = Vec3::new(
                    (x as f32 - 4.5) * 1.05,
                    0.49 + layer as f32 * 0.99,
                    (z as f32 - 4.5) * 1.05,
                );
                w.add_box(Vec3::new(0.5, 0.5, 0.5), 50.0, p, Quat::IDENTITY, BodyKind::Dynamic);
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
        for v in [
            b.pos.x, b.pos.y, b.pos.z, b.vel.x, b.vel.y, b.vel.z, b.rot.w, b.rot.x, b.rot.y,
            b.rot.z, b.ang_vel.x, b.ang_vel.y, b.ang_vel.z,
        ] {
            out.push(v.to_bits());
        }
    }
    out
}

#[test]
fn multi_island_parallel_branch_is_exercised_and_bitwise_identical() {
    let mut s = multi_island(false, 2);
    let mut p = multi_island(true, 2);
    let mut max_contacts = 0usize;
    let mut max_islands = 0u32;
    for _ in 0..12 {
        s.step(1.0 / 60.0);
        p.step(1.0 / 60.0);
        max_contacts = max_contacts.max(s.contact_count());
        max_islands = max_islands.max(p.parallel_last_islands);
    }
    assert!(max_contacts >= 512, "scene must exceed the 512 manifold threshold: {}", max_contacts);
    // 关键：并行分支确实被触发（1.0.0 的测试场景从未进入该分支）
    assert!(p.parallel_solves > 0, "parallel branch was never entered");
    assert!(p.parallel_last_islands >= 2, "expected at least 2 islands, got {}", p.parallel_last_islands);
    assert_eq!(p.parallel_last_threads, 2);
    assert_eq!(s.parallel_solves, 0, "serial world must never touch the parallel path");
    assert!(max_islands >= 2);
    assert_eq!(
        snapshot_bits(&s),
        snapshot_bits(&p),
        "multi-island parallel result must be bitwise identical to serial"
    );
}

#[test]
fn single_island_falls_back_to_serial_without_creating_threads() {
    let mut s = single_island(false);
    let mut p = single_island(true);
    let mut max_contacts = 0usize;
    for _ in 0..6 {
        s.step(1.0 / 60.0);
        p.step(1.0 / 60.0);
        max_contacts = max_contacts.max(s.contact_count());
    }
    assert!(max_contacts >= 512, "single island must still exceed the threshold: {}", max_contacts);
    // 单一连通分量无法并行：应回退串行，而不是为 1 个岛白建线程
    assert_eq!(p.parallel_solves, 0, "single island should fall back to the serial path");
    assert_eq!(p.parallel_last_islands, 0);
    assert_eq!(snapshot_bits(&s), snapshot_bits(&p));
}

/// 手动基准：cargo test --release --test parallel_v12 -- --ignored --nocapture
#[test]
#[ignore]
fn parallel_speedup_report() {
    for threads in [2u32, 4] {
        let mut s = multi_island(false, threads);
        let mut p = multi_island(true, threads);
        // 预热
        s.step(1.0 / 60.0);
        p.step(1.0 / 60.0);
        let rounds = 40;
        let t0 = Instant::now();
        for _ in 0..rounds {
            s.step(1.0 / 60.0);
        }
        let serial = t0.elapsed().as_secs_f64() / rounds as f64 * 1e3;
        let t1 = Instant::now();
        for _ in 0..rounds {
            p.step(1.0 / 60.0);
        }
        let parallel = t1.elapsed().as_secs_f64() / rounds as f64 * 1e3;
        println!(
            "threads={} islands={} bodies={} contacts={} serial={:.3} ms/step parallel={:.3} ms/step speedup={:.2}x",
            threads,
            p.parallel_last_islands,
            p.body_count(),
            p.contact_count(),
            serial,
            parallel,
            serial / parallel
        );
    }
}
