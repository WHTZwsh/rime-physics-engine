use crate::assets::{Assets, CompoundPart, HullAsset, MeshAsset};
use crate::body::{Body, BodyKind};
use crate::math::{Quat, Vec3};
use crate::shape::Shape;

pub fn sweep_sphere(pos: Vec3, radius: f32, disp: Vec3, target: &Body) -> Option<(f32, Vec3)> {
    sweep_sphere_assets(pos, radius, disp, target, &Assets::default())
}

pub fn sweep_sphere_assets(pos: Vec3, radius: f32, disp: Vec3, target: &Body, assets: &Assets) -> Option<(f32, Vec3)> {
    if disp.len_sq() <= 1e-14 || !(radius > 0.0) {
        return None;
    }
    match target.shape {
        Shape::Sphere { radius: br } => sweep_sphere_sphere(pos, radius, disp, target.pos, br),
        Shape::Box { half } => sweep_sphere_box(pos, radius, disp, target.pos, target.rot, half),
        Shape::Capsule { radius: br, half_height } => {
            sweep_sphere_capsule(pos, radius, disp, target.pos, target.rot, br, half_height)
        }
        Shape::Cylinder { radius: br, half_height } => {
            sweep_sphere_cylinder(pos, radius, disp, target.pos, target.rot, br, half_height)
        }
        Shape::ConvexHull { id, half } => {
            let hull = assets.hull(id)?;
            let inv = target.rot.conjugate();
            let p = inv.rotate(pos - target.pos);
            let v = inv.rotate(disp);
            slab_enter(p, v, half.abs() + Vec3::splat(radius))?;
            let (t, n_local) = first_t_convex(0.0, 1.0, |t| {
                let (sd, to_hull) = hull_sdf_local(p + v * t, hull);
                (sd - radius, to_hull)
            })?;
            Some((t, target.rot.rotate(n_local).normalized()))
        }
        Shape::TriangleMesh { id, half, .. } => {
            let mesh = assets.mesh(id)?;
            let inv = target.rot.conjugate();
            let p = inv.rotate(pos - target.pos);
            let v = inv.rotate(disp);
            slab_enter(p, v, half.abs() + Vec3::splat(radius))?;
            let (t, n_local) = sweep_sphere_mesh_local(p, v, radius, mesh)?;
            Some((t, target.rot.rotate(n_local).normalized()))
        }
        Shape::Compound { id, .. } => {
            let parts = assets.compound(id)?;
            sweep_sphere_compound(pos, radius, disp, target, parts, assets)
        }
    }
}

fn hull_sdf_local(q: Vec3, hull: &HullAsset) -> (f32, Vec3) {
    let sup = |d: Vec3| -> Vec3 {
        let mut best = hull.points[0];
        let mut bd = best.dot(d);
        for p in hull.points.iter().skip(1) {
            let dd = p.dot(d);
            if dd > bd {
                bd = dd;
                best = *p;
            }
        }
        best
    };
    let g = crate::gjk::gjk(
        &|d: Vec3| {
            let l = d.len();
            if l > 1e-12 { q + d * (1e-6 / l) } else { q }
        },
        &sup,
    );
    if !g.intersect && g.distance > 1e-4 {
        let delta = g.point_b - q;
        let n = if delta.len_sq() > 1e-12 { delta.normalized() } else { Vec3::new(0.0, 1.0, 0.0) };
        (g.distance, n)
    } else {
        let mut best = (f32::MAX, Vec3::new(0.0, 1.0, 0.0));
        for k in 0..14 {
            let d = crate::world::sample_dir(k);
            let sp = sup(d);
            let depth = (sp - q).dot(d);
            if depth < best.0 {
                best = (depth, d);
            }
        }
        (-best.0.max(0.0), -best.1)
    }
}

fn sweep_sphere_compound(
    pos: Vec3,
    radius: f32,
    disp: Vec3,
    target: &Body,
    parts: &[CompoundPart],
    assets: &Assets,
) -> Option<(f32, Vec3)> {
    let mut best: Option<(f32, Vec3)> = None;
    for part in parts {
        let wp = target.pos + target.rot.rotate(part.pos);
        let wr = (target.rot.mul(part.rot)).normalize();
        let mut pb = Body::new(part.shape, 1.0, wp, wr, BodyKind::Static, 0, 0);
        pb.update_aabb();
        if let Some((t, n)) = sweep_sphere_assets(pos, radius, disp, &pb, assets) {
            if best.map_or(true, |(bt, _)| t < bt) {
                best = Some((t, n));
            }
        }
    }
    best
}

fn sweep_sphere_mesh_local(p: Vec3, v: Vec3, radius: f32, mesh: &MeshAsset) -> Option<(f32, Vec3)> {
    let r2 = radius * radius;
    let swept_min = p.min(p + v) - Vec3::splat(radius);
    let swept_max = p.max(p + v) + Vec3::splat(radius);
    let mut best: Option<(f32, Vec3)> = None;
    let mut stack: Vec<u32> = Vec::with_capacity(64);
    stack.push(0);
    while let Some(ni) = stack.pop() {
        let node = mesh.nodes[ni as usize];
        if node.max.x < swept_min.x || node.min.x > swept_max.x
            || node.max.y < swept_min.y || node.min.y > swept_max.y
            || node.max.z < swept_min.z || node.min.z > swept_max.z
        {
            continue;
        }
        if node.count > 0 {
            for k in node.start..(node.start + node.count) {
                let tri = mesh.tris[k as usize];
                if ((tri[1] - tri[0]).cross(tri[2] - tri[0])).len_sq() < 1e-18 {
                    continue;
                }
                if let Some((t, n)) = first_t_convex(0.0, 1.0, |t| {
                    let q = p + v * t;
                    let (closest, _) = crate::world::closest_on_triangle_full(q, tri[0], tri[1], tri[2]);
                    let delta = closest - q;
                    let d2 = delta.len_sq();
                    let n = if d2 > 1e-12 { delta * (1.0 / d2.sqrt()) } else { Vec3::new(0.0, 1.0, 0.0) };
                    (d2 - r2, n)
                }) {
                    if best.map_or(true, |(bt, _)| t < bt) {
                        best = Some((t, n));
                        if t <= 1e-6 {
                            return best;
                        }
                    }
                }
            }
        } else {
            stack.push(node.left);
            stack.push(node.right);
        }
    }
    best
}

fn first_t_convex<F>(lo0: f32, hi0: f32, f: F) -> Option<(f32, Vec3)>
where
    F: Fn(f32) -> (f32, Vec3),
{
    let (v0, n0) = f(lo0);
    if v0 <= 0.0 {
        return Some((lo0, n0));
    }
    let phi = 0.61803398875f32;
    let mut a = lo0;
    let mut b = hi0;
    let mut c = b - phi * (b - a);
    let mut d = a + phi * (b - a);
    let mut fc = f(c).0;
    let mut fd = f(d).0;
    for _ in 0..44 {
        if fc < fd {
            b = d;
            d = c;
            fd = fc;
            c = b - phi * (b - a);
            fc = f(c).0;
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + phi * (b - a);
            fd = f(d).0;
        }
    }
    let t_min = 0.5 * (a + b);
    if f(t_min).0 > 0.0 {
        return None;
    }
    let mut lo = lo0;
    let mut hi = t_min;
    for _ in 0..24 {
        let mid = 0.5 * (lo + hi);
        if f(mid).0 <= 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    let (_, n) = f(hi);
    Some((hi, if n.len_sq() > 1e-12 { n.normalized() } else { Vec3::new(0.0, 1.0, 0.0) }))
}

/// 圆柱有符号距离（局部坐标）。
pub(crate) fn cylinder_sdf_local(q: Vec3, radius: f32, half_height: f32) -> f32 {
    let rad = (q.x * q.x + q.z * q.z).sqrt();
    let dx = rad - radius.max(0.0);
    let dy = q.y.abs() - half_height.max(0.0);
    let ox = dx.max(0.0);
    let oy = dy.max(0.0);
    if ox > 0.0 || oy > 0.0 {
        (ox * ox + oy * oy).sqrt()
    } else {
        dx.max(dy)
    }
}

fn sweep_sphere_cylinder(pos: Vec3, radius: f32, disp: Vec3, center: Vec3, rot: Quat, br: f32, half_height: f32) -> Option<(f32, Vec3)> {
    let inv = rot.conjugate();
    let p = inv.rotate(pos - center);
    let v = inv.rotate(disp);
    let f2 = |t: f32| cylinder_sdf_local(p + v * t, br, half_height) - radius;
    if f2(0.0) <= 0.0 {
        let n_local = crate::world::cyl_outward_local(p, br, half_height);
        return Some((0.0, rot.rotate(-n_local)));
    }
    let ext = Vec3::new(br + radius, half_height.max(0.0) + radius, br + radius);
    let mut lo = slab_enter(p, v, ext)?.max(0.0);
    let mut hi = 1.0f32;
    let mut found = false;
    for k in 0..32 {
        let t = lo + (hi - lo) * (k as f32 / 32.0);
        if f2(t) <= 0.0 {
            hi = t;
            found = true;
            break;
        }
        lo = t;
    }
    if !found {
        return None;
    }
    for _ in 0..18 {
        let mid = 0.5 * (lo + hi);
        if f2(mid) <= 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    let q = p + v * hi;
    let rad = (q.x * q.x + q.z * q.z).sqrt();
    let (rx, rz) = if rad > 1e-9 { (q.x / rad, q.z / rad) } else { (1.0, 0.0) };
    let dx = rad - br;
    let dy = q.y.abs() - half_height.max(0.0);
    let sgn = if q.y >= 0.0 { 1.0 } else { -1.0 };
    let n_local = if dx > 0.0 || dy > 0.0 {
        let c = Vec3::new(rx * dx.max(0.0), sgn * dy.max(0.0), rz * dx.max(0.0));
        let l = c.len();
        if l > 1e-9 { c * (1.0 / l) } else { Vec3::new(0.0, sgn, 0.0) }
    } else if dx >= dy {
        Vec3::new(rx, 0.0, rz)
    } else {
        Vec3::new(0.0, sgn, 0.0)
    };
    let n = rot.rotate(-n_local);
    Some((hi, if n.len_sq() > 1e-12 { n.normalized() } else { Vec3::new(0.0, 1.0, 0.0) }))
}

/// 胶囊有符号距离（局部坐标）：到轴线段的距离减去半径。
pub(crate) fn capsule_sdf_local(q: Vec3, half_height: f32, radius: f32) -> f32 {
    let h = half_height.max(0.0);
    let clamped = Vec3::new(q.x, q.y.clamp(-h, h), q.z);
    (q - clamped).len() - radius.max(0.0)
}

fn sweep_sphere_capsule(pos: Vec3, radius: f32, disp: Vec3, center: Vec3, rot: Quat, br: f32, half_height: f32) -> Option<(f32, Vec3)> {
    let inv = rot.conjugate();
    let p = inv.rotate(pos - center);
    let v = inv.rotate(disp);
    let f = |t: f32| capsule_sdf_local(p + v * t, half_height, br + radius);
    if f(0.0) <= 0.0 {
        let h = half_height.max(0.0);
        let clamped = Vec3::new(p.x, p.y.clamp(-h, h), p.z);
        let mut n_local = (p - clamped).normalized();
        if !(n_local.len_sq() > 1e-12) {
            n_local = Vec3::new(0.0, 1.0, 0.0);
        }
        return Some((0.0, rot.rotate(-n_local)));
    }
    // 外接 AABB（半径为 capsule 半径 + 源球半径）求进入下界，再粗扫 + 二分细化。
    let ext = Vec3::new(br, half_height.max(0.0) + br, br) + Vec3::splat(radius);
    let mut lo = slab_enter(p, v, ext)?.max(0.0);
    let mut hi = 1.0f32;
    let mut found = false;
    for k in 0..32 {
        let t = lo + (hi - lo) * (k as f32 / 32.0);
        if f(t) <= 0.0 {
            hi = t;
            found = true;
            break;
        }
        lo = t;
    }
    if !found {
        return None;
    }
    for _ in 0..18 {
        let mid = 0.5 * (lo + hi);
        if f(mid) <= 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    let h = half_height.max(0.0);
    let q = p + v * hi;
    let clamped = Vec3::new(q.x, q.y.clamp(-h, h), q.z);
    let delta = q - clamped;
    let n_local = if delta.len_sq() > 1e-12 { delta.normalized() } else { Vec3::new(0.0, 1.0, 0.0) };
    let n = rot.rotate(-n_local);
    Some((hi, if n.len_sq() > 1e-12 { n.normalized() } else { Vec3::new(0.0, 1.0, 0.0) }))
}

fn sweep_sphere_sphere(pos: Vec3, radius: f32, disp: Vec3, center: Vec3, br: f32) -> Option<(f32, Vec3)> {
    let p = pos - center;
    let r = radius + br;
    let c = p.len_sq() - r * r;
    if c <= 0.0 {
        return Some((0.0, if p.len_sq() > 1e-12 { -p.normalized() } else { Vec3::new(0.0, 1.0, 0.0) }));
    }
    let a = disp.len_sq();
    let b = p.dot(disp);
    let disc = b * b - a * c;
    if disc < 0.0 {
        return None;
    }
    let t = (-b - disc.sqrt()) / a;
    if !(0.0..=1.0).contains(&t) {
        return None;
    }
    let q = p + disp * t;
    let n = if q.len_sq() > 1e-12 { -q.normalized() } else { Vec3::new(0.0, 1.0, 0.0) };
    Some((t, n))
}

fn sign(v: f32) -> f32 {
    if v >= 0.0 { 1.0 } else { -1.0 }
}

/// 盒体有符号距离（局部坐标）：外部为正，内部为负。
pub(crate) fn box_sdf(q: Vec3, half: Vec3) -> f32 {
    let dx = q.x.abs() - half.x;
    let dy = q.y.abs() - half.y;
    let dz = q.z.abs() - half.z;
    let ox = dx.max(0.0);
    let oy = dy.max(0.0);
    let oz = dz.max(0.0);
    if ox > 0.0 || oy > 0.0 || oz > 0.0 {
        (ox * ox + oy * oy + oz * oz).sqrt()
    } else {
        dx.max(dy).max(dz)
    }
}

/// 盒体表面外法线（从盒指向查询点，局部坐标）。
pub(crate) fn box_outward(q: Vec3, half: Vec3) -> Vec3 {
    let dx = q.x.abs() - half.x;
    let dy = q.y.abs() - half.y;
    let dz = q.z.abs() - half.z;
    let ox = dx.max(0.0);
    let oy = dy.max(0.0);
    let oz = dz.max(0.0);
    if ox > 0.0 || oy > 0.0 || oz > 0.0 {
        let v = Vec3::new(sign(q.x) * ox, sign(q.y) * oy, sign(q.z) * oz);
        v.normalized()
    } else if dx >= dy && dx >= dz {
        Vec3::new(sign(q.x), 0.0, 0.0)
    } else if dy >= dz {
        Vec3::new(0.0, sign(q.y), 0.0)
    } else {
        Vec3::new(0.0, 0.0, sign(q.z))
    }
}

/// 射线与膨胀 AABB 的进入时间，返回 [0, 1] 内的下界。
fn slab_enter(p: Vec3, v: Vec3, ext: Vec3) -> Option<f32> {
    let mut tmin = 0.0f32;
    let mut tmax = 1.0f32;
    for i in 0..3 {
        let pi = p.component(i);
        let vi = v.component(i);
        let e = ext.component(i);
        if vi.abs() < 1e-9 {
            if pi.abs() > e {
                return None;
            }
        } else {
            let mut t1 = (-e - pi) / vi;
            let mut t2 = (e - pi) / vi;
            if t1 > t2 {
                core::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return None;
            }
        }
    }
    Some(tmin)
}

fn sweep_sphere_box(pos: Vec3, radius: f32, disp: Vec3, center: Vec3, rot: Quat, half: Vec3) -> Option<(f32, Vec3)> {
    let inv = rot.conjugate();
    let h = half.abs();
    let p = inv.rotate(pos - center);
    let v = inv.rotate(disp);
    let f = |t: f32| box_sdf(p + v * t, h) - radius;
    if f(0.0) <= 0.0 {
        return Some((0.0, rot.rotate(-box_outward(p, h))));
    }
    // 线段两端都在盒外时仍可能穿洞，先以膨胀 AABB 求进入下界。
    let mut lo = slab_enter(p, v, h + Vec3::splat(radius))?.max(0.0);
    let mut hi = 1.0f32;
    let mut found = false;
    // 粗扫寻找第一次变号区间，再二分细化；迭代次数固定保证确定性。
    // 32 个样本足够覆盖薄壁掠射场景，仍保持 O(1)。
    for k in 0..32 {
        let t = lo + (hi - lo) * (k as f32 / 32.0);
        if f(t) <= 0.0 {
            hi = t;
            found = true;
            break;
        }
        lo = t;
    }
    if !found {
        return None;
    }
    for _ in 0..18 {
        let mid = 0.5 * (lo + hi);
        if f(mid) <= 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    let n_local = -box_outward(p + v * hi, h);
    let n = rot.rotate(n_local);
    Some((hi, if n.len_sq() > 1e-12 { n.normalized() } else { Vec3::new(0.0, 1.0, 0.0) }))
}
