use crate::body::{Body, BodyKind};
use crate::math::{Mat3, Quat, Vec3};
use crate::assets::{support_world, Assets};
use crate::gjk::{epa, gjk};
use crate::shape::Shape;

pub const MAX_CONTACTS: usize = 4;

#[derive(Clone, Copy, Debug)]
pub struct ContactPoint {
    pub ra: Vec3,
    pub rb: Vec3,
    pub penetration: f32,
    pub mass_n: f32,
    pub mass_t: [f32; 2],
    pub bias: f32,
    pub bias_pos: f32,
    pub normal_impulse: f32,
    pub tangent_impulse: [f32; 2],
    pub pseudo_impulse: f32,
}

impl ContactPoint {
    pub const ZERO: ContactPoint = ContactPoint {
        ra: Vec3::ZERO,
        rb: Vec3::ZERO,
        penetration: 0.0,
        mass_n: 0.0,
        mass_t: [0.0, 0.0],
        bias: 0.0,
        bias_pos: 0.0,
        normal_impulse: 0.0,
        tangent_impulse: [0.0, 0.0],
        pseudo_impulse: 0.0,
    };
}

#[derive(Clone, Copy, Debug)]
pub struct Manifold {
    pub a: u32,
    pub b: u32,
    pub normal: Vec3,
    pub tangent: [Vec3; 2],
    pub points: [ContactPoint; MAX_CONTACTS],
    pub count: usize,
    pub friction: f32,
    pub static_friction: f32,
    pub restitution: f32,
}

impl Manifold {
    pub fn new(a: u32, b: u32, normal: Vec3, friction: f32, static_friction: f32, restitution: f32) -> Manifold {
        Manifold {
            a,
            b,
            normal,
            tangent: tangent_basis(normal),
            points: [ContactPoint::ZERO; MAX_CONTACTS],
            count: 0,
            friction,
            static_friction,
            restitution,
        }
    }
}

#[inline]
pub fn tangent_basis(n: Vec3) -> [Vec3; 2] {
    let t1 = if n.x.abs() > 0.57735026 {
        Vec3::new(n.y, -n.x, 0.0).normalized()
    } else {
        Vec3::new(0.0, n.z, -n.y).normalized()
    };
    let t2 = n.cross(t1);
    [t1, t2]
}

struct RawManifold {
    normal: Vec3,
    count: usize,
    points: [(Vec3, f32); MAX_CONTACTS],
}

impl RawManifold {
    fn new(normal: Vec3) -> RawManifold {
        RawManifold {
            normal,
            count: 0,
            points: [(Vec3::ZERO, 0.0); MAX_CONTACTS],
        }
    }

    fn push(&mut self, p: Vec3, pen: f32) {
        if self.count < MAX_CONTACTS {
            self.points[self.count] = (p, pen);
            self.count += 1;
            return;
        }
        let mut min_i = 0;
        for i in 1..MAX_CONTACTS {
            if self.points[i].1 < self.points[min_i].1 {
                min_i = i;
            }
        }
        if pen > self.points[min_i].1 {
            self.points[min_i] = (p, pen);
        }
    }
}

pub fn collide(a: &Body, ai: u32, b: &Body, bi: u32, assets: &Assets) -> Option<Manifold> {
    let raw = collide_raw_shapes(a, b, assets)?;
    let friction = (a.friction * b.friction).sqrt();
    let static_friction = if a.static_friction > 0.0 || b.static_friction > 0.0 {
        let sa = if a.static_friction > 0.0 { a.static_friction } else { a.friction };
        let sb = if b.static_friction > 0.0 { b.static_friction } else { b.friction };
        (sa * sb).sqrt().max(friction)
    } else {
        friction
    };
    let mut m = Manifold::new(ai, bi, raw.normal, friction, static_friction, a.restitution.max(b.restitution));
    for i in 0..raw.count {
        let (p, pen) = raw.points[i];
        m.points[i] = ContactPoint {
            ra: p - a.pos,
            rb: p - b.pos,
            penetration: pen.max(0.0),
            ..ContactPoint::ZERO
        };
    }
    m.count = raw.count;
    Some(m)
}

/// 形状级窄相入口：分发解析快速路径 / 通用 GJK-EPA / 复合形状 / 三角网格。
fn collide_raw_shapes(a: &Body, b: &Body, assets: &Assets) -> Option<RawManifold> {
    let a_comp = matches!(a.shape, Shape::Compound { .. });
    let b_comp = matches!(b.shape, Shape::Compound { .. });
    if a_comp || b_comp {
        return collide_compound(a, b, assets);
    }
    let a_mesh = a.shape.is_mesh();
    let b_mesh = b.shape.is_mesh();
    if a_mesh || b_mesh {
        if a_mesh && b_mesh {
            return None;
        }
        if a_mesh {
            // A=mesh, B=convex：先算 convex→mesh 法线，再翻转为 A→B
            let mut raw = collide_convex_mesh(b, a, assets)?;
            raw.normal = -raw.normal;
            return Some(raw);
        }
        return collide_convex_mesh(a, b, assets);
    }
    // 旧形状解析快速路径（sphere / box / capsule 两两）
    let fast = match (&a.shape, &b.shape) {
        (Shape::Sphere { radius: ra }, Shape::Sphere { radius: rb }) => collide_sphere_sphere(a, b, *ra, *rb),
        (Shape::Sphere { radius }, Shape::Box { half }) => collide_sphere_box(a, b, *radius, *half),
        (Shape::Box { half }, Shape::Sphere { radius }) => collide_box_sphere(a, b, *half, *radius),
        (Shape::Box { half: ha }, Shape::Box { half: hb }) => collide_box_box(a, b, *ha, *hb),
        (Shape::Sphere { radius }, Shape::Capsule { radius: cr, half_height: ch }) => {
            collide_sphere_capsule(a, b, *radius, *cr, *ch)
        }
        (Shape::Capsule { radius: cr, half_height: ch }, Shape::Sphere { radius }) => {
            collide_capsule_sphere(a, b, *cr, *ch, *radius)
        }
        (Shape::Capsule { radius: ca, half_height: ha }, Shape::Capsule { radius: cb, half_height: hb }) => {
            collide_capsule_capsule(a, b, *ca, *ha, *cb, *hb)
        }
        (Shape::Box { half }, Shape::Capsule { radius: cr, half_height: ch }) => {
            collide_box_capsule(a, b, *half, *cr, *ch)
        }
        (Shape::Capsule { radius: cr, half_height: ch }, Shape::Box { half }) => {
            collide_capsule_box(a, b, *cr, *ch, *half)
        }
        _ => {
            // 含圆柱 / 凸包等新形状：通用 GJK + EPA
            return collide_generic(&a.shape, a.pos, a.rot, &b.shape, b.pos, b.rot, assets);
        }
    };
    let _ = &a.shape;
    fast
}

/// 通用凸体对（GJK 距离 + EPA 深度）：单点流形，法线 A→B。
fn collide_generic(
    sa: &Shape,
    pa: Vec3,
    ra: Quat,
    sb: &Shape,
    pb: Vec3,
    rb: Quat,
    assets: &Assets,
) -> Option<RawManifold> {
    let sup_a = |d: Vec3| support_world(sa, pa, ra, d, assets);
    let sup_b = |d: Vec3| support_world(sb, pb, rb, d, assets);
    let mut raw = collide_support_pair_centered(&sup_a, &sup_b, Some(pa), Some(pb))?;
    // 多点流形扩展（特征点过滤法）：取两侧形状的表面代表点（顶点 / 圆周采样），
    // 凡是落入对方内部的点都是真实接触点；避免大平面接触退化为单角点。
    let n = raw.normal;
    let base_depth = raw.points[0].1;
    let (small_first, other_first) = if bound_radius(sa) <= bound_radius(sb) { (0, 1) } else { (1, 0) };
    let mut cands: Vec<(Vec3, f32)> = Vec::with_capacity(48);
    let mut pts: Vec<Vec3> = Vec::with_capacity(48);
    let collect = |slot: usize, cands: &mut Vec<(Vec3, f32)>, pts: &mut Vec<Vec3>| {
        pts.clear();
        let (shape, pos, rot, oshape, opos, orot) = if slot == 0 {
            (sa, pa, ra, sb, pb, rb)
        } else {
            (sb, pb, rb, sa, pa, ra)
        };
        feature_points(shape, pos, rot, assets, pts);
        for &p in pts.iter() {
            let (sd, _, _) = crate::world::shape_sdf_at(oshape, opos, orot, assets, p);
            if sd < -1e-4 && -sd < 8.0 {
                for c in cands.iter() {
                    if (c.0 - p).len() < 1e-3 {
                        return;
                    }
                }
                if cands.len() < 48 {
                    cands.push((p, -sd));
                }
            }
        }
    };
    collect(small_first, &mut cands, &mut pts);
    if cands.len() < 2 {
        collect(other_first, &mut cands, &mut pts);
    }
    // 剔除离群点：只保留与最深点深度同一量级（≤ 3×+slop）的接触点
    let _ = base_depth;
    if cands.len() >= 2 {
        cands.sort_by(|a, b| b.1.total_cmp(&a.1));
        let deepest = cands[0].1;
        let mut out = RawManifold::new(n);
        for &(p, pen) in cands.iter() {
            if pen > deepest * 3.0 + 0.02 && out.count > 0 {
                continue;
            }
            out.push(p, pen);
            if out.count >= MAX_CONTACTS {
                break;
            }
        }
        if out.count > 0 {
            raw = out;
        }
    }
    let _ = (small_first, other_first);
    Some(raw)
}

/// 形状的表面代表点（局部采样后转世界）：用于多点流形生成。
fn feature_points(shape: &Shape, pos: Vec3, rot: Quat, assets: &Assets, out: &mut Vec<Vec3>) {
    match *shape {
        Shape::Sphere { .. } => {
            // 球面接触为单点，交由 EPA 单点流形处理
        }
        Shape::Box { half } => {
            let h = half.abs();
            for sx in [-1.0f32, 1.0] {
                for sy in [-1.0f32, 1.0] {
                    for sz in [-1.0f32, 1.0] {
                        out.push(pos + rot.rotate(Vec3::new(sx * h.x, sy * h.y, sz * h.z)));
                    }
                }
            }
        }
        Shape::Capsule { radius, half_height } => {
            let axis = rot.to_mat3().col(1);
            let h = half_height.max(0.0);
            let r = radius.max(0.0);
            let helper = if axis.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
            let e1 = axis.cross(helper).normalized();
            let e2 = axis.cross(e1);
            for s in [-1.0f32, 1.0] {
                let c = pos + axis * (h * s);
                out.push(c + axis * (r * s));
                out.push(c + e1 * r);
                out.push(c - e1 * r);
                out.push(c + e2 * r);
                out.push(c - e2 * r);
            }
        }
        Shape::Cylinder { radius, half_height } => {
            let axis = rot.to_mat3().col(1);
            let h = half_height.max(0.0);
            let r = radius.max(0.0);
            let helper = if axis.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
            let e1 = axis.cross(helper).normalized();
            let e2 = axis.cross(e1);
            for s in [-1.0f32, 1.0] {
                let c = pos + axis * (h * s);
                out.push(c); // 端盖圆心
                for k in 0..8 {
                    let a = k as f32 * core::f32::consts::FRAC_PI_4;
                    out.push(c + (e1 * a.cos() + e2 * a.sin()) * r);
                }
            }
        }
        Shape::ConvexHull { id, .. } => {
            if let Some(hull) = assets.hull(id) {
                for p in hull.points.iter().take(48) {
                    out.push(pos + rot.rotate(*p));
                }
            }
        }
        Shape::Compound { id, .. } => {
            if let Some(parts) = assets.compound(id) {
                for part in parts {
                    let wp = pos + rot.rotate(part.pos);
                    let wr = (rot.mul(part.rot)).normalize();
                    feature_points(&part.shape, wp, wr, assets, out);
                }
            }
        }
        Shape::TriangleMesh { .. } => {}
    }
}

fn bound_radius(s: &Shape) -> f32 {
    match *s {
        Shape::Sphere { radius } => radius.abs(),
        Shape::Box { half } => half.abs().len(),
        Shape::Capsule { radius, half_height } => radius.abs() + half_height.abs(),
        Shape::Cylinder { radius, half_height } => (radius * radius + half_height * half_height).sqrt(),
        Shape::ConvexHull { half, .. } | Shape::TriangleMesh { half, .. } | Shape::Compound { half, .. } => half.abs().len(),
    }
}

/// 带回 refine 中心（各体近似质心）的窄相。
/// EPA 的接触点从 Minkowski 面顶点平均还原在大平面上不可靠（支撑点返回角点），
/// 因此改为：取两侧沿法线的支撑点中「距对方质心更近」的一侧，再沿法线内移半个穿透深度。
fn collide_support_pair_centered(
    sup_a: &dyn Fn(Vec3) -> Vec3,
    sup_b: &dyn Fn(Vec3) -> Vec3,
    center_a: Option<Vec3>,
    center_b: Option<Vec3>,
) -> Option<RawManifold> {
    let g = gjk(sup_a, sup_b);
    if !g.intersect {
        // 极浅接近：距离大于阈值视为分离
        if g.distance > 1e-3 {
            return None;
        }
        let d = g.point_a - g.point_b;
        if d.len_sq() < 1e-12 {
            return None;
        }
        let n_ab = d.normalized() * -1.0;
        let mut raw = RawManifold::new(n_ab);
        raw.push((g.point_a + g.point_b) * 0.5, 0.0);
        return Some(raw);
    }
    if let Some(e) = epa(sup_a, sup_b) {
        if e.depth.is_finite() && e.normal.len_sq() > 0.5 {
            let n = e.normal;
            let point = match (center_a, center_b) {
                (Some(ca), Some(cb)) => {
                    let pa = sup_a(n);
                    let pb = sup_b(n * -1.0);
                    // 距对方中心更近的一侧支撑点为锚，向重叠区内移半深度。
                    let da = (pa - cb).len_sq();
                    let db = (pb - ca).len_sq();
                    if da <= db { pa + n * (e.depth * 0.5) } else { pb + n * (e.depth * 0.5) }
                }
                _ => e.point,
            };
            let mut raw = RawManifold::new(n);
            raw.push(point, e.depth);
            return Some(raw);
        }
    }
    // EPA 退化兜底：给出零深度接触点（用质心连线作近似法线）
    let ca = sup_a(Vec3::new(1.0, 0.0, 0.0)) + sup_a(Vec3::new(-1.0, 0.0, 0.0));
    let cb = sup_b(Vec3::new(1.0, 0.0, 0.0)) + sup_b(Vec3::new(-1.0, 0.0, 0.0));
    let d = cb - ca;
    let n = if d.len_sq() > 1e-12 { d.normalized() } else { Vec3::new(0.0, 1.0, 0.0) };
    let mut raw = RawManifold::new(n);
    raw.push((ca + cb) * 0.25, 1e-4);
    Some(raw)
}

/// 凸体（A）对复合形状（B）或 复合对复合/任意：遍历部件、合并流形。
/// 复合部件对（单凸体 / 网格等）：网格部件走解析凸体-三角形路径，其余走通用 GJK/EPA。
fn collide_parts(
    sa: Shape, pa: Vec3, ra: Quat,
    sb: Shape, pb: Vec3, rb: Quat,
    assets: &Assets,
) -> Option<RawManifold> {
    let a_mesh = sa.is_mesh();
    let b_mesh = sb.is_mesh();
    if a_mesh || b_mesh {
        if a_mesh && b_mesh {
            return None;
        }
        let ca = Body::new(sa, 1.0, pa, ra, BodyKind::Static, 1, 0);
        let cb = Body::new(sb, 1.0, pb, rb, BodyKind::Static, 2, 0);
        return if a_mesh {
            let mut raw = collide_convex_mesh(&cb, &ca, assets)?;
            raw.normal = -raw.normal;
            Some(raw)
        } else {
            collide_convex_mesh(&ca, &cb, assets)
        };
    }
    collide_generic(&sa, pa, ra, &sb, pb, rb, assets)
}

fn collide_compound(a: &Body, b: &Body, assets: &Assets) -> Option<RawManifold> {
    let a_parts: Vec<(Shape, Vec3, Quat)> = match a.shape {
        Shape::Compound { id, .. } => match assets.compound(id) {
            Some(parts) => parts.iter().map(|p| (p.shape, a.pos + a.rot.rotate(p.pos), (a.rot.mul(p.rot)).normalize())).collect(),
            None => return None,
        },
        _ => vec![(a.shape, a.pos, a.rot)],
    };
    let b_parts: Vec<(Shape, Vec3, Quat)> = match b.shape {
        Shape::Compound { id, .. } => match assets.compound(id) {
            Some(parts) => parts.iter().map(|p| (p.shape, b.pos + b.rot.rotate(p.pos), (b.rot.mul(p.rot)).normalize())).collect(),
            None => return None,
        },
        _ => vec![(b.shape, b.pos, b.rot)],
    };
    let mut out: Option<RawManifold> = None;
    for (sa, pa, ra) in &a_parts {
        for (sb, pb, rb) in &b_parts {
            if let Some(raw) = collide_parts(*sa, *pa, *ra, *sb, *pb, *rb, assets) {
                match &mut out {
                    None => out = Some(raw),
                    Some(acc) => {
                        // 合并：最深接触的法线为主法线，累加各部件接触点（上限 MAX_CONTACTS）
                        if raw.normal.dot(acc.normal) < 0.5 {
                            // 法线差异大（分属不同面）：仍取最深法线的部件
                            if raw.points[0].1 > acc.points[0].1 {
                                let keep_pts = acc.points;
                                let keep_n = acc.count;
                                *acc = raw;
                                for i in 0..keep_n {
                                    acc.push(keep_pts[i].0, keep_pts[i].1);
                                }
                            } else {
                                acc.push(raw.points[0].0, raw.points[0].1);
                            }
                        } else {
                            if raw.points[0].1 > acc.points[0].1 {
                                acc.normal = raw.normal;
                            }
                            for i in 0..raw.count {
                                acc.push(raw.points[i].0, raw.points[i].1);
                            }
                        }
                    }
                }
            }
        }
    }
    out
}

/// 凸体（A）对单个三角形（世界坐标，B=网格面）的接触检测。
/// 直接基于特征点/顶点过滤（不依赖 EPA，薄片形状不会能量化退化）：
/// ① 凸体的表面代表点落到网格面背侧（沿面法线负侧）→ 接触；
/// ② 三角形顶点/边中点嵌入凸体内部 → 接触（SDF 判据）。
/// 结果写入 out_pts，法线写入 out_normal（A→B 约定：从凸体指向网格）。
fn collide_convex_triangle(
    convex: &Body,
    w0: Vec3,
    w1: Vec3,
    w2: Vec3,
    assets: &Assets,
    out_pts: &mut Vec<(Vec3, f32)>,
    out_normal: &mut Vec3,
) -> bool {
    out_pts.clear();
    let tri_n_raw = (w1 - w0).cross(w2 - w0);
    let ln = tri_n_raw.len();
    if ln < 1e-12 {
        return false;
    }
    let tri_n = tri_n_raw * (1.0 / ln);
    // 网格为单面碰撞：三角形按顶点逆时针缠绕定义外侧法线 n_face（右手定则）。
    let n_face = tri_n;
    let mut best_pen = 0.0f32;
    let mut best_n = -n_face;

    // ① 球体：解析球 vs 三角
    if let Shape::Sphere { radius } = convex.shape {
        let q = crate::world::closest_on_triangle_full(convex.pos, w0, w1, w2).0;
        let d = convex.pos - q;
        let dist = d.len();
        let r = radius.max(0.0);
        if dist < r {
            let pen = r - dist;
            // 法线 A(球)→B(网格)：从球心指向最近三角点
            let n_a_to_b = if dist > 1e-9 {
                -(d * (1.0 / dist))
            } else {
                -n_face
            };
            out_pts.push((q, pen));
            *out_normal = n_a_to_b;
            return true;
        }
        return false;
    }

    // ② 凸体特征点（表面代表点）穿到网格面背侧
    let mut pts: Vec<Vec3> = Vec::with_capacity(48);
    feature_points(&convex.shape, convex.pos, convex.rot, assets, &mut pts);
    for &p in pts.iter() {
        let plane_d = (p - w0).dot(n_face);
        if plane_d < 0.0 {
            // 投影落在三角形内（用最近点是否等于投影判断）
            let closest = crate::world::closest_on_triangle_full(p, w0, w1, w2).0;
            let proj = p - n_face * plane_d;
            if (closest - proj).len() <= 2e-3 {
                let pen = -plane_d;
                if pen > best_pen {
                    best_pen = pen;
                    best_n = -n_face;
                }
                out_pts.push((p, pen));
            }
        }
    }
    // ③ 三角形顶点 / 边中点嵌入凸体内部
    let tri_pts = [w0, w1, w2, (w0 + w1) * 0.5, (w1 + w2) * 0.5, (w2 + w0) * 0.5];
    for &p in tri_pts.iter() {
        let (sd, n_sdf, _) = crate::world::shape_sdf_at(&convex.shape, convex.pos, convex.rot, assets, p);
        if sd < -1e-4 {
            let pen = -sd;
            if pen > best_pen {
                best_pen = pen;
                best_n = -n_sdf; // 从凸体指向落在其内部的网格点
            }
            out_pts.push((p, pen));
        }
    }
    if out_pts.is_empty() {
        return false;
    }
    out_pts.sort_by(|a, b| b.1.total_cmp(&a.1));
    out_pts.truncate(MAX_CONTACTS);
    *out_normal = best_n;
    true
}

/// 凸体（A）对静态三角网格（B）：BVH 遍历 + 每叶三角形走 GJK-EPA，合并为单法线流形。
fn collide_convex_mesh(convex: &Body, mesh_body: &Body, assets: &Assets) -> Option<RawManifold> {
    let mesh_id = match mesh_body.shape {
        Shape::TriangleMesh { id, .. } => id,
        _ => return None,
    };
    let mesh = assets.mesh(mesh_id)?;
    let mpos = mesh_body.pos;
    let mrot = mesh_body.rot;
    // 凸体世界 AABB（用于遍历剪枝）
    let ca_min = convex.aabb_min;
    let ca_max = convex.aabb_max;
    let mut hits: [(Vec3, f32, Vec3); MAX_CONTACTS] = [(Vec3::ZERO, 0.0, Vec3::ZERO); MAX_CONTACTS];
    let mut hit_count = 0usize;
    let mut best_pen = -1.0f32;
    let mut best_normal = Vec3::new(0.0, 1.0, 0.0);
    let mut stack: Vec<u32> = Vec::with_capacity(64);
    stack.push(0);
    let mut tri_pts: Vec<(Vec3, f32)> = Vec::with_capacity(4);
    let mut tri_normal = Vec3::new(0.0, 1.0, 0.0);
    while let Some(ni) = stack.pop() {
        let node = mesh.nodes[ni as usize];
        // 节点局部 AABB → 世界保守 AABB（8 角变换）
        let mut nmin = Vec3::splat(f32::MAX);
        let mut nmax = Vec3::splat(f32::MIN);
        for c in 0..8 {
            let corner = Vec3::new(
                if c & 1 == 0 { node.min.x } else { node.max.x },
                if c & 2 == 0 { node.min.y } else { node.max.y },
                if c & 4 == 0 { node.min.z } else { node.max.z },
            );
            let w = mpos + mrot.rotate(corner);
            nmin = nmin.min(w);
            nmax = nmax.max(w);
        }
        if ca_min.x > nmax.x || ca_max.x < nmin.x || ca_min.y > nmax.y || ca_max.y < nmin.y || ca_min.z > nmax.z || ca_max.z < nmin.z {
            continue;
        }
        if node.count > 0 {
            for k in node.start..(node.start + node.count) {
                let t = mesh.tris[k as usize];
                let w0 = mpos + mrot.rotate(t[0]);
                let w1 = mpos + mrot.rotate(t[1]);
                let w2 = mpos + mrot.rotate(t[2]);
                if collide_convex_triangle(convex, w0, w1, w2, assets, &mut tri_pts, &mut tri_normal) {
                    for &(p, pen) in tri_pts.iter() {
                        if pen > best_pen {
                            best_pen = pen;
                            best_normal = tri_normal;
                        }
                        if hit_count < MAX_CONTACTS {
                            hits[hit_count] = (p, pen, tri_normal);
                            hit_count += 1;
                        } else {
                            let mut mi = 0;
                            for i in 1..MAX_CONTACTS {
                                if hits[i].1 < hits[mi].1 {
                                    mi = i;
                                }
                            }
                            if pen > hits[mi].1 {
                                hits[mi] = (p, pen, tri_normal);
                            }
                        }
                    }
                }
            }
        } else {
            stack.push(node.left);
            stack.push(node.right);
        }
    }
    if hit_count == 0 {
        return None;
    }
    let mut raw = RawManifold::new(best_normal);
    for h in hits.iter().take(hit_count) {
        raw.push(h.0, h.1);
    }
    Some(raw)
}

/// 胶囊体段端点（世界坐标）：局部 Y 轴方向 ±half_height。
pub fn capsule_segment(body: &Body, half_height: f32) -> (Vec3, Vec3) {
    let axis = body.rot.to_mat3().col(1);
    let h = half_height.max(0.0);
    (body.pos - axis * h, body.pos + axis * h)
}

/// 点到线段最近点。
pub fn closest_point_on_segment(p: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let ab = b - a;
    let l2 = ab.len_sq();
    if l2 <= 1e-12 {
        return a;
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    a + ab * t
}

/// 线段-线段最近点对（标准 Ericson 算法，含平行退化处理）。
pub fn segment_segment_closest(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> (Vec3, Vec3) {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.len_sq();
    let e = d2.len_sq();
    let f = d2.dot(r);
    if a <= 1e-12 && e <= 1e-12 {
        return (p1, p2);
    }
    if a <= 1e-12 {
        let t = (f / e).clamp(0.0, 1.0);
        return (p1, p2 + d2 * t);
    }
    let c = d1.dot(r);
    if e <= 1e-12 {
        let s = (-c / a).clamp(0.0, 1.0);
        return (p1 + d1 * s, p2);
    }
    let b = d1.dot(d2);
    let denom = a * e - b * b;
    let mut s = if denom > 1e-10 { ((b * f - c * e) / denom).clamp(0.0, 1.0) } else { 0.0 };
    let mut t = (b * s + f) / e;
    if t < 0.0 {
        t = 0.0;
        s = (-c / a).clamp(0.0, 1.0);
    } else if t > 1.0 {
        t = 1.0;
        s = ((b - c) / a).clamp(0.0, 1.0);
    }
    (p1 + d1 * s, p2 + d2 * t)
}

/// 球心 sc 半径 sr 与球心 pc 半径 pr 的原始流形（法线从第一个中心指向第二个）。
fn sphere_sphere_raw(sc: Vec3, sr: f32, pc: Vec3, pr: f32) -> Option<RawManifold> {
    let d = pc - sc;
    let rs = sr + pr;
    let d2 = d.len_sq();
    if d2 >= rs * rs {
        return None;
    }
    let dist = d2.sqrt();
    let n = if dist > 1e-6 { d * (1.0 / dist) } else { Vec3::new(0.0, 1.0, 0.0) };
    let pen = rs - dist;
    let mut raw = RawManifold::new(n);
    raw.push(sc + n * (sr - pen * 0.5), pen);
    Some(raw)
}

fn collide_sphere_capsule(s: &Body, c: &Body, sr: f32, cr: f32, ch: f32) -> Option<RawManifold> {
    let (a0, a1) = capsule_segment(c, ch);
    let q = closest_point_on_segment(s.pos, a0, a1);
    sphere_sphere_raw(s.pos, sr, q, cr)
}

fn collide_capsule_sphere(c: &Body, s: &Body, cr: f32, ch: f32, sr: f32) -> Option<RawManifold> {
    let mut raw = collide_sphere_capsule(s, c, sr, cr, ch)?;
    raw.normal = -raw.normal;
    Some(raw)
}

fn collide_capsule_capsule(a: &Body, b: &Body, ra: f32, ha: f32, rb: f32, hb: f32) -> Option<RawManifold> {
    let (a0, a1) = capsule_segment(a, ha);
    let (b0, b1) = capsule_segment(b, hb);
    let (qa, qb) = segment_segment_closest(a0, a1, b0, b1);
    sphere_sphere_raw(qa, ra, qb, rb)
}

/// 线段上距 AABB 最近的点：点到凸集的距离沿线段是凸函数，用固定次数三分搜索保证确定性。
fn segment_box_closest_local(l0: Vec3, l1: Vec3, half: Vec3) -> Vec3 {
    let dist = |q: Vec3| -> f32 {
        let dx = (q.x.abs() - half.x).max(0.0);
        let dy = (q.y.abs() - half.y).max(0.0);
        let dz = (q.z.abs() - half.z).max(0.0);
        (dx * dx + dy * dy + dz * dz).sqrt()
    };
    let mut lo = 0.0f32;
    let mut hi = 1.0f32;
    for _ in 0..24 {
        let t1 = lo + (hi - lo) / 3.0;
        let t2 = hi - (hi - lo) / 3.0;
        if dist(l0 + (l1 - l0) * t1) <= dist(l0 + (l1 - l0) * t2) {
            hi = t2;
        } else {
            lo = t1;
        }
    }
    l0 + (l1 - l0) * (0.5 * (lo + hi))
}

/// 盒（box 为第一个刚体）对胶囊：把胶囊段变换到盒局部空间，三分搜索最近段点后复用球-盒流形。
fn collide_box_capsule(box_body: &Body, cap_body: &Body, half: Vec3, cr: f32, ch: f32) -> Option<RawManifold> {
    let inv = box_body.rot.conjugate();
    let axis = cap_body.rot.to_mat3().col(1);
    let axis_local = inv.rotate(axis);
    let center_local = inv.rotate(cap_body.pos - box_body.pos);
    let l0 = center_local - axis_local * ch.max(0.0);
    let l1 = center_local + axis_local * ch.max(0.0);
    let q = segment_box_closest_local(l0, l1, half.abs());
    let q_world = box_body.pos + box_body.rot.rotate(q);
    sphere_box_raw(q_world, cr, box_body.pos, box_body.rot, half)
}

fn collide_capsule_box(cap_body: &Body, box_body: &Body, cr: f32, ch: f32, half: Vec3) -> Option<RawManifold> {
    let mut raw = collide_box_capsule(box_body, cap_body, half, cr, ch)?;
    raw.normal = -raw.normal;
    Some(raw)
}

fn collide_sphere_sphere(a: &Body, b: &Body, ra: f32, rb: f32) -> Option<RawManifold> {
    let d = b.pos - a.pos;
    let rs = ra + rb;
    let d2 = d.len_sq();
    if d2 >= rs * rs {
        return None;
    }
    let dist = d2.sqrt();
    let n = if dist > 1e-6 { d * (1.0 / dist) } else { Vec3::new(0.0, 1.0, 0.0) };
    let pen = rs - dist;
    let mut raw = RawManifold::new(n);
    raw.push(a.pos + n * (ra - pen * 0.5), pen);
    Some(raw)
}

fn sphere_box_raw(sp: Vec3, sr: f32, bx: Vec3, brot: Quat, bh: Vec3) -> Option<RawManifold> {
    let c = brot.conjugate().rotate(sp - bx);
    let h = bh.abs();
    let inside = c.x.abs() <= h.x && c.y.abs() <= h.y && c.z.abs() <= h.z;
    if inside {
        let dx = h.x - c.x.abs();
        let dy = h.y - c.y.abs();
        let dz = h.z - c.z.abs();
        let (axis, dist) = if dx <= dy && dx <= dz {
            (0usize, dx)
        } else if dy <= dz {
            (1usize, dy)
        } else {
            (2usize, dz)
        };
        let s = if c.component(axis) >= 0.0 { 1.0 } else { -1.0 };
        let n_local = Vec3::axis(axis) * s;
        let mut q = c;
        q.set_component(axis, s * h.component(axis));
        let mut raw = RawManifold::new(brot.rotate(n_local));
        raw.push(bx + brot.rotate(q), sr + dist);
        return Some(raw);
    }
    let q = Vec3::new(c.x.clamp(-h.x, h.x), c.y.clamp(-h.y, h.y), c.z.clamp(-h.z, h.z));
    let delta = c - q;
    let d2 = delta.len_sq();
    if d2 >= sr * sr {
        return None;
    }
    if d2 > 1e-12 {
        let dist = d2.sqrt();
        let n_local = delta * (1.0 / dist);
        let mut raw = RawManifold::new(brot.rotate(n_local));
        raw.push(bx + brot.rotate(q), sr - dist);
        Some(raw)
    } else {
        let dx = h.x - c.x.abs();
        let dy = h.y - c.y.abs();
        let dz = h.z - c.z.abs();
        let (axis, _) = if dx <= dy && dx <= dz {
            (0usize, dx)
        } else if dy <= dz {
            (1usize, dy)
        } else {
            (2usize, dz)
        };
        let s = if c.component(axis) >= 0.0 { 1.0 } else { -1.0 };
        let mut q = c;
        q.set_component(axis, s * h.component(axis));
        let n_local = Vec3::axis(axis) * s;
        let mut raw = RawManifold::new(brot.rotate(n_local));
        raw.push(bx + brot.rotate(q), sr);
        Some(raw)
    }
}

fn collide_sphere_box(a: &Body, b: &Body, r: f32, half: Vec3) -> Option<RawManifold> {
    let mut raw = sphere_box_raw(a.pos, r, b.pos, b.rot, half)?;
    raw.normal = -raw.normal;
    Some(raw)
}

fn collide_box_sphere(a: &Body, b: &Body, half: Vec3, r: f32) -> Option<RawManifold> {
    sphere_box_raw(b.pos, r, a.pos, a.rot, half)
}

#[derive(Clone, Copy)]
enum AxisKind {
    FaceA(usize),
    FaceB(usize),
    Edge(usize, usize),
}

fn clip_plane(input: &[Vec3], output: &mut [Vec3], n: Vec3, offset: f32) -> usize {
    let len = input.len();
    let mut count = 0usize;
    if len == 0 {
        return 0;
    }
    for i in 0..len {
        let a = input[i];
        let b = input[(i + 1) % len];
        let da = n.dot(a) - offset;
        let db = n.dot(b) - offset;
        if da <= 0.0 {
            output[count] = a;
            count += 1;
        }
        if (da <= 0.0) != (db <= 0.0) {
            let t = da / (da - db);
            output[count] = a + (b - a) * t;
            count += 1;
        }
    }
    count
}

fn face_contacts(
    ref_body: &Body,
    inc_body: &Body,
    ref_rot: &Mat3,
    inc_rot: &Mat3,
    ref_half: Vec3,
    inc_half: Vec3,
    ref_axis: usize,
    n_ab: Vec3,
    ref_outward: Vec3,
) -> RawManifold {
    let rh = ref_half.abs();
    let ih = inc_half.abs();
    let ref_col = ref_rot.col(ref_axis);
    let rsgn = if ref_col.dot(ref_outward) >= 0.0 { 1.0 } else { -1.0 };
    let ref_n = ref_col * rsgn;
    let ref_c = ref_body.pos + ref_col * (rsgn * rh.component(ref_axis));

    let mut inc_k = 0usize;
    let mut inc_best = -1.0f32;
    for k in 0..3 {
        let d = inc_rot.col(k).dot(ref_n).abs();
        if d > inc_best {
            inc_best = d;
            inc_k = k;
        }
    }
    let inc_col = inc_rot.col(inc_k);
    let inc_sgn = if inc_col.dot(ref_n) > 0.0 { -1.0 } else { 1.0 };
    let inc_c = inc_body.pos + inc_col * (inc_sgn * ih.component(inc_k));
    let u_idx = (inc_k + 1) % 3;
    let v_idx = (inc_k + 2) % 3;
    let u = inc_rot.col(u_idx) * ih.component(u_idx);
    let v = inc_rot.col(v_idx) * ih.component(v_idx);

    let mut poly_a = [Vec3::ZERO; 8];
    let mut poly_b = [Vec3::ZERO; 8];
    poly_a[0] = inc_c + u + v;
    poly_a[1] = inc_c - u + v;
    poly_a[2] = inc_c - u - v;
    poly_a[3] = inc_c + u - v;
    let mut len = 4usize;

    let su_idx = (ref_axis + 1) % 3;
    let sv_idx = (ref_axis + 2) % 3;
    let su = ref_rot.col(su_idx);
    let sv = ref_rot.col(sv_idx);
    let hu = rh.component(su_idx);
    let hv = rh.component(sv_idx);
    let du = su.dot(ref_c);
    let dv = sv.dot(ref_c);

    len = clip_plane(&poly_a[..len], &mut poly_b, su, du + hu);
    core::mem::swap(&mut poly_a, &mut poly_b);
    len = clip_plane(&poly_a[..len], &mut poly_b, -su, -du + hu);
    core::mem::swap(&mut poly_a, &mut poly_b);
    len = clip_plane(&poly_a[..len], &mut poly_b, sv, dv + hv);
    core::mem::swap(&mut poly_a, &mut poly_b);
    len = clip_plane(&poly_a[..len], &mut poly_b, -sv, -dv + hv);
    core::mem::swap(&mut poly_a, &mut poly_b);

    // 裁剪后的多边形最多 8 个顶点：先收集全部穿透点，再用面积缩减挑出
    // 覆盖最均匀的 4 点流形（最深点 + 最远点 + 两侧支持点），比单纯取
    // "最深的 4 个"更能抑制长接触面上的抖动。
    let mut cand: [(Vec3, f32); 8] = [(Vec3::ZERO, 0.0); 8];
    let mut cn = 0usize;
    let mut deepest: Option<(Vec3, f32)> = None;
    for i in 0..len {
        let p = poly_a[i];
        let sep = ref_n.dot(p - ref_c);
        if deepest.map_or(true, |(_, d)| -sep > d) {
            deepest = Some((p, -sep));
        }
        if sep <= 0.0 && cn < 8 {
            cand[cn] = (p, -sep);
            cn += 1;
        }
    }
    let mut raw = RawManifold::new(n_ab);
    if cn == 0 {
        if let Some((p, d)) = deepest {
            raw.push(p, d.max(0.0));
        }
        return raw;
    }
    if cn <= 4 {
        for i in 0..cn {
            let (p, pen) = cand[i];
            raw.push(p, pen);
        }
    } else {
        for (p, pen) in reduce_contacts(&cand[..cn], n_ab) {
            raw.push(p, pen);
        }
    }
    raw
}

/// 接触点面积缩减：保留最深点 p0、距 p0 最远点 p1、与 (p0,p1) 三角形
/// 有向面积最大的 p2，以及相反一侧支持点 p3（无相反侧时取次大者）。
fn reduce_contacts(cand: &[(Vec3, f32)], normal: Vec3) -> Vec<(Vec3, f32)> {
    let mut deepest = 0usize;
    for i in 1..cand.len() {
        if cand[i].1 > cand[deepest].1 {
            deepest = i;
        }
    }
    let p0 = deepest;
    let mut far = 0usize;
    let mut far_d = -1.0f32;
    for i in 0..cand.len() {
        let d = (cand[i].0 - cand[p0].0).len_sq();
        if d > far_d {
            far_d = d;
            far = i;
        }
    }
    let p1 = far;
    let e01 = cand[p1].0 - cand[p0].0;
    let mut p2 = usize::MAX;
    let mut p3 = usize::MAX;
    let mut best2 = 0.0f32;
    let mut best3 = 0.0f32;
    let mut best3_any = 0.0f32;
    for i in 0..cand.len() {
        if i == p0 || i == p1 {
            continue;
        }
        let cc = e01.cross(cand[i].0 - cand[p0].0).dot(normal);
        let mag = cc.abs();
        if mag > best2 {
            best2 = mag;
            p2 = i;
        }
    }
    if p2 == usize::MAX {
        // 退化（共线）：按距离补齐
        let mut rest: Vec<usize> = (0..cand.len()).filter(|&i| i != p0 && i != p1).collect();
        rest.sort_by(|&a, &b| {
            (cand[b].0 - cand[p0].0).len_sq().total_cmp(&(cand[a].0 - cand[p0].0).len_sq())
        });
        let mut out = vec![cand[p0], cand[p1]];
        for i in rest.into_iter().take(2) {
            out.push(cand[i]);
        }
        return out;
    }
    let s2 = e01.cross(cand[p2].0 - cand[p0].0).dot(normal).signum();
    for i in 0..cand.len() {
        if i == p0 || i == p1 || i == p2 {
            continue;
        }
        let cc = e01.cross(cand[i].0 - cand[p0].0).dot(normal);
        let mag = cc.abs();
        // 优先取与 p2 相反一侧的支持点，其次取同侧次大点。
        if cc * s2 < 0.0 && mag > best3 {
            best3 = mag;
            p3 = i;
        }
        if mag > best3_any {
            best3_any = mag;
        }
    }
    if p3 == usize::MAX {
        let mut alt = usize::MAX;
        let mut alt_d = 0.0f32;
        for i in 0..cand.len() {
            if i == p0 || i == p1 || i == p2 {
                continue;
            }
            let d = (cand[i].0 - cand[p0].0).len_sq() + (cand[i].0 - cand[p1].0).len_sq();
            if d > alt_d {
                alt_d = d;
                alt = i;
            }
        }
        p3 = alt;
    }
    let mut out = vec![cand[p0], cand[p1], cand[p2]];
    if p3 != usize::MAX {
        out.push(cand[p3]);
    }
    out
}

fn collide_box_box(a: &Body, b: &Body, ha: Vec3, hb: Vec3) -> Option<RawManifold> {
    let ha = ha.abs();
    let hb = hb.abs();
    let ra = a.rot.to_mat3();
    let rb = b.rot.to_mat3();
    let acs = [ra.col(0), ra.col(1), ra.col(2)];
    let bcs = [rb.col(0), rb.col(1), rb.col(2)];
    let has = [ha.x, ha.y, ha.z];
    let hbs = [hb.x, hb.y, hb.z];
    let d = b.pos - a.pos;

    let mut c = [[0.0f32; 3]; 3];
    let mut absc = [[0.0f32; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let v = acs[i].dot(bcs[j]);
            c[i][j] = v;
            absc[i][j] = v.abs();
        }
    }
    let da = [d.dot(acs[0]), d.dot(acs[1]), d.dot(acs[2])];
    let db = [d.dot(bcs[0]), d.dot(bcs[1]), d.dot(bcs[2])];

    let mut best_overlap = f32::MAX;
    let mut best_kind = AxisKind::FaceA(0);

    for i in 0..3 {
        let ext_b = hbs[0] * absc[i][0] + hbs[1] * absc[i][1] + hbs[2] * absc[i][2];
        let overlap = has[i] + ext_b - da[i].abs();
        if overlap <= 0.0 {
            return None;
        }
        if overlap < best_overlap {
            best_overlap = overlap;
            best_kind = AxisKind::FaceA(i);
        }
    }
    for j in 0..3 {
        let ext_a = has[0] * absc[0][j] + has[1] * absc[1][j] + has[2] * absc[2][j];
        let overlap = hbs[j] + ext_a - db[j].abs();
        if overlap <= 0.0 {
            return None;
        }
        if overlap < best_overlap {
            best_overlap = overlap;
            best_kind = AxisKind::FaceB(j);
        }
    }
    for i in 0..3 {
        for j in 0..3 {
            let axis = acs[i].cross(bcs[j]);
            let len = axis.len();
            if len < 1e-5 {
                continue;
            }
            let n = axis * (1.0 / len);
            let mut ra_ext = 0.0;
            let mut rb_ext = 0.0;
            for k in 0..3 {
                ra_ext += has[k] * n.dot(acs[k]).abs();
                rb_ext += hbs[k] * n.dot(bcs[k]).abs();
            }
            let sep = d.dot(n).abs();
            let overlap = ra_ext + rb_ext - sep;
            if overlap <= 0.0 {
                return None;
            }
            if overlap < best_overlap - 1e-4 {
                best_overlap = overlap;
                best_kind = AxisKind::Edge(i, j);
            }
        }
    }

    match best_kind {
        AxisKind::FaceA(i) => {
            let n = if da[i] >= 0.0 { acs[i] } else { -acs[i] };
            Some(face_contacts(a, b, &ra, &rb, ha, hb, i, n, n))
        }
        AxisKind::FaceB(j) => {
            let n = if db[j] >= 0.0 { bcs[j] } else { -bcs[j] };
            Some(face_contacts(b, a, &rb, &ra, hb, ha, j, n, -n))
        }
        AxisKind::Edge(i, j) => {
            let axis = acs[i].cross(bcs[j]);
            let len = axis.len();
            if len < 1e-6 {
                return None;
            }
            let mut n = axis * (1.0 / len);
            if d.dot(n) < 0.0 {
                n = -n;
            }
            let mut ca = a.pos;
            let mut cb = b.pos;
            for k in 0..3 {
                if k != i {
                    let s = if acs[k].dot(d) >= 0.0 { 1.0 } else { -1.0 };
                    ca += acs[k] * (has[k] * s);
                }
                if k != j {
                    let s = if bcs[k].dot(-d) >= 0.0 { 1.0 } else { -1.0 };
                    cb += bcs[k] * (hbs[k] * s);
                }
            }
            let u = acs[i] * has[i];
            let v = bcs[j] * hbs[j];
            let r = ca - cb;
            let aa = u.dot(u);
            let bb = u.dot(v);
            let cc = v.dot(v);
            let dd = u.dot(r);
            let ee = v.dot(r);
            let denom = aa * cc - bb * bb;
            let mut s = if denom > 1e-8 { ((bb * ee - cc * dd) / denom).clamp(-1.0, 1.0) } else { 0.0 };
            let mut t = ((bb * s + ee) / cc).clamp(-1.0, 1.0);
            s = ((bb * t - dd) / aa).clamp(-1.0, 1.0);
            t = ((bb * s + ee) / cc).clamp(-1.0, 1.0);
            let p = (ca + u * s + cb + v * t) * 0.5;
            let mut raw = RawManifold::new(n);
            raw.push(p, best_overlap);
            Some(raw)
        }
    }
}
