use crate::body::Body;
use crate::math::{Mat3, Quat, Vec3};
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

pub fn collide(a: &Body, ai: u32, b: &Body, bi: u32) -> Option<Manifold> {
    let raw = match (&a.shape, &b.shape) {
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
    }?;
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
