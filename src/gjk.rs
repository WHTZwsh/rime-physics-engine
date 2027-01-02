//! 通用凸体碰撞：GJK 距离/相交判定 + EPA 穿透深度。
//! 所有形状统一通过「支撑函数」接入（球/盒/胶囊/圆柱解析，凸包为点集最大投影），
//! 与具体形状解耦；解析快速路径仍保留在 collide.rs 中。
//! 固定迭代上限 + 固定数学顺序，保证确定性。

use crate::math::Vec3;

const GJK_MAX_ITER: usize = 64;
const EPA_MAX_ITER: usize = 96;
const EPA_MAX_FACES: usize = 256;
const EPS: f32 = 1e-6;

/// GJK 结果：分离（dist > 0）或相交。
#[derive(Clone, Copy, Debug)]
pub struct GjkResult {
    /// 最近点（A 上）
    pub point_a: Vec3,
    /// 最近点（B 上）
    pub point_b: Vec3,
    /// 分离距离（相交时 <= 0）
    pub distance: f32,
    /// 是否相交
    pub intersect: bool,
}

/// 支撑函数组合的一次采样：A 上支撑点 - B 上支撑点。
#[inline]
fn minkowski(sup_a: &dyn Fn(Vec3) -> Vec3, sup_b: &dyn Fn(Vec3) -> Vec3, d: Vec3) -> (Vec3, Vec3) {
    let a = sup_a(d);
    let b = sup_b(-d);
    (a, b)
}

/// 单纯形顶点：Minkowski 差向量 + A/B 上的对应点。
#[derive(Clone, Copy, Default)]
struct SimplexVert {
    w: Vec3,
    a: Vec3,
    b: Vec3,
}

fn closest_point_on_line(a: Vec3, b: Vec3) -> (Vec3, f32) {
    let ab = b - a;
    let l2 = ab.len_sq();
    if l2 <= 1e-14 {
        return (a, 0.0);
    }
    let t = (-a.dot(ab) / l2).clamp(0.0, 1.0);
    (a + ab * t, t)
}

/// 三角形上距原点最近点及重心坐标（Ericson, Real-Time Collision Detection 5.1.5）。
fn closest_point_on_triangle(a: Vec3, b: Vec3, c: Vec3) -> (Vec3, [f32; 3]) {
    let ab = b - a;
    let ac = c - a;
    let ap = -a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, [1.0, 0.0, 0.0]);
    }
    let bp = -b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b, [0.0, 1.0, 0.0]);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (a + ab * v, [1.0 - v, v, 0.0]);
    }
    let cp = -c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c, [0.0, 0.0, 1.0]);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (a + ac * w, [1.0 - w, 0.0, w]);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (b + (c - b) * w, [0.0, 1.0 - w, w]);
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    (a + ab * v + ac * w, [1.0 - v - w, v, w])
}

/// 四面体上距原点最近点：返回 (最近点, 是否在内部, 活跃子集)。
fn tetra_closest(s: &[SimplexVert; 4]) -> (Vec3, bool, Vec<usize>) {
    // 原点在四面体内判定：四个面，原点与对顶点同侧。
    let mut inside = true;
    for (a, b, c, d) in [(0usize, 1usize, 2usize, 3usize), (0, 2, 3, 1), (0, 3, 1, 2), (1, 3, 2, 0)] {
        let n = (s[b].w - s[a].w).cross(s[c].w - s[a].w);
        let orient = n.dot(s[d].w - s[a].w);
        let origin_side = n.dot(-s[a].w);
        if orient * origin_side < 0.0 {
            inside = false;
        }
    }
    if inside {
        return (Vec3::ZERO, true, vec![0, 1, 2, 3]);
    }
    let mut best_d2 = f32::MAX;
    let mut best_q = Vec3::ZERO;
    let mut best_face = [0usize; 3];
    let mut best_bary = [0.0f32; 3];
    for (a, b, c, _d) in [(0usize, 1usize, 2usize, 3usize), (0, 2, 3, 1), (0, 3, 1, 2), (1, 3, 2, 0)] {
        let (q, bary) = closest_point_on_triangle(s[a].w, s[b].w, s[c].w);
        let d2 = q.len_sq();
        if d2 < best_d2 {
            best_d2 = d2;
            best_q = q;
            best_face = [a, b, c];
            best_bary = bary;
        }
    }
    let mut active: Vec<usize> = Vec::with_capacity(3);
    for (k, &vi) in best_face.iter().enumerate() {
        if best_bary[k] > 1e-9 {
            active.push(vi);
        }
    }
    if active.is_empty() {
        active.push(best_face[0]);
    }
    (best_q, false, active)
}

/// GJK 最近点/相交判定。所有运算单线程确定性。
pub fn gjk(sup_a: &dyn Fn(Vec3) -> Vec3, sup_b: &dyn Fn(Vec3) -> Vec3) -> GjkResult {
    let (simplex, hit) = gjk_raw(sup_a, sup_b);
    if hit {
        return GjkResult { point_a: Vec3::ZERO, point_b: Vec3::ZERO, distance: 0.0, intersect: true };
    }
    finish(&simplex)
}

/// GJK 迭代核心：返回 (最终单纯形, 是否相交)。
fn gjk_raw(sup_a: &dyn Fn(Vec3) -> Vec3, sup_b: &dyn Fn(Vec3) -> Vec3) -> (Vec<SimplexVert>, bool) {
    let (sa0, sb0) = minkowski(sup_a, sup_b, Vec3::new(1.0, 0.0, 0.0));
    let mut simplex: Vec<SimplexVert> = Vec::with_capacity(4);
    simplex.push(SimplexVert { w: sa0 - sb0, a: sa0, b: sb0 });
    let mut dir = -(sa0 - sb0);

    for _ in 0..GJK_MAX_ITER {
        if dir.len_sq() < 1e-14 {
            // 原点落在单纯形内：尝试任意方向扩展（若各方向都无进展视为相交）
            dir = Vec3::new(0.0, 1.0, 0.0);
        }
        let (sa, sb) = minkowski(sup_a, sup_b, dir);
        let w = sa - sb;
        if simplex.iter().any(|v| (v.w - w).len_sq() < 1e-12) {
            // 重复顶点：无进展，按当前单纯形收敛（原点在单纯形上则视为相交）
            let f = finish(&simplex);
            if f.distance < 1e-5 {
                return (simplex, true);
            }
            return (simplex, false);
        }
        simplex.push(SimplexVert { w, a: sa, b: sb });

        // 将单纯形化简到最近原点的一侧
        match simplex.len() {
            2 => {
                let (c, _t) = closest_point_on_line(simplex[0].w, simplex[1].w);
                dir = -c;
                if c.len_sq() < EPS * EPS {
                    // 原点在线段上：换垂直方向继续扩维（为 EPA 准备包含原点的四面体）
                    let axis = simplex[1].w - simplex[0].w;
                    let helper = if axis.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
                    let perp = axis.cross(helper);
                    dir = if perp.len_sq() > 1e-12 { perp } else { Vec3::new(0.0, 0.0, 1.0) };
                }
            }
            3 => {
                let (c, bary) = closest_point_on_triangle(simplex[0].w, simplex[1].w, simplex[2].w);
                if c.len_sq() < EPS * EPS {
                    // 原点在三角形上/内：沿法线扩维，继续保持三点单纯形
                    let n = (simplex[1].w - simplex[0].w).cross(simplex[2].w - simplex[0].w);
                    dir = if n.len_sq() > 1e-14 {
                        n
                    } else {
                        let axis = simplex[1].w - simplex[0].w;
                        let helper = if axis.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
                        axis.cross(helper)
                    };
                } else {
                    dir = -c;
                    // 丢弃重心为 0 的顶点（收缩到最近子单纯形）
                    let mut ns: Vec<SimplexVert> = Vec::with_capacity(4);
                    for k in 0..3 {
                        if bary[k] > 1e-9 {
                            ns.push(simplex[k]);
                        }
                    }
                    if ns.is_empty() {
                        ns.push(simplex[0]);
                    }
                    simplex = ns;
                }
            }
            4 => {
                let arr = [simplex[0], simplex[1], simplex[2], simplex[3]];
                let (c, inside, active) = tetra_closest(&arr);
                if inside {
                    return (arr.to_vec(), true);
                }
                dir = -c;
                simplex = active.into_iter().map(|i| arr[i]).collect();
                if dir.len_sq() < EPS * EPS {
                    return (simplex, true);
                }
            }
            _ => {}
        }
    }
    (simplex, false)
}

/// 从当前单纯形提取最近点对。
fn finish(simplex: &[SimplexVert]) -> GjkResult {
    let n = simplex.len();
    let mut point = Vec3::ZERO;
    let mut pa = Vec3::ZERO;
    let mut pb = Vec3::ZERO;
    match n {
        0 => {
            return GjkResult { point_a: Vec3::ZERO, point_b: Vec3::ZERO, distance: 0.0, intersect: true };
        }
        1 => {
            point = simplex[0].w;
            pa = simplex[0].a;
            pb = simplex[0].b;
        }
        2 => {
            let (c, t) = closest_point_on_line(simplex[0].w, simplex[1].w);
            point = c;
            pa = simplex[0].a + (simplex[1].a - simplex[0].a) * t;
            pb = simplex[0].b + (simplex[1].b - simplex[0].b) * t;
        }
        3 => {
            let (c, bary) = closest_point_on_triangle(simplex[0].w, simplex[1].w, simplex[2].w);
            point = c;
            pa = simplex[0].a * bary[0] + simplex[1].a * bary[1] + simplex[2].a * bary[2];
            pb = simplex[0].b * bary[0] + simplex[1].b * bary[1] + simplex[2].b * bary[2];
        }
        _ => {}
    }
    let d = point.len();
    GjkResult {
        point_a: pa,
        point_b: pb,
        distance: d,
        intersect: d < 1e-5,
    }
}

/// EPA 结果：穿透深度的法线（从 A 指向 B 需调用方按约定取反）、深度与接触点。
#[derive(Clone, Copy, Debug)]
pub struct EpaResult {
    /// 从 B 指向 A 的分离法线（把 A 沿 -normal 推动即可分离）
    pub normal: Vec3,
    pub depth: f32,
    pub point: Vec3,
}

struct EpaFace {
    verts: [usize; 3],
    normal: Vec3,
    dist: f32,
}

pub fn epa(sup_a: &dyn Fn(Vec3) -> Vec3, sup_b: &dyn Fn(Vec3) -> Vec3) -> Option<EpaResult> {
    let (simplex, hit) = gjk_raw(sup_a, sup_b);
    if !hit {
        return None;
    }
    let mut verts: Vec<SimplexVert> = simplex;
    let sup = |d: Vec3| -> SimplexVert {
        let (sa, sb) = minkowski(sup_a, sup_b, d);
        SimplexVert { w: sa - sb, a: sa, b: sb }
    };
    // 扩展 simplex 至包含原点的非退化四面体
    let mut guard = 0;
    while verts.len() < 4 && guard < 24 {
        guard += 1;
        let v: SimplexVert = match verts.len() {
            1 => {
                let d = if verts[0].w.len_sq() > 1e-12 { -verts[0].w } else { Vec3::new(1.0, 0.0, 0.0) };
                sup(d.normalized())
            }
            2 => {
                let axis = verts[1].w - verts[0].w;
                let helper = if axis.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
                let perp = axis.cross(helper);
                if perp.len_sq() < 1e-12 {
                    return None;
                }
                sup(perp.normalized())
            }
            _ => {
                let n = (verts[1].w - verts[0].w).cross(verts[2].w - verts[0].w);
                if n.len_sq() < 1e-12 {
                    // 三点共线：换一个扩展方向
                    return None;
                }
                let n = n.normalized();
                let cand = sup(n);
                if (cand.w - verts[0].w).dot(n).abs() < 1e-6 {
                    sup(-n)
                } else {
                    cand
                }
            }
        };
        if verts.iter().any(|u| (u.w - v.w).len_sq() < 1e-12) {
            // 无法扩展出新的维度（退化情形）
            if verts.len() < 4 {
                return None;
            }
            break;
        }
        verts.push(v);
    }
    if verts.len() < 4 {
        return None;
    }
    // 验证原点在四面体内（数值边界上可能失败；若在外则说明未真正相交）
    let arr = [verts[0], verts[1], verts[2], verts[3]];
    let (_q, inside, _) = tetra_closest(&arr);
    if !inside {
        // GJK 判交但四面体不含原点：按退化处理，不输出穿透（极浅接触）
        return None;
    }

    // 以初始四面体质心为固定内部参考点判外法线朝向：
    // 原点可能落在面/棱的边界上（退化接触），不能用作朝向参考。
    let center = (verts[0].w + verts[1].w + verts[2].w + verts[3].w) * 0.25;
    let make = |a: usize, b: usize, c: usize, vs: &[SimplexVert]| -> Option<EpaFace> {
        let n = (vs[b].w - vs[a].w).cross(vs[c].w - vs[a].w);
        let len = n.len();
        if len < 1e-12 {
            return None;
        }
        let n = n * (1.0 / len);
        // 质心应在面内侧：n·(center - a) < 0 时 n 朝外
        if n.dot(center - vs[a].w) <= 0.0 {
            Some(EpaFace { verts: [a, b, c], normal: n, dist: n.dot(vs[a].w) })
        } else {
            Some(EpaFace { verts: [a, c, b], normal: -n, dist: (-n).dot(vs[a].w) })
        }
    };
    let mut faces: Vec<EpaFace> = Vec::with_capacity(EPA_MAX_FACES);
    for (a, b, c) in [(0usize, 1usize, 2usize), (0, 3, 1), (0, 2, 3), (1, 3, 2)] {
        if let Some(f) = make(a, b, c, &verts) {
            faces.push(f);
        }
    }
    if faces.len() < 4 {
        return None;
    }
    for _ in 0..EPA_MAX_ITER {
        let mut bi = 0usize;
        let mut bd = f32::MAX;
        for (i, f) in faces.iter().enumerate() {
            if f.dist < bd {
                bd = f.dist;
                bi = i;
            }
        }
        let fv = faces[bi].verts;
        let fnrm = faces[bi].normal;
        let fdist = faces[bi].dist;
        let (sa, sb) = minkowski(sup_a, sup_b, fnrm);
        let w = sa - sb;
        let dw = fnrm.dot(w);
        let dup = verts.iter().any(|v| (v.w - w).len_sq() < 1e-12);
        if dw - fdist < 1e-5 || dup {
            if fdist >= -1e-6 {
                let p = (verts[fv[0]].a + verts[fv[1]].a + verts[fv[2]].a) / 3.0;
                return Some(EpaResult { normal: fnrm, depth: fdist.max(0.0), point: p });
            }
            // 退化面（在原点外侧）：移除后继续
            faces.swap_remove(bi);
            if faces.is_empty() {
                return None;
            }
            continue;
        }
        let new_idx = verts.len();
        verts.push(SimplexVert { w, a: sa, b: sb });
        let mut border: Vec<(usize, usize)> = Vec::new();
        let mut keep: Vec<EpaFace> = Vec::with_capacity(faces.len() + 4);
        for face in faces.into_iter() {
            let vis = face.normal.dot(w) - face.dist > 1e-6;
            if vis {
                let [x, y, z] = face.verts;
                for &(e0, e1) in &[(x, y), (y, z), (z, x)] {
                    if let Some(pos) = border.iter().position(|&(a, b)| a == e1 && b == e0) {
                        border.swap_remove(pos);
                    } else {
                        border.push((e0, e1));
                    }
                }
            } else {
                keep.push(face);
            }
        }
        faces = keep;
        for (e0, e1) in border {
            if let Some(nf) = make(e0, e1, new_idx, &verts) {
                faces.push(nf);
            }
        }
        if faces.is_empty() || faces.len() > EPA_MAX_FACES {
            return None;
        }
    }
    if faces.is_empty() {
        return None;
    }
    let mut bi = 0usize;
    let mut bd = f32::MAX;
    for (i, f) in faces.iter().enumerate() {
        if f.dist < bd {
            bd = f.dist;
            bi = i;
        }
    }
    let f = &faces[bi];
    let p = (verts[f.verts[0]].a + verts[f.verts[1]].a + verts[f.verts[2]].a) / 3.0;
    Some(EpaResult { normal: f.normal, depth: f.dist.max(0.0), point: p })
}
