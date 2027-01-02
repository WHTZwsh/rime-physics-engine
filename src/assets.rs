//! 形状资产：凸包点集、静态三角网格（BVH）、复合形状部件表。
//! 资产由 `World` 持有并通过 `Shape::*{ id }` 引用；支撑函数与窄相碰撞在此实现。

use crate::math::{Quat, Vec3};
use crate::shape::Shape;

/// 凸包资产：点集 + 局部 AABB（以原点为中心的对称半界）+ 近似体积。
#[derive(Clone, Debug)]
pub struct HullAsset {
    pub points: Vec<Vec3>,
    /// 局部 AABB 半界（对称化：max(|x|),max(|y|),max(|z|)）
    pub half: Vec3,
    /// 质心（AABB 中心近似，支撑函数不依赖）
    pub center: Vec3,
}

/// 静态三角网格资产 + 扁平 BVH。
#[derive(Clone, Debug)]
pub struct MeshAsset {
    pub tris: Vec<[Vec3; 3]>,
    pub nodes: Vec<BvhNode>,
    pub half: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct BvhNode {
    pub min: Vec3,
    pub max: Vec3,
    /// 叶子：start/count 指向三角形索引（count > 0）；内部：left/right 为子节点下标
    pub start: u32,
    pub count: u32,
    pub left: u32,
    pub right: u32,
}

/// 复合形状部件。
#[derive(Clone, Copy, Debug)]
pub struct CompoundPart {
    pub shape: Shape,
    pub pos: Vec3,
    pub rot: Quat,
}

#[derive(Clone, Debug, Default)]
pub struct Assets {
    pub hulls: Vec<HullAsset>,
    pub meshes: Vec<MeshAsset>,
    pub compounds: Vec<Vec<CompoundPart>>,
}

impl Assets {
    pub fn add_hull(&mut self, points: Vec<Vec3>) -> u32 {
        if points.is_empty() || points.len() > 4096 {
            return 0;
        }
        if !points.iter().all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            return 0;
        }
        let mut lo = Vec3::splat(f32::MAX);
        let mut hi = Vec3::splat(f32::MIN);
        for p in &points {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        let size = hi - lo;
        if size.len_sq() < 1e-12 {
            return 0;
        }
        let half = size * 0.5;
        let center = (lo + hi) * 0.5;
        self.hulls.push(HullAsset { points, half, center });
        self.hulls.len() as u32
    }

    pub fn add_mesh(&mut self, tris: Vec<[Vec3; 3]>) -> u32 {
        if tris.is_empty() || tris.len() > 262144 {
            return 0;
        }
        for t in &tris {
            for p in t {
                if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                    return 0;
                }
            }
        }
        let mut lo = Vec3::splat(f32::MAX);
        let mut hi = Vec3::splat(f32::MIN);
        for t in &tris {
            for p in t {
                lo = lo.min(*p);
                hi = hi.max(*p);
            }
        }
        let half = (hi - lo) * 0.5 + Vec3::splat(1e-4);
        let mesh = build_mesh_bvh(tris, half);
        self.meshes.push(mesh);
        self.meshes.len() as u32
    }

    pub fn add_compound(&mut self, parts: Vec<CompoundPart>) -> u32 {
        if parts.is_empty() || parts.len() > 64 {
            return 0;
        }
        for p in &parts {
            if !valid_part(&p.shape) {
                return 0;
            }
        }
        self.compounds.push(parts);
        self.compounds.len() as u32
    }

    pub fn hull(&self, id: u32) -> Option<&HullAsset> {
        if id == 0 {
            return None;
        }
        self.hulls.get((id - 1) as usize)
    }

    pub fn mesh(&self, id: u32) -> Option<&MeshAsset> {
        if id == 0 {
            return None;
        }
        self.meshes.get((id - 1) as usize)
    }

    pub fn compound(&self, id: u32) -> Option<&[CompoundPart]> {
        if id == 0 {
            return None;
        }
        self.compounds.get((id - 1) as usize).map(|v| v.as_slice())
    }
}

fn valid_part(s: &Shape) -> bool {
    match s {
        Shape::Sphere { radius } => *radius > 0.0,
        Shape::Box { half } => half.x > 0.0 && half.y > 0.0 && half.z > 0.0,
        Shape::Capsule { radius, half_height } => *radius > 0.0 && *half_height >= 0.0,
        Shape::Cylinder { radius, half_height } => *radius > 0.0 && *half_height > 0.0,
        Shape::ConvexHull { id, .. } => *id > 0,
        _ => false,
    }
}

fn build_mesh_bvh(tris: Vec<[Vec3; 3]>, half: Vec3) -> MeshAsset {
    let n = tris.len();
    let mut order: Vec<u32> = (0..n as u32).collect();
    let mut nodes: Vec<BvhNode> = Vec::with_capacity(2 * n);
    let centroid = |t: &[Vec3; 3]| (t[0] + t[1] + t[2]) * (1.0 / 3.0);
    // 显式栈建树，避免深递归
    let mut stack: Vec<(u32, usize, usize)> = Vec::new();
    nodes.push(BvhNode { min: Vec3::ZERO, max: Vec3::ZERO, start: 0, count: 0, left: 0, right: 0 });
    stack.push((0, 0, n));
    while let Some((node_idx, start, count)) = stack.pop() {
        let mut lo = Vec3::splat(f32::MAX);
        let mut hi = Vec3::splat(f32::MIN);
        for k in start..(start + count) {
            let t = &tris[order[k] as usize];
            for p in t {
                lo = lo.min(*p);
                hi = hi.max(*p);
            }
        }
        nodes[node_idx as usize].min = lo;
        nodes[node_idx as usize].max = hi;
        if count <= 4 {
            nodes[node_idx as usize].start = start as u32;
            nodes[node_idx as usize].count = count as u32;
            continue;
        }
        // 沿质心分布最长的轴按中位数分割
        let ext = hi - lo;
        let axis = if ext.x >= ext.y && ext.x >= ext.z { 0 } else if ext.y >= ext.z { 1 } else { 2 };
        order[start..start + count].sort_by(|&a, &b| {
            centroid(&tris[a as usize]).component(axis).total_cmp(&centroid(&tris[b as usize]).component(axis))
        });
        let mid = start + count / 2;
        let left = nodes.len() as u32;
        nodes.push(BvhNode { min: Vec3::ZERO, max: Vec3::ZERO, start: 0, count: 0, left: 0, right: 0 });
        let right = nodes.len() as u32;
        nodes.push(BvhNode { min: Vec3::ZERO, max: Vec3::ZERO, start: 0, count: 0, left: 0, right: 0 });
        nodes[node_idx as usize].left = left;
        nodes[node_idx as usize].right = right;
        stack.push((left, start, mid - start));
        stack.push((right, mid, start + count - mid));
    }
    // 按 BVH 叶子顺序重排三角形，使叶子 start/count 可直接索引 tris。
    let tris: Vec<[Vec3; 3]> = order.iter().map(|&i| tris[i as usize]).collect();
    MeshAsset { tris, nodes, half }
}

// ============ 支撑函数（GJK 接口） ============

#[inline]
fn local_dir(rot: Quat, d: Vec3) -> Vec3 {
    rot.conjugate().rotate(d)
}

/// 单形状在给定世界位姿下的支撑点。TriangleMesh 不支持（碰撞走 BVH 专用路径）。
pub fn support_world(shape: &Shape, pos: Vec3, rot: Quat, d: Vec3, assets: &Assets) -> Vec3 {
    match *shape {
        Shape::Sphere { radius } => {
            let l = d.len();
            let n = if l > 1e-12 { d * (1.0 / l) } else { Vec3::new(0.0, 1.0, 0.0) };
            pos + n * radius.max(0.0)
        }
        Shape::Box { half } => {
            let ld = local_dir(rot, d);
            let lp = Vec3::new(
                if ld.x >= 0.0 { half.x } else { -half.x },
                if ld.y >= 0.0 { half.y } else { -half.y },
                if ld.z >= 0.0 { half.z } else { -half.z },
            );
            pos + rot.rotate(lp)
        }
        Shape::Capsule { radius, half_height } => {
            let axis = rot.to_mat3().col(1);
            let h = half_height.max(0.0);
            let base = if d.dot(axis) >= 0.0 { pos + axis * h } else { pos - axis * h };
            let l = d.len();
            let n = if l > 1e-12 { d * (1.0 / l) } else { Vec3::new(0.0, 1.0, 0.0) };
            base + n * radius.max(0.0)
        }
        Shape::Cylinder { radius, half_height } => {
            let ld = local_dir(rot, d);
            let r = radius.max(0.0);
            let h = half_height.max(0.0);
            let rad = Vec3::new(ld.x, 0.0, ld.z);
            let rl = rad.len();
            let xy = if rl > 1e-12 {
                Vec3::new(rad.x / rl * r, if ld.y >= 0.0 { h } else { -h }, rad.z / rl * r)
            } else {
                Vec3::new(0.0, if ld.y >= 0.0 { h } else { -h }, 0.0)
            };
            pos + rot.rotate(xy)
        }
        Shape::ConvexHull { id, .. } => {
            if let Some(hull) = assets.hull(id) {
                let mut best = hull.points[0];
                let mut best_d = best.dot(d);
                for p in hull.points.iter().skip(1) {
                    let dd = p.dot(d);
                    if dd > best_d {
                        best_d = dd;
                        best = *p;
                    }
                }
                pos + rot.rotate(best)
            } else {
                pos
            }
        }
        Shape::Compound { id, half, .. } => {
            if let Some(parts) = assets.compound(id) {
                let mut best = Vec3::ZERO;
                let mut best_d = f32::MIN;
                for part in parts {
                    let wp = pos + rot.rotate(part.pos);
                    let wr = (rot.mul(part.rot)).normalize();
                    let p = support_world(&part.shape, wp, wr, d, assets);
                    let dd = p.dot(d);
                    if dd > best_d {
                        best_d = dd;
                        best = p;
                    }
                }
                best
            } else {
                // 资产缺失：退回局部包围盒
                support_world(&Shape::Box { half }, pos, rot, d, assets)
            }
        }
        Shape::TriangleMesh { half, .. } => support_world(&Shape::Box { half }, pos, rot, d, assets),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn support_cylinder_axis_and_radial() {
        let a = Assets::default();
        let s = Shape::Cylinder { radius: 0.5, half_height: 2.0 };
        let p = support_world(&s, Vec3::ZERO, Quat::IDENTITY, Vec3::new(1.0, 0.0, 0.0), &a);
        assert!((p.x - 0.5).abs() < 1e-5);
        let q = support_world(&s, Vec3::ZERO, Quat::IDENTITY, Vec3::new(0.3, 1.0, 0.0), &a);
        assert!((q.y - 2.0).abs() < 1e-5);
        assert!((q.x - 0.5).abs() < 1e-5);
    }

    #[test]
    fn support_hull_picks_extreme_point() {
        let mut a = Assets::default();
        let id = a.add_hull(vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 2.0),
        ]);
        assert_ne!(id, 0);
        let s = Shape::ConvexHull { id, half: Vec3::splat(1.0) };
        let p = support_world(&s, Vec3::ZERO, Quat::IDENTITY, Vec3::new(0.0, 0.0, 1.0), &a);
        assert!((p.z - 2.0).abs() < 1e-6);
        let q = support_world(&s, Vec3::ZERO, Quat::IDENTITY, Vec3::new(0.0, 1.0, 0.0), &a);
        assert!((q.y - 1.0).abs() < 1e-6);
        // 平移生效
        let r = support_world(&s, Vec3::new(5.0, 0.0, 0.0), Quat::IDENTITY, Vec3::new(0.0, 1.0, 0.0), &a);
        assert!((r.x - 5.0).abs() < 1e-6);
    }
}
