use crate::body::Body;
use crate::math::{Quat, Vec3};
use crate::world::apply_pair;

/// 距离关节：把两个刚体上的局部锚点约束在固定距离（刚性或带柔度）。
/// 使用顺序冲量 + Baumgarte 位置稳定，单线程确定性。
#[derive(Clone, Copy, Debug)]
pub struct DistanceJoint {
    pub handle: u32,
    pub gen: u32,
    pub body_a: u32,
    pub body_b: u32,
    pub local_a: Vec3,
    pub local_b: Vec3,
    pub length: f32,
    pub compliance: f32,
    pub damping: f32,
    pub impulse: f32,
    pub alive: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct JointSolverData {
    pub ai: usize,
    pub bi: usize,
    pub ra: Vec3,
    pub rb: Vec3,
    pub n: Vec3,
    pub mass: f32,
    pub soft: f32,
    pub bias: f32,
    pub joint_index: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct JointInfo {
    pub body_a: u32,
    pub body_b: u32,
    pub length: f32,
    pub distance: f32,
}

#[inline]
fn joint_rel_vel(bodies: &[Body], ai: usize, bi: usize, ra: Vec3, rb: Vec3) -> Vec3 {
    let a = &bodies[ai];
    let b = &bodies[bi];
    (b.vel + b.ang_vel.cross(rb)) - (a.vel + a.ang_vel.cross(ra))
}

pub fn prepare_joint(
    bodies: &mut [Body],
    ai: usize,
    bi: usize,
    j: &mut DistanceJoint,
    joint_index: usize,
    h: f32,
    warm_start: bool,
) -> Option<JointSolverData> {
    let (a, b) = (&bodies[ai], &bodies[bi]);
    if a.inv_mass == 0.0 && b.inv_mass == 0.0 {
        return None;
    }
    let ra = a.rot.rotate(j.local_a);
    let rb = b.rot.rotate(j.local_b);
    let pa = a.pos + ra;
    let pb = b.pos + rb;
    let delta = pb - pa;
    let dist = delta.len();
    if dist <= 1e-6 {
        return None;
    }
    let n = delta * (1.0 / dist);
    let rna = ra.cross(n);
    let rnb = rb.cross(n);
    let k = a.inv_mass + b.inv_mass
        + rna.dot(a.inv_inertia_world.mul_vec(rna))
        + rnb.dot(b.inv_inertia_world.mul_vec(rnb));
    let soft = j.compliance.max(0.0) / (h * h);
    let mass = if k + soft > 1e-9 { 1.0 / (k + soft) } else { 0.0 };
    let vn = joint_rel_vel(bodies, ai, bi, ra, rb).dot(n);
    const BETA: f32 = 0.2;
    let bias = (-(BETA / h) * (dist - j.length) - j.damping.clamp(0.0, 1.0) * vn)
        .clamp(-2.0 / h, 2.0 / h);
    let data = JointSolverData { ai, bi, ra, rb, n, mass, soft, bias, joint_index };
    if warm_start && j.impulse != 0.0 {
        apply_pair(bodies, ai, bi, n * j.impulse, ra, rb);
    }
    Some(data)
}

#[inline]
pub fn solve_joint(bodies: &mut [Body], data: &JointSolverData, impulse: &mut f32) {
    let vn = joint_rel_vel(bodies, data.ai, data.bi, data.ra, data.rb).dot(data.n);
    // 柔度以累计冲量松弛速度约束（C = dist - length 与力成正比），刚性时 soft=0 退化为 Baumgarte。
    let dj = (data.bias - vn - data.soft * *impulse) * data.mass;
    *impulse += dj;
    apply_pair(bodies, data.ai, data.bi, data.n * dj, data.ra, data.rb);
}


/// 刚性关节类型：Fixed 保持两体相对位姿（6 自由度），BallSocket 只对齐锚点（3 自由度）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RigidKind {
    Fixed = 0,
    BallSocket = 1,
}

impl RigidKind {
    pub fn from_u32(v: u32) -> RigidKind {
        if v == 1 { RigidKind::BallSocket } else { RigidKind::Fixed }
    }
}

/// 固定 / 球窝关节：锚点对齐 + （Fixed）相对旋转锁定。
/// 顺序冲量求解（线速度 + 角速度分离），Baumgarte 位置稳定，确定性。
#[derive(Clone, Copy, Debug)]
pub struct RigidJoint {
    pub handle: u32,
    pub gen: u32,
    pub body_a: u32,
    pub body_b: u32,
    pub kind: RigidKind,
    pub local_a: Vec3,
    pub local_b: Vec3,
    /// Fixed：创建时的相对旋转 qa⁻¹·qb，运行期把相对旋转拉回该值。
    pub ref_rel: Quat,
    /// BallSocket 3 值；Fixed 3 点 × 3 轴共 9 值。
    pub impulse_lin: [f32; 9],
    pub alive: bool,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct RigidJointInfo {
    pub body_a: u32,
    pub body_b: u32,
    /// 0 = Fixed，1 = BallSocket
    pub kind: u32,
    /// 当前锚点误差（米）
    pub position_error: f32,
    /// 当前相对旋转误差（弧度，Fixed 专用，BallSocket 为 0）
    pub rotation_error: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct RigidSolverData {
    pub joint_index: usize,
    pub ai: usize,
    pub bi: usize,
    /// BallSocket 1 组锚点；Fixed 3 组锚点（构成姿态锁定）。
    pub points: [RigidPointData; 3],
    pub point_count: usize,
    /// Fixed 的角误差向量（世界系），用于附加的角速度修正；BallSocket 不使用。
    pub ang_bias: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct RigidPointData {
    pub ra: Vec3,
    pub rb: Vec3,
    pub bias: [f32; 3],
    pub k: [f32; 3],
}

const RIGID_BETA: f32 = 0.45;
/// 每子步允许修正的最大位移（米）：位置 bias 速度上限 = 该值/h，
/// 防止初始锚点误差过大时单步瞬移引发振荡爆炸（Box2D maxLinearCorrection 同款策略）。
const RIGID_MAX_LIN_CORRECTION: f32 = 0.2;
/// 每子步允许修正的最大旋转（弧度）：角 bias 速度上限 = 该值/h。
const RIGID_MAX_ROT_CORRECTION: f32 = 0.15;

pub fn prepare_rigid_joint(
    bodies: &mut [Body],
    ai: usize,
    bi: usize,
    j: &mut RigidJoint,
    joint_index: usize,
    h: f32,
    warm_start: bool,
) -> Option<RigidSolverData> {
    let (a, b) = (&bodies[ai], &bodies[bi]);
    if a.inv_mass == 0.0 && b.inv_mass == 0.0 {
        return None;
    }
    let ra = a.rot.rotate(j.local_a);
    let rb = b.rot.rotate(j.local_b);
    let inv_h = 1.0 / h;

    let mut points = [RigidPointData {
        ra: Vec3::ZERO,
        rb: Vec3::ZERO,
        bias: [0.0f32; 3],
        k: [0.0f32; 3],
    }; 3];
    let mut point_count = 1usize;

    if j.kind == RigidKind::Fixed {
        // Fixed 用 3 组点对约束锁定姿态：b 侧锚点 = local_b + ref_rel⁻¹·off_k，
        // a 侧锚点 = local_a + off_k，创建时三点对齐（无初始应力）。
        let offs = [
            Vec3::new(0.22, 0.0, 0.0),
            Vec3::new(0.0, 0.22, 0.0),
            Vec3::new(0.0, 0.0, 0.22),
        ];
        let inv_ref = j.ref_rel.conjugate();
        point_count = 3;
        for (k, off) in offs.iter().enumerate() {
            let la = j.local_a + *off;
            let lb = j.local_b + inv_ref.rotate(*off);
            let ra_k = a.rot.rotate(la);
            let rb_k = b.rot.rotate(lb);
            let delta = (b.pos + rb_k) - (a.pos + ra_k);
            for ax in 0..3 {
                let n = Vec3::axis(ax);
                let rna = ra_k.cross(n);
                let rnb = rb_k.cross(n);
                let kk = a.inv_mass
                    + b.inv_mass
                    + rna.dot(a.inv_inertia_world.mul_vec(rna))
                    + rnb.dot(b.inv_inertia_world.mul_vec(rnb));
                points[k].k[ax] = if kk > 1e-9 { 1.0 / kk } else { 0.0 };
                let max_lin = RIGID_MAX_LIN_CORRECTION * inv_h;
                points[k].bias[ax] = (-(RIGID_BETA * inv_h) * delta.component(ax))
                    .clamp(-max_lin, max_lin);
            }
            points[k].ra = ra_k;
            points[k].rb = rb_k;
        }
        // 附加的连续四元数误差角速度修正（世界系），辅助三点约束快速归位。
        let rel = a.rot.conjugate().mul(b.rot);
        let err = j.ref_rel.conjugate().mul(rel);
        let sgn = if err.w >= 0.0 { 1.0f32 } else { -1.0f32 };
        let e = Vec3::new(err.x * sgn, err.y * sgn, err.z * sgn) * 2.0;
        let max_rot = RIGID_MAX_ROT_CORRECTION * inv_h;
        let ang_bias = Vec3::new(
            (-(RIGID_BETA * inv_h) * e.x).clamp(-max_rot, max_rot),
            (-(RIGID_BETA * inv_h) * e.y).clamp(-max_rot, max_rot),
            (-(RIGID_BETA * inv_h) * e.z).clamp(-max_rot, max_rot),
        );
        let data = RigidSolverData { joint_index, ai, bi, points, point_count, ang_bias };
        if warm_start {
            for k in 0..3 {
                apply_pair(bodies, ai, bi, Vec3::axis(0) * j.impulse_lin[k * 3]
                    + Vec3::axis(1) * j.impulse_lin[k * 3 + 1]
                    + Vec3::axis(2) * j.impulse_lin[k * 3 + 2],
                    points[k].ra, points[k].rb);
            }
        }
        return Some(data);
    }

    // BallSocket：单锚点对齐
    let delta = (b.pos + rb) - (a.pos + ra);
    for ax in 0..3 {
        let n = Vec3::axis(ax);
        let rna = ra.cross(n);
        let rnb = rb.cross(n);
        let kk = a.inv_mass
            + b.inv_mass
            + rna.dot(a.inv_inertia_world.mul_vec(rna))
            + rnb.dot(b.inv_inertia_world.mul_vec(rnb));
        points[0].k[ax] = if kk > 1e-9 { 1.0 / kk } else { 0.0 };
        let max_lin = RIGID_MAX_LIN_CORRECTION * inv_h;
        points[0].bias[ax] = (-(RIGID_BETA * inv_h) * delta.component(ax)).clamp(-max_lin, max_lin);
    }
    points[0].ra = ra;
    points[0].rb = rb;
    let data = RigidSolverData {
        joint_index,
        ai,
        bi,
        points,
        point_count,
        ang_bias: Vec3::ZERO,
    };
    if warm_start {
        apply_pair(
            bodies,
            ai,
            bi,
            Vec3::axis(0) * j.impulse_lin[0]
                + Vec3::axis(1) * j.impulse_lin[1]
                + Vec3::axis(2) * j.impulse_lin[2],
            ra,
            rb,
        );
    }
    Some(data)
}

#[inline]
fn apply_angular_impulse(bodies: &mut [Body], ai: usize, bi: usize, impulse: Vec3) {
    {
        let a = &mut bodies[ai];
        if a.inv_mass > 0.0 {
            a.ang_vel -= a.inv_inertia_world.mul_vec(impulse);
        }
    }
    {
        let b = &mut bodies[bi];
        if b.inv_mass > 0.0 {
            b.ang_vel += b.inv_inertia_world.mul_vec(impulse);
        }
    }
}

pub fn solve_rigid_joint(bodies: &mut [Body], d: &RigidSolverData, j: &mut RigidJoint) {
    for pi in 0..d.point_count {
        let p = &d.points[pi];
        for ax in 0..3 {
            let n = Vec3::axis(ax);
            let vn = joint_rel_vel(bodies, d.ai, d.bi, p.ra, p.rb).dot(n);
            let dj = (p.bias[ax] - vn) * p.k[ax];
            j.impulse_lin[pi * 3 + ax] += dj;
            apply_pair(bodies, d.ai, d.bi, n * dj, p.ra, p.rb);
        }
    }
    if d.point_count == 3 && d.ang_bias.len_sq() > 1e-12 {
        // 角速度误差修正：直接把相对角速度拉向目标（与位置锚点协同收敛）。
        let wrel = bodies[d.bi].ang_vel - bodies[d.ai].ang_vel;
        let target = d.ang_bias;
        let k = {
            let a = &bodies[d.ai];
            let b = &bodies[d.bi];
            (a.inv_inertia_world.m[0][0] + b.inv_inertia_world.m[0][0]
                + a.inv_inertia_world.m[1][1] + b.inv_inertia_world.m[1][1]
                + a.inv_inertia_world.m[2][2] + b.inv_inertia_world.m[2][2])
                * (1.0 / 3.0)
        };
        if k > 1e-9 {
            let delta = (target - wrel) * (1.0 / (3.0 * k));
            apply_angular_impulse(bodies, d.ai, d.bi, delta);
        }
    }
}


// ============ 铰链关节 / 滑动关节（1.0.0） ============

#[inline]
fn ortho_basis(h: Vec3) -> (Vec3, Vec3) {
    let helper = if h.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    let u = h.cross(helper).normalized();
    let v = h.cross(u);
    (u, v)
}

/// 铰链关节：锚点对齐 + 只允许绕 axis 的相对旋转（可带角度限位与马达）。
#[derive(Clone, Copy, Debug)]
pub struct HingeJoint {
    pub handle: u32,
    pub gen: u32,
    pub body_a: u32,
    pub body_b: u32,
    pub local_a: Vec3,
    pub local_b: Vec3,
    /// 铰链轴（a 局部、已归一）
    pub axis_a: Vec3,
    pub ref_rel: Quat,
    pub limit_enabled: bool,
    pub min_angle: f32,
    pub max_angle: f32,
    pub motor_enabled: bool,
    pub motor_speed: f32,
    pub motor_max_torque: f32,
    pub impulse_lin: [f32; 3],
    pub impulse_ang: [f32; 2],
    pub limit_impulse: f32,
    pub motor_impulse: f32,
    pub alive: bool,
}

pub struct HingeSolverData {
    pub joint_index: usize,
    pub ai: usize,
    pub bi: usize,
    pub anchor: RigidPointData,
    pub u: Vec3,
    pub v: Vec3,
    pub k_u: f32,
    pub k_v: f32,
    pub bias_u: f32,
    pub bias_v: f32,
    /// 绕轴角（当前）与限位 bias（沿轴单边角速度修正，正值表示推动正向旋转）
    pub angle: f32,
    pub axis: Vec3,
    pub axis_k: f32,
    pub limit_bias: f32,
    pub has_limit_bias: bool,
}

/// 滑动关节：只允许沿 axis 的相对平移（可带行程限位与马达）。
#[derive(Clone, Copy, Debug)]
pub struct SliderJoint {
    pub handle: u32,
    pub gen: u32,
    pub body_a: u32,
    pub body_b: u32,
    pub local_a: Vec3,
    pub local_b: Vec3,
    pub axis_a: Vec3,
    pub ref_rel: Quat,
    pub limit_enabled: bool,
    pub min_pos: f32,
    pub max_pos: f32,
    pub motor_enabled: bool,
    pub motor_speed: f32,
    pub motor_max_force: f32,
    pub impulse_u: f32,
    pub impulse_v: f32,
    /// 角锁定（3 轴，与 Fixed 相同的连续误差向量机制）
    pub impulse_ang: [f32; 3],
    pub limit_impulse: f32,
    pub motor_impulse: f32,
    pub alive: bool,
}

pub struct SliderSolverData {
    pub joint_index: usize,
    pub ai: usize,
    pub bi: usize,
    pub ra: Vec3,
    pub rb: Vec3,
    pub axis: Vec3,
    pub u: Vec3,
    pub v: Vec3,
    pub k_u: f32,
    pub k_v: f32,
    pub bias_u: f32,
    pub bias_v: f32,
    pub slide: f32,
    pub axis_k: f32,
    pub limit_bias: f32,
    pub has_limit_bias: bool,
    pub ang_bias: Vec3,
    pub ang_k: Vec3,
}

/// 通用关节配置（限位 / 马达），作用于 Hinge / Slider。limit 单位：铰链为弧度、滑动为米。
pub fn prepare_hinge(
    bodies: &mut [Body],
    ai: usize,
    bi: usize,
    j: &mut HingeJoint,
    joint_index: usize,
    h: f32,
    warm_start: bool,
) -> Option<HingeSolverData> {
    let (a, b) = (&bodies[ai], &bodies[bi]);
    if a.inv_mass == 0.0 && b.inv_mass == 0.0 {
        return None;
    }
    let inv_h = 1.0 / h;
    let ra = a.rot.rotate(j.local_a);
    let rb = b.rot.rotate(j.local_b);
    let delta = (b.pos + rb) - (a.pos + ra);
    let mut anchor = RigidPointData { ra, rb, bias: [0.0; 3], k: [0.0; 3] };
    let max_lin = RIGID_MAX_LIN_CORRECTION * inv_h;
    for ax in 0..3 {
        let n = Vec3::axis(ax);
        let rna = ra.cross(n);
        let rnb = rb.cross(n);
        let kk = a.inv_mass + b.inv_mass
            + rna.dot(a.inv_inertia_world.mul_vec(rna))
            + rnb.dot(b.inv_inertia_world.mul_vec(rnb));
        anchor.k[ax] = if kk > 1e-9 { 1.0 / kk } else { 0.0 };
        anchor.bias[ax] = (-(RIGID_BETA * inv_h) * delta.component(ax)).clamp(-max_lin, max_lin);
    }
    // 铰链轴（世界）
    let axis = a.rot.rotate(j.axis_a).normalized();
    if axis.len_sq() < 0.5 {
        return None;
    }
    let (u, v) = ortho_basis(axis);
    // 相对旋转误差
    let rel = a.rot.conjugate().mul(b.rot);
    let err = j.ref_rel.conjugate().mul(rel);
    let sgn = if err.w >= 0.0 { 1.0f32 } else { -1.0f32 };
    let e = Vec3::new(err.x * sgn, err.y * sgn, err.z * sgn) * 2.0;
    let e_perp = e - axis * e.dot(axis);
    let max_rot = RIGID_MAX_ROT_CORRECTION * inv_h;
    let iis = a.inv_inertia_world;
    let iib = b.inv_inertia_world;
    let k_u_raw = u.dot(iis.mul_vec(u)) + u.dot(iib.mul_vec(u));
    let k_v_raw = v.dot(iis.mul_vec(v)) + v.dot(iib.mul_vec(v));
    let k_u = if k_u_raw > 1e-9 { 1.0 / k_u_raw } else { 0.0 };
    let k_v = if k_v_raw > 1e-9 { 1.0 / k_v_raw } else { 0.0 };
    let bias_u = (-(RIGID_BETA * inv_h) * e_perp.dot(u)).clamp(-max_rot, max_rot);
    let bias_v = (-(RIGID_BETA * inv_h) * e_perp.dot(v)).clamp(-max_rot, max_rot);
    // 绕轴角：θ = 2 atan2(axis·v_err, w_err)
    let along = err.x * axis.x + err.y * axis.y + err.z * axis.z;
    let angle = 2.0 * along.atan2(err.w.abs().max(1e-9));
    let angle = if err.w < 0.0 { -angle } else { angle };
    let axis_k_raw = axis.dot(iis.mul_vec(axis)) + axis.dot(iib.mul_vec(axis));
    let axis_k = if axis_k_raw > 1e-9 { 1.0 / axis_k_raw } else { 0.0 };
    // 限位（单边 bias，沿 axis 角速度目标）
    let mut limit_bias = 0.0f32;
    let mut has_limit_bias = false;
    if j.limit_enabled {
        if angle < j.min_angle {
            limit_bias = ((j.min_angle - angle) * RIGID_BETA * inv_h).clamp(0.0, max_rot);
            has_limit_bias = true;
        } else if angle > j.max_angle {
            limit_bias = -((angle - j.max_angle) * RIGID_BETA * inv_h).clamp(0.0, max_rot);
            has_limit_bias = true;
        }
    }
    if warm_start {
        for ax in 0..3 {
            let n = Vec3::axis(ax);
            apply_pair(bodies, ai, bi, n * j.impulse_lin[ax], ra, rb);
        }
        apply_angular_impulse(bodies, ai, bi, u * j.impulse_ang[0] + v * j.impulse_ang[1]);
    }
    Some(HingeSolverData {
        joint_index,
        ai,
        bi,
        anchor,
        u,
        v,
        k_u,
        k_v,
        bias_u,
        bias_v,
        angle,
        axis,
        axis_k,
        limit_bias,
        has_limit_bias,
    })
}

pub fn solve_hinge(bodies: &mut [Body], d: &HingeSolverData, j: &mut HingeJoint) {
    // 锚点（3 轴）
    for ax in 0..3 {
        let n = Vec3::axis(ax);
        let vn = joint_rel_vel(bodies, d.ai, d.bi, d.anchor.ra, d.anchor.rb).dot(n);
        let dj = (d.anchor.bias[ax] - vn) * d.anchor.k[ax];
        j.impulse_lin[ax] += dj;
        apply_pair(bodies, d.ai, d.bi, n * dj, d.anchor.ra, d.anchor.rb);
    }
    // 垂直于轴的角误差（双向）
    for (k, (dir, bias, kk, slot)) in [(d.u, d.bias_u, d.k_u, 0usize), (d.v, d.bias_v, d.k_v, 1usize)].into_iter().enumerate() {
        let _ = k;
        let wrel = (bodies[d.bi].ang_vel - bodies[d.ai].ang_vel).dot(dir);
        let dj = (bias - wrel) * kk;
        j.impulse_ang[slot] += dj;
        apply_angular_impulse(bodies, d.ai, d.bi, dir * dj);
    }
    // 限位（单边，只能朝解除越限的方向推）
    if d.has_limit_bias {
        let wrel = (bodies[d.bi].ang_vel - bodies[d.ai].ang_vel).dot(d.axis);
        let dj = (d.limit_bias - wrel) * d.axis_k;
        let old = j.limit_impulse;
        let new_imp = if d.limit_bias > 0.0 { (old + dj).max(0.0) } else { (old + dj).min(0.0) };
        let d_imp = new_imp - old;
        j.limit_impulse = new_imp;
        apply_angular_impulse(bodies, d.ai, d.bi, d.axis * d_imp);
    } else {
        j.limit_impulse = 0.0;
    }
    // 马达（速度目标 + 力矩限幅）
    if j.motor_enabled && j.motor_max_torque > 0.0 {
        let wrel = (bodies[d.bi].ang_vel - bodies[d.ai].ang_vel).dot(d.axis);
        let dj = (j.motor_speed - wrel) * d.axis_k;
        let max_imp = j.motor_max_torque * (1.0 / 120.0_f32).min(0.05);
        // 以单步最大力矩限幅（按子步时间常数 1/120 估计）
        let new_imp = (j.motor_impulse + dj).clamp(-max_imp, max_imp);
        let d_imp = new_imp - j.motor_impulse;
        j.motor_impulse = new_imp;
        apply_angular_impulse(bodies, d.ai, d.bi, d.axis * d_imp);
    }
}

pub fn prepare_slider(
    bodies: &mut [Body],
    ai: usize,
    bi: usize,
    j: &mut SliderJoint,
    joint_index: usize,
    h: f32,
    warm_start: bool,
) -> Option<SliderSolverData> {
    let (a, b) = (&bodies[ai], &bodies[bi]);
    if a.inv_mass == 0.0 && b.inv_mass == 0.0 {
        return None;
    }
    let inv_h = 1.0 / h;
    let ra = a.rot.rotate(j.local_a);
    let rb = b.rot.rotate(j.local_b);
    let delta = (b.pos + rb) - (a.pos + ra);
    let axis = a.rot.rotate(j.axis_a).normalized();
    if axis.len_sq() < 0.5 {
        return None;
    }
    let (u, v) = ortho_basis(axis);
    let max_lin = RIGID_MAX_LIN_CORRECTION * inv_h;
    let kv = |n: Vec3| -> f32 {
        let rna = ra.cross(n);
        let rnb = rb.cross(n);
        let kk = a.inv_mass + b.inv_mass
            + rna.dot(a.inv_inertia_world.mul_vec(rna))
            + rnb.dot(b.inv_inertia_world.mul_vec(rnb));
        if kk > 1e-9 { 1.0 / kk } else { 0.0 }
    };
    let k_u = kv(u);
    let k_v = kv(v);
    let bias_u = (-(RIGID_BETA * inv_h) * delta.dot(u)).clamp(-max_lin, max_lin);
    let bias_v = (-(RIGID_BETA * inv_h) * delta.dot(v)).clamp(-max_lin, max_lin);
    // 沿轴位移与限位
    let slide = delta.dot(axis);
    let k_ax = kv(axis);
    let mut limit_bias = 0.0f32;
    let mut has_limit_bias = false;
    if j.limit_enabled {
        if slide < j.min_pos {
            limit_bias = ((j.min_pos - slide) * RIGID_BETA * inv_h).clamp(0.0, max_lin);
            has_limit_bias = true;
        } else if slide > j.max_pos {
            limit_bias = -((slide - j.max_pos) * RIGID_BETA * inv_h).clamp(0.0, max_lin);
            has_limit_bias = true;
        }
    }
    // 旋转全锁（同 Fixed 的连续四元数误差向量）
    let rel = a.rot.conjugate().mul(b.rot);
    let err = j.ref_rel.conjugate().mul(rel);
    let sgn = if err.w >= 0.0 { 1.0f32 } else { -1.0f32 };
    let e = Vec3::new(err.x * sgn, err.y * sgn, err.z * sgn) * 2.0;
    let max_rot = RIGID_MAX_ROT_CORRECTION * inv_h;
    let ang_bias = Vec3::new(
        (-(RIGID_BETA * inv_h) * e.x).clamp(-max_rot, max_rot),
        (-(RIGID_BETA * inv_h) * e.y).clamp(-max_rot, max_rot),
        (-(RIGID_BETA * inv_h) * e.z).clamp(-max_rot, max_rot),
    );
    let ang_k = Vec3::new(
        {
            let kk = a.inv_inertia_world.m[0][0] + b.inv_inertia_world.m[0][0];
            if kk > 1e-9 { 1.0 / kk } else { 0.0 }
        },
        {
            let kk = a.inv_inertia_world.m[1][1] + b.inv_inertia_world.m[1][1];
            if kk > 1e-9 { 1.0 / kk } else { 0.0 }
        },
        {
            let kk = a.inv_inertia_world.m[2][2] + b.inv_inertia_world.m[2][2];
            if kk > 1e-9 { 1.0 / kk } else { 0.0 }
        },
    );
    if warm_start {
        apply_pair(bodies, ai, bi, u * j.impulse_u + v * j.impulse_v, ra, rb);
        for k in 0..3 {
            apply_angular_impulse(bodies, ai, bi, Vec3::axis(k) * j.impulse_ang[k]);
        }
    }
    Some(SliderSolverData {
        joint_index,
        ai,
        bi,
        ra,
        rb,
        axis,
        u,
        v,
        k_u,
        k_v,
        bias_u,
        bias_v,
        slide,
        axis_k: k_ax,
        limit_bias,
        has_limit_bias,
        ang_bias,
        ang_k,
    })
}

pub fn solve_slider(bodies: &mut [Body], d: &SliderSolverData, j: &mut SliderJoint) {
    // 垂直轴（2 个线性约束）
    for (dir, bias, kk, slot) in [(d.u, d.bias_u, d.k_u, 0usize), (d.v, d.bias_v, d.k_v, 1usize)] {
        let vn = joint_rel_vel(bodies, d.ai, d.bi, d.ra, d.rb).dot(dir);
        let dj = (bias - vn) * kk;
        if slot == 0 {
            j.impulse_u += dj;
        } else {
            j.impulse_v += dj;
        }
        apply_pair(bodies, d.ai, d.bi, dir * dj, d.ra, d.rb);
    }
    // 旋转全锁（3 轴）
    for k in 0..3 {
        let ax = Vec3::axis(k);
        let wrel = (bodies[d.bi].ang_vel - bodies[d.ai].ang_vel).dot(ax);
        let dj = (d.ang_bias.component(k) - wrel) * d.ang_k.component(k);
        j.impulse_ang[k] += dj;
        apply_angular_impulse(bodies, d.ai, d.bi, ax * dj);
    }
    // 限位（单边沿轴）
    if d.has_limit_bias {
        let vn = joint_rel_vel(bodies, d.ai, d.bi, d.ra, d.rb).dot(d.axis);
        let dj = (d.limit_bias - vn) * d.axis_k;
        let old = j.limit_impulse;
        let new_imp = if d.limit_bias > 0.0 { (old + dj).max(0.0) } else { (old + dj).min(0.0) };
        let d_imp = new_imp - old;
        j.limit_impulse = new_imp;
        apply_pair(bodies, d.ai, d.bi, d.axis * d_imp, d.ra, d.rb);
    } else {
        j.limit_impulse = 0.0;
    }
    // 马达（沿轴速度目标 + 力限幅）
    if j.motor_enabled && j.motor_max_force > 0.0 {
        let vn = joint_rel_vel(bodies, d.ai, d.bi, d.ra, d.rb).dot(d.axis);
        let dj = (j.motor_speed - vn) * d.axis_k;
        let max_imp = j.motor_max_force * (1.0 / 120.0_f32).min(0.05);
        let new_imp = (j.motor_impulse + dj).clamp(-max_imp, max_imp);
        let d_imp = new_imp - j.motor_impulse;
        j.motor_impulse = new_imp;
        apply_pair(bodies, d.ai, d.bi, d.axis * d_imp, d.ra, d.rb);
    }
}
