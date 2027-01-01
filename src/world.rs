use crate::body::{Body, BodyKind};
use crate::ccd::sweep_sphere;
use crate::collide::{collide, Manifold};
use crate::joint::{prepare_joint, solve_joint, DistanceJoint, JointInfo, JointSolverData};
use crate::material::{self, MaterialPreset};
use crate::math::{Quat, Vec3};
use crate::optimizer;
use crate::shape::Shape;
use crate::spring::{self, SpringInfo, SpringJoint};
use crate::thermal;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ContactInfo {
    pub body_a: u32,
    pub body_b: u32,
    pub nx: f32,
    pub ny: f32,
    pub nz: f32,
    pub px: f32,
    pub py: f32,
    pub pz: f32,
    pub penetration: f32,
    pub normal_impulse: f32,
    pub tangent_impulse: f32,
}

pub struct World {
    pub bodies: Vec<Body>,
    free: Vec<u32>,
    pub gravity: Vec3,
    pub velocity_iterations: u32,
    pub position_iterations: u32,
    pub max_substeps: u32,
    pub max_substep_dt: f32,
    pub warm_start_enabled: bool,
    pub sleep_enabled: bool,
    pub newtonian_gravity_enabled: bool,
    pub electromagnetic_enabled: bool,
    pub magnetic_field: Vec3,
    pub fluid_density: f32,
    pub fluid_level: f32,
    pub air_density: f32,
    pub wind: Vec3,
    pub air_viscosity: f32,
    pub magnus_enabled: bool,
    pub magnus_coefficient: f32,
    pub atmosphere_enabled: bool,
    pub fluid_viscosity: f32,
    pub fluid_flow: Vec3,
    pub added_mass_enabled: bool,
    pub frame_omega: Vec3,
    pub frame_origin: Vec3,
    pub fixed_substeps: u32,
    pub motion_optimization_enabled: bool,
    pub max_speed: f32,
    pub gyroscopic_enabled: bool,
    pub bernoulli_enabled: bool,
    pub flow_gradient: Vec3,
    pub gas_temperature: f32,
    pub thermal_enabled: bool,
    pub ambient_temperature: f32,
    pub radiation_enabled: bool,
    springs: Vec<SpringJoint>,
    spring_free: Vec<u32>,
    order: Vec<u32>,
    pairs: Vec<(u32, u32)>,
    manifolds: Vec<Manifold>,
    contacts: Vec<ContactInfo>,
    events: Vec<ContactInfo>,
    prev_pairs: Vec<u64>,
    cur_pairs: Vec<u64>,
    pending_events: Vec<ContactInfo>,
    cache: Vec<ContactCache>,
    joints: Vec<DistanceJoint>,
    joint_free: Vec<u32>,
    joint_data: Vec<JointSolverData>,
}

#[derive(Clone, Copy, Debug, Default)]
struct ContactCache {
    key: u64,
    normal: Vec3,
    used: bool,
    points: [(Vec3, Vec3, [f32; 3]); crate::collide::MAX_CONTACTS],
    count: usize,
}

impl World {
    pub fn new() -> World {
        World {
            bodies: Vec::new(),
            free: Vec::new(),
            gravity: Vec3::new(0.0, -9.81, 0.0),
            velocity_iterations: 10,
            position_iterations: 4,
            max_substeps: 8,
            max_substep_dt: 1.0 / 120.0,
            warm_start_enabled: true,
            sleep_enabled: true,
            newtonian_gravity_enabled: false,
            electromagnetic_enabled: false,
            magnetic_field: Vec3::ZERO,
            fluid_density: 0.0,
            fluid_level: 0.0,
            air_density: 1.225,
            wind: Vec3::ZERO,
            air_viscosity: 1.81e-5,
            magnus_enabled: false,
            magnus_coefficient: 0.5,
            atmosphere_enabled: false,
            fluid_viscosity: 0.0,
            fluid_flow: Vec3::ZERO,
            added_mass_enabled: false,
            frame_omega: Vec3::ZERO,
            frame_origin: Vec3::ZERO,
            fixed_substeps: 1,
            motion_optimization_enabled: false,
            max_speed: 0.0,
            gyroscopic_enabled: false,
            bernoulli_enabled: false,
            flow_gradient: Vec3::ZERO,
            gas_temperature: 0.0,
            thermal_enabled: false,
            ambient_temperature: 293.15,
            radiation_enabled: false,
            springs: Vec::new(),
            spring_free: Vec::new(),
            order: Vec::new(),
            pairs: Vec::new(),
            manifolds: Vec::new(),
            contacts: Vec::new(),
            events: Vec::new(),
            prev_pairs: Vec::new(),
            cur_pairs: Vec::new(),
            pending_events: Vec::new(),
            cache: Vec::new(),
            joints: Vec::new(),
            joint_free: Vec::new(),
            joint_data: Vec::new(),
        }
    }

    pub fn set_sleep_enabled(&mut self, enabled: bool) {
        self.sleep_enabled = enabled;
        if !enabled {
            for b in &mut self.bodies {
                if b.alive && b.kind == BodyKind::Dynamic {
                    b.wake();
                }
            }
        }
    }

    pub fn set_warm_start_enabled(&mut self, enabled: bool) {
        self.warm_start_enabled = enabled;
    }

    pub fn set_newtonian_gravity_enabled(&mut self, enabled: bool) {
        self.newtonian_gravity_enabled = enabled;
    }

    pub fn set_electromagnetic_enabled(&mut self, enabled: bool) {
        self.electromagnetic_enabled = enabled;
    }

    pub fn set_magnetic_field(&mut self, field: Vec3) {
        if field.x.is_finite() && field.y.is_finite() && field.z.is_finite() {
            self.magnetic_field = field;
        }
    }

    pub fn set_fluid(&mut self, density: f32, level: f32) {
        if density.is_finite() && density >= 0.0 && level.is_finite() {
            self.fluid_density = density;
            self.fluid_level = level;
        }
    }

    pub fn set_air_density(&mut self, density: f32) {
        if density.is_finite() && density >= 0.0 {
            self.air_density = density;
        }
    }

    pub(crate) fn finite_vec(v: Vec3) -> bool {
        v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
    }

    pub fn set_wind(&mut self, wind: Vec3) {
        if Self::finite_vec(wind) {
            self.wind = wind;
        }
    }

    pub fn set_air_viscosity(&mut self, viscosity: f32) {
        if viscosity.is_finite() && viscosity >= 0.0 {
            self.air_viscosity = viscosity;
        }
    }

    pub fn set_magnus_enabled(&mut self, enabled: bool) {
        self.magnus_enabled = enabled;
    }

    pub fn set_magnus_coefficient(&mut self, coefficient: f32) {
        if coefficient.is_finite() && coefficient >= 0.0 {
            self.magnus_coefficient = coefficient;
        }
    }

    pub fn set_atmosphere_enabled(&mut self, enabled: bool) {
        self.atmosphere_enabled = enabled;
    }

    pub fn set_fluid_viscosity(&mut self, viscosity: f32) {
        if viscosity.is_finite() && viscosity >= 0.0 {
            self.fluid_viscosity = viscosity;
        }
    }

    pub fn set_fluid_flow(&mut self, flow: Vec3) {
        if Self::finite_vec(flow) {
            self.fluid_flow = flow;
        }
    }

    pub fn set_added_mass_enabled(&mut self, enabled: bool) {
        self.added_mass_enabled = enabled;
    }

    pub fn set_frame_omega(&mut self, omega: Vec3) {
        if Self::finite_vec(omega) {
            self.frame_omega = omega;
        }
    }

    pub fn set_frame_origin(&mut self, origin: Vec3) {
        if Self::finite_vec(origin) {
            self.frame_origin = origin;
        }
    }

    pub fn set_fixed_substeps(&mut self, substeps: u32) {
        let n = substeps.clamp(1, 64);
        self.fixed_substeps = n;
        if self.max_substeps < n {
            self.max_substeps = n;
        }
    }

    /// 移动实体动作优化总开关：CFL 自适应子步、解析阻力积分、动量数值守卫与能量休眠。
    pub fn set_motion_optimization_enabled(&mut self, enabled: bool) {
        self.motion_optimization_enabled = enabled;
    }

    /// 速度上限（m/s，0 表示不限制）；超过上限时按动量方向等比缩放，防止数值爆炸。
    pub fn set_max_speed(&mut self, speed: f32) {
        if speed.is_finite() && speed >= 0.0 {
            self.max_speed = speed;
        }
    }

    /// 欧拉刚体旋转方程（角动量守恒 / 陀螺进动）。
    pub fn set_gyroscopic_enabled(&mut self, enabled: bool) {
        self.gyroscopic_enabled = enabled;
    }

    /// 伯努利压差升力：`F = ½ρV·∇|v_rel|²`。
    pub fn set_bernoulli_enabled(&mut self, enabled: bool) {
        self.bernoulli_enabled = enabled;
    }

    /// 流场速度平方梯度 `∇|v|²`（m/s²），由伯努利原理产生压强梯度。
    pub fn set_flow_gradient(&mut self, x: f32, y: f32, z: f32) {
        if Self::finite_vec(Vec3::new(x, y, z)) {
            self.flow_gradient = Vec3::new(x, y, z);
        }
    }

    /// 理想气体状态方程环境气温（K；<=0 表示关闭密度-温度修正）。
    pub fn set_gas_temperature(&mut self, kelvin: f32) {
        if kelvin.is_finite() && kelvin >= 0.0 {
            self.gas_temperature = kelvin;
        }
    }

    /// 牛顿冷却定律（热传导）开关。
    pub fn set_thermal_enabled(&mut self, enabled: bool) {
        self.thermal_enabled = enabled;
    }

    /// 环境温度（K）。
    pub fn set_ambient_temperature(&mut self, kelvin: f32) {
        if kelvin.is_finite() && kelvin > 0.0 {
            self.ambient_temperature = kelvin;
        }
    }

    /// 斯特藩-玻尔兹曼热辐射定律开关。
    pub fn set_radiation_enabled(&mut self, enabled: bool) {
        self.radiation_enabled = enabled;
    }

    pub fn set_body_material(&mut self, handle: u32, preset: MaterialPreset) -> bool {
        match self.body_index(handle) {
            Some(i) => material::apply_to_body(&mut self.bodies[i], preset),
            None => false,
        }
    }

    pub fn body_index(&self, handle: u32) -> Option<usize> {
        let low = handle & 0xffff;
        if low == 0 {
            return None;
        }
        let idx = (low - 1) as usize;
        let b = self.bodies.get(idx)?;
        if b.alive && b.handle == handle {
            Some(idx)
        } else {
            None
        }
    }

    pub fn add_sphere(&mut self, radius: f32, density: f32, pos: Vec3, kind: BodyKind) -> u32 {
        if !(radius > 0.0) || !radius.is_finite() || !density.is_finite() || !pos.x.is_finite() || !pos.y.is_finite() || !pos.z.is_finite() {
            return 0;
        }
        if kind == BodyKind::Dynamic && !(density > 0.0) {
            return 0;
        }
        self.add_body(Shape::Sphere { radius }, density, pos, Quat::IDENTITY, kind)
    }

    pub fn add_box(&mut self, half: Vec3, density: f32, pos: Vec3, rot: Quat, kind: BodyKind) -> u32 {
        if !(half.x > 0.0 && half.y > 0.0 && half.z > 0.0)
            || !half.x.is_finite()
            || !half.y.is_finite()
            || !half.z.is_finite()
            || !density.is_finite()
            || (kind == BodyKind::Dynamic && !(density > 0.0))
            || !pos.x.is_finite()
            || !pos.y.is_finite()
            || !pos.z.is_finite()
            || !rot.w.is_finite()
            || !rot.x.is_finite()
            || !rot.y.is_finite()
            || !rot.z.is_finite()
        {
            return 0;
        }
        self.add_body(Shape::Box { half }, density, pos, rot, kind)
    }

    pub fn add_body(&mut self, shape: Shape, density: f32, pos: Vec3, rot: Quat, kind: BodyKind) -> u32 {
        let (idx, gen) = if let Some(i) = self.free.pop() {
            (i as usize, self.bodies[i as usize].gen)
        } else {
            if self.bodies.len() > 65533 {
                return 0;
            }
            (self.bodies.len(), 0)
        };
        let handle = ((gen & 0xffff) << 16) | ((idx as u32) + 1);
        if handle == 0 {
            self.free.push(idx as u32);
            return 0;
        }
        let body = Body::new(shape, density, pos, rot, kind, handle, gen);
        if idx == self.bodies.len() {
            self.bodies.push(body);
        } else {
            self.bodies[idx] = body;
        }
        handle
    }

    pub fn remove_body(&mut self, handle: u32) -> bool {
        if let Some(i) = self.body_index(handle) {
            self.bodies[i].alive = false;
            self.bodies[i].gen = self.bodies[i].gen.wrapping_add(1);
            self.free.push(i as u32);
            // 清除旧接触记录：槽位复用后新物体对必须重新触发 begin-contact 事件。
            let idx = i as u64;
            self.prev_pairs.retain(|&k| (k >> 32) != idx && (k & 0xffff_ffff) != idx);
            for j in &mut self.joints {
                if j.alive && (j.body_a == handle || j.body_b == handle) {
                    j.alive = false;
                }
            }
            true
        } else {
            false
        }
    }

    /// 距离关节：返回非 0 句柄表示成功；任一刚体失效、长度非法时返回 0。
    pub fn add_distance_joint(
        &mut self,
        a: u32,
        b: u32,
        local_a: Vec3,
        local_b: Vec3,
        length: f32,
        compliance: f32,
        damping: f32,
    ) -> u32 {
        if a == b || self.body_index(a).is_none() || self.body_index(b).is_none() {
            return 0;
        }
        if !length.is_finite() || length <= 0.0 || !compliance.is_finite() || compliance < 0.0
            || !damping.is_finite() || damping < 0.0
            || !local_a.x.is_finite() || !local_a.y.is_finite() || !local_a.z.is_finite()
            || !local_b.x.is_finite() || !local_b.y.is_finite() || !local_b.z.is_finite()
        {
            return 0;
        }
        let (idx, gen) = if let Some(i) = self.joint_free.pop() {
            (i as usize, self.joints[i as usize].gen)
        } else {
            if self.joints.len() > 65533 {
                return 0;
            }
            (self.joints.len(), 0)
        };
        let handle = ((gen & 0xffff) << 16) | ((idx as u32) + 1);
        if handle == 0 {
            self.joint_free.push(idx as u32);
            return 0;
        }
        let j = DistanceJoint {
            handle,
            gen,
            body_a: a,
            body_b: b,
            local_a,
            local_b,
            length,
            compliance,
            damping: damping.min(1.0),
            impulse: 0.0,
            alive: true,
        };
        if idx == self.joints.len() {
            self.joints.push(j);
        } else {
            self.joints[idx] = j;
        }
        for body in &mut self.bodies {
            if body.alive && (body.handle == a || body.handle == b) {
                body.wake();
            }
        }
        handle
    }

    pub fn remove_distance_joint(&mut self, handle: u32) -> bool {
        let low = handle & 0xffff;
        if low == 0 {
            return false;
        }
        let idx = (low - 1) as usize;
        if let Some(j) = self.joints.get_mut(idx) {
            if j.alive && j.handle == handle {
                j.alive = false;
                j.gen = j.gen.wrapping_add(1);
                self.joint_free.push(idx as u32);
                return true;
            }
        }
        false
    }

    pub fn joint_count(&self) -> usize {
        self.joints.iter().filter(|j| j.alive).count()
    }

    /// 射线投射：返回沿 dir（可为任意长度，内部归一化）方向 [0, max_t] 内的最近命中。
    /// 起点 inside 刚体时 t=0、法线朝外。被过滤掩码排除的刚体不参与检测。
    pub fn raycast(&self, origin: Vec3, dir: Vec3, max_t: f32) -> Option<RayHit> {
        if !origin.x.is_finite() || !origin.y.is_finite() || !origin.z.is_finite() {
            return None;
        }
        if !dir.x.is_finite() || !dir.y.is_finite() || !dir.z.is_finite() || !max_t.is_finite() || max_t <= 0.0 {
            return None;
        }
        let len_sq = dir.len_sq();
        if len_sq <= 1e-12 {
            return None;
        }
        let dir_len = len_sq.sqrt();
        let max_param = max_t / dir_len;
        let mut best: Option<RayHit> = None;
        for b in &self.bodies {
            if !b.alive {
                continue;
            }
            let hit = match b.shape {
                Shape::Sphere { radius } => raycast_sphere(origin, dir, max_param, b.pos, radius, b.rot),
                Shape::Box { half } => raycast_box(origin, dir, max_param, b.pos, b.rot, half),
            };
            if let Some((t_param, point, normal)) = hit {
                let t = t_param * dir_len;
                let better = match &best {
                    None => true,
                    Some(prev) => t < prev.t,
                };
                if better {
                    best = Some(RayHit {
                        handle: b.handle,
                        t,
                        point,
                        normal,
                    });
                }
            }
        }
        best
    }

    /// 点查询：返回距 point 有符号距离（外部为正、内部为负）最小的刚体及表面信息。
    pub fn point_query(&self, point: Vec3) -> Option<PointHit> {
        if !point.x.is_finite() || !point.y.is_finite() || !point.z.is_finite() {
            return None;
        }
        let mut best: Option<PointHit> = None;
        for b in &self.bodies {
            if !b.alive {
                continue;
            }
            let (dist, normal, surface) = match b.shape {
                Shape::Sphere { radius } => {
                    let r = radius.max(0.0);
                    let d = point - b.pos;
                    let l = d.len();
                    if l > 1e-12 {
                        let n = d * (1.0 / l);
                        (l - r, n, b.pos + n * r)
                    } else {
                        (-r, Vec3::new(0.0, 1.0, 0.0), b.pos + Vec3::new(0.0, r, 0.0))
                    }
                }
                Shape::Box { half } => {
                    let h = half.abs();
                    let inv = b.rot.conjugate();
                    let q = inv.rotate(point - b.pos);
                    let dist = crate::ccd::box_sdf(q, h);
                    let n_local = crate::ccd::box_outward(q, h);
                    let n = b.rot.rotate(n_local);
                    (dist, n, point - n * dist)
                }
            };
            let better = match &best {
                None => true,
                Some(prev) => dist < prev.distance,
            };
            if better {
                best = Some(PointHit {
                    handle: b.handle,
                    distance: dist,
                    point: surface,
                    normal,
                });
            }
        }
        best
    }

    pub fn joint_info(&self, i: usize) -> Option<JointInfo> {
        let mut seen = 0;
        for j in &self.joints {
            if !j.alive {
                continue;
            }
            if seen == i {
                let ai = self.body_index(j.body_a)?;
                let bi = self.body_index(j.body_b)?;
                let a = &self.bodies[ai];
                let b = &self.bodies[bi];
                let pa = a.pos + a.rot.rotate(j.local_a);
                let pb = b.pos + b.rot.rotate(j.local_b);
                return Some(JointInfo {
                    body_a: j.body_a,
                    body_b: j.body_b,
                    length: j.length,
                    distance: (pb - pa).len(),
                });
            }
            seen += 1;
        }
        None
    }

    /// 弹簧-阻尼关节：F = k*(d-L) + hardening*(d-L)^3 + c*vn。
    /// break_distance > 0 时超过该距离自动断裂并移除关节。
    pub fn add_spring_joint(
        &mut self,
        a: u32,
        b: u32,
        local_a: Vec3,
        local_b: Vec3,
        length: f32,
        stiffness: f32,
        damping: f32,
        hardening: f32,
        break_distance: f32,
    ) -> u32 {
        if a == b || self.body_index(a).is_none() || self.body_index(b).is_none() {
            return 0;
        }
        let ok = [length, stiffness, damping, hardening, break_distance]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.0)
            && [local_a.x, local_a.y, local_a.z, local_b.x, local_b.y, local_b.z]
                .iter()
                .all(|v| v.is_finite());
        if !ok {
            return 0;
        }
        let (idx, gen) = if let Some(i) = self.spring_free.pop() {
            (i as usize, self.springs[i as usize].gen)
        } else {
            if self.springs.len() > 65533 {
                return 0;
            }
            (self.springs.len(), 0)
        };
        let handle = ((gen & 0xffff) << 16) | ((idx as u32) + 1);
        if handle == 0 {
            self.spring_free.push(idx as u32);
            return 0;
        }
        let s = SpringJoint {
            handle,
            gen,
            body_a: a,
            body_b: b,
            local_a,
            local_b,
            length,
            stiffness,
            damping,
            hardening,
            break_distance,
            force: 0.0,
            alive: true,
        };
        if idx == self.springs.len() {
            self.springs.push(s);
        } else {
            self.springs[idx] = s;
        }
        for body in &mut self.bodies {
            if body.alive && (body.handle == a || body.handle == b) {
                body.wake();
            }
        }
        handle
    }

    pub fn remove_spring_joint(&mut self, handle: u32) -> bool {
        let low = handle & 0xffff;
        if low == 0 {
            return false;
        }
        let idx = (low - 1) as usize;
        if let Some(s) = self.springs.get_mut(idx) {
            if s.alive && s.handle == handle {
                s.alive = false;
                s.gen = s.gen.wrapping_add(1);
                s.force = 0.0;
                self.spring_free.push(idx as u32);
                return true;
            }
        }
        false
    }

    pub fn spring_count(&self) -> usize {
        self.springs.iter().filter(|s| s.alive).count()
    }

    pub fn spring_info(&self, i: usize) -> Option<SpringInfo> {
        let mut seen = 0;
        for s in &self.springs {
            if !s.alive {
                continue;
            }
            if seen == i {
                let ai = self.body_index(s.body_a)?;
                let bi = self.body_index(s.body_b)?;
                let a = &self.bodies[ai];
                let b = &self.bodies[bi];
                let pa = a.pos + a.rot.rotate(s.local_a);
                let pb = b.pos + b.rot.rotate(s.local_b);
                return Some(SpringInfo {
                    body_a: s.body_a,
                    body_b: s.body_b,
                    length: s.length,
                    distance: (pb - pa).len(),
                    force: s.force,
                });
            }
            seen += 1;
        }
        None
    }

    pub fn step(&mut self, dt: f32) {
        self.events.clear();
        if !dt.is_finite() || dt <= 0.0 || self.bodies.is_empty() {
            self.contacts.clear();
            self.manifolds.clear();
            return;
        }
        let dt = dt.min(0.5);
        let n = optimizer::safe_substeps(
            &self.bodies,
            dt,
            self.max_substep_dt,
            self.max_substeps,
            self.fixed_substeps,
            self.motion_optimization_enabled,
        );
        let h = dt / n as f32;
        for _ in 0..n {
            self.substep_ccd(h, 0);
        }
        self.snapshot_contacts();
    }

    /// 碰撞过滤：双向掩码均匹配才允许碰撞（默认 group=1 / mask=0xFFFF 全通过）。
    fn pair_allowed(a: &Body, b: &Body) -> bool {
        (a.filter_group & b.filter_mask) != 0 && (b.filter_group & a.filter_mask) != 0
    }

    /// 首次 TOI（单位秒），仅对启用 CCD 的动态球体生效。
    fn first_toi(&self, h: f32) -> Option<f32> {
        let mut best = h;
        for (i, a) in self.bodies.iter().enumerate() {
            if !a.alive || a.kind != BodyKind::Dynamic || a.sleeping || !a.ccd_enabled {
                continue;
            }
            let radius = match a.shape {
                Shape::Sphere { radius } => radius,
                _ => continue,
            };
            let disp = a.vel * h;
            if disp.len_sq() <= 1e-12 {
                continue;
            }
            for (j, b) in self.bodies.iter().enumerate() {
                if i == j || !b.alive {
                    continue;
                }
                if !Self::pair_allowed(a, b) {
                    continue;
                }
                if let Some((t, _)) = sweep_sphere(a.pos, radius, disp, b) {
                    if t > 1e-4 && t < 1.0 {
                        let secs = t * h;
                        if secs < best {
                            best = secs;
                        }
                    }
                }
            }
        }
        if best < h * (1.0 - 1e-4) {
            Some(best)
        } else {
            None
        }
    }

    fn substep_ccd(&mut self, h: f32, depth: u32) {
        if depth < 4 {
            if let Some(t) = self.first_toi(h) {
                if t > 1e-5 && t < h - 1e-5 {
                    // 略微越过 TOI 建立接触流形，随后按剩余时间继续求解。
                    let first = (t + (h * 1e-4).min(h - t)).min(h);
                    self.substep(first);
                    let rest = h - first;
                    if rest > 1e-9 {
                        self.substep_ccd(rest, depth + 1);
                    }
                    return;
                }
            }
        }
        self.substep(h);
    }

    fn substep(&mut self, h: f32) {
        thermal::apply_thermal(
            &mut self.bodies,
            h,
            self.ambient_temperature,
            self.thermal_enabled,
            self.radiation_enabled,
        );
        self.integrate_forces(h);
        for b in &mut self.bodies {
            if !b.alive {
                continue;
            }
            match b.kind {
                BodyKind::Dynamic => {
                    if !b.sleeping {
                        b.update_aabb();
                    }
                }
                BodyKind::Kinematic => b.update_aabb(),
                BodyKind::Static => {}
            }
            b.pseudo_vel = Vec3::ZERO;
            b.pseudo_ang_vel = Vec3::ZERO;
        }
        self.build_manifolds();
        self.prepare(h);
        self.prepare_joints(h);
        self.warm_start();
        self.solve_velocity();
        self.apply_rolling_resistance();
        self.solve_position();
        self.record_events();
        self.store_cache();
        self.integrate_positions(h);
        if self.motion_optimization_enabled || self.max_speed > 0.0 {
            let max_speed = self.max_speed;
            for b in &mut self.bodies {
                optimizer::sanitize_motion(b, max_speed);
            }
        }
        self.update_sleep(h);
    }

    fn warm_start(&mut self) {
        if !self.warm_start_enabled {
            return;
        }
        let mcount = self.manifolds.len();
        for mi in 0..mcount {
            let mut m = self.manifolds[mi];
            if manifold_is_sensor(&self.bodies, &m) {
                continue;
            }
            let ai = m.a as usize;
            let bi = m.b as usize;
            let n = m.normal;
            for pi in 0..m.count {
                let p = &mut m.points[pi];
                if p.normal_impulse == 0.0 && p.tangent_impulse[0] == 0.0 && p.tangent_impulse[1] == 0.0 {
                    continue;
                }
                let impulse = n * p.normal_impulse
                    + m.tangent[0] * p.tangent_impulse[0]
                    + m.tangent[1] * p.tangent_impulse[1];
                apply_pair(&mut self.bodies, ai, bi, impulse, p.ra, p.rb);
            }
            self.manifolds[mi] = m;
        }
    }

    fn store_cache(&mut self) {
        let mut cache = core::mem::take(&mut self.cache);
        cache.clear();
        for m in &self.manifolds {
            if m.count == 0 {
                continue;
            }
            let mut c = ContactCache {
                key: ((m.a as u64) << 32) | (m.b as u64),
                normal: m.normal,
                used: false,
                points: [(Vec3::ZERO, Vec3::ZERO, [0.0, 0.0, 0.0]); crate::collide::MAX_CONTACTS],
                count: m.count,
            };
            for pi in 0..m.count {
                let p = &m.points[pi];
                c.points[pi] = (p.ra, p.rb, [p.normal_impulse, p.tangent_impulse[0], p.tangent_impulse[1]]);
            }
            cache.push(c);
        }
        self.cache = cache;
    }

    /// 高度与温度修正后的空气密度（指数大气 + 理想气体状态方程）。
    fn air_density_at(&self, y: f32) -> f32 {
        let rho = thermal::ideal_gas_density(self.air_density, self.gas_temperature);
        if self.atmosphere_enabled {
            rho * (-y.max(0.0) / 8500.0).exp()
        } else {
            rho
        }
    }

    fn integrate_forces(&mut self, h: f32) {
        spring::apply_springs(&mut self.bodies, &mut self.springs, &mut self.spring_free);
        self.apply_field_forces();
        let g = self.gravity;
        let fluid_density = self.fluid_density;
        let fluid_level = self.fluid_level;
        let added_mass_enabled = self.added_mass_enabled;
        let optimized = self.motion_optimization_enabled;
        let gyro = self.gyroscopic_enabled;
        let rho_air_base = thermal::ideal_gas_density(self.air_density, self.gas_temperature);
        let atmosphere_enabled = self.atmosphere_enabled;
        let air_viscosity = self.air_viscosity;
        let fluid_viscosity = self.fluid_viscosity;
        for b in &mut self.bodies {
            if !b.alive {
                continue;
            }
            if b.kind != BodyKind::Dynamic {
                b.force = Vec3::ZERO;
                b.torque = Vec3::ZERO;
                continue;
            }
            if b.sleeping {
                b.force = Vec3::ZERO;
                b.torque = Vec3::ZERO;
                continue;
            }
            b.update_inertia();
            // 流体附加质量（球体理论值 0.5ρV）：浸没越深惯性越大，水下运动更真实。
            let added_mass = if added_mass_enabled && fluid_density > 0.0 {
                0.5 * fluid_density * submerged_volume(b, fluid_level)
            } else {
                0.0
            };
            let inv_mass_eff = if b.mass + added_mass > 1e-9 {
                1.0 / (b.mass + added_mass)
            } else {
                b.inv_mass
            };
            let acc = (g * b.gravity_scale * b.mass + b.force) * inv_mass_eff;
            // 欧拉旋转方程：开启时按角动量定理 L(t+h)=L+τh 精确积分，保证自由进动守恒。
            let base_w = if gyro {
                optimizer::integrate_angular_momentum(b, h)
            } else {
                b.ang_vel + b.inv_inertia_world.mul_vec(b.torque) * h
            };
            if optimized {
                // 依据牛顿第二定律与 Stokes / Newton 阻力解析解更新移动实体，
                // 避免大步长显式积分的终端速度超调与自旋数值发散。
                let rho_air = if atmosphere_enabled {
                    rho_air_base * (-b.pos.y.max(0.0) / 8500.0).exp()
                } else {
                    rho_air_base
                };
                let (k_lin, k_quad, k_ang) = optimizer::drag_rates(
                    b, inv_mass_eff, rho_air, air_viscosity, fluid_density, fluid_level, fluid_viscosity,
                );
                let v = optimizer::integrate_viscous(b.vel, acc, h, k_lin);
                b.vel = optimizer::quadratic_damp(v, h, k_quad);
                b.ang_vel = base_w / (1.0 + h * k_ang);
            } else {
                let lv = 1.0 / (1.0 + h * b.linear_damping.max(0.0));
                b.vel = (b.vel + acc * h) * lv;
                let av = 1.0 / (1.0 + h * b.angular_damping.max(0.0));
                b.ang_vel = base_w * av;
            }
            b.force = Vec3::ZERO;
            b.torque = Vec3::ZERO;
        }
    }

    fn build_manifolds(&mut self) {
        self.order.clear();
        for (i, b) in self.bodies.iter().enumerate() {
            if b.alive {
                self.order.push(i as u32);
            }
        }
        let bodies = &self.bodies;
        self.order.sort_unstable_by(|&i, &j| bodies[i as usize].aabb_min.x.total_cmp(&bodies[j as usize].aabb_min.x));
        self.pairs.clear();
        let count = self.order.len();
        for ii in 0..count {
            let i = self.order[ii];
            let bi = &self.bodies[i as usize];
            for jj in (ii + 1)..count {
                let j = self.order[jj];
                let bj = &self.bodies[j as usize];
                if bj.aabb_min.x > bi.aabb_max.x {
                    break;
                }
                if bj.aabb_min.y > bi.aabb_max.y || bj.aabb_max.y < bi.aabb_min.y {
                    continue;
                }
                if bj.aabb_min.z > bi.aabb_max.z || bj.aabb_max.z < bi.aabb_min.z {
                    continue;
                }
                if bi.inv_mass == 0.0 && bj.inv_mass == 0.0 {
                    continue;
                }
                if bi.sleeping && bj.sleeping {
                    continue;
                }
                if !Self::pair_allowed(bi, bj) {
                    continue;
                }
                if i < j {
                    self.pairs.push((i, j));
                } else {
                    self.pairs.push((j, i));
                }
            }
        }
        self.manifolds.clear();
        for k in 0..self.pairs.len() {
            let (ai, bi) = self.pairs[k];
            let m = {
                let a = &self.bodies[ai as usize];
                let b = &self.bodies[bi as usize];
                collide(a, ai, b, bi)
            };
            if let Some(m) = m {
                let a = &self.bodies[ai as usize];
                let b = &self.bodies[bi as usize];
                let a_active = match a.kind {
                    BodyKind::Dynamic => !a.sleeping,
                    BodyKind::Kinematic => a.vel.len_sq() > 1e-4 || a.ang_vel.len_sq() > 1e-4,
                    BodyKind::Static => false,
                };
                let b_active = match b.kind {
                    BodyKind::Dynamic => !b.sleeping,
                    BodyKind::Kinematic => b.vel.len_sq() > 1e-4 || b.ang_vel.len_sq() > 1e-4,
                    BodyKind::Static => false,
                };
                let wake_a = a.sleeping && b_active;
                let wake_b = b.sleeping && a_active;
                if wake_a {
                    self.bodies[ai as usize].wake();
                }
                if wake_b {
                    self.bodies[bi as usize].wake();
                }
                self.manifolds.push(m);
            }
        }
    }

    fn prepare(&mut self, h: f32) {
        const BETA: f32 = 0.2;
        const SLOP: f32 = 0.002;
        const MAX_BIAS: f32 = 2.5;
        let inv_h = 1.0 / h;
        let bodies = &self.bodies;
        let cache = &mut self.cache;
        for m in &mut self.manifolds {
            if manifold_is_sensor(bodies, m) {
                continue;
            }
            let a = &bodies[m.a as usize];
            let b = &bodies[m.b as usize];
            let (ia, ib) = (a.inv_mass, b.inv_mass);
            let (iia, iib) = (a.inv_inertia_world, b.inv_inertia_world);
            let (va, wa, vb, wb) = (a.vel, a.ang_vel, b.vel, b.ang_vel);
            let n = m.normal;
            let tang = m.tangent;
            let restitution = m.restitution;
            let rest_threshold = a.restitution_threshold.max(b.restitution_threshold);
            let rest_decay = a.restitution_decay.max(b.restitution_decay);
            for pi in 0..m.count {
                let p = &mut m.points[pi];
                let rna = p.ra.cross(n);
                let rnb = p.rb.cross(n);
                let k = ia + ib + rna.dot(iia.mul_vec(rna)) + rnb.dot(iib.mul_vec(rnb));
                p.mass_n = if k > 1e-9 { 1.0 / k } else { 0.0 };
                for ti in 0..2 {
                    let t = tang[ti];
                    let rta = p.ra.cross(t);
                    let rtb = p.rb.cross(t);
                    let kt = ia + ib + rta.dot(iia.mul_vec(rta)) + rtb.dot(iib.mul_vec(rtb));
                    p.mass_t[ti] = if kt > 1e-9 { 1.0 / kt } else { 0.0 };
                }
                let rv = (vb + wb.cross(p.rb)) - (va + wa.cross(p.ra));
                let vn0 = rv.dot(n);
                let impact = (-vn0).max(0.0);
                // 真实材料：低于塑性阈值不反弹，高速碰撞恢复系数随冲击速度衰减。
                let e_eff = if rest_threshold > 0.0 && impact <= rest_threshold {
                    0.0
                } else if rest_decay > 0.0 && impact > rest_threshold {
                    restitution / (1.0 + rest_decay * (impact - rest_threshold))
                } else {
                    restitution
                };
                p.bias = if vn0 < -1.0 { -e_eff * vn0 } else { 0.0 };
                let pen = (p.penetration - SLOP).max(0.0);
                p.bias_pos = (BETA * pen * inv_h).min(MAX_BIAS);
                p.normal_impulse = 0.0;
                p.tangent_impulse = [0.0, 0.0];
                p.pseudo_impulse = 0.0;
            }
            let key = ((m.a as u64) << 32) | (m.b as u64);
            if self.warm_start_enabled && m.count > 0 {
                let (mut ca, mut cn) = (Vec3::ZERO, 0.0f32);
                for pi in 0..m.count {
                    let p = &m.points[pi];
                    ca += p.ra;
                    cn += (p.ra - m.points[0].ra).len_sq();
                }
                ca = ca * (1.0 / m.count as f32);
                cn = (cn / m.count as f32).sqrt().max(1.0e-3);
                let mut best = usize::MAX;
                let mut best_d = f32::MAX;
                let mut best_scale = 1.0f32;
                for ci in 0..cache.len() {
                    let c = &cache[ci];
                    if c.used || c.key != key || c.count == 0 || c.normal.dot(m.normal) <= 0.9 {
                        continue;
                    }
                    let (mut pa, mut pn) = (Vec3::ZERO, 0.0f32);
                    for qi in 0..c.count {
                        pa += c.points[qi].0;
                        pn += (c.points[qi].0 - c.points[0].0).len_sq();
                    }
                    pa = pa * (1.0 / c.count as f32);
                    pn = (pn / c.count as f32).sqrt().max(1.0e-3);
                    let dc = (ca - pa).len_sq() / cn.max(pn).powi(2);
                    if dc < 0.25 && dc < best_d {
                        best_d = dc;
                        best = ci;
                        best_scale = cn.max(pn);
                    }
                }
                if best != usize::MAX {
                    let c = &mut cache[best];
                    c.used = true;
                    let stabilizing = {
                        let mut stable = true;
                        for pi in 0..m.count {
                            let p = &m.points[pi];
                            let rv = (b.vel + b.ang_vel.cross(p.rb)) - (a.vel + a.ang_vel.cross(p.ra));
                            if rv.dot(m.normal) < -1.0 {
                                stable = false;
                                break;
                            }
                        }
                        stable
                    };
                    if stabilizing {
                        for pi in 0..m.count {
                            let p = &mut m.points[pi];
                            let mut bi = usize::MAX;
                            let mut bd = f32::MAX;
                            for qi in 0..c.count {
                                let d = (c.points[qi].0 - p.ra).len_sq();
                                if d < bd {
                                    bd = d;
                                    bi = qi;
                                }
                            }
                            if bi != usize::MAX && bd <= 0.25 * best_scale * best_scale {
                                let old = c.points[bi].2;
                                let n = old[0].max(0.0);
                                let f = m.friction * n;
                                p.normal_impulse = n;
                                p.tangent_impulse = [old[1].clamp(-f, f), old[2].clamp(-f, f)];
                            }
                        }
                    }
                }
            }
        }
    }

    fn prepare_joints(&mut self, h: f32) {
        self.joint_data.clear();
        for ji in 0..self.joints.len() {
            let mut j = self.joints[ji];
            if !j.alive {
                j.impulse = 0.0;
                self.joints[ji] = j;
                continue;
            }
            let ai = match self.body_index(j.body_a) {
                Some(i) => i,
                None => continue,
            };
            let bi = match self.body_index(j.body_b) {
                Some(i) => i,
                None => continue,
            };
            if let Some(d) = prepare_joint(&mut self.bodies, ai, bi, &mut j, ji, h, self.warm_start_enabled) {
                self.joints[ji].impulse = j.impulse;
                self.joint_data.push(d);
            } else {
                j.impulse = 0.0;
                self.joints[ji] = j;
            }
        }
    }

    fn solve_joints(&mut self) {
        for i in 0..self.joint_data.len() {
            let d = self.joint_data[i];
            let ji = d.joint_index;
            let mut imp = self.joints[ji].impulse;
            solve_joint(&mut self.bodies, &d, &mut imp);
            self.joints[ji].impulse = imp;
        }
    }

    /// 滚动阻力：法向冲量作用线沿滚动方向前移 c = Crr * r，产生阻碍滚动的力矩冲量。
    /// 纯滚动时接触点相对速度为零，改用两体质心相对切向速度判断滚动方向。
    fn apply_rolling_resistance(&mut self) {
        let mcount = self.manifolds.len();
        for mi in 0..mcount {
            let m = self.manifolds[mi];
            if m.count == 0 {
                continue;
            }
            let mut jn = 0.0f32;
            let mut vt = Vec3::ZERO;
            for p in &m.points[..m.count] {
                jn += p.normal_impulse;
                let rv = rel_vel(&self.bodies, m.a as usize, m.b as usize, p.ra, p.rb);
                vt += rv - m.normal * rv.dot(m.normal);
            }
            if jn <= 1e-8 {
                continue;
            }
            let mut vt = vt * (1.0 / m.count as f32);
            if vt.len_sq() < 1e-8 {
                let va = self.bodies[m.a as usize].vel;
                let vb = self.bodies[m.b as usize].vel;
                // 接触点相对速度为零（纯滚动）时，用质心相对切向速度作为滚动方向（b 相对 a）。
                let rel = vb - va;
                vt = rel - m.normal * rel.dot(m.normal);
            }
            if vt.len_sq() < 1e-8 {
                continue;
            }
            let t_hat = vt.normalized();
            let n = m.normal;
            for side in 0..2 {
                let idx = if side == 0 { m.a as usize } else { m.b as usize };
                let b = &self.bodies[idx];
                if b.kind != BodyKind::Dynamic || b.sleeping || !(b.rolling_friction > 0.0) {
                    continue;
                }
                let r = if side == 0 { m.points[0].ra } else { m.points[0].rb };
                let radius = r.len();
                if radius <= 1e-6 {
                    continue;
                }
                let c = b.rolling_friction.min(1.0) * radius;
                let extra = (t_hat * c).cross(n * jn);
                let sign = if side == 0 { -1.0 } else { 1.0 };
                let dw = b.inv_inertia_world.mul_vec(extra) * sign;
                if dw.len_sq() <= 1e-14 {
                    continue;
                }
                let b = &mut self.bodies[idx];
                let proj = b.ang_vel.dot(dw);
                if proj >= 0.0 {
                    continue;
                }
                let scale = (b.ang_vel.len() / dw.len()).min(1.0);
                b.ang_vel += dw * scale;
            }
        }
    }

    fn solve_velocity(&mut self) {
        let mcount = self.manifolds.len();
        for _ in 0..self.velocity_iterations {
            for mi in 0..mcount {
                let mut m = self.manifolds[mi];
                if manifold_is_sensor(&self.bodies, &m) {
                    continue;
                }
                let ai = m.a as usize;
                let bi = m.b as usize;
                let n = m.normal;
                for pi in 0..m.count {
                    let p = &mut m.points[pi];
                    let vn = rel_vel(&self.bodies, ai, bi, p.ra, p.rb).dot(n);
                    let dj = (p.bias - vn) * p.mass_n;
                    let new_imp = (p.normal_impulse + dj).max(0.0);
                    let dj = new_imp - p.normal_impulse;
                    p.normal_impulse = new_imp;
                    apply_pair(&mut self.bodies, ai, bi, n * dj, p.ra, p.rb);
                    for ti in 0..2 {
                        let t = m.tangent[ti];
                        let vt = rel_vel(&self.bodies, ai, bi, p.ra, p.rb).dot(t);
                        let djt = -vt * p.mass_t[ti];
                        let old = p.tangent_impulse[ti];
                        let static_limit = m.static_friction * p.normal_impulse;
                        // Stribeck 摩擦曲线：低速滑动更粘、高速更滑，可复现粘滑（stick-slip）。
                        let vs = self.bodies[ai].stribeck_velocity.max(self.bodies[bi].stribeck_velocity);
                        let kinetic_mu = if vs > 0.0 && m.static_friction > m.friction {
                            let s = vt / vs;
                            m.friction + (m.static_friction - m.friction) * (-s * s).exp()
                        } else {
                            m.friction
                        };
                        let kinetic_limit = kinetic_mu * p.normal_impulse;
                        // 静摩擦可完全锁住切向滑移；超出静摩擦上限后转为动摩擦。
                        let max_f = if (old + djt).abs() <= static_limit {
                            static_limit
                        } else {
                            kinetic_limit
                        };
                        let new_t = (old + djt).clamp(-max_f, max_f);
                        let djt = new_t - old;
                        p.tangent_impulse[ti] = new_t;
                        apply_pair(&mut self.bodies, ai, bi, t * djt, p.ra, p.rb);
                    }
                }
                self.manifolds[mi] = m;
            }
            self.solve_joints();
        }
    }

    fn solve_position(&mut self) {
        let mcount = self.manifolds.len();
        for _ in 0..self.position_iterations {
            for mi in 0..mcount {
                let mut m = self.manifolds[mi];
                if manifold_is_sensor(&self.bodies, &m) {
                    continue;
                }
                let ai = m.a as usize;
                let bi = m.b as usize;
                let n = m.normal;
                for pi in 0..m.count {
                    let p = &mut m.points[pi];
                    let vn = pseudo_rel(&self.bodies, ai, bi, p.ra, p.rb).dot(n);
                    let dj = (p.bias_pos - vn) * p.mass_n;
                    let new_imp = (p.pseudo_impulse + dj).max(0.0);
                    let dj = new_imp - p.pseudo_impulse;
                    p.pseudo_impulse = new_imp;
                    apply_pair_pseudo(&mut self.bodies, ai, bi, n * dj, p.ra, p.rb);
                }
                self.manifolds[mi] = m;
            }
        }
    }

    fn integrate_positions(&mut self, h: f32) {
        let precise_rot = self.gyroscopic_enabled || self.motion_optimization_enabled;
        for b in &mut self.bodies {
            if !b.alive {
                continue;
            }
            let mut moved = false;
            match b.kind {
                BodyKind::Dynamic => {
                    if !b.sleeping {
                        b.pos += (b.vel + b.pseudo_vel) * h;
                        let w = b.ang_vel + b.pseudo_ang_vel;
                        if self.gyroscopic_enabled && b.inv_inertia_local.x > 0.0
                            && b.inv_inertia_local.y > 0.0 && b.inv_inertia_local.z > 0.0
                        {
                            // 角动量守恒：L 固定在子步内，RK4 推进姿态后由 L 反解 ω。
                            let l = optimizer::world_angular_momentum(b);
                            b.rot = optimizer::integrate_orientation_rk4(b, l, h);
                            b.ang_vel = optimizer::omega_from_angular_momentum(
                                &b.rot, l, b.inv_inertia_local,
                            ) + b.pseudo_ang_vel;
                        } else {
                            b.rot = if precise_rot {
                                b.rot.integrate_midpoint(w, h)
                            } else {
                                b.rot.integrate(w, h)
                            };
                        }
                        moved = true;
                    }
                }
                BodyKind::Kinematic => {
                    b.pos += b.vel * h;
                    b.rot = b.rot.integrate(b.ang_vel, h);
                    moved = true;
                }
                BodyKind::Static => {}
            }
            // 位置积分后立即刷新 AABB，保证 step() 返回后外部查询读到的是最新包围盒。
            if moved {
                b.update_aabb();
            }
            b.pseudo_vel = Vec3::ZERO;
            b.pseudo_ang_vel = Vec3::ZERO;
        }
    }

    fn update_sleep(&mut self, h: f32) {
        if !self.sleep_enabled {
            return;
        }
        let energy_aware = self.motion_optimization_enabled;
        for b in &mut self.bodies {
            if b.alive && b.kind == BodyKind::Dynamic && !b.sleeping {
                // 优化器开启时按动能与外力功率判断静止，避免大惯量旋转体被误判休眠。
                let quiet = if energy_aware {
                    let specific_ke = optimizer::kinetic_energy(b) / b.mass.max(1e-6);
                    let force_acc = b.force.len() * b.inv_mass;
                    specific_ke < 0.00125 && force_acc < 0.05 && b.torque.len() < 0.01
                } else {
                    b.vel.len_sq() < 0.0025 && b.ang_vel.len_sq() < 0.01
                };
                if quiet {
                    b.sleep_time += h;
                    if b.sleep_time >= 0.5 {
                        b.sleeping = true;
                        b.vel = Vec3::ZERO;
                        b.ang_vel = Vec3::ZERO;
                        b.force = Vec3::ZERO;
                        b.torque = Vec3::ZERO;
                    }
                } else {
                    b.sleep_time = 0.0;
                }
            }
        }
    }

    fn record_events(&mut self) {
        let World { manifolds, bodies, prev_pairs, cur_pairs, pending_events, events, .. } = self;
        cur_pairs.clear();
        pending_events.clear();
        for m in manifolds.iter() {
            let sensor = manifold_is_sensor(bodies, m);
            if !sensor {
                let mut total = 0.0f32;
                for q in &m.points[..m.count] {
                    total += q.normal_impulse;
                }
                if total <= 1e-6 {
                    continue;
                }
            }
            let key = ((m.a as u64) << 32) | (m.b as u64);
            let existed = prev_pairs.binary_search(&key).is_ok();
            if !existed {
                let mut info = contact_info_of(bodies, m);
                info.penetration = 0.0;
                pending_events.push(info);
            }
            cur_pairs.push(key);
        }
        cur_pairs.sort_unstable();
        core::mem::swap(prev_pairs, cur_pairs);
        events.append(pending_events);
    }

    fn snapshot_contacts(&mut self) {
        let World { manifolds, bodies, contacts, .. } = self;
        contacts.clear();
        for m in manifolds.iter() {
            let sensor = manifold_is_sensor(bodies, m);
            if !sensor {
                let mut total = 0.0f32;
                for q in &m.points[..m.count] {
                    total += q.normal_impulse;
                }
                if total <= 1e-6 {
                    continue;
                }
            }
            contacts.push(contact_info_of(bodies, m));
        }
    }

    pub fn contact_count(&self) -> usize {
        self.contacts.len()
    }

    pub fn contact(&self, i: usize) -> Option<ContactInfo> {
        self.contacts.get(i).copied()
    }

    pub fn event_count(&self) -> usize {
        self.events.len()
    }

    pub fn event(&self, i: usize) -> Option<ContactInfo> {
        self.events.get(i).copied()
    }

    pub fn body_count(&self) -> usize {
        self.bodies.iter().filter(|b| b.alive).count()
    }

    pub fn memory_usage(&self) -> usize {
        core::mem::size_of::<World>()
            + self.bodies.capacity() * core::mem::size_of::<Body>()
            + self.free.capacity() * 4
            + self.order.capacity() * 4
            + self.pairs.capacity() * core::mem::size_of::<(u32, u32)>()
            + self.manifolds.capacity() * core::mem::size_of::<Manifold>()
            + (self.contacts.capacity() + self.events.capacity() + self.pending_events.capacity()) * core::mem::size_of::<ContactInfo>()
            + (self.prev_pairs.capacity() + self.cur_pairs.capacity()) * 8
            + self.joints.capacity() * core::mem::size_of::<DistanceJoint>()
            + self.joint_free.capacity() * 4
            + self.joint_data.capacity() * core::mem::size_of::<JointSolverData>()
    }
}

impl Default for World {
    fn default() -> World {
        World::new()
    }
}

fn contact_info_of(bodies: &[Body], m: &Manifold) -> ContactInfo {
    let mut total = 0.0f32;
    let mut p = Vec3::ZERO;
    let mut tsum = 0.0f32;
    let mut pen = 0.0f32;
    let base = bodies[m.a as usize].pos;
    for q in &m.points[..m.count] {
        let imp = q.normal_impulse;
        total += imp;
        p += (base + q.ra) * imp;
        tsum += (q.tangent_impulse[0] * q.tangent_impulse[0] + q.tangent_impulse[1] * q.tangent_impulse[1]).sqrt();
        if q.penetration > pen {
            pen = q.penetration;
        }
    }
    if total > 1e-9 {
        p = p * (1.0 / total);
    } else {
        p = base + m.points[0].ra;
    }
    ContactInfo {
        body_a: bodies[m.a as usize].handle,
        body_b: bodies[m.b as usize].handle,
        nx: m.normal.x,
        ny: m.normal.y,
        nz: m.normal.z,
        px: p.x,
        py: p.y,
        pz: p.z,
        penetration: pen,
        normal_impulse: total,
        tangent_impulse: tsum,
    }
}

#[inline]
fn rel_vel(bodies: &[Body], ai: usize, bi: usize, ra: Vec3, rb: Vec3) -> Vec3 {
    let a = &bodies[ai];
    let b = &bodies[bi];
    (b.vel + b.ang_vel.cross(rb)) - (a.vel + a.ang_vel.cross(ra))
}

#[inline]
fn pseudo_rel(bodies: &[Body], ai: usize, bi: usize, ra: Vec3, rb: Vec3) -> Vec3 {
    let a = &bodies[ai];
    let b = &bodies[bi];
    (b.pseudo_vel + b.pseudo_ang_vel.cross(rb)) - (a.pseudo_vel + a.pseudo_ang_vel.cross(ra))
}

#[inline]
pub(crate) fn apply_pair(bodies: &mut [Body], ai: usize, bi: usize, impulse: Vec3, ra: Vec3, rb: Vec3) {
    {
        let a = &mut bodies[ai];
        if a.inv_mass > 0.0 {
            a.vel -= impulse * a.inv_mass;
            a.ang_vel -= a.inv_inertia_world.mul_vec(ra.cross(impulse));
        }
    }
    {
        let b = &mut bodies[bi];
        if b.inv_mass > 0.0 {
            b.vel += impulse * b.inv_mass;
            b.ang_vel += b.inv_inertia_world.mul_vec(rb.cross(impulse));
        }
    }
}

#[inline]
fn apply_pair_pseudo(bodies: &mut [Body], ai: usize, bi: usize, impulse: Vec3, ra: Vec3, rb: Vec3) {
    {
        let a = &mut bodies[ai];
        if a.inv_mass > 0.0 {
            a.pseudo_vel -= impulse * a.inv_mass;
            a.pseudo_ang_vel -= a.inv_inertia_world.mul_vec(ra.cross(impulse));
        }
    }
    {
        let b = &mut bodies[bi];
        if b.inv_mass > 0.0 {
            b.pseudo_vel += impulse * b.inv_mass;
            b.pseudo_ang_vel += b.inv_inertia_world.mul_vec(rb.cross(impulse));
        }
    }
}

const GRAVITATIONAL_CONSTANT: f32 = 6.67430e-11;
const COULOMB_CONSTANT: f32 = 8.9875517923e9;

/// 射线投射命中：t 为沿（归一化）方向的距离，point 为命中点，normal 为表面外法线。
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct RayHit {
    pub handle: u32,
    pub t: f32,
    pub point: Vec3,
    pub normal: Vec3,
}

/// 点查询命中：distance 为有符号距离（外部为正、内部为负），point 为最近表面点。
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct PointHit {
    pub handle: u32,
    pub distance: f32,
    pub point: Vec3,
    pub normal: Vec3,
}

fn manifold_is_sensor(bodies: &[Body], m: &Manifold) -> bool {
    bodies[m.a as usize].sensor || bodies[m.b as usize].sensor
}

fn raycast_sphere(origin: Vec3, dir: Vec3, max_t: f32, center: Vec3, radius: f32, _rot: Quat) -> Option<(f32, Vec3, Vec3)> {
    let _ = _rot;
    let r = radius.max(0.0);
    let m = origin - center;
    let a = dir.len_sq();
    let b = m.dot(dir);
    let c = m.len_sq() - r * r;
    if c <= 0.0 {
        // 起点在球内：命中 t=0，法线取最近表面外向。
        let n = if m.len_sq() > 1e-12 { m.normalized() } else { Vec3::new(0.0, 1.0, 0.0) };
        return Some((0.0, origin, n));
    }
    let disc = b * b - a * c;
    if disc < 0.0 {
        return None;
    }
    let t = (-b - disc.sqrt()) / a;
    if t < 0.0 || t > max_t {
        return None;
    }
    let point = origin + dir * t;
    let n = (point - center).normalized();
    Some((t, point, if n.len_sq() > 1e-12 { n } else { Vec3::new(0.0, 1.0, 0.0) }))
}

fn raycast_box(origin: Vec3, dir: Vec3, max_t: f32, center: Vec3, rot: Quat, half: Vec3) -> Option<(f32, Vec3, Vec3)> {
    let h = half.abs();
    let inv = rot.conjugate();
    let p = inv.rotate(origin - center);
    let v = inv.rotate(dir);
    let a = v.len_sq();
    if a <= 1e-12 {
        return None;
    }
    let mut tmin = 0.0f32;
    let mut tmax = max_t;
    let mut tmin_axis = 0usize;
    let mut tmin_sign = 1.0f32;
    let mut inside = true;
    for i in 0..3 {
        let pi = p.component(i);
        let vi = v.component(i);
        let e = h.component(i);
        if pi.abs() > e {
            inside = false;
        }
        if vi.abs() < 1e-12 {
            if pi.abs() > e {
                return None;
            }
            continue;
        }
        let inv_v = 1.0 / vi;
        let (mut t1, mut t2) = (((-e - pi) * inv_v), ((e - pi) * inv_v));
        let mut sign = -1.0f32;
        if t1 > t2 {
            core::mem::swap(&mut t1, &mut t2);
            sign = 1.0;
        }
        if t1 > tmin {
            tmin = t1;
            tmin_axis = i;
            tmin_sign = sign;
        }
        tmax = tmax.min(t2);
        if tmin > tmax {
            return None;
        }
    }
    if inside {
        // 起点在盒内：命中 t=0，法线取最近面外向。
        let n_local = crate::ccd::box_outward(p, h);
        return Some((0.0, origin, rot.rotate(n_local)));
    }
    if tmin <= 0.0 || tmin > max_t {
        return None;
    }
    let point_local = p + v * tmin;
    let n_local = Vec3::axis(tmin_axis) * tmin_sign;
    let point = rot.rotate(point_local) + center;
    let normal = rot.rotate(n_local);
    Some((tmin, point, normal))
}

pub(crate) fn submerged_volume(b: &Body, level: f32) -> f32 {
    match b.shape {
        Shape::Sphere { radius } => {
            let r = radius.max(0.0);
            let h = (level - (b.pos.y - r)).clamp(0.0, 2.0 * r);
            core::f32::consts::PI * h * h * (3.0 * r - h) / 3.0
        }
        Shape::Box { half } => {
            let r = b.rot.to_mat3().abs();
            let h = half.abs();
            let ext_y = r.m[1][0] * h.x + r.m[1][1] * h.y + r.m[1][2] * h.z;
            let height = (2.0 * ext_y).max(1e-6);
            let frac = ((level - (b.pos.y - ext_y)) / height).clamp(0.0, 1.0);
            b.shape.volume() * frac
        }
    }
}

impl World {
    fn apply_field_forces(&mut self) {
        let n = self.bodies.len();
        let g_enabled = self.newtonian_gravity_enabled;
        let em = self.electromagnetic_enabled;
        let bfield = self.magnetic_field;
        let fluid_density = self.fluid_density;
        let fluid_level = self.fluid_level;
        let fluid_viscosity = self.fluid_viscosity;
        let fluid_flow = self.fluid_flow;
        let air_viscosity = self.air_viscosity;
        let wind = self.wind;
        let magnus_enabled = self.magnus_enabled;
        let magnus_coeff = self.magnus_coefficient;
        let bernoulli_enabled = self.bernoulli_enabled;
        let flow_gradient = self.flow_gradient;
        let optimized = self.motion_optimization_enabled;
        let frame_omega = self.frame_omega;
        let frame_origin = self.frame_origin;
        let gravity = self.gravity;
        if g_enabled || em {
            for i in 0..n {
                let a = self.bodies[i];
                if !a.alive || a.kind != BodyKind::Dynamic || a.sleeping {
                    continue;
                }
                for j in (i + 1)..n {
                    let b = self.bodies[j];
                    if !b.alive || b.kind != BodyKind::Dynamic || b.sleeping {
                        continue;
                    }
                    let d = b.pos - a.pos;
                    let r2 = d.len_sq().max(0.01);
                    let mut mag = 0.0f32;
                    if g_enabled && a.mass > 0.0 && b.mass > 0.0 {
                        mag += GRAVITATIONAL_CONSTANT * a.mass * b.mass / r2;
                    }
                    if em && a.charge != 0.0 && b.charge != 0.0 {
                        mag -= COULOMB_CONSTANT * a.charge * b.charge / r2;
                    }
                    if mag != 0.0 {
                        let force = d * (mag / r2.sqrt());
                        self.bodies[i].force += force;
                        self.bodies[j].force -= force;
                    }
                }
            }
        }
        for i in 0..n {
            let b = self.bodies[i];
            if !b.alive || b.kind != BodyKind::Dynamic || b.sleeping {
                continue;
            }
            let mut force = Vec3::ZERO;
            let mut torque = Vec3::ZERO;
            if em && b.charge != 0.0 && bfield.len_sq() > 0.0 {
                force += b.vel.cross(bfield) * b.charge;
            }
            // 指数大气（对流层尺度高度 8500 m）+ 理想气体状态方程（温度修正空气密度）。
            let rho_air = self.air_density_at(b.pos.y);
            let v_air = b.vel - wind;
            let r_eq = material::equivalent_radius(b.shape);
            if rho_air > 0.0 {
                if !optimized {
                    if b.drag_coefficient > 0.0 && b.drag_area > 0.0 {
                        let speed = v_air.len();
                        if speed > 0.0 {
                            force += v_air * (-0.5 * rho_air * b.drag_coefficient * b.drag_area * speed);
                        }
                    }
                    // Stokes 线性粘滞阻力与球体自旋粘滞阻尼（低雷诺数解析解）
                    if air_viscosity > 0.0 {
                        force += v_air * (-6.0 * std::f32::consts::PI * air_viscosity * r_eq);
                        torque += b.ang_vel * (-8.0 * std::f32::consts::PI * air_viscosity * r_eq * r_eq * r_eq);
                    }
                }
                // 马格努斯效应：旋转球在气流中受 F = Cm·ρ·A·r·(ω × v_rel)
                if magnus_enabled && magnus_coeff > 0.0 && b.magnus_factor > 0.0
                    && b.drag_area > 0.0 && v_air.len_sq() > 0.0 && b.ang_vel.len_sq() > 0.0
                {
                    force += b.ang_vel.cross(v_air)
                        * (magnus_coeff * b.magnus_factor * rho_air * b.drag_area * r_eq);
                }
            }
            let mut vsub = 0.0f32;
            if fluid_density > 0.0 {
                vsub = submerged_volume(&b, fluid_level);
                if vsub > 0.0 {
                    let volume = b.shape.volume().max(1e-9);
                    let frac = (vsub / volume).clamp(0.0, 1.0);
                    force += gravity * (-fluid_density * vsub);
                    if !optimized {
                        let v_rel = b.vel - fluid_flow;
                        if b.drag_coefficient > 0.0 && b.drag_area > 0.0 {
                            let speed = v_rel.len();
                            if speed > 0.0 {
                                force += v_rel * (-0.5 * fluid_density * b.drag_coefficient * b.drag_area * speed * frac);
                            }
                        }
                        if fluid_viscosity > 0.0 {
                            force += v_rel * (-6.0 * std::f32::consts::PI * fluid_viscosity * r_eq * frac);
                            torque += b.ang_vel * (-8.0 * std::f32::consts::PI * fluid_viscosity * r_eq * r_eq * r_eq * frac);
                        }
                    }
                }
            }
            // 伯努利原理：沿流线 p + ½ρ|v|² = const ⇒ ∇p = −½ρ∇|v|²，
            // 体积 V 上的压力梯度力 F = −V∇p = ½ρV·∇|v_rel|²。
            if bernoulli_enabled && flow_gradient.len_sq() > 0.0 {
                let eff_rho_vol = rho_air * b.shape.volume().max(0.0) + fluid_density * vsub;
                force += flow_gradient * (0.5 * eff_rho_vol);
            }
            // 旋转参考系：科里奥利力 + 离心力
            if frame_omega.len_sq() > 0.0 && b.mass > 0.0 {
                let r = b.pos - frame_origin;
                force += frame_omega.cross(b.vel) * (-2.0 * b.mass);
                force += frame_omega.cross(frame_omega.cross(r)) * (-b.mass);
            }
            if force.len_sq() > 1e18 {
                force = force.normalized() * 1e9;
            }
            if torque.len_sq() > 1e18 {
                torque = torque.normalized() * 1e9;
            }
            if force.len_sq() > 0.0 {
                self.bodies[i].force += force;
            }
            if torque.len_sq() > 0.0 {
                self.bodies[i].torque += torque;
            }
        }
    }
}
