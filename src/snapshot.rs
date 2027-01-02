//! 世界快照序列化：把全部刚体、关节、弹簧与世界参数编码为紧凑字节流，
//! 支持 `restore()` 精确恢复。字节布局固定小端，保证同版本引擎间逐位可复现，
//! 用于网络回滚、回放与存档。

use crate::body::{Body, BodyKind};
use crate::joint::{DistanceJoint, HingeJoint, RigidJoint, RigidKind, SliderJoint};
use crate::math::{Quat, Vec3};
use crate::material::MaterialPreset;
use crate::shape::Shape;
use crate::spring::SpringJoint;
use crate::world::World;

const MAGIC: u32 = 0x5249_4D45; // "RIME"
const FORMAT: u32 = 4;

struct Writer {
    buf: Vec<u8>,
}

impl Writer {
    fn new() -> Writer {
        Writer { buf: Vec::with_capacity(4096) }
    }
    fn u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn f32(&mut self, v: f32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn u64(&mut self, v: u64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    fn vec3(&mut self, v: Vec3) {
        self.f32(v.x);
        self.f32(v.y);
        self.f32(v.z);
    }
    fn quat(&mut self, q: Quat) {
        self.f32(q.w);
        self.f32(q.x);
        self.f32(q.y);
        self.f32(q.z);
    }
    fn bool(&mut self, v: bool) {
        self.buf.push(if v { 1 } else { 0 });
    }
    fn handles(&mut self, list: &[u32]) {
        self.u32(list.len() as u32);
        for &h in list {
            self.u32(h);
        }
    }
}

struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn new(data: &'a [u8]) -> Reader<'a> {
        Reader { data, pos: 0 }
    }
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        if self.pos + n > self.data.len() {
            return None;
        }
        let s = &self.data[self.pos..self.pos + n];
        self.pos += n;
        Some(s)
    }
    fn u32(&mut self) -> Option<u32> {
        let b = self.take(4)?;
        Some(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    fn f32(&mut self) -> Option<f32> {
        self.u32().map(f32::from_bits)
    }
    fn u64(&mut self) -> Option<u64> {
        let b = self.take(8)?;
        Some(u64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]))
    }
    fn vec3(&mut self) -> Option<Vec3> {
        let (x, y, z) = (self.f32()?, self.f32()?, self.f32()?);
        Some(Vec3::new(x, y, z))
    }
    fn quat(&mut self) -> Option<Quat> {
        let (w, x, y, z) = (self.f32()?, self.f32()?, self.f32()?, self.f32()?);
        Some(Quat::new(w, x, y, z))
    }
    fn bool(&mut self) -> Option<bool> {
        let b = self.take(1)?[0];
        Some(b != 0)
    }
    fn handles(&mut self) -> Option<Vec<u32>> {
        let n = self.u32()? as usize;
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            out.push(self.u32()?);
        }
        Some(out)
    }
    fn u64s(&mut self) -> Option<Vec<u64>> {
        let n = self.u32()? as usize;
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            out.push(self.u64()?);
        }
        Some(out)
    }
    fn finished(&self) -> bool {
        self.pos == self.data.len()
    }
}

fn shape_tag(shape: &Shape) -> u32 {
    match shape {
        Shape::Sphere { .. } => 0,
        Shape::Box { .. } => 1,
        Shape::Capsule { .. } => 2,
        Shape::Cylinder { .. } => 3,
        Shape::ConvexHull { .. } => 4,
        Shape::TriangleMesh { .. } => 5,
        Shape::Compound { .. } => 6,
    }
}

fn write_shape(w: &mut Writer, s: &Shape) {
    w.u32(shape_tag(s));
    match *s {
        Shape::Sphere { radius } => w.f32(radius),
        Shape::Box { half } => w.vec3(half),
        Shape::Capsule { radius, half_height } => {
            w.f32(radius);
            w.f32(half_height);
        }
        Shape::Cylinder { radius, half_height } => {
            w.f32(radius);
            w.f32(half_height);
        }
        Shape::ConvexHull { id, half } => {
            w.u32(id);
            w.vec3(half);
        }
        Shape::TriangleMesh { id, half } => {
            w.u32(id);
            w.vec3(half);
        }
        Shape::Compound { id, half } => {
            w.u32(id);
            w.vec3(half);
        }
    }
}

fn read_shape(r: &mut Reader) -> Option<Shape> {
    let tag = r.u32()?;
    match tag {
        0 => Some(Shape::Sphere { radius: r.f32()? }),
        1 => Some(Shape::Box { half: r.vec3()? }),
        2 => Some(Shape::Capsule { radius: r.f32()?, half_height: r.f32()? }),
        3 => Some(Shape::Cylinder { radius: r.f32()?, half_height: r.f32()? }),
        4 => Some(Shape::ConvexHull { id: r.u32()?, half: r.vec3()? }),
        5 => Some(Shape::TriangleMesh { id: r.u32()?, half: r.vec3()? }),
        6 => Some(Shape::Compound { id: r.u32()?, half: r.vec3()? }),
        _ => None,
    }
}

/// 形状资产：凸包点集、三角网格（三角形 + BVH 节点原样保存）、复合部件表。
/// 恢复后资产与源世界完全一致，支撑函数 / 窄相 / 射线查询可逐位复现。
fn write_assets(w: &mut Writer, assets: &crate::assets::Assets) {
    w.u32(assets.hulls.len() as u32);
    for h in &assets.hulls {
        w.u32(h.points.len() as u32);
        for p in &h.points {
            w.vec3(*p);
        }
        w.vec3(h.half);
        w.vec3(h.center);
    }
    w.u32(assets.meshes.len() as u32);
    for m in &assets.meshes {
        w.vec3(m.half);
        w.u32(m.tris.len() as u32);
        for t in &m.tris {
            w.vec3(t[0]);
            w.vec3(t[1]);
            w.vec3(t[2]);
        }
        w.u32(m.nodes.len() as u32);
        for nd in &m.nodes {
            w.vec3(nd.min);
            w.vec3(nd.max);
            w.u32(nd.start);
            w.u32(nd.count);
            w.u32(nd.left);
            w.u32(nd.right);
        }
    }
    w.u32(assets.compounds.len() as u32);
    for comp in &assets.compounds {
        w.u32(comp.len() as u32);
        for part in comp {
            write_shape(w, &part.shape);
            w.vec3(part.pos);
            w.quat(part.rot);
        }
    }
}

fn read_assets(r: &mut Reader) -> Option<crate::assets::Assets> {
    use crate::assets::{Assets, BvhNode, CompoundPart, HullAsset, MeshAsset};
    let mut assets = Assets::default();
    let hn = r.u32()? as usize;
    if hn > 65536 {
        return None;
    }
    for _ in 0..hn {
        let pn = r.u32()? as usize;
        if pn == 0 || pn > 4096 {
            return None;
        }
        let mut points = Vec::with_capacity(pn);
        for _ in 0..pn {
            points.push(r.vec3()?);
        }
        let half = r.vec3()?;
        let center = r.vec3()?;
        assets.hulls.push(HullAsset { points, half, center });
    }
    let mn = r.u32()? as usize;
    if mn > 65536 {
        return None;
    }
    for _ in 0..mn {
        let half = r.vec3()?;
        let tn = r.u32()? as usize;
        if tn == 0 || tn > 262144 {
            return None;
        }
        let mut tris = Vec::with_capacity(tn);
        for _ in 0..tn {
            let a = r.vec3()?;
            let b = r.vec3()?;
            let c = r.vec3()?;
            tris.push([a, b, c]);
        }
        let nn = r.u32()? as usize;
        if nn == 0 || nn > tn * 2 + 2 {
            return None;
        }
        let mut nodes = Vec::with_capacity(nn);
        for _ in 0..nn {
            let min = r.vec3()?;
            let max = r.vec3()?;
            let start = r.u32()?;
            let count = r.u32()?;
            let left = r.u32()?;
            let right = r.u32()?;
            if start as usize > tn || count as usize > tn || left as usize > nn || right as usize > nn {
                return None;
            }
            nodes.push(BvhNode { min, max, start, count, left, right });
        }
        assets.meshes.push(MeshAsset { tris, nodes, half });
    }
    let cn = r.u32()? as usize;
    if cn > 65536 {
        return None;
    }
    for _ in 0..cn {
        let pn = r.u32()? as usize;
        if pn == 0 || pn > 64 {
            return None;
        }
        let mut parts = Vec::with_capacity(pn);
        for _ in 0..pn {
            let shape = read_shape(r)?;
            let pos = r.vec3()?;
            let rot = r.quat()?;
            parts.push(CompoundPart { shape, pos, rot });
        }
        assets.compounds.push(parts);
    }
    Some(assets)
}

fn write_body(w: &mut Writer, b: &Body) {
    w.u32(b.handle);
    w.u32(b.gen);
    w.bool(b.alive);
    w.u32(b.kind as u32);
    w.u32(shape_tag(&b.shape));
    match b.shape {
        Shape::Sphere { radius } => w.f32(radius),
        Shape::Box { half } => w.vec3(half),
        Shape::Capsule { radius, half_height } => {
            w.f32(radius);
            w.f32(half_height);
        }
        Shape::Cylinder { radius, half_height } => {
            w.f32(radius);
            w.f32(half_height);
        }
        Shape::ConvexHull { id, half } | Shape::TriangleMesh { id, half } | Shape::Compound { id, half } => {
            w.u32(id);
            w.vec3(half);
        }
    }
    w.vec3(b.pos);
    w.quat(b.rot);
    w.vec3(b.vel);
    w.vec3(b.ang_vel);
    w.f32(b.mass);
    w.f32(b.inv_mass);
    w.vec3(b.inv_inertia_local);
    w.f32(b.friction);
    w.f32(b.static_friction);
    w.f32(b.rolling_friction);
    w.bool(b.ccd_enabled);
    w.bool(b.sensor);
    w.u32(b.filter_group);
    w.u32(b.filter_mask);
    w.f32(b.restitution);
    w.f32(b.linear_damping);
    w.f32(b.angular_damping);
    w.f32(b.gravity_scale);
    w.f32(b.charge);
    w.f32(b.drag_coefficient);
    w.f32(b.drag_area);
    w.f32(b.restitution_threshold);
    w.f32(b.restitution_decay);
    w.f32(b.stribeck_velocity);
    w.f32(b.magnus_factor);
    w.u32(b.material as u32);
    w.f32(b.temperature);
    w.f32(b.heat_capacity);
    w.f32(b.heat_transfer);
    w.f32(b.emissivity);
    w.bool(b.sleeping);
    w.f32(b.sleep_time);
    w.u64(b.user_data);
}

fn read_body(r: &mut Reader) -> Option<Body> {
    let handle = r.u32()?;
    let gen = r.u32()?;
    let alive = r.bool()?;
    let kind = BodyKind::from_u32(r.u32()?);
    let tag = r.u32()?;
    let shape = match tag {
        0 => Shape::Sphere { radius: r.f32()? },
        1 => Shape::Box { half: r.vec3()? },
        2 => {
            let radius = r.f32()?;
            let half_height = r.f32()?;
            Shape::Capsule { radius, half_height }
        }
        3 => {
            let radius = r.f32()?;
            let half_height = r.f32()?;
            Shape::Cylinder { radius, half_height }
        }
        4 => {
            let id = r.u32()?;
            Shape::ConvexHull { id, half: r.vec3()? }
        }
        5 => {
            let id = r.u32()?;
            Shape::TriangleMesh { id, half: r.vec3()? }
        }
        6 => {
            let id = r.u32()?;
            Shape::Compound { id, half: r.vec3()? }
        }
        _ => return None,
    };
    let pos = r.vec3()?;
    let rot = r.quat()?;
    let vel = r.vec3()?;
    let ang_vel = r.vec3()?;
    let mass = r.f32()?;
    let inv_mass = r.f32()?;
    let inv_inertia_local = r.vec3()?;
    let friction = r.f32()?;
    let static_friction = r.f32()?;
    let rolling_friction = r.f32()?;
    let ccd_enabled = r.bool()?;
    let sensor = r.bool()?;
    let filter_group = r.u32()?;
    let filter_mask = r.u32()?;
    let restitution = r.f32()?;
    let linear_damping = r.f32()?;
    let angular_damping = r.f32()?;
    let gravity_scale = r.f32()?;
    let charge = r.f32()?;
    let drag_coefficient = r.f32()?;
    let drag_area = r.f32()?;
    let restitution_threshold = r.f32()?;
    let restitution_decay = r.f32()?;
    let stribeck_velocity = r.f32()?;
    let magnus_factor = r.f32()?;
    let material = MaterialPreset::from_u32(r.u32()?);
    let temperature = r.f32()?;
    let heat_capacity = r.f32()?;
    let heat_transfer = r.f32()?;
    let emissivity = r.f32()?;
    let sleeping = r.bool()?;
    let sleep_time = r.f32()?;
    let user_data = r.u64()?;
    // Body::new 仅作占位构造；快照中的位级状态随后原样覆盖，
    // 避免二次 normalize / 重算引入末位浮点偏差（保证逐位恢复）。
    let mut b = Body::new(shape, 0.0, pos, rot, kind, handle, gen);
    b.alive = alive;
    b.rot = rot;
    b.pos = pos;
    b.vel = vel;
    b.ang_vel = ang_vel;
    b.mass = mass;
    b.inv_mass = inv_mass;
    b.inv_inertia_local = inv_inertia_local;
    b.friction = friction;
    b.static_friction = static_friction;
    b.rolling_friction = rolling_friction;
    b.ccd_enabled = ccd_enabled;
    b.sensor = sensor;
    b.filter_group = filter_group;
    b.filter_mask = filter_mask;
    b.restitution = restitution;
    b.linear_damping = linear_damping;
    b.angular_damping = angular_damping;
    b.gravity_scale = gravity_scale;
    b.charge = charge;
    b.drag_coefficient = drag_coefficient;
    b.drag_area = drag_area;
    b.restitution_threshold = restitution_threshold;
    b.restitution_decay = restitution_decay;
    b.stribeck_velocity = stribeck_velocity;
    b.magnus_factor = magnus_factor;
    b.material = material;
    b.temperature = temperature;
    b.heat_capacity = heat_capacity;
    b.heat_transfer = heat_transfer;
    b.emissivity = emissivity;
    b.sleeping = sleeping;
    b.sleep_time = sleep_time;
    b.user_data = user_data;
    b.update_inertia();
    b.update_aabb();
    Some(b)
}

fn write_distance_joint(w: &mut Writer, j: &DistanceJoint) {
    w.u32(j.handle);
    w.u32(j.gen);
    w.u32(j.body_a);
    w.u32(j.body_b);
    w.vec3(j.local_a);
    w.vec3(j.local_b);
    w.f32(j.length);
    w.f32(j.compliance);
    w.f32(j.damping);
    w.f32(j.impulse);
    w.bool(j.alive);
}

fn write_rigid_joint(w: &mut Writer, j: &RigidJoint) {
    w.u32(j.handle);
    w.u32(j.gen);
    w.u32(j.body_a);
    w.u32(j.body_b);
    w.u32(j.kind as u32);
    w.vec3(j.local_a);
    w.vec3(j.local_b);
    w.quat(j.ref_rel);
    for k in 0..9 {
        w.f32(j.impulse_lin[k]);
    }
    w.bool(j.alive);
}

fn write_spring(w: &mut Writer, j: &SpringJoint) {
    w.u32(j.handle);
    w.u32(j.gen);
    w.u32(j.body_a);
    w.u32(j.body_b);
    w.vec3(j.local_a);
    w.vec3(j.local_b);
    w.f32(j.length);
    w.f32(j.stiffness);
    w.f32(j.damping);
    w.f32(j.hardening);
    w.f32(j.break_distance);
    w.f32(j.force);
    w.bool(j.alive);
}

fn write_hinge(w: &mut Writer, j: &HingeJoint) {
    w.u32(j.handle);
    w.u32(j.gen);
    w.u32(j.body_a);
    w.u32(j.body_b);
    w.vec3(j.local_a);
    w.vec3(j.local_b);
    w.vec3(j.axis_a);
    w.quat(j.ref_rel);
    w.bool(j.limit_enabled);
    w.f32(j.min_angle);
    w.f32(j.max_angle);
    w.bool(j.motor_enabled);
    w.f32(j.motor_speed);
    w.f32(j.motor_max_torque);
    for k in 0..3 { w.f32(j.impulse_lin[k]); }
    for k in 0..2 { w.f32(j.impulse_ang[k]); }
    w.f32(j.limit_impulse);
    w.f32(j.motor_impulse);
    w.bool(j.alive);
}

fn write_slider(w: &mut Writer, j: &SliderJoint) {
    w.u32(j.handle);
    w.u32(j.gen);
    w.u32(j.body_a);
    w.u32(j.body_b);
    w.vec3(j.local_a);
    w.vec3(j.local_b);
    w.vec3(j.axis_a);
    w.quat(j.ref_rel);
    w.bool(j.limit_enabled);
    w.f32(j.min_pos);
    w.f32(j.max_pos);
    w.bool(j.motor_enabled);
    w.f32(j.motor_speed);
    w.f32(j.motor_max_force);
    w.f32(j.impulse_u);
    w.f32(j.impulse_v);
    for k in 0..3 { w.f32(j.impulse_ang[k]); }
    w.f32(j.limit_impulse);
    w.f32(j.motor_impulse);
    w.bool(j.alive);
}

impl World {
    /// 把世界完整状态（刚体 / 关节 / 弹簧 / 参数）编码为字节流。
    pub fn snapshot(&self) -> Vec<u8> {
        let mut w = Writer::new();
        w.u32(MAGIC);
        w.u32(FORMAT);
        // 形状资产（1.0.0，格式 v4）
        write_assets(&mut w, &self.assets);
        // 世界参数
        w.vec3(self.gravity);
        w.u32(self.velocity_iterations);
        w.u32(self.position_iterations);
        w.u32(self.max_substeps);
        w.f32(self.max_substep_dt);
        w.bool(self.warm_start_enabled);
        w.bool(self.sleep_enabled);
        w.bool(self.newtonian_gravity_enabled);
        w.bool(self.electromagnetic_enabled);
        w.vec3(self.magnetic_field);
        w.f32(self.fluid_density);
        w.f32(self.fluid_level);
        w.f32(self.air_density);
        w.vec3(self.wind);
        w.f32(self.air_viscosity);
        w.bool(self.magnus_enabled);
        w.f32(self.magnus_coefficient);
        w.bool(self.atmosphere_enabled);
        w.f32(self.fluid_viscosity);
        w.vec3(self.fluid_flow);
        w.bool(self.added_mass_enabled);
        w.vec3(self.frame_omega);
        w.vec3(self.frame_origin);
        w.u32(self.fixed_substeps);
        w.bool(self.motion_optimization_enabled);
        w.f32(self.max_speed);
        w.bool(self.gyroscopic_enabled);
        w.bool(self.bernoulli_enabled);
        w.vec3(self.flow_gradient);
        w.f32(self.gas_temperature);
        w.bool(self.thermal_enabled);
        w.f32(self.ambient_temperature);
        w.bool(self.radiation_enabled);
        w.f32(self.field_cutoff);
        // 刚体
        w.u32(self.bodies.len() as u32);
        for b in &self.bodies {
            write_body(&mut w, b);
        }
        w.handles(&self.free);
        // 距离关节
        w.u32(self.joints.len() as u32);
        for j in &self.joints {
            write_distance_joint(&mut w, j);
        }
        w.handles(&self.joint_free);
        // 刚性关节
        w.u32(self.rigid_joints.len() as u32);
        for j in &self.rigid_joints {
            write_rigid_joint(&mut w, j);
        }
        w.handles(&self.rigid_free);
        // 弹簧
        w.u32(self.springs.len() as u32);
        for j in &self.springs {
            write_spring(&mut w, j);
        }
        w.handles(&self.spring_free);
        // 铰链 / 滑动关节（1.0.0）
        w.u32(self.hinge_joints.len() as u32);
        for j in &self.hinge_joints {
            write_hinge(&mut w, j);
        }
        w.handles(&self.hinge_free);
        w.u32(self.slider_joints.len() as u32);
        for j in &self.slider_joints {
            write_slider(&mut w, j);
        }
        w.handles(&self.slider_free);
        // 热启动接触缓存与事件对状态：保证 restore 后与源世界逐位一致地继续模拟。
        w.u32(self.cache.len() as u32);
        for c in &self.cache {
            w.u64(c.key);
            w.vec3(c.normal);
            w.bool(c.used);
            w.u32(c.count as u32);
            for pi in 0..c.count {
                w.vec3(c.points[pi].0);
                w.vec3(c.points[pi].1);
                for k in 0..3 {
                    w.f32(c.points[pi].2[k]);
                }
            }
        }
        w.u32(self.prev_pairs.len() as u32);
        for &k in &self.prev_pairs {
            w.u64(k);
        }
        w.u32(self.cur_pairs.len() as u32);
        for &k in &self.cur_pairs {
            w.u64(k);
        }
        // SAP 有序索引：恢复后无需重建即可与源世界保持完全相同的配对顺序。
        w.u32(self.order.len() as u32);
        for &i in &self.order {
            w.u32(i);
        }
        w.buf
    }

    /// 从字节流恢复世界状态。格式不符或数据截断时返回 false 且不修改世界。
    pub fn restore(&mut self, data: &[u8]) -> bool {
        let mut r = Reader::new(data);
        let magic = match r.u32() {
            Some(v) => v,
            None => return false,
        };
        if magic != MAGIC {
            return false;
        }
        let format = match r.u32() {
            Some(v) => v,
            None => return false,
        };
        if format != FORMAT {
            return false;
        }
        let assets = match read_assets(&mut r) {
            Some(v) => v,
            None => return false,
        };
        let gravity = match r.vec3() {
            Some(v) => v,
            None => return false,
        };
        let velocity_iterations = match r.u32() {
            Some(v) => v,
            None => return false,
        };
        let position_iterations = match r.u32() {
            Some(v) => v,
            None => return false,
        };
        let max_substeps = match r.u32() {
            Some(v) => v,
            None => return false,
        };
        let max_substep_dt = match r.f32() {
            Some(v) => v,
            None => return false,
        };
        let warm_start_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let sleep_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let newtonian_gravity_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let electromagnetic_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let magnetic_field = match r.vec3() {
            Some(v) => v,
            None => return false,
        };
        let fluid_density = match r.f32() {
            Some(v) => v,
            None => return false,
        };
        let fluid_level = match r.f32() {
            Some(v) => v,
            None => return false,
        };
        let air_density = match r.f32() {
            Some(v) => v,
            None => return false,
        };
        let wind = match r.vec3() {
            Some(v) => v,
            None => return false,
        };
        let air_viscosity = match r.f32() {
            Some(v) => v,
            None => return false,
        };
        let magnus_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let magnus_coefficient = match r.f32() {
            Some(v) => v,
            None => return false,
        };
        let atmosphere_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let fluid_viscosity = match r.f32() {
            Some(v) => v,
            None => return false,
        };
        let fluid_flow = match r.vec3() {
            Some(v) => v,
            None => return false,
        };
        let added_mass_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let frame_omega = match r.vec3() {
            Some(v) => v,
            None => return false,
        };
        let frame_origin = match r.vec3() {
            Some(v) => v,
            None => return false,
        };
        let fixed_substeps = match r.u32() {
            Some(v) => v,
            None => return false,
        };
        let motion_optimization_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let max_speed = match r.f32() {
            Some(v) => v,
            None => return false,
        };
        let gyroscopic_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let bernoulli_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let flow_gradient = match r.vec3() {
            Some(v) => v,
            None => return false,
        };
        let gas_temperature = match r.f32() {
            Some(v) => v,
            None => return false,
        };
        let thermal_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let ambient_temperature = match r.f32() {
            Some(v) => v,
            None => return false,
        };
        let radiation_enabled = match r.bool() {
            Some(v) => v,
            None => return false,
        };
        let field_cutoff = match r.f32() {
            Some(v) => v,
            None => return false,
        };
        // 先读完全部数据，全部成功后才落地，保证失败时不破坏现有世界。
        let body_count = match r.u32() {
            Some(v) => v as usize,
            None => return false,
        };
        if body_count > 65535 {
            return false;
        }
        let mut bodies = Vec::with_capacity(body_count);
        for _ in 0..body_count {
            match read_body(&mut r) {
                Some(b) => bodies.push(b),
                None => return false,
            }
        }
        let free = match r.handles() {
            Some(v) => v,
            None => return false,
        };
        let joint_count = match r.u32() {
            Some(v) => v as usize,
            None => return false,
        };
        let mut joints = Vec::with_capacity(joint_count);
        for _ in 0..joint_count {
            let handle = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let gen = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let body_a = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let body_b = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let local_a = match r.vec3() {
                Some(v) => v,
                None => return false,
            };
            let local_b = match r.vec3() {
                Some(v) => v,
                None => return false,
            };
            let length = match r.f32() {
                Some(v) => v,
                None => return false,
            };
            let compliance = match r.f32() {
                Some(v) => v,
                None => return false,
            };
            let damping = match r.f32() {
                Some(v) => v,
                None => return false,
            };
            let impulse = match r.f32() {
                Some(v) => v,
                None => return false,
            };
            let alive = match r.bool() {
                Some(v) => v,
                None => return false,
            };
            joints.push(DistanceJoint {
                handle,
                gen,
                body_a,
                body_b,
                local_a,
                local_b,
                length,
                compliance,
                damping,
                impulse,
                alive,
            });
        }
        let joint_free = match r.handles() {
            Some(v) => v,
            None => return false,
        };
        let rigid_count = match r.u32() {
            Some(v) => v as usize,
            None => return false,
        };
        let mut rigid_joints = Vec::with_capacity(rigid_count);
        for _ in 0..rigid_count {
            let handle = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let gen = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let body_a = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let body_b = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let kind = match r.u32() {
                Some(v) => RigidKind::from_u32(v),
                None => return false,
            };
            let local_a = match r.vec3() {
                Some(v) => v,
                None => return false,
            };
            let local_b = match r.vec3() {
                Some(v) => v,
                None => return false,
            };
            let ref_rel = match r.quat() {
                Some(v) => v,
                None => return false,
            };
            let mut impulse_lin = [0.0f32; 9];
            for k in 0..9 {
                impulse_lin[k] = match r.f32() {
                    Some(v) => v,
                    None => return false,
                };
            }
            let alive = match r.bool() {
                Some(v) => v,
                None => return false,
            };
            rigid_joints.push(RigidJoint {
                handle,
                gen,
                body_a,
                body_b,
                kind,
                local_a,
                local_b,
                ref_rel,
                impulse_lin,
                alive,
            });
        }
        let rigid_free = match r.handles() {
            Some(v) => v,
            None => return false,
        };
        let spring_count = match r.u32() {
            Some(v) => v as usize,
            None => return false,
        };
        let mut springs = Vec::with_capacity(spring_count);
        for _ in 0..spring_count {
            let handle = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let gen = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let body_a = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let body_b = match r.u32() {
                Some(v) => v,
                None => return false,
            };
            let local_a = match r.vec3() {
                Some(v) => v,
                None => return false,
            };
            let local_b = match r.vec3() {
                Some(v) => v,
                None => return false,
            };
            let length = match r.f32() {
                Some(v) => v,
                None => return false,
            };
            let stiffness = match r.f32() {
                Some(v) => v,
                None => return false,
            };
            let damping = match r.f32() {
                Some(v) => v,
                None => return false,
            };
            let hardening = match r.f32() {
                Some(v) => v,
                None => return false,
            };
            let break_distance = match r.f32() {
                Some(v) => v,
                None => return false,
            };
            let force = match r.f32() {
                Some(v) => v,
                None => return false,
            };
            let alive = match r.bool() {
                Some(v) => v,
                None => return false,
            };
            springs.push(SpringJoint {
                handle,
                gen,
                body_a,
                body_b,
                local_a,
                local_b,
                length,
                stiffness,
                damping,
                hardening,
                break_distance,
                force,
                alive,
            });
        }
        let spring_free = match r.handles() {
            Some(v) => v,
            None => return false,
        };
        macro_rules! rd_f32 {
            () => {
                match r.f32() {
                    Some(v) => v,
                    None => return false,
                }
            };
        }
        macro_rules! rd_bool {
            () => {
                match r.bool() {
                    Some(v) => v,
                    None => return false,
                }
            };
        }
        macro_rules! rd_u32 {
            () => {
                match r.u32() {
                    Some(v) => v,
                    None => return false,
                }
            };
        }
        macro_rules! rd_vec3 {
            () => {
                match r.vec3() {
                    Some(v) => v,
                    None => return false,
                }
            };
        }
        macro_rules! rd_quat {
            () => {
                match r.quat() {
                    Some(v) => v,
                    None => return false,
                }
            };
        }
        let hinge_count = rd_u32!() as usize;
        let mut hinge_joints = Vec::with_capacity(hinge_count);
        for _ in 0..hinge_count {
            let handle = rd_u32!();
            let gen = rd_u32!();
            let body_a = rd_u32!();
            let body_b = rd_u32!();
            let local_a = rd_vec3!();
            let local_b = rd_vec3!();
            let axis_a = rd_vec3!();
            let ref_rel = rd_quat!();
            let limit_enabled = rd_bool!();
            let min_angle = rd_f32!();
            let max_angle = rd_f32!();
            let motor_enabled = rd_bool!();
            let motor_speed = rd_f32!();
            let motor_max_torque = rd_f32!();
            let mut impulse_lin = [0.0f32; 3];
            for k in 0..3 { impulse_lin[k] = rd_f32!(); }
            let mut impulse_ang = [0.0f32; 2];
            for k in 0..2 { impulse_ang[k] = rd_f32!(); }
            let limit_impulse = rd_f32!();
            let motor_impulse = rd_f32!();
            let alive = rd_bool!();
            hinge_joints.push(HingeJoint {
                handle, gen, body_a, body_b, local_a, local_b, axis_a, ref_rel,
                limit_enabled, min_angle, max_angle, motor_enabled, motor_speed, motor_max_torque,
                impulse_lin, impulse_ang, limit_impulse, motor_impulse, alive,
            });
        }
        let hinge_free = match r.handles() {
            Some(v) => v,
            None => return false,
        };
        let slider_count = rd_u32!() as usize;
        let mut slider_joints = Vec::with_capacity(slider_count);
        for _ in 0..slider_count {
            let handle = rd_u32!();
            let gen = rd_u32!();
            let body_a = rd_u32!();
            let body_b = rd_u32!();
            let local_a = rd_vec3!();
            let local_b = rd_vec3!();
            let axis_a = rd_vec3!();
            let ref_rel = rd_quat!();
            let limit_enabled = rd_bool!();
            let min_pos = rd_f32!();
            let max_pos = rd_f32!();
            let motor_enabled = rd_bool!();
            let motor_speed = rd_f32!();
            let motor_max_force = rd_f32!();
            let impulse_u = rd_f32!();
            let impulse_v = rd_f32!();
            let mut impulse_ang = [0.0f32; 3];
            for k in 0..3 { impulse_ang[k] = rd_f32!(); }
            let limit_impulse = rd_f32!();
            let motor_impulse = rd_f32!();
            let alive = rd_bool!();
            slider_joints.push(SliderJoint {
                handle, gen, body_a, body_b, local_a, local_b, axis_a, ref_rel,
                limit_enabled, min_pos, max_pos, motor_enabled, motor_speed, motor_max_force,
                impulse_u, impulse_v, impulse_ang, limit_impulse, motor_impulse, alive,
            });
        }
        let slider_free = match r.handles() {
            Some(v) => v,
            None => return false,
        };
        let cache_count = match r.u32() {
            Some(v) => v as usize,
            None => return false,
        };
        let mut cache = Vec::with_capacity(cache_count);
        for _ in 0..cache_count {
            let key = match r.u64() {
                Some(v) => v,
                None => return false,
            };
            let normal = match r.vec3() {
                Some(v) => v,
                None => return false,
            };
            let used = match r.bool() {
                Some(v) => v,
                None => return false,
            };
            let count = match r.u32() {
                Some(v) => v as usize,
                None => return false,
            };
            if count > crate::collide::MAX_CONTACTS {
                return false;
            }
            let mut points = [(Vec3::ZERO, Vec3::ZERO, [0.0f32; 3]); crate::collide::MAX_CONTACTS];
            for pi in 0..count {
                let pa = match r.vec3() {
                    Some(v) => v,
                    None => return false,
                };
                let pb = match r.vec3() {
                    Some(v) => v,
                    None => return false,
                };
                let mut imp = [0.0f32; 3];
                for k in 0..3 {
                    imp[k] = match r.f32() {
                        Some(v) => v,
                        None => return false,
                    };
                }
                points[pi] = (pa, pb, imp);
            }
            cache.push(crate::world::ContactCache { key, normal, used, points, count });
        }
        let prev_pairs = match r.u64s() {
            Some(v) => v,
            None => return false,
        };
        let cur_pairs = match r.u64s() {
            Some(v) => v,
            None => return false,
        };
        let order = match r.handles() {
            Some(v) => v,
            None => return false,
        };
        if !r.finished() {
            return false;
        }
        // 全部解析成功：一次性替换状态
        self.gravity = gravity;
        self.velocity_iterations = velocity_iterations;
        self.position_iterations = position_iterations;
        self.max_substeps = max_substeps;
        self.max_substep_dt = max_substep_dt;
        self.warm_start_enabled = warm_start_enabled;
        self.sleep_enabled = sleep_enabled;
        self.newtonian_gravity_enabled = newtonian_gravity_enabled;
        self.electromagnetic_enabled = electromagnetic_enabled;
        self.magnetic_field = magnetic_field;
        self.fluid_density = fluid_density;
        self.fluid_level = fluid_level;
        self.air_density = air_density;
        self.wind = wind;
        self.air_viscosity = air_viscosity;
        self.magnus_enabled = magnus_enabled;
        self.magnus_coefficient = magnus_coefficient;
        self.atmosphere_enabled = atmosphere_enabled;
        self.fluid_viscosity = fluid_viscosity;
        self.fluid_flow = fluid_flow;
        self.added_mass_enabled = added_mass_enabled;
        self.frame_omega = frame_omega;
        self.frame_origin = frame_origin;
        self.fixed_substeps = fixed_substeps;
        self.motion_optimization_enabled = motion_optimization_enabled;
        self.max_speed = max_speed;
        self.gyroscopic_enabled = gyroscopic_enabled;
        self.bernoulli_enabled = bernoulli_enabled;
        self.flow_gradient = flow_gradient;
        self.gas_temperature = gas_temperature;
        self.thermal_enabled = thermal_enabled;
        self.ambient_temperature = ambient_temperature;
        self.radiation_enabled = radiation_enabled;
        self.field_cutoff = field_cutoff;
        self.assets = assets;
        self.bodies = bodies;
        self.free = free;
        self.joints = joints;
        self.joint_free = joint_free;
        self.rigid_joints = rigid_joints;
        self.rigid_free = rigid_free;
        self.springs = springs;
        self.spring_free = spring_free;
        self.hinge_joints = hinge_joints;
        self.hinge_free = hinge_free;
        self.slider_joints = slider_joints;
        self.slider_free = slider_free;
        // 派生状态重建
        self.contacts.clear();
        self.events.clear();
        self.event_infos.clear();
        self.manifolds.clear();
        self.pairs.clear();
        self.cache.clear();
        self.joint_data.clear();
        self.rigid_data.clear();
        self.hinge_data.clear();
        self.slider_data.clear();
        self.cache = cache;
        self.prev_pairs = prev_pairs;
        self.cur_pairs = cur_pairs;
        self.order = order;
        self.sap_dirty = false;
        self.pending_events.clear();
        self.sap_dirty = true;
        self.last_step_dt_clamped = false;
        self.last_step_dt = 0.0;
        for b in &mut self.bodies {
            b.update_inertia();
            b.update_aabb();
        }
        true
    }
}
