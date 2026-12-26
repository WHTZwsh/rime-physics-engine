use crate::body::{Body, BodyKind};
use crate::collide::{collide, Manifold};
use crate::math::{Quat, Vec3};
use crate::shape::Shape;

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
    order: Vec<u32>,
    pairs: Vec<(u32, u32)>,
    manifolds: Vec<Manifold>,
    contacts: Vec<ContactInfo>,
    events: Vec<ContactInfo>,
    prev_pairs: Vec<u64>,
    cur_pairs: Vec<u64>,
    pending_events: Vec<ContactInfo>,
    cache: Vec<ContactCache>,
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
            order: Vec::new(),
            pairs: Vec::new(),
            manifolds: Vec::new(),
            contacts: Vec::new(),
            events: Vec::new(),
            prev_pairs: Vec::new(),
            cur_pairs: Vec::new(),
            pending_events: Vec::new(),
            cache: Vec::new(),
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
            true
        } else {
            false
        }
    }

    pub fn step(&mut self, dt: f32) {
        self.events.clear();
        if !dt.is_finite() || dt <= 0.0 || self.bodies.is_empty() {
            self.contacts.clear();
            self.manifolds.clear();
            return;
        }
        let dt = dt.min(0.5);
        let n = ((dt / self.max_substep_dt).ceil() as u32).clamp(1, self.max_substeps);
        let h = dt / n as f32;
        for _ in 0..n {
            self.substep(h);
        }
        self.snapshot_contacts();
    }

    fn substep(&mut self, h: f32) {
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
        self.warm_start();
        self.solve_velocity();
        self.solve_position();
        self.record_events();
        self.store_cache();
        self.integrate_positions(h);
        self.update_sleep(h);
    }

    fn warm_start(&mut self) {
        if !self.warm_start_enabled {
            return;
        }
        let mcount = self.manifolds.len();
        for mi in 0..mcount {
            let mut m = self.manifolds[mi];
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

    fn integrate_forces(&mut self, h: f32) {
        let g = self.gravity;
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
            let acc = g * b.gravity_scale + b.force * b.inv_mass;
            let lv = 1.0 / (1.0 + h * b.linear_damping.max(0.0));
            b.vel = (b.vel + acc * h) * lv;
            let av = 1.0 / (1.0 + h * b.angular_damping.max(0.0));
            b.ang_vel = (b.ang_vel + b.inv_inertia_world.mul_vec(b.torque) * h) * av;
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
            let a = &bodies[m.a as usize];
            let b = &bodies[m.b as usize];
            let (ia, ib) = (a.inv_mass, b.inv_mass);
            let (iia, iib) = (a.inv_inertia_world, b.inv_inertia_world);
            let (va, wa, vb, wb) = (a.vel, a.ang_vel, b.vel, b.ang_vel);
            let n = m.normal;
            let tang = m.tangent;
            let restitution = m.restitution;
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
                p.bias = if vn0 < -1.0 { -restitution * vn0 } else { 0.0 };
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

    fn solve_velocity(&mut self) {
        let mcount = self.manifolds.len();
        for _ in 0..self.velocity_iterations {
            for mi in 0..mcount {
                let mut m = self.manifolds[mi];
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
                        let max_f = m.friction * p.normal_impulse;
                        let old = p.tangent_impulse[ti];
                        let new_t = (old + djt).clamp(-max_f, max_f);
                        let djt = new_t - old;
                        p.tangent_impulse[ti] = new_t;
                        apply_pair(&mut self.bodies, ai, bi, t * djt, p.ra, p.rb);
                    }
                }
                self.manifolds[mi] = m;
            }
        }
    }

    fn solve_position(&mut self) {
        let mcount = self.manifolds.len();
        for _ in 0..self.position_iterations {
            for mi in 0..mcount {
                let mut m = self.manifolds[mi];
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
        for b in &mut self.bodies {
            if !b.alive {
                continue;
            }
            match b.kind {
                BodyKind::Dynamic => {
                    if !b.sleeping {
                        b.pos += (b.vel + b.pseudo_vel) * h;
                        b.rot = b.rot.integrate(b.ang_vel + b.pseudo_ang_vel, h);
                    }
                }
                BodyKind::Kinematic => {
                    b.pos += b.vel * h;
                    b.rot = b.rot.integrate(b.ang_vel, h);
                }
                BodyKind::Static => {}
            }
            b.pseudo_vel = Vec3::ZERO;
            b.pseudo_ang_vel = Vec3::ZERO;
        }
    }

    fn update_sleep(&mut self, h: f32) {
        if !self.sleep_enabled {
            return;
        }
        for b in &mut self.bodies {
            if b.alive && b.kind == BodyKind::Dynamic && !b.sleeping {
                if b.vel.len_sq() < 0.0025 && b.ang_vel.len_sq() < 0.01 {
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
            let mut total = 0.0f32;
            for q in &m.points[..m.count] {
                total += q.normal_impulse;
            }
            if total > 1e-6 {
                let key = ((m.a as u64) << 32) | (m.b as u64);
                if !prev_pairs.contains(&key) {
                    let mut info = contact_info_of(bodies, m);
                    info.penetration = 0.0;
                    pending_events.push(info);
                }
                cur_pairs.push(key);
            }
        }
        core::mem::swap(prev_pairs, cur_pairs);
        events.append(pending_events);
    }

    fn snapshot_contacts(&mut self) {
        let World { manifolds, bodies, contacts, .. } = self;
        contacts.clear();
        for m in manifolds.iter() {
            let mut total = 0.0f32;
            for q in &m.points[..m.count] {
                total += q.normal_impulse;
            }
            if total > 1e-6 {
                contacts.push(contact_info_of(bodies, m));
            }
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
fn apply_pair(bodies: &mut [Body], ai: usize, bi: usize, impulse: Vec3, ra: Vec3, rb: Vec3) {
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
