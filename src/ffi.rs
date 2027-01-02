use crate::body::{Body, BodyKind};
use crate::joint::JointInfo;
use crate::material::MaterialPreset;
use crate::math::{Quat, Vec3};
use crate::optimizer;
use crate::shape::Shape;
use crate::spring::SpringInfo;
use crate::world::{ContactInfo, World};

static VERSION: &[u8] = concat!(env!("CARGO_PKG_VERSION"), "\0").as_bytes();

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CRayHit {
    pub handle: u32,
    pub t: f32,
    pub px: f32,
    pub py: f32,
    pub pz: f32,
    pub nx: f32,
    pub ny: f32,
    pub nz: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CPointHit {
    pub handle: u32,
    pub distance: f32,
    pub px: f32,
    pub py: f32,
    pub pz: f32,
    pub nx: f32,
    pub ny: f32,
    pub nz: f32,
}

#[inline]
unsafe fn world<'a>(w: *mut World) -> Option<&'a mut World> {
    if w.is_null() {
        None
    } else {
        Some(&mut *w)
    }
}

#[inline]
unsafe fn body_mut<'a>(w: *mut World, id: u32) -> Option<&'a mut Body> {
    let wd = world(w)?;
    let i = wd.body_index(id)?;
    Some(&mut wd.bodies[i])
}

#[no_mangle]
pub extern "C" fn rime_version() -> *const core::ffi::c_char {
    VERSION.as_ptr() as *const core::ffi::c_char
}

#[no_mangle]
pub extern "C" fn rime_world_create() -> *mut World {
    Box::into_raw(Box::new(World::new()))
}

/// FFI 边界守卫：Rust panic 不允许跨越 C ABI（unwind 跨界是未定义行为），
/// 关键驱动入口统一 catch_unwind 并回退默认值，保证宿主进程不会被引擎内部异常终止。
fn guarded<R: Default>(f: impl FnOnce() -> R) -> R {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)) {
        Ok(v) => v,
        Err(_) => R::default(),
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_destroy(w: *mut World) {
    guarded(|| {
        if !w.is_null() {
            drop(Box::from_raw(w));
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_gravity(w: *mut World, x: f32, y: f32, z: f32) {
    if let Some(wd) = world(w) {
        if x.is_finite() && y.is_finite() && z.is_finite() {
            wd.gravity = Vec3::new(x, y, z);
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_gravity(w: *mut World, out: *mut f32) {
    if out.is_null() {
        return;
    }
    let g = world(w).map(|wd| wd.gravity).unwrap_or(Vec3::new(0.0, -9.81, 0.0));
    *out.add(0) = g.x;
    *out.add(1) = g.y;
    *out.add(2) = g.z;
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_solver(w: *mut World, velocity_iterations: u32, position_iterations: u32) {
    if let Some(wd) = world(w) {
        wd.velocity_iterations = velocity_iterations.clamp(1, 64);
        wd.position_iterations = position_iterations.min(32);
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_sleep_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) {
        wd.set_sleep_enabled(enabled != 0);
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_sleep_enabled(w: *mut World) -> u32 {
    world(w).map(|wd| wd.sleep_enabled as u32).unwrap_or(1)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_warm_start_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) {
        wd.set_warm_start_enabled(enabled != 0);
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_warm_start_enabled(w: *mut World) -> u32 {
    world(w).map(|wd| wd.warm_start_enabled as u32).unwrap_or(1)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_newtonian_gravity_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) {
        wd.set_newtonian_gravity_enabled(enabled != 0);
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_newtonian_gravity_enabled(w: *mut World) -> u32 {
    world(w).map(|wd| wd.newtonian_gravity_enabled as u32).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_electromagnetic_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) {
        wd.set_electromagnetic_enabled(enabled != 0);
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_electromagnetic_enabled(w: *mut World) -> u32 {
    world(w).map(|wd| wd.electromagnetic_enabled as u32).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_magnetic_field(w: *mut World, x: f32, y: f32, z: f32) {
    if x.is_finite() && y.is_finite() && z.is_finite() {
        if let Some(wd) = world(w) {
            wd.set_magnetic_field(Vec3::new(x, y, z));
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_magnetic_field(w: *mut World, out: *mut f32) {
    if out.is_null() {
        return;
    }
    let f = world(w).map(|wd| wd.magnetic_field).unwrap_or(Vec3::ZERO);
    *out.add(0) = f.x;
    *out.add(1) = f.y;
    *out.add(2) = f.z;
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_fluid(w: *mut World, density: f32, level: f32) {
    if density.is_finite() && density >= 0.0 && level.is_finite() {
        if let Some(wd) = world(w) {
            wd.set_fluid(density, level);
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_fluid_density(w: *mut World) -> f32 {
    world(w).map(|wd| wd.fluid_density).unwrap_or(0.0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_fluid_level(w: *mut World) -> f32 {
    world(w).map(|wd| wd.fluid_level).unwrap_or(0.0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_air_density(w: *mut World, density: f32) {
    if density.is_finite() && density >= 0.0 {
        if let Some(wd) = world(w) {
            wd.set_air_density(density);
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_air_density(w: *mut World) -> f32 {
    world(w).map(|wd| wd.air_density).unwrap_or(1.225)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_step(w: *mut World, dt: f32) {
    guarded(|| {
        if let Some(wd) = world(w) {
            wd.step(dt);
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_sphere(
    w: *mut World,
    radius: f32,
    density: f32,
    px: f32,
    py: f32,
    pz: f32,
    kind: u32,
) -> u32 {
    match world(w) {
        Some(wd) => wd.add_sphere(radius, density, Vec3::new(px, py, pz), BodyKind::from_u32(kind)),
        None => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_box(
    w: *mut World,
    hx: f32,
    hy: f32,
    hz: f32,
    density: f32,
    px: f32,
    py: f32,
    pz: f32,
    qw: f32,
    qx: f32,
    qy: f32,
    qz: f32,
    kind: u32,
) -> u32 {
    match world(w) {
        Some(wd) => wd.add_box(
            Vec3::new(hx, hy, hz),
            density,
            Vec3::new(px, py, pz),
            Quat::new(qw, qx, qy, qz),
            BodyKind::from_u32(kind),
        ),
        None => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_remove_body(w: *mut World, id: u32) -> u32 {
    match world(w) {
        Some(wd) => wd.remove_body(id) as u32,
        None => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_exists(w: *mut World, id: u32) -> u32 {
    match world(w) {
        Some(wd) => wd.body_index(id).is_some() as u32,
        None => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_body_count(w: *mut World) -> u32 {
    world(w).map(|wd| wd.body_count() as u32).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_memory_usage(w: *mut World) -> usize {
    world(w).map(|wd| wd.memory_usage()).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_event_count(w: *mut World) -> u32 {
    world(w).map(|wd| wd.event_count() as u32).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_event(w: *mut World, index: u32, out: *mut ContactInfo) -> u32 {
    if out.is_null() {
        return 0;
    }
    if let Some(wd) = world(w) {
        if let Some(c) = wd.event(index as usize) {
            *out = c;
            return 1;
        }
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_contact_count(w: *mut World) -> u32 {
    world(w).map(|wd| wd.contact_count() as u32).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_contact(w: *mut World, index: u32, out: *mut ContactInfo) -> u32 {
    if out.is_null() {
        return 0;
    }
    if let Some(wd) = world(w) {
        if let Some(c) = wd.contact(index as usize) {
            *out = c;
            return 1;
        }
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_position(w: *mut World, id: u32, x: f32, y: f32, z: f32) {
    if x.is_finite() && y.is_finite() && z.is_finite() {
        if let Some(b) = body_mut(w, id) {
            b.set_position(Vec3::new(x, y, z));
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_position(w: *mut World, id: u32, out: *mut f32) {
    if out.is_null() {
        return;
    }
    let mut p = Vec3::ZERO;
    if let Some(wd) = world(w) {
        if let Some(i) = wd.body_index(id) {
            p = wd.bodies[i].pos;
        }
    }
    *out.add(0) = p.x;
    *out.add(1) = p.y;
    *out.add(2) = p.z;
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_rotation(w: *mut World, id: u32, qw: f32, qx: f32, qy: f32, qz: f32) {
    if qw.is_finite() && qx.is_finite() && qy.is_finite() && qz.is_finite() {
        if let Some(b) = body_mut(w, id) {
            b.set_rotation(Quat::new(qw, qx, qy, qz));
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_rotation(w: *mut World, id: u32, out: *mut f32) {
    if out.is_null() {
        return;
    }
    let mut q = Quat::IDENTITY;
    if let Some(wd) = world(w) {
        if let Some(i) = wd.body_index(id) {
            q = wd.bodies[i].rot;
        }
    }
    *out.add(0) = q.w;
    *out.add(1) = q.x;
    *out.add(2) = q.y;
    *out.add(3) = q.z;
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_velocity(w: *mut World, id: u32, vx: f32, vy: f32, vz: f32) {
    if vx.is_finite() && vy.is_finite() && vz.is_finite() {
        if let Some(b) = body_mut(w, id) {
            b.set_velocity(Vec3::new(vx, vy, vz));
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_velocity(w: *mut World, id: u32, out: *mut f32) {
    if out.is_null() {
        return;
    }
    let mut v = Vec3::ZERO;
    if let Some(wd) = world(w) {
        if let Some(i) = wd.body_index(id) {
            v = wd.bodies[i].vel;
        }
    }
    *out.add(0) = v.x;
    *out.add(1) = v.y;
    *out.add(2) = v.z;
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_angular_velocity(w: *mut World, id: u32, wx: f32, wy: f32, wz: f32) {
    if wx.is_finite() && wy.is_finite() && wz.is_finite() {
        if let Some(b) = body_mut(w, id) {
            b.set_angular_velocity(Vec3::new(wx, wy, wz));
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_angular_velocity(w: *mut World, id: u32, out: *mut f32) {
    if out.is_null() {
        return;
    }
    let mut v = Vec3::ZERO;
    if let Some(wd) = world(w) {
        if let Some(i) = wd.body_index(id) {
            v = wd.bodies[i].ang_vel;
        }
    }
    *out.add(0) = v.x;
    *out.add(1) = v.y;
    *out.add(2) = v.z;
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_friction(w: *mut World, id: u32, friction: f32) {
    if friction.is_finite() && friction >= 0.0 {
        if let Some(b) = body_mut(w, id) {
            b.friction = friction;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_friction(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map(|b| b.friction).unwrap_or(0.0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_restitution(w: *mut World, id: u32, restitution: f32) {
    if restitution.is_finite() && restitution >= 0.0 {
        if let Some(b) = body_mut(w, id) {
            b.restitution = restitution;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_restitution(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map(|b| b.restitution).unwrap_or(0.0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_linear_damping(w: *mut World, id: u32, damping: f32) {
    if damping.is_finite() && damping >= 0.0 {
        if let Some(b) = body_mut(w, id) {
            b.linear_damping = damping;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_angular_damping(w: *mut World, id: u32, damping: f32) {
    if damping.is_finite() && damping >= 0.0 {
        if let Some(b) = body_mut(w, id) {
            b.angular_damping = damping;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_gravity_scale(w: *mut World, id: u32, scale: f32) {
    if scale.is_finite() {
        if let Some(b) = body_mut(w, id) {
            b.gravity_scale = scale;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_charge(w: *mut World, id: u32, charge: f32) {
    if charge.is_finite() {
        if let Some(b) = body_mut(w, id) {
            b.charge = charge;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_charge(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map(|b| b.charge).unwrap_or(0.0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_drag(w: *mut World, id: u32, coefficient: f32, area: f32) {
    if coefficient.is_finite() && coefficient >= 0.0 && area.is_finite() && area >= 0.0 {
        if let Some(b) = body_mut(w, id) {
            b.drag_coefficient = coefficient;
            b.drag_area = area;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_drag_coefficient(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map(|b| b.drag_coefficient).unwrap_or(0.0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_drag_area(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map(|b| b.drag_area).unwrap_or(0.0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_apply_impulse(
    w: *mut World,
    id: u32,
    ix: f32,
    iy: f32,
    iz: f32,
    px: f32,
    py: f32,
    pz: f32,
) {
    if ix.is_finite() && iy.is_finite() && iz.is_finite() && px.is_finite() && py.is_finite() && pz.is_finite() {
        if let Some(b) = body_mut(w, id) {
            b.apply_impulse_at(Vec3::new(ix, iy, iz), Vec3::new(px, py, pz));
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_apply_force(
    w: *mut World,
    id: u32,
    fx: f32,
    fy: f32,
    fz: f32,
    px: f32,
    py: f32,
    pz: f32,
) {
    if fx.is_finite() && fy.is_finite() && fz.is_finite() && px.is_finite() && py.is_finite() && pz.is_finite() {
        if let Some(b) = body_mut(w, id) {
            b.apply_force_at(Vec3::new(fx, fy, fz), Vec3::new(px, py, pz));
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_user_data(w: *mut World, id: u32, data: u64) {
    if let Some(b) = body_mut(w, id) {
        b.user_data = data;
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_user_data(w: *mut World, id: u32) -> u64 {
    body_mut(w, id).map(|b| b.user_data).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_mass(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map(|b| b.mass).unwrap_or(0.0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_is_sleeping(w: *mut World, id: u32) -> u32 {
    body_mut(w, id).map(|b| b.sleeping as u32).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_wake(w: *mut World, id: u32) {
    if let Some(b) = body_mut(w, id) {
        b.wake();
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_static_friction(w: *mut World, id: u32, friction: f32) {
    if friction.is_finite() && friction >= 0.0 {
        if let Some(b) = body_mut(w, id) {
            b.static_friction = friction;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_static_friction(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map(|b| b.static_friction).unwrap_or(0.0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_rolling_friction(w: *mut World, id: u32, crr: f32) {
    if crr.is_finite() && crr >= 0.0 {
        if let Some(b) = body_mut(w, id) {
            b.rolling_friction = crr.min(1.0);
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_rolling_friction(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map(|b| b.rolling_friction).unwrap_or(0.0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_ccd_enabled(w: *mut World, id: u32, enabled: u32) {
    if let Some(b) = body_mut(w, id) {
        b.ccd_enabled = enabled != 0;
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_ccd_enabled(w: *mut World, id: u32) -> u32 {
    body_mut(w, id).map(|b| b.ccd_enabled as u32).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_distance_joint(
    w: *mut World,
    a: u32,
    b: u32,
    lax: f32,
    lay: f32,
    laz: f32,
    lbx: f32,
    lby: f32,
    lbz: f32,
    length: f32,
    compliance: f32,
    damping: f32,
) -> u32 {
    match world(w) {
        Some(wd) => wd.add_distance_joint(
            a,
            b,
            Vec3::new(lax, lay, laz),
            Vec3::new(lbx, lby, lbz),
            length,
            compliance,
            damping,
        ),
        None => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_remove_distance_joint(w: *mut World, handle: u32) -> u32 {
    world(w).map(|wd| wd.remove_distance_joint(handle) as u32).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_joint_count(w: *mut World) -> u32 {
    world(w).map(|wd| wd.joint_count() as u32).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_joint_info(w: *mut World, index: u32, out: *mut JointInfo) -> u32 {
    if out.is_null() {
        return 0;
    }
    if let Some(wd) = world(w) {
        if let Some(info) = wd.joint_info(index as usize) {
            *out = info;
            return 1;
        }
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_sensor(w: *mut World, id: u32, sensor: u32) {
    if let Some(b) = body_mut(w, id) {
        b.sensor = sensor != 0;
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_is_sensor(w: *mut World, id: u32) -> u32 {
    body_mut(w, id).map(|b| b.sensor as u32).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_filter(w: *mut World, id: u32, group: u32, mask: u32) {
    if let Some(b) = body_mut(w, id) {
        b.filter_group = group & 0xFFFF;
        b.filter_mask = mask & 0xFFFF;
    }
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_filter_group(w: *mut World, id: u32) -> u32 {
    body_mut(w, id).map(|b| b.filter_group).unwrap_or(1)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_filter_mask(w: *mut World, id: u32) -> u32 {
    body_mut(w, id).map(|b| b.filter_mask).unwrap_or(0xFFFF)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_get_aabb(w: *mut World, id: u32, out: *mut f32) {
    if out.is_null() {
        return;
    }
    let mut min = Vec3::ZERO;
    let mut max = Vec3::ZERO;
    if let Some(wd) = world(w) {
        if let Some(i) = wd.body_index(id) {
            min = wd.bodies[i].aabb_min;
            max = wd.bodies[i].aabb_max;
        }
    }
    *out.add(0) = min.x;
    *out.add(1) = min.y;
    *out.add(2) = min.z;
    *out.add(3) = max.x;
    *out.add(4) = max.y;
    *out.add(5) = max.z;
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_raycast(
    w: *mut World,
    ox: f32,
    oy: f32,
    oz: f32,
    dx: f32,
    dy: f32,
    dz: f32,
    max_t: f32,
    out: *mut CRayHit,
) -> u32 {
    if out.is_null() {
        return 0;
    }
    if let Some(wd) = world(w) {
        if let Some(hit) = wd.raycast(Vec3::new(ox, oy, oz), Vec3::new(dx, dy, dz), max_t) {
            *out = CRayHit {
                handle: hit.handle,
                t: hit.t,
                px: hit.point.x,
                py: hit.point.y,
                pz: hit.point.z,
                nx: hit.normal.x,
                ny: hit.normal.y,
                nz: hit.normal.z,
            };
            return 1;
        }
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_point_query(w: *mut World, x: f32, y: f32, z: f32, out: *mut CPointHit) -> u32 {
    if out.is_null() {
        return 0;
    }
    if let Some(wd) = world(w) {
        if let Some(hit) = wd.point_query(Vec3::new(x, y, z)) {
            *out = CPointHit {
                handle: hit.handle,
                distance: hit.distance,
                px: hit.point.x,
                py: hit.point.y,
                pz: hit.point.z,
                nx: hit.normal.x,
                ny: hit.normal.y,
                nz: hit.normal.z,
            };
            return 1;
        }
    }
    0
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CSpringInfo {
    pub body_a: u32,
    pub body_b: u32,
    pub length: f32,
    pub distance: f32,
    pub force: f32,
}

#[inline]
unsafe fn write_vec3(out: *mut f32, v: Vec3) {
    if !out.is_null() {
        *out.add(0) = v.x;
        *out.add(1) = v.y;
        *out.add(2) = v.z;
    }
}

#[inline]
fn nonneg(v: f32) -> f32 {
    if v.is_finite() && v >= 0.0 { v } else { 0.0 }
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_wind(w: *mut World, x: f32, y: f32, z: f32) {
    if let Some(wd) = world(w) { wd.set_wind(Vec3::new(x, y, z)); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_wind(w: *mut World, out3: *mut f32) {
    if let Some(wd) = world(w) { write_vec3(out3, wd.wind); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_air_viscosity(w: *mut World, viscosity: f32) {
    if let Some(wd) = world(w) { wd.set_air_viscosity(viscosity); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_air_viscosity(w: *mut World) -> f32 {
    world(w).map_or(0.0, |wd| wd.air_viscosity)
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_magnus_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) { wd.set_magnus_enabled(enabled != 0); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_magnus_enabled(w: *mut World) -> u32 {
    world(w).map_or(0, |wd| u32::from(wd.magnus_enabled))
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_magnus_coefficient(w: *mut World, coefficient: f32) {
    if let Some(wd) = world(w) { wd.set_magnus_coefficient(coefficient); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_magnus_coefficient(w: *mut World) -> f32 {
    world(w).map_or(0.0, |wd| wd.magnus_coefficient)
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_atmosphere_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) { wd.set_atmosphere_enabled(enabled != 0); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_atmosphere_enabled(w: *mut World) -> u32 {
    world(w).map_or(0, |wd| u32::from(wd.atmosphere_enabled))
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_fluid_viscosity(w: *mut World, viscosity: f32) {
    if let Some(wd) = world(w) { wd.set_fluid_viscosity(viscosity); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_fluid_viscosity(w: *mut World) -> f32 {
    world(w).map_or(0.0, |wd| wd.fluid_viscosity)
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_fluid_flow(w: *mut World, x: f32, y: f32, z: f32) {
    if let Some(wd) = world(w) { wd.set_fluid_flow(Vec3::new(x, y, z)); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_fluid_flow(w: *mut World, out3: *mut f32) {
    if let Some(wd) = world(w) { write_vec3(out3, wd.fluid_flow); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_added_mass_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) { wd.set_added_mass_enabled(enabled != 0); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_added_mass_enabled(w: *mut World) -> u32 {
    world(w).map_or(0, |wd| u32::from(wd.added_mass_enabled))
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_frame_omega(w: *mut World, x: f32, y: f32, z: f32) {
    if let Some(wd) = world(w) { wd.set_frame_omega(Vec3::new(x, y, z)); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_frame_omega(w: *mut World, out3: *mut f32) {
    if let Some(wd) = world(w) { write_vec3(out3, wd.frame_omega); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_frame_origin(w: *mut World, x: f32, y: f32, z: f32) {
    if let Some(wd) = world(w) { wd.set_frame_origin(Vec3::new(x, y, z)); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_frame_origin(w: *mut World, out3: *mut f32) {
    if let Some(wd) = world(w) { write_vec3(out3, wd.frame_origin); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_fixed_substeps(w: *mut World, substeps: u32) {
    if let Some(wd) = world(w) { wd.set_fixed_substeps(substeps); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_fixed_substeps(w: *mut World) -> u32 {
    world(w).map_or(0, |wd| wd.fixed_substeps)
}

#[no_mangle]
pub unsafe extern "C" fn rime_body_set_material(w: *mut World, id: u32, preset: u32) -> u32 {
    match world(w) {
        Some(wd) => u32::from(wd.set_body_material(id, MaterialPreset::from_u32(preset))),
        None => 0,
    }
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_get_material(w: *mut World, id: u32) -> u32 {
    body_mut(w, id).map_or(0, |b| b.material as u32)
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_set_restitution_threshold(w: *mut World, id: u32, threshold: f32) {
    if let Some(b) = body_mut(w, id) { b.restitution_threshold = nonneg(threshold); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_get_restitution_threshold(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map_or(0.0, |b| b.restitution_threshold)
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_set_restitution_decay(w: *mut World, id: u32, decay: f32) {
    if let Some(b) = body_mut(w, id) { b.restitution_decay = nonneg(decay); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_get_restitution_decay(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map_or(0.0, |b| b.restitution_decay)
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_set_stribeck_velocity(w: *mut World, id: u32, velocity: f32) {
    if let Some(b) = body_mut(w, id) { b.stribeck_velocity = nonneg(velocity); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_get_stribeck_velocity(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map_or(0.0, |b| b.stribeck_velocity)
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_set_magnus_factor(w: *mut World, id: u32, factor: f32) {
    if let Some(b) = body_mut(w, id) { b.magnus_factor = nonneg(factor); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_get_magnus_factor(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map_or(0.0, |b| b.magnus_factor)
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_spring_joint(
    w: *mut World,
    a: u32,
    b: u32,
    lax: f32,
    lay: f32,
    laz: f32,
    lbx: f32,
    lby: f32,
    lbz: f32,
    length: f32,
    stiffness: f32,
    damping: f32,
    hardening: f32,
    break_distance: f32,
) -> u32 {
    match world(w) {
        Some(wd) => wd.add_spring_joint(
            a,
            b,
            Vec3::new(lax, lay, laz),
            Vec3::new(lbx, lby, lbz),
            length,
            stiffness,
            damping,
            hardening,
            break_distance,
        ),
        None => 0,
    }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_remove_spring_joint(w: *mut World, handle: u32) -> u32 {
    world(w).map_or(0, |wd| u32::from(wd.remove_spring_joint(handle)))
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_spring_count(w: *mut World) -> u32 {
    world(w).map_or(0, |wd| wd.spring_count() as u32)
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_spring_info(w: *mut World, index: u32, out: *mut CSpringInfo) -> u32 {
    if out.is_null() {
        return 0;
    }
    match world(w).and_then(|wd| wd.spring_info(index as usize)) {
        Some(SpringInfo { body_a, body_b, length, distance, force }) => {
            *out = CSpringInfo { body_a, body_b, length, distance, force };
            1
        }
        None => 0,
    }
}

// ---- 0.8.0：移动实体动作优化与 5 个新增物理定律 ----
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_motion_optimization_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) { wd.set_motion_optimization_enabled(enabled != 0); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_motion_optimization_enabled(w: *mut World) -> u32 {
    world(w).map_or(0, |wd| u32::from(wd.motion_optimization_enabled))
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_max_speed(w: *mut World, speed: f32) {
    if let Some(wd) = world(w) { wd.set_max_speed(speed); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_max_speed(w: *mut World) -> f32 {
    world(w).map_or(0.0, |wd| wd.max_speed)
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_gyroscopic_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) { wd.set_gyroscopic_enabled(enabled != 0); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_gyroscopic_enabled(w: *mut World) -> u32 {
    world(w).map_or(0, |wd| u32::from(wd.gyroscopic_enabled))
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_bernoulli_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) { wd.set_bernoulli_enabled(enabled != 0); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_bernoulli_enabled(w: *mut World) -> u32 {
    world(w).map_or(0, |wd| u32::from(wd.bernoulli_enabled))
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_flow_gradient(w: *mut World, x: f32, y: f32, z: f32) {
    if let Some(wd) = world(w) { wd.set_flow_gradient(x, y, z); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_flow_gradient(w: *mut World, out3: *mut f32) {
    if let Some(wd) = world(w) { write_vec3(out3, wd.flow_gradient); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_gas_temperature(w: *mut World, kelvin: f32) {
    if let Some(wd) = world(w) { wd.set_gas_temperature(kelvin); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_gas_temperature(w: *mut World) -> f32 {
    world(w).map_or(0.0, |wd| wd.gas_temperature)
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_thermal_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) { wd.set_thermal_enabled(enabled != 0); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_thermal_enabled(w: *mut World) -> u32 {
    world(w).map_or(0, |wd| u32::from(wd.thermal_enabled))
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_ambient_temperature(w: *mut World, kelvin: f32) {
    if let Some(wd) = world(w) { wd.set_ambient_temperature(kelvin); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_ambient_temperature(w: *mut World) -> f32 {
    world(w).map_or(0.0, |wd| wd.ambient_temperature)
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_set_radiation_enabled(w: *mut World, enabled: u32) {
    if let Some(wd) = world(w) { wd.set_radiation_enabled(enabled != 0); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_world_get_radiation_enabled(w: *mut World) -> u32 {
    world(w).map_or(0, |wd| u32::from(wd.radiation_enabled))
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_set_temperature(w: *mut World, id: u32, kelvin: f32) {
    if let Some(b) = body_mut(w, id) {
        if kelvin.is_finite() && kelvin >= 1.0 { b.temperature = kelvin.min(6000.0); }
    }
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_get_temperature(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map_or(293.15, |b| b.temperature)
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_set_heat_capacity(w: *mut World, id: u32, capacity: f32) {
    if let Some(b) = body_mut(w, id) { b.heat_capacity = nonneg(capacity); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_get_heat_capacity(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map_or(0.0, |b| b.heat_capacity)
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_set_heat_transfer(w: *mut World, id: u32, coeff: f32) {
    if let Some(b) = body_mut(w, id) { b.heat_transfer = nonneg(coeff); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_get_heat_transfer(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map_or(0.0, |b| b.heat_transfer)
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_set_emissivity(w: *mut World, id: u32, eps: f32) {
    if let Some(b) = body_mut(w, id) { b.emissivity = eps.clamp(0.0, 1.0); }
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_get_emissivity(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map_or(0.0, |b| b.emissivity)
}
#[no_mangle]
pub unsafe extern "C" fn rime_body_kinetic_energy(w: *mut World, id: u32) -> f32 {
    body_mut(w, id).map_or(0.0, |b| optimizer::kinetic_energy(b))
}

// ============ v0.9.0 新增：胶囊体 / 刚性关节 / 扩展查询 / 事件 / 快照 ============

/// 引擎 C ABI 版本号：0.9.x 返回 9。小版本内保持向后兼容。
#[no_mangle]
pub extern "C" fn rime_abi_version() -> u32 {
    10
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_capsule(
    w: *mut World,
    radius: f32,
    half_height: f32,
    density: f32,
    px: f32,
    py: f32,
    pz: f32,
    qw: f32,
    qx: f32,
    qy: f32,
    qz: f32,
    kind: u32,
) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.add_capsule(
            radius,
            half_height,
            density,
            Vec3::new(px, py, pz),
            Quat::new(qw, qx, qy, qz),
            BodyKind::from_u32(kind),
        ),
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_fixed_joint(
    w: *mut World,
    a: u32,
    b: u32,
    lax: f32,
    lay: f32,
    laz: f32,
    lbx: f32,
    lby: f32,
    lbz: f32,
) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.add_fixed_joint(a, b, Vec3::new(lax, lay, laz), Vec3::new(lbx, lby, lbz)),
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_ball_socket_joint(
    w: *mut World,
    a: u32,
    b: u32,
    lax: f32,
    lay: f32,
    laz: f32,
    lbx: f32,
    lby: f32,
    lbz: f32,
) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.add_ball_socket_joint(a, b, Vec3::new(lax, lay, laz), Vec3::new(lbx, lby, lbz)),
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_remove_rigid_joint(w: *mut World, handle: u32) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.remove_rigid_joint(handle) as u32,
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_rigid_joint_count(w: *mut World) -> u32 {
    guarded(|| world(w).map(|wd| wd.rigid_joint_count() as u32).unwrap_or(0))
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CRigidJointInfo {
    pub body_a: u32,
    pub body_b: u32,
    pub kind: u32,
    pub position_error: f32,
    pub rotation_error: f32,
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_rigid_joint_info(w: *mut World, i: u32, out: *mut CRigidJointInfo) -> u32 {
    if out.is_null() {
        return 0;
    }
    guarded(|| match world(w).and_then(|wd| wd.rigid_joint_info(i as usize)) {
        Some(info) => {
            *out = CRigidJointInfo {
                body_a: info.body_a,
                body_b: info.body_b,
                kind: info.kind,
                position_error: info.position_error,
                rotation_error: info.rotation_error,
            };
            1
        }
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_raycast_all(
    w: *mut World,
    ox: f32,
    oy: f32,
    oz: f32,
    dx: f32,
    dy: f32,
    dz: f32,
    max_t: f32,
    out: *mut CRayHit,
    cap: u32,
) -> u32 {
    if out.is_null() || cap == 0 {
        return 0;
    }
    guarded(|| {
        match world(w) {
            Some(wd) => {
                let mut hits: Vec<crate::world::RayHit> = Vec::with_capacity(cap as usize);
                let n = wd.raycast_all(Vec3::new(ox, oy, oz), Vec3::new(dx, dy, dz), max_t, &mut hits);
                let n = (n as usize).min(cap as usize);
                for (k, hit) in hits.iter().take(n).enumerate() {
                    *out.add(k) = CRayHit {
                        handle: hit.handle,
                        t: hit.t,
                        px: hit.point.x,
                        py: hit.point.y,
                        pz: hit.point.z,
                        nx: hit.normal.x,
                        ny: hit.normal.y,
                        nz: hit.normal.z,
                    };
                }
                n as u32
            }
            None => 0,
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_overlap_sphere(
    w: *mut World,
    x: f32,
    y: f32,
    z: f32,
    radius: f32,
    out: *mut u32,
    cap: u32,
) -> u32 {
    if out.is_null() || cap == 0 {
        return 0;
    }
    guarded(|| match world(w) {
        Some(wd) => {
            let mut handles: Vec<u32> = Vec::with_capacity(cap as usize);
            let n = wd.overlap_sphere(Vec3::new(x, y, z), radius, &mut handles);
            let n = (n as usize).min(cap as usize);
            for (k, h) in handles.iter().take(n).enumerate() {
                *out.add(k) = *h;
            }
            n as u32
        }
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_overlap_aabb(
    w: *mut World,
    minx: f32,
    miny: f32,
    minz: f32,
    maxx: f32,
    maxy: f32,
    maxz: f32,
    out: *mut u32,
    cap: u32,
) -> u32 {
    if out.is_null() || cap == 0 {
        return 0;
    }
    guarded(|| match world(w) {
        Some(wd) => {
            let mut handles: Vec<u32> = Vec::with_capacity(cap as usize);
            let n = wd.overlap_aabb(
                Vec3::new(minx, miny, minz),
                Vec3::new(maxx, maxy, maxz),
                &mut handles,
            );
            let n = (n as usize).min(cap as usize);
            for (k, h) in handles.iter().take(n).enumerate() {
                *out.add(k) = *h;
            }
            n as u32
        }
        None => 0,
    })
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CEventInfo {
    pub kind: u32,
    pub body_a: u32,
    pub body_b: u32,
    pub nx: f32,
    pub ny: f32,
    pub nz: f32,
    pub px: f32,
    pub py: f32,
    pub pz: f32,
    pub normal_impulse: f32,
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_event_info_count(w: *mut World) -> u32 {
    guarded(|| world(w).map(|wd| wd.event_info_count() as u32).unwrap_or(0))
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_event_info(w: *mut World, i: u32, out: *mut CEventInfo) -> u32 {
    if out.is_null() {
        return 0;
    }
    guarded(|| match world(w).and_then(|wd| wd.event_info(i as usize)) {
        Some(e) => {
            *out = CEventInfo {
                kind: e.kind,
                body_a: e.body_a,
                body_b: e.body_b,
                nx: e.nx,
                ny: e.ny,
                nz: e.nz,
                px: e.px,
                py: e.py,
                pz: e.pz,
                normal_impulse: e.normal_impulse,
            };
            1
        }
        None => 0,
    })
}

/// 快照所需字节数。
#[no_mangle]
pub unsafe extern "C" fn rime_world_snapshot_size(w: *mut World) -> u32 {
    guarded(|| world(w).map(|wd| wd.snapshot().len() as u32).unwrap_or(0))
}

/// 把世界快照写入 buf；容量不足时返回 0（可用 snapshot_size 预查）。
#[no_mangle]
pub unsafe extern "C" fn rime_world_snapshot(w: *mut World, buf: *mut u8, cap: u32) -> u32 {
    if buf.is_null() || cap == 0 {
        return 0;
    }
    guarded(|| match world(w) {
        Some(wd) => {
            let data = wd.snapshot();
            if data.len() as u32 > cap {
                return 0u32;
            }
            std::ptr::copy_nonoverlapping(data.as_ptr(), buf, data.len());
            data.len() as u32
        }
        None => 0,
    })
}

/// 从字节流恢复世界；格式不符或截断返回 0 且不破坏现有状态。
#[no_mangle]
pub unsafe extern "C" fn rime_world_restore(w: *mut World, buf: *const u8, len: u32) -> u32 {
    if buf.is_null() || len == 0 {
        return 0;
    }
    guarded(|| match world(w) {
        Some(wd) => {
            let data = std::slice::from_raw_parts(buf, len as usize);
            wd.restore(data) as u32
        }
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_field_cutoff(w: *mut World, cutoff: f32) {
    guarded(|| {
        if let Some(wd) = world(w) {
            wd.field_cutoff = if cutoff.is_finite() && cutoff > 0.0 { cutoff } else { 0.0 };
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_get_field_cutoff(w: *mut World, out: *mut f32) {
    guarded(|| {
        if let (Some(wd), false) = (world(w), out.is_null()) {
            *out = wd.field_cutoff;
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_last_step_dt_clamped(w: *mut World) -> u32 {
    guarded(|| world(w).map(|wd| wd.last_step_dt_clamped as u32).unwrap_or(0))
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_last_step_dt(w: *mut World, out: *mut f32) {
    guarded(|| {
        if let (Some(wd), false) = (world(w), out.is_null()) {
            *out = wd.last_step_dt;
        }
    })
}


// ============ v1.0.0 新增：完整形状族 / 铰链滑动关节 / 并行 / 调试 / 原点重定位 ============

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_cylinder(
    w: *mut World,
    radius: f32,
    half_height: f32,
    density: f32,
    px: f32,
    py: f32,
    pz: f32,
    qw: f32,
    qx: f32,
    qy: f32,
    qz: f32,
    kind: u32,
) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.add_cylinder(
            radius,
            half_height,
            density,
            Vec3::new(px, py, pz),
            Quat::new(qw, qx, qy, qz),
            BodyKind::from_u32(kind),
        ),
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_hull_asset(w: *mut World, points_xyz: *const f32, count: u32) -> u32 {
    if points_xyz.is_null() || count == 0 || count > 4096 {
        return 0;
    }
    guarded(|| {
        let data = std::slice::from_raw_parts(points_xyz, count as usize * 3);
        let mut pts = Vec::with_capacity(count as usize);
        for c in data.chunks_exact(3) {
            pts.push(Vec3::new(c[0], c[1], c[2]));
        }
        match world(w) {
            Some(wd) => wd.add_hull_asset(&pts),
            None => 0,
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_hull(
    w: *mut World,
    hull_id: u32,
    density: f32,
    px: f32,
    py: f32,
    pz: f32,
    qw: f32,
    qx: f32,
    qy: f32,
    qz: f32,
    kind: u32,
) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.add_hull(
            hull_id,
            density,
            Vec3::new(px, py, pz),
            Quat::new(qw, qx, qy, qz),
            BodyKind::from_u32(kind),
        ),
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_mesh_asset(
    w: *mut World,
    vertices_xyz: *const f32,
    vertex_count: u32,
    indices: *const u32,
    index_count: u32,
) -> u32 {
    if vertices_xyz.is_null() || indices.is_null() || vertex_count == 0 || index_count == 0 {
        return 0;
    }
    guarded(|| {
        let verts = std::slice::from_raw_parts(vertices_xyz, vertex_count as usize * 3);
        let idx = std::slice::from_raw_parts(indices, index_count as usize);
        match world(w) {
            Some(wd) => wd.add_mesh_asset(verts, idx),
            None => 0,
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_mesh(
    w: *mut World,
    mesh_id: u32,
    px: f32,
    py: f32,
    pz: f32,
    qw: f32,
    qx: f32,
    qy: f32,
    qz: f32,
    kind: u32,
) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.add_mesh(
            mesh_id,
            Vec3::new(px, py, pz),
            Quat::new(qw, qx, qy, qz),
            BodyKind::from_u32(kind),
        ),
        None => 0,
    })
}

/// 复合形状资产：每部件 11 个 float = [类型, a, b, c, px, py, pz, qw, qx, qy, qz]。
/// 类型：0=球(a=r)、1=盒(a,b,c=half)、2=胶囊(a=r,b=hh)、3=圆柱(a=r,b=hh)、4=凸包(a=id)。
#[no_mangle]
pub unsafe extern "C" fn rime_world_add_compound_asset(w: *mut World, parts: *const f32, count: u32) -> u32 {
    if parts.is_null() || count == 0 || count > 64 {
        return 0;
    }
    guarded(|| {
        let data = std::slice::from_raw_parts(parts, count as usize * 11);
        let mut list = Vec::with_capacity(count as usize);
        for p in data.chunks_exact(11) {
            let shape = match p[0] as u32 {
                0 => Shape::Sphere { radius: p[1] },
                1 => Shape::Box { half: Vec3::new(p[1], p[2], p[3]) },
                2 => Shape::Capsule { radius: p[1], half_height: p[2] },
                3 => Shape::Cylinder { radius: p[1], half_height: p[2] },
                4 => {
                    let id = p[1] as u32;
                    let half = match world(w).and_then(|wd| wd.assets.hull(id).map(|h| h.half)) {
                        Some(h) => h,
                        None => return 0,
                    };
                    Shape::ConvexHull { id, half }
                }
                _ => return 0,
            };
            list.push((
                shape,
                Vec3::new(p[4], p[5], p[6]),
                Quat::new(p[7], p[8], p[9], p[10]),
            ));
        }
        match world(w) {
            Some(wd) => wd.add_compound_asset(&list),
            None => 0,
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_compound(
    w: *mut World,
    comp_id: u32,
    halfx: f32,
    halfy: f32,
    halfz: f32,
    density: f32,
    px: f32,
    py: f32,
    pz: f32,
    qw: f32,
    qx: f32,
    qy: f32,
    qz: f32,
    kind: u32,
) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.add_compound(
            comp_id,
            Vec3::new(halfx, halfy, halfz),
            density,
            Vec3::new(px, py, pz),
            Quat::new(qw, qx, qy, qz),
            BodyKind::from_u32(kind),
        ),
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_hinge_joint(
    w: *mut World,
    a: u32,
    b: u32,
    lax: f32,
    lay: f32,
    laz: f32,
    lbx: f32,
    lby: f32,
    lbz: f32,
    ax: f32,
    ay: f32,
    az: f32,
) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.add_hinge_joint(
            a,
            b,
            Vec3::new(lax, lay, laz),
            Vec3::new(lbx, lby, lbz),
            Vec3::new(ax, ay, az),
        ),
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_configure_hinge(
    w: *mut World,
    handle: u32,
    limit_enabled: u32,
    min_angle: f32,
    max_angle: f32,
    motor_enabled: u32,
    motor_speed: f32,
    motor_max_torque: f32,
) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.configure_hinge(
            handle,
            limit_enabled != 0,
            min_angle,
            max_angle,
            motor_enabled != 0,
            motor_speed,
            motor_max_torque,
        ) as u32,
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_remove_hinge_joint(w: *mut World, handle: u32) -> u32 {
    guarded(|| world(w).map(|wd| wd.remove_hinge_joint(handle) as u32).unwrap_or(0))
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_hinge_joint_count(w: *mut World) -> u32 {
    guarded(|| world(w).map(|wd| wd.hinge_joint_count() as u32).unwrap_or(0))
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_add_slider_joint(
    w: *mut World,
    a: u32,
    b: u32,
    lax: f32,
    lay: f32,
    laz: f32,
    lbx: f32,
    lby: f32,
    lbz: f32,
    ax: f32,
    ay: f32,
    az: f32,
) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.add_slider_joint(
            a,
            b,
            Vec3::new(lax, lay, laz),
            Vec3::new(lbx, lby, lbz),
            Vec3::new(ax, ay, az),
        ),
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_configure_slider(
    w: *mut World,
    handle: u32,
    limit_enabled: u32,
    min_pos: f32,
    max_pos: f32,
    motor_enabled: u32,
    motor_speed: f32,
    motor_max_force: f32,
) -> u32 {
    guarded(|| match world(w) {
        Some(wd) => wd.configure_slider(
            handle,
            limit_enabled != 0,
            min_pos,
            max_pos,
            motor_enabled != 0,
            motor_speed,
            motor_max_force,
        ) as u32,
        None => 0,
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_remove_slider_joint(w: *mut World, handle: u32) -> u32 {
    guarded(|| world(w).map(|wd| wd.remove_slider_joint(handle) as u32).unwrap_or(0))
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_slider_joint_count(w: *mut World) -> u32 {
    guarded(|| world(w).map(|wd| wd.slider_joint_count() as u32).unwrap_or(0))
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_set_parallel(w: *mut World, enabled: u32, threads: u32) {
    guarded(|| {
        if let Some(wd) = world(w) {
            wd.parallel_enabled = enabled != 0;
            wd.parallel_threads = threads;
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn rime_world_rebase(w: *mut World, x: f32, y: f32, z: f32) {
    guarded(|| {
        if let Some(wd) = world(w) {
            wd.rebase(Vec3::new(x, y, z));
        }
    })
}

/// 调试线框：写入线段端点（每 6 个 f32 一条线）。返回写入的 float 数；容量不足时截断。
#[no_mangle]
pub unsafe extern "C" fn rime_world_debug_lines(w: *mut World, out: *mut f32, cap_floats: u32) -> u32 {
    if out.is_null() || cap_floats == 0 {
        return 0;
    }
    guarded(|| match world(w) {
        Some(wd) => {
            let mut lines: Vec<f32> = Vec::with_capacity(1024);
            wd.debug_lines(&mut lines);
            let n = lines.len().min(cap_floats as usize);
            std::ptr::copy_nonoverlapping(lines.as_ptr(), out, n);
            n as u32
        }
        None => 0,
    })
}
