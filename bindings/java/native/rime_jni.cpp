#include <vector>
#include <jni.h>
#include "rime.h"

static inline RimeWorld* W(jlong p) {
    return reinterpret_cast<RimeWorld*>(static_cast<intptr_t>(p));
}

static inline void put_floats(JNIEnv* env, jfloatArray out, const float* src, jsize n) {
    if (!out) return;
    jsize len = env->GetArrayLength(out);
    if (len < n) n = len;
    if (n > 0) env->SetFloatArrayRegion(out, 0, n, src);
}

extern "C" {

JNIEXPORT jstring JNICALL Java_com_rime_physics_RimeNative_version(JNIEnv* env, jclass) {
    return env->NewStringUTF(rime_version());
}

JNIEXPORT jlong JNICALL Java_com_rime_physics_RimeNative_createWorld(JNIEnv*, jclass) {
    return static_cast<jlong>(reinterpret_cast<intptr_t>(rime_world_create()));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_destroyWorld(JNIEnv*, jclass, jlong world) {
    rime_world_destroy(W(world));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setGravity(JNIEnv*, jclass, jlong world, jfloat x, jfloat y, jfloat z) {
    rime_world_set_gravity(W(world), x, y, z);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getGravity(JNIEnv* env, jclass, jlong world, jfloatArray out) {
    float g[3];
    rime_world_get_gravity(W(world), g);
    put_floats(env, out, g, 3);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setSolver(JNIEnv*, jclass, jlong world, jint vi, jint pi) {
    rime_world_set_solver(W(world), static_cast<uint32_t>(vi), static_cast<uint32_t>(pi));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setSleepEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_sleep_enabled(W(world), enabled ? 1u : 0u);
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isSleepEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_sleep_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setWarmStartEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_warm_start_enabled(W(world), enabled ? 1u : 0u);
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isWarmStartEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_warm_start_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setNewtonianGravityEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_newtonian_gravity_enabled(W(world), enabled ? 1u : 0u);
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isNewtonianGravityEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_newtonian_gravity_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setElectromagneticEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_electromagnetic_enabled(W(world), enabled ? 1u : 0u);
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isElectromagneticEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_electromagnetic_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setMagneticField(JNIEnv*, jclass, jlong world, jfloat x, jfloat y, jfloat z) {
    rime_world_set_magnetic_field(W(world), x, y, z);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getMagneticField(JNIEnv* env, jclass, jlong world, jfloatArray out) {
    float f[3];
    rime_world_get_magnetic_field(W(world), f);
    put_floats(env, out, f, 3);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setFluid(JNIEnv*, jclass, jlong world, jfloat density, jfloat level) {
    rime_world_set_fluid(W(world), density, level);
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getFluidDensity(JNIEnv*, jclass, jlong world) {
    return rime_world_get_fluid_density(W(world));
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getFluidLevel(JNIEnv*, jclass, jlong world) {
    return rime_world_get_fluid_level(W(world));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setAirDensity(JNIEnv*, jclass, jlong world, jfloat density) {
    rime_world_set_air_density(W(world), density);
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getAirDensity(JNIEnv*, jclass, jlong world) {
    return rime_world_get_air_density(W(world));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_step(JNIEnv*, jclass, jlong world, jfloat dt) {
    rime_world_step(W(world), dt);
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addSphere(JNIEnv*, jclass, jlong world, jfloat radius, jfloat density, jfloat x, jfloat y, jfloat z, jint kind) {
    return static_cast<jint>(rime_world_add_sphere(W(world), radius, density, x, y, z, static_cast<uint32_t>(kind)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addBox(JNIEnv*, jclass, jlong world, jfloat hx, jfloat hy, jfloat hz, jfloat density, jfloat x, jfloat y, jfloat z, jfloat qw, jfloat qx, jfloat qy, jfloat qz, jint kind) {
    return static_cast<jint>(rime_world_add_box(W(world), hx, hy, hz, density, x, y, z, qw, qx, qy, qz, static_cast<uint32_t>(kind)));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_removeBody(JNIEnv*, jclass, jlong world, jint id) {
    return rime_world_remove_body(W(world), static_cast<uint32_t>(id)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_bodyExists(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_exists(W(world), static_cast<uint32_t>(id)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_bodyCount(JNIEnv*, jclass, jlong world) {
    return static_cast<jint>(rime_world_body_count(W(world)));
}

JNIEXPORT jlong JNICALL Java_com_rime_physics_RimeNative_memoryUsage(JNIEnv*, jclass, jlong world) {
    return static_cast<jlong>(rime_world_memory_usage(W(world)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_eventCount(JNIEnv*, jclass, jlong world) {
    return static_cast<jint>(rime_world_event_count(W(world)));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_getEvent(JNIEnv* env, jclass, jlong world, jint index, jintArray ids, jfloatArray data) {
    RimeContact c;
    if (!rime_world_get_event(W(world), static_cast<uint32_t>(index), &c)) return JNI_FALSE;
    if (ids && env->GetArrayLength(ids) >= 2) {
        jint v[2] = {static_cast<jint>(c.body_a), static_cast<jint>(c.body_b)};
        env->SetIntArrayRegion(ids, 0, 2, v);
    }
    if (data && env->GetArrayLength(data) >= 8) {
        jfloat v[8] = {c.nx, c.ny, c.nz, c.px, c.py, c.pz, c.normal_impulse, c.tangent_impulse};
        env->SetFloatArrayRegion(data, 0, 8, v);
    }
    return JNI_TRUE;
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_contactCount(JNIEnv*, jclass, jlong world) {
    return static_cast<jint>(rime_world_contact_count(W(world)));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_getContact(JNIEnv* env, jclass, jlong world, jint index, jintArray ids, jfloatArray data) {
    RimeContact c;
    if (!rime_world_get_contact(W(world), static_cast<uint32_t>(index), &c)) return JNI_FALSE;
    if (ids && env->GetArrayLength(ids) >= 2) {
        jint v[2] = {static_cast<jint>(c.body_a), static_cast<jint>(c.body_b)};
        env->SetIntArrayRegion(ids, 0, 2, v);
    }
    if (data && env->GetArrayLength(data) >= 9) {
        jfloat v[9] = {c.nx, c.ny, c.nz, c.px, c.py, c.pz, c.penetration, c.normal_impulse, c.tangent_impulse};
        env->SetFloatArrayRegion(data, 0, 9, v);
    }
    return JNI_TRUE;
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setPosition(JNIEnv*, jclass, jlong world, jint id, jfloat x, jfloat y, jfloat z) {
    rime_body_set_position(W(world), static_cast<uint32_t>(id), x, y, z);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getPosition(JNIEnv* env, jclass, jlong world, jint id, jfloatArray out) {
    float v[3];
    rime_body_get_position(W(world), static_cast<uint32_t>(id), v);
    put_floats(env, out, v, 3);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setRotation(JNIEnv*, jclass, jlong world, jint id, jfloat qw, jfloat qx, jfloat qy, jfloat qz) {
    rime_body_set_rotation(W(world), static_cast<uint32_t>(id), qw, qx, qy, qz);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getRotation(JNIEnv* env, jclass, jlong world, jint id, jfloatArray out) {
    float v[4];
    rime_body_get_rotation(W(world), static_cast<uint32_t>(id), v);
    put_floats(env, out, v, 4);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setVelocity(JNIEnv*, jclass, jlong world, jint id, jfloat x, jfloat y, jfloat z) {
    rime_body_set_velocity(W(world), static_cast<uint32_t>(id), x, y, z);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getVelocity(JNIEnv* env, jclass, jlong world, jint id, jfloatArray out) {
    float v[3];
    rime_body_get_velocity(W(world), static_cast<uint32_t>(id), v);
    put_floats(env, out, v, 3);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setAngularVelocity(JNIEnv*, jclass, jlong world, jint id, jfloat x, jfloat y, jfloat z) {
    rime_body_set_angular_velocity(W(world), static_cast<uint32_t>(id), x, y, z);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getAngularVelocity(JNIEnv* env, jclass, jlong world, jint id, jfloatArray out) {
    float v[3];
    rime_body_get_angular_velocity(W(world), static_cast<uint32_t>(id), v);
    put_floats(env, out, v, 3);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setFriction(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_friction(W(world), static_cast<uint32_t>(id), v);
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getFriction(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_friction(W(world), static_cast<uint32_t>(id));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setRestitution(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_restitution(W(world), static_cast<uint32_t>(id), v);
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getRestitution(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_restitution(W(world), static_cast<uint32_t>(id));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setLinearDamping(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_linear_damping(W(world), static_cast<uint32_t>(id), v);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setAngularDamping(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_angular_damping(W(world), static_cast<uint32_t>(id), v);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setGravityScale(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_gravity_scale(W(world), static_cast<uint32_t>(id), v);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setCharge(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_charge(W(world), static_cast<uint32_t>(id), v);
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getCharge(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_charge(W(world), static_cast<uint32_t>(id));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setDrag(JNIEnv*, jclass, jlong world, jint id, jfloat cd, jfloat area) {
    rime_body_set_drag(W(world), static_cast<uint32_t>(id), cd, area);
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getDragCoefficient(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_drag_coefficient(W(world), static_cast<uint32_t>(id));
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getDragArea(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_drag_area(W(world), static_cast<uint32_t>(id));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_applyImpulse(JNIEnv*, jclass, jlong world, jint id, jfloat ix, jfloat iy, jfloat iz, jfloat px, jfloat py, jfloat pz) {
    rime_body_apply_impulse(W(world), static_cast<uint32_t>(id), ix, iy, iz, px, py, pz);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_applyForce(JNIEnv*, jclass, jlong world, jint id, jfloat fx, jfloat fy, jfloat fz, jfloat px, jfloat py, jfloat pz) {
    rime_body_apply_force(W(world), static_cast<uint32_t>(id), fx, fy, fz, px, py, pz);
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setUserData(JNIEnv*, jclass, jlong world, jint id, jlong value) {
    rime_body_set_user_data(W(world), static_cast<uint32_t>(id), static_cast<uint64_t>(value));
}

JNIEXPORT jlong JNICALL Java_com_rime_physics_RimeNative_getUserData(JNIEnv*, jclass, jlong world, jint id) {
    return static_cast<jlong>(rime_body_get_user_data(W(world), static_cast<uint32_t>(id)));
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getMass(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_mass(W(world), static_cast<uint32_t>(id));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isSleeping(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_is_sleeping(W(world), static_cast<uint32_t>(id)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_wake(JNIEnv*, jclass, jlong world, jint id) {
    rime_body_wake(W(world), static_cast<uint32_t>(id));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setStaticFriction(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_static_friction(W(world), static_cast<uint32_t>(id), v);
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getStaticFriction(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_static_friction(W(world), static_cast<uint32_t>(id));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setRollingFriction(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_rolling_friction(W(world), static_cast<uint32_t>(id), v);
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getRollingFriction(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_rolling_friction(W(world), static_cast<uint32_t>(id));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setCcdEnabled(JNIEnv*, jclass, jlong world, jint id, jboolean enabled) {
    rime_body_set_ccd_enabled(W(world), static_cast<uint32_t>(id), enabled ? 1u : 0u);
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_getCcdEnabled(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_ccd_enabled(W(world), static_cast<uint32_t>(id)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addDistanceJoint(JNIEnv*, jclass, jlong world,
        jint a, jint b, jfloat lax, jfloat lay, jfloat laz, jfloat lbx, jfloat lby, jfloat lbz,
        jfloat length, jfloat compliance, jfloat damping) {
    return static_cast<jint>(rime_world_add_distance_joint(W(world), static_cast<uint32_t>(a), static_cast<uint32_t>(b),
        lax, lay, laz, lbx, lby, lbz, length, compliance, damping));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_removeDistanceJoint(JNIEnv*, jclass, jlong world, jint handle) {
    return rime_world_remove_distance_joint(W(world), static_cast<uint32_t>(handle)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_jointCount(JNIEnv*, jclass, jlong world) {
    return static_cast<jint>(rime_world_joint_count(W(world)));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_getJointInfo(JNIEnv* env, jclass, jlong world, jint index, jintArray ids, jfloatArray data) {
    RimeJointInfo info;
    if (!rime_world_get_joint_info(W(world), static_cast<uint32_t>(index), &info)) return JNI_FALSE;
    if (ids && env->GetArrayLength(ids) >= 2) {
        jint v[2] = {static_cast<jint>(info.body_a), static_cast<jint>(info.body_b)};
        env->SetIntArrayRegion(ids, 0, 2, v);
    }
    if (data && env->GetArrayLength(data) >= 2) {
        jfloat v[2] = {info.length, info.distance};
        env->SetFloatArrayRegion(data, 0, 2, v);
    }
    return JNI_TRUE;
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setSensor(JNIEnv*, jclass, jlong world, jint id, jboolean sensor) {
    rime_body_set_sensor(W(world), static_cast<uint32_t>(id), sensor ? 1u : 0u);
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isSensor(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_is_sensor(W(world), static_cast<uint32_t>(id)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setFilter(JNIEnv*, jclass, jlong world, jint id, jint group, jint mask) {
    rime_body_set_filter(W(world), static_cast<uint32_t>(id), static_cast<uint32_t>(group), static_cast<uint32_t>(mask));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_getFilterGroup(JNIEnv*, jclass, jlong world, jint id) {
    return static_cast<jint>(rime_body_get_filter_group(W(world), static_cast<uint32_t>(id)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_getFilterMask(JNIEnv*, jclass, jlong world, jint id) {
    return static_cast<jint>(rime_body_get_filter_mask(W(world), static_cast<uint32_t>(id)));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getAabb(JNIEnv* env, jclass, jlong world, jint id, jfloatArray out) {
    float v[6];
    rime_body_get_aabb(W(world), static_cast<uint32_t>(id), v);
    if (out && env->GetArrayLength(out) >= 6) {
        env->SetFloatArrayRegion(out, 0, 6, v);
    }
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_raycast(JNIEnv* env, jclass, jlong world,
    jfloat ox, jfloat oy, jfloat oz, jfloat dx, jfloat dy, jfloat dz, jfloat maxT, jfloatArray out) {
    RimeRayHit hit;
    if (!rime_world_raycast(W(world), ox, oy, oz, dx, dy, dz, maxT, &hit)) return JNI_FALSE;
    if (out && env->GetArrayLength(out) >= 8) {
        jfloat v[8] = {static_cast<jfloat>(hit.handle), hit.t, hit.px, hit.py, hit.pz, hit.nx, hit.ny, hit.nz};
        env->SetFloatArrayRegion(out, 0, 8, v);
    }
    return JNI_TRUE;
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_pointQuery(JNIEnv* env, jclass, jlong world,
    jfloat x, jfloat y, jfloat z, jfloatArray out) {
    RimePointHit hit;
    if (!rime_world_point_query(W(world), x, y, z, &hit)) return JNI_FALSE;
    if (out && env->GetArrayLength(out) >= 8) {
        jfloat v[8] = {static_cast<jfloat>(hit.handle), hit.distance, hit.px, hit.py, hit.pz, hit.nx, hit.ny, hit.nz};
        env->SetFloatArrayRegion(out, 0, 8, v);
    }
    return JNI_TRUE;
}

/* 0.7.0: realism fields, materials, spring joints */
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setWind(JNIEnv*, jclass, jlong world, jfloat x, jfloat y, jfloat z) {
    rime_world_set_wind(W(world), x, y, z);
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getWind(JNIEnv* env, jclass, jlong world, jfloatArray out) {
    float v[3]; rime_world_get_wind(W(world), v); put_floats(env, out, v, 3);
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setAirViscosity(JNIEnv*, jclass, jlong world, jfloat v) {
    rime_world_set_air_viscosity(W(world), v);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getAirViscosity(JNIEnv*, jclass, jlong world) {
    return rime_world_get_air_viscosity(W(world));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setMagnusEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_magnus_enabled(W(world), enabled ? 1u : 0u);
}
JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isMagnusEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_magnus_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setMagnusCoefficient(JNIEnv*, jclass, jlong world, jfloat v) {
    rime_world_set_magnus_coefficient(W(world), v);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getMagnusCoefficient(JNIEnv*, jclass, jlong world) {
    return rime_world_get_magnus_coefficient(W(world));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setAtmosphereEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_atmosphere_enabled(W(world), enabled ? 1u : 0u);
}
JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isAtmosphereEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_atmosphere_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setFluidViscosity(JNIEnv*, jclass, jlong world, jfloat v) {
    rime_world_set_fluid_viscosity(W(world), v);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getFluidViscosity(JNIEnv*, jclass, jlong world) {
    return rime_world_get_fluid_viscosity(W(world));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setFluidFlow(JNIEnv*, jclass, jlong world, jfloat x, jfloat y, jfloat z) {
    rime_world_set_fluid_flow(W(world), x, y, z);
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getFluidFlow(JNIEnv* env, jclass, jlong world, jfloatArray out) {
    float v[3]; rime_world_get_fluid_flow(W(world), v); put_floats(env, out, v, 3);
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setAddedMassEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_added_mass_enabled(W(world), enabled ? 1u : 0u);
}
JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isAddedMassEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_added_mass_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setFrameOmega(JNIEnv*, jclass, jlong world, jfloat x, jfloat y, jfloat z) {
    rime_world_set_frame_omega(W(world), x, y, z);
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getFrameOmega(JNIEnv* env, jclass, jlong world, jfloatArray out) {
    float v[3]; rime_world_get_frame_omega(W(world), v); put_floats(env, out, v, 3);
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setFrameOrigin(JNIEnv*, jclass, jlong world, jfloat x, jfloat y, jfloat z) {
    rime_world_set_frame_origin(W(world), x, y, z);
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getFrameOrigin(JNIEnv* env, jclass, jlong world, jfloatArray out) {
    float v[3]; rime_world_get_frame_origin(W(world), v); put_floats(env, out, v, 3);
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setFixedSubsteps(JNIEnv*, jclass, jlong world, jint n) {
    rime_world_set_fixed_substeps(W(world), static_cast<uint32_t>(n));
}
JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_getFixedSubsteps(JNIEnv*, jclass, jlong world) {
    return static_cast<jint>(rime_world_get_fixed_substeps(W(world)));
}
JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_setMaterial(JNIEnv*, jclass, jlong world, jint id, jint preset) {
    return rime_body_set_material(W(world), static_cast<uint32_t>(id), static_cast<uint32_t>(preset)) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_getMaterial(JNIEnv*, jclass, jlong world, jint id) {
    return static_cast<jint>(rime_body_get_material(W(world), static_cast<uint32_t>(id)));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setRestitutionThreshold(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_restitution_threshold(W(world), static_cast<uint32_t>(id), v);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getRestitutionThreshold(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_restitution_threshold(W(world), static_cast<uint32_t>(id));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setRestitutionDecay(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_restitution_decay(W(world), static_cast<uint32_t>(id), v);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getRestitutionDecay(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_restitution_decay(W(world), static_cast<uint32_t>(id));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setStribeckVelocity(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_stribeck_velocity(W(world), static_cast<uint32_t>(id), v);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getStribeckVelocity(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_stribeck_velocity(W(world), static_cast<uint32_t>(id));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setMagnusFactor(JNIEnv*, jclass, jlong world, jint id, jfloat v) {
    rime_body_set_magnus_factor(W(world), static_cast<uint32_t>(id), v);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getMagnusFactor(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_magnus_factor(W(world), static_cast<uint32_t>(id));
}
JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addSpringJoint(JNIEnv*, jclass, jlong world,
    jint a, jint b, jfloat lax, jfloat lay, jfloat laz, jfloat lbx, jfloat lby, jfloat lbz,
    jfloat length, jfloat stiffness, jfloat damping, jfloat hardening, jfloat breakDistance) {
    return static_cast<jint>(rime_world_add_spring_joint(W(world),
        static_cast<uint32_t>(a), static_cast<uint32_t>(b),
        lax, lay, laz, lbx, lby, lbz, length, stiffness, damping, hardening, breakDistance));
}
JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_removeSpringJoint(JNIEnv*, jclass, jlong world, jint handle) {
    return rime_world_remove_spring_joint(W(world), static_cast<uint32_t>(handle)) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_springCount(JNIEnv*, jclass, jlong world) {
    return static_cast<jint>(rime_world_spring_count(W(world)));
}
JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_getSpringInfo(JNIEnv* env, jclass, jlong world,
    jint index, jintArray ids, jfloatArray data) {
    RimeSpringInfo info;
    if (!rime_world_get_spring_info(W(world), static_cast<uint32_t>(index), &info)) return JNI_FALSE;
    if (ids && env->GetArrayLength(ids) >= 2) {
        jint v[2] = {static_cast<jint>(info.body_a), static_cast<jint>(info.body_b)};
        env->SetIntArrayRegion(ids, 0, 2, v);
    }
    if (data && env->GetArrayLength(data) >= 3) {
        jfloat v[3] = {info.length, info.distance, info.force};
        env->SetFloatArrayRegion(data, 0, 3, v);
    }
    return JNI_TRUE;
}

/* 0.8.0: motion optimization, 5 physical laws and thermal state */
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setMotionOptimizationEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_motion_optimization_enabled(W(world), enabled ? 1u : 0u);
}
JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isMotionOptimizationEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_motion_optimization_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setMaxSpeed(JNIEnv*, jclass, jlong world, jfloat speed) {
    rime_world_set_max_speed(W(world), speed);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getMaxSpeed(JNIEnv*, jclass, jlong world) {
    return rime_world_get_max_speed(W(world));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setGyroscopicEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_gyroscopic_enabled(W(world), enabled ? 1u : 0u);
}
JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isGyroscopicEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_gyroscopic_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setBernoulliEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_bernoulli_enabled(W(world), enabled ? 1u : 0u);
}
JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isBernoulliEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_bernoulli_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setFlowGradient(JNIEnv*, jclass, jlong world, jfloat x, jfloat y, jfloat z) {
    rime_world_set_flow_gradient(W(world), x, y, z);
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_getFlowGradient(JNIEnv* env, jclass, jlong world, jfloatArray out) {
    float v[3]; rime_world_get_flow_gradient(W(world), v); put_floats(env, out, v, 3);
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setGasTemperature(JNIEnv*, jclass, jlong world, jfloat kelvin) {
    rime_world_set_gas_temperature(W(world), kelvin);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getGasTemperature(JNIEnv*, jclass, jlong world) {
    return rime_world_get_gas_temperature(W(world));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setThermalEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_thermal_enabled(W(world), enabled ? 1u : 0u);
}
JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isThermalEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_thermal_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setAmbientTemperature(JNIEnv*, jclass, jlong world, jfloat kelvin) {
    rime_world_set_ambient_temperature(W(world), kelvin);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getAmbientTemperature(JNIEnv*, jclass, jlong world) {
    return rime_world_get_ambient_temperature(W(world));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setRadiationEnabled(JNIEnv*, jclass, jlong world, jboolean enabled) {
    rime_world_set_radiation_enabled(W(world), enabled ? 1u : 0u);
}
JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_isRadiationEnabled(JNIEnv*, jclass, jlong world) {
    return rime_world_get_radiation_enabled(W(world)) ? JNI_TRUE : JNI_FALSE;
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setTemperature(JNIEnv*, jclass, jlong world, jint id, jfloat kelvin) {
    rime_body_set_temperature(W(world), static_cast<uint32_t>(id), kelvin);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getTemperature(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_temperature(W(world), static_cast<uint32_t>(id));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setHeatCapacity(JNIEnv*, jclass, jlong world, jint id, jfloat capacity) {
    rime_body_set_heat_capacity(W(world), static_cast<uint32_t>(id), capacity);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getHeatCapacity(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_heat_capacity(W(world), static_cast<uint32_t>(id));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setHeatTransfer(JNIEnv*, jclass, jlong world, jint id, jfloat coeff) {
    rime_body_set_heat_transfer(W(world), static_cast<uint32_t>(id), coeff);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getHeatTransfer(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_heat_transfer(W(world), static_cast<uint32_t>(id));
}
JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setEmissivity(JNIEnv*, jclass, jlong world, jint id, jfloat eps) {
    rime_body_set_emissivity(W(world), static_cast<uint32_t>(id), eps);
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getEmissivity(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_get_emissivity(W(world), static_cast<uint32_t>(id));
}
JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getKineticEnergy(JNIEnv*, jclass, jlong world, jint id) {
    return rime_body_kinetic_energy(W(world), static_cast<uint32_t>(id));
}

}

// ============ 0.9.0 新增 ============

extern "C" {

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_abiVersion(JNIEnv*, jclass) {
    return static_cast<jint>(rime_abi_version());
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addCapsule(JNIEnv*, jclass, jlong world,
        jfloat radius, jfloat halfHeight, jfloat density, jfloat x, jfloat y, jfloat z,
        jfloat qw, jfloat qx, jfloat qy, jfloat qz, jint kind) {
    return static_cast<jint>(rime_world_add_capsule(W(world), radius, halfHeight, density, x, y, z,
                                                    qw, qx, qy, qz, static_cast<uint32_t>(kind)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addFixedJoint(JNIEnv*, jclass, jlong world,
        jint a, jint b, jfloat lax, jfloat lay, jfloat laz, jfloat lbx, jfloat lby, jfloat lbz) {
    return static_cast<jint>(rime_world_add_fixed_joint(W(world), static_cast<uint32_t>(a),
                                                        static_cast<uint32_t>(b), lax, lay, laz, lbx, lby, lbz));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addBallSocketJoint(JNIEnv*, jclass, jlong world,
        jint a, jint b, jfloat lax, jfloat lay, jfloat laz, jfloat lbx, jfloat lby, jfloat lbz) {
    return static_cast<jint>(rime_world_add_ball_socket_joint(W(world), static_cast<uint32_t>(a),
                                                              static_cast<uint32_t>(b), lax, lay, laz, lbx, lby, lbz));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_removeRigidJoint(JNIEnv*, jclass, jlong world, jint handle) {
    return rime_world_remove_rigid_joint(W(world), static_cast<uint32_t>(handle)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_rigidJointCount(JNIEnv*, jclass, jlong world) {
    return static_cast<jint>(rime_world_rigid_joint_count(W(world)));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_rigidJointInfo(JNIEnv* env, jclass, jlong world,
        jint index, jfloatArray out5) {
    RimeRigidJointInfo info;
    if (!rime_world_rigid_joint_info(W(world), static_cast<uint32_t>(index), &info)) return JNI_FALSE;
    float vals[5] = {static_cast<float>(info.body_a), static_cast<float>(info.body_b),
                     static_cast<float>(info.kind), info.position_error, info.rotation_error};
    env->SetFloatArrayRegion(out5, 0, 5, vals);
    return JNI_TRUE;
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_raycastAll(JNIEnv* env, jclass, jlong world,
        jfloat ox, jfloat oy, jfloat oz, jfloat dx, jfloat dy, jfloat dz, jfloat maxT,
        jfloatArray outHits, jint cap) {
    if (cap <= 0) return 0;
    std::vector<RimeRayHit> hits(cap);
    uint32_t n = rime_world_raycast_all(W(world), ox, oy, oz, dx, dy, dz, maxT, hits.data(), static_cast<uint32_t>(cap));
    for (uint32_t k = 0; k < n; ++k) {
        float vals[8] = {static_cast<float>(hits[k].handle), hits[k].t,
                         hits[k].px, hits[k].py, hits[k].pz, hits[k].nx, hits[k].ny, hits[k].nz};
        env->SetFloatArrayRegion(outHits, static_cast<jsize>(k) * 8, 8, vals);
    }
    return static_cast<jint>(n);
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_overlapSphere(JNIEnv* env, jclass, jlong world,
        jfloat x, jfloat y, jfloat z, jfloat radius, jintArray out, jint cap) {
    if (cap <= 0) return 0;
    std::vector<uint32_t> ids(cap);
    uint32_t n = rime_world_overlap_sphere(W(world), x, y, z, radius, ids.data(), static_cast<uint32_t>(cap));
    env->SetIntArrayRegion(out, 0, static_cast<jsize>(n), reinterpret_cast<const jint*>(ids.data()));
    return static_cast<jint>(n);
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_overlapAabb(JNIEnv* env, jclass, jlong world,
        jfloat minx, jfloat miny, jfloat minz, jfloat maxx, jfloat maxy, jfloat maxz, jintArray out, jint cap) {
    if (cap <= 0) return 0;
    std::vector<uint32_t> ids(cap);
    uint32_t n = rime_world_overlap_aabb(W(world), minx, miny, minz, maxx, maxy, maxz, ids.data(), static_cast<uint32_t>(cap));
    env->SetIntArrayRegion(out, 0, static_cast<jsize>(n), reinterpret_cast<const jint*>(ids.data()));
    return static_cast<jint>(n);
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_eventInfoCount(JNIEnv*, jclass, jlong world) {
    return static_cast<jint>(rime_world_event_info_count(W(world)));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_eventInfo(JNIEnv* env, jclass, jlong world,
        jint index, jfloatArray out10) {
    RimeEventInfo e;
    if (!rime_world_event_info(W(world), static_cast<uint32_t>(index), &e)) return JNI_FALSE;
    float vals[10] = {static_cast<float>(e.kind), static_cast<float>(e.body_a), static_cast<float>(e.body_b),
                      e.nx, e.ny, e.nz, e.px, e.py, e.pz, e.normal_impulse};
    env->SetFloatArrayRegion(out10, 0, 10, vals);
    return JNI_TRUE;
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_snapshotSize(JNIEnv*, jclass, jlong world) {
    return static_cast<jint>(rime_world_snapshot_size(W(world)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_snapshot(JNIEnv* env, jclass, jlong world, jbyteArray buf) {
    jsize cap = env->GetArrayLength(buf);
    std::vector<uint8_t> data(cap);
    uint32_t written = rime_world_snapshot(W(world), data.data(), static_cast<uint32_t>(cap));
    if (written > 0) {
        env->SetByteArrayRegion(buf, 0, static_cast<jsize>(written), reinterpret_cast<const jbyte*>(data.data()));
    }
    return static_cast<jint>(written);
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_restore(JNIEnv* env, jclass, jlong world,
        jbyteArray buf, jint len) {
    if (len <= 0) return JNI_FALSE;
    jbyte* data = env->GetByteArrayElements(buf, nullptr);
    bool ok = rime_world_restore(W(world), reinterpret_cast<const uint8_t*>(data), static_cast<uint32_t>(len)) != 0;
    env->ReleaseByteArrayElements(buf, data, JNI_ABORT);
    return ok ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setFieldCutoff(JNIEnv*, jclass, jlong world, jfloat cutoff) {
    rime_world_set_field_cutoff(W(world), cutoff);
}

JNIEXPORT jfloat JNICALL Java_com_rime_physics_RimeNative_getFieldCutoff(JNIEnv*, jclass, jlong world) {
    return rime_world_get_field_cutoff(W(world));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_lastStepDtClamped(JNIEnv*, jclass, jlong world) {
    return rime_world_last_step_dt_clamped(W(world)) ? JNI_TRUE : JNI_FALSE;
}


// ============ 1.0.0 新增：完整形状族 / 铰链滑动关节 / 并行 / 调试 / 原点重定位 ============

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addCylinder(JNIEnv*, jclass, jlong world,
        jfloat radius, jfloat halfHeight, jfloat density, jfloat x, jfloat y, jfloat z,
        jfloat qw, jfloat qx, jfloat qy, jfloat qz, jint kind) {
    return static_cast<jint>(rime_world_add_cylinder(W(world), radius, halfHeight, density,
        x, y, z, qw, qx, qy, qz, static_cast<uint32_t>(kind)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addHullAsset(JNIEnv* env, jclass, jlong world,
        jfloatArray pointsXyz, jint count) {
    if (!pointsXyz || count <= 0) return 0;
    jint len = env->GetArrayLength(pointsXyz);
    if (count > len / 3) count = len / 3;
    if (count <= 0) return 0;
    std::vector<float> pts(static_cast<size_t>(count) * 3);
    env->GetFloatArrayRegion(pointsXyz, 0, count * 3, pts.data());
    return static_cast<jint>(rime_world_add_hull_asset(W(world), pts.data(), static_cast<uint32_t>(count)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addHull(JNIEnv*, jclass, jlong world,
        jint hullId, jfloat density, jfloat x, jfloat y, jfloat z,
        jfloat qw, jfloat qx, jfloat qy, jfloat qz, jint kind) {
    return static_cast<jint>(rime_world_add_hull(W(world), static_cast<uint32_t>(hullId), density,
        x, y, z, qw, qx, qy, qz, static_cast<uint32_t>(kind)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addMeshAsset(JNIEnv* env, jclass, jlong world,
        jfloatArray verticesXyz, jint vertexCount, jintArray indices, jint indexCount) {
    if (!verticesXyz || !indices || vertexCount <= 0 || indexCount <= 0) return 0;
    jint vlen = env->GetArrayLength(verticesXyz);
    jint ilen = env->GetArrayLength(indices);
    if (vertexCount > vlen / 3) vertexCount = vlen / 3;
    if (indexCount > ilen) indexCount = ilen;
    if (vertexCount <= 0 || indexCount <= 0) return 0;
    std::vector<float> verts(static_cast<size_t>(vertexCount) * 3);
    std::vector<jint> idx(static_cast<size_t>(indexCount));
    env->GetFloatArrayRegion(verticesXyz, 0, vertexCount * 3, verts.data());
    env->GetIntArrayRegion(indices, 0, indexCount, idx.data());
    std::vector<uint32_t> uidx(static_cast<size_t>(indexCount));
    for (jint i = 0; i < indexCount; ++i) uidx[static_cast<size_t>(i)] = idx[static_cast<size_t>(i)] < 0 ? 0u : static_cast<uint32_t>(idx[static_cast<size_t>(i)]);
    return static_cast<jint>(rime_world_add_mesh_asset(W(world), verts.data(),
        static_cast<uint32_t>(vertexCount), uidx.data(), static_cast<uint32_t>(indexCount)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addMesh(JNIEnv*, jclass, jlong world,
        jint meshId, jfloat x, jfloat y, jfloat z,
        jfloat qw, jfloat qx, jfloat qy, jfloat qz, jint kind) {
    return static_cast<jint>(rime_world_add_mesh(W(world), static_cast<uint32_t>(meshId),
        x, y, z, qw, qx, qy, qz, static_cast<uint32_t>(kind)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addCompoundAsset(JNIEnv* env, jclass, jlong world,
        jfloatArray parts, jint count) {
    if (!parts || count <= 0) return 0;
    jint len = env->GetArrayLength(parts);
    if (count > len / 11) count = len / 11;
    if (count <= 0) return 0;
    std::vector<float> data(static_cast<size_t>(count) * 11);
    env->GetFloatArrayRegion(parts, 0, count * 11, data.data());
    return static_cast<jint>(rime_world_add_compound_asset(W(world), data.data(), static_cast<uint32_t>(count)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addCompound(JNIEnv*, jclass, jlong world,
        jint compId, jfloat halfx, jfloat halfy, jfloat halfz, jfloat density,
        jfloat x, jfloat y, jfloat z, jfloat qw, jfloat qx, jfloat qy, jfloat qz, jint kind) {
    return static_cast<jint>(rime_world_add_compound(W(world), static_cast<uint32_t>(compId),
        halfx, halfy, halfz, density, x, y, z, qw, qx, qy, qz, static_cast<uint32_t>(kind)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addHingeJoint(JNIEnv*, jclass, jlong world,
        jint a, jint b, jfloat lax, jfloat lay, jfloat laz,
        jfloat lbx, jfloat lby, jfloat lbz, jfloat ax, jfloat ay, jfloat az) {
    return static_cast<jint>(rime_world_add_hinge_joint(W(world),
        static_cast<uint32_t>(a), static_cast<uint32_t>(b),
        lax, lay, laz, lbx, lby, lbz, ax, ay, az));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_configureHinge(JNIEnv*, jclass, jlong world,
        jint handle, jboolean limitEnabled, jfloat minAngle, jfloat maxAngle,
        jboolean motorEnabled, jfloat motorSpeed, jfloat motorMaxTorque) {
    return rime_world_configure_hinge(W(world), static_cast<uint32_t>(handle),
        limitEnabled ? 1u : 0u, minAngle, maxAngle,
        motorEnabled ? 1u : 0u, motorSpeed, motorMaxTorque) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_removeHingeJoint(JNIEnv*, jclass, jlong world, jint handle) {
    return rime_world_remove_hinge_joint(W(world), static_cast<uint32_t>(handle)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_hingeJointCount(JNIEnv*, jclass, jlong world) {
    return static_cast<jint>(rime_world_hinge_joint_count(W(world)));
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_addSliderJoint(JNIEnv*, jclass, jlong world,
        jint a, jint b, jfloat lax, jfloat lay, jfloat laz,
        jfloat lbx, jfloat lby, jfloat lbz, jfloat ax, jfloat ay, jfloat az) {
    return static_cast<jint>(rime_world_add_slider_joint(W(world),
        static_cast<uint32_t>(a), static_cast<uint32_t>(b),
        lax, lay, laz, lbx, lby, lbz, ax, ay, az));
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_configureSlider(JNIEnv*, jclass, jlong world,
        jint handle, jboolean limitEnabled, jfloat minPos, jfloat maxPos,
        jboolean motorEnabled, jfloat motorSpeed, jfloat motorMaxForce) {
    return rime_world_configure_slider(W(world), static_cast<uint32_t>(handle),
        limitEnabled ? 1u : 0u, minPos, maxPos,
        motorEnabled ? 1u : 0u, motorSpeed, motorMaxForce) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jboolean JNICALL Java_com_rime_physics_RimeNative_removeSliderJoint(JNIEnv*, jclass, jlong world, jint handle) {
    return rime_world_remove_slider_joint(W(world), static_cast<uint32_t>(handle)) ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_sliderJointCount(JNIEnv*, jclass, jlong world) {
    return static_cast<jint>(rime_world_slider_joint_count(W(world)));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_setParallel(JNIEnv*, jclass, jlong world,
        jboolean enabled, jint threads) {
    rime_world_set_parallel(W(world), enabled ? 1u : 0u,
        threads < 0 ? 0u : static_cast<uint32_t>(threads));
}

JNIEXPORT void JNICALL Java_com_rime_physics_RimeNative_rebase(JNIEnv*, jclass, jlong world, jfloat x, jfloat y, jfloat z) {
    rime_world_rebase(W(world), x, y, z);
}

JNIEXPORT jint JNICALL Java_com_rime_physics_RimeNative_debugLines(JNIEnv* env, jclass, jlong world,
        jfloatArray out, jint capFloats) {
    if (!out || capFloats <= 0) return 0;
    jint len = env->GetArrayLength(out);
    if (capFloats > len) capFloats = len;
    if (capFloats <= 0) return 0;
    std::vector<float> tmp(static_cast<size_t>(capFloats));
    uint32_t n = rime_world_debug_lines(W(world), tmp.data(), static_cast<uint32_t>(capFloats));
    jint cnt = static_cast<jint>(n > static_cast<uint32_t>(capFloats) ? static_cast<uint32_t>(capFloats) : n);
    if (cnt > 0) env->SetFloatArrayRegion(out, 0, cnt, tmp.data());
    return cnt;
}

} /* extern "C" */
