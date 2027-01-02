#ifndef RIME_HPP
#define RIME_HPP

#include "rime.h"
#include <vector>

namespace rime {

struct Vec3 {
    float x;
    float y;
    float z;
};

struct Quat {
    float w;
    float x;
    float y;
    float z;
};

class World {
public:
    World() : w_(rime_world_create()) {}
    explicit World(const Vec3& gravity) : w_(rime_world_create()) { set_gravity(gravity); }
    ~World() { if (w_) rime_world_destroy(w_); }
    World(const World&) = delete;
    World& operator=(const World&) = delete;
    World(World&& other) noexcept : w_(other.w_) { other.w_ = nullptr; }
    World& operator=(World&& other) noexcept {
        if (this != &other) {
            if (w_) rime_world_destroy(w_);
            w_ = other.w_;
            other.w_ = nullptr;
        }
        return *this;
    }

    RimeWorld* raw() const { return w_; }
    void set_gravity(const Vec3& g) { rime_world_set_gravity(w_, g.x, g.y, g.z); }
    Vec3 gravity() const {
        float g[3];
        rime_world_get_gravity(w_, g);
        return {g[0], g[1], g[2]};
    }
    void set_solver(uint32_t velocity_iterations, uint32_t position_iterations) {
        rime_world_set_solver(w_, velocity_iterations, position_iterations);
    }
    void set_sleep_enabled(bool enabled) { rime_world_set_sleep_enabled(w_, enabled ? 1u : 0u); }
    bool sleep_enabled() const { return rime_world_get_sleep_enabled(w_) != 0; }
    void set_warm_start_enabled(bool enabled) { rime_world_set_warm_start_enabled(w_, enabled ? 1u : 0u); }
    bool warm_start_enabled() const { return rime_world_get_warm_start_enabled(w_) != 0; }
    void set_newtonian_gravity_enabled(bool enabled) { rime_world_set_newtonian_gravity_enabled(w_, enabled ? 1u : 0u); }
    bool newtonian_gravity_enabled() const { return rime_world_get_newtonian_gravity_enabled(w_) != 0; }
    void set_electromagnetic_enabled(bool enabled) { rime_world_set_electromagnetic_enabled(w_, enabled ? 1u : 0u); }
    bool electromagnetic_enabled() const { return rime_world_get_electromagnetic_enabled(w_) != 0; }
    void set_magnetic_field(const Vec3& field) { rime_world_set_magnetic_field(w_, field.x, field.y, field.z); }
    Vec3 magnetic_field() const {
        float f[3];
        rime_world_get_magnetic_field(w_, f);
        return {f[0], f[1], f[2]};
    }
    void set_fluid(float density, float level) { rime_world_set_fluid(w_, density, level); }
    float fluid_density() const { return rime_world_get_fluid_density(w_); }
    float fluid_level() const { return rime_world_get_fluid_level(w_); }
    void set_air_density(float density) { rime_world_set_air_density(w_, density); }
    float air_density() const { return rime_world_get_air_density(w_); }
    void step(float dt) { rime_world_step(w_, dt); }

    uint32_t add_sphere(float radius, float density, const Vec3& pos, RimeBodyKind kind = RIME_DYNAMIC) {
        return rime_world_add_sphere(w_, radius, density, pos.x, pos.y, pos.z, static_cast<uint32_t>(kind));
    }
    uint32_t add_box(const Vec3& half, float density, const Vec3& pos, const float q[4], RimeBodyKind kind = RIME_DYNAMIC) {
        return rime_world_add_box(w_, half.x, half.y, half.z, density, pos.x, pos.y, pos.z, q[0], q[1], q[2], q[3], static_cast<uint32_t>(kind));
    }
    uint32_t add_box(const Vec3& half, float density, const Vec3& pos, RimeBodyKind kind = RIME_DYNAMIC) {
        return rime_world_add_box(w_, half.x, half.y, half.z, density, pos.x, pos.y, pos.z, 1.0f, 0.0f, 0.0f, 0.0f, static_cast<uint32_t>(kind));
    }
    bool remove_body(uint32_t id) { return rime_world_remove_body(w_, id) != 0; }

    bool exists(uint32_t id) const { return rime_body_exists(w_, id) != 0; }
    uint32_t body_count() const { return rime_world_body_count(w_); }
    size_t memory_usage() const { return rime_world_memory_usage(w_); }

    void set_position(uint32_t id, const Vec3& p) { rime_body_set_position(w_, id, p.x, p.y, p.z); }
    Vec3 position(uint32_t id) const {
        float v[3];
        rime_body_get_position(w_, id, v);
        return {v[0], v[1], v[2]};
    }
    void set_rotation(uint32_t id, float w, float x, float y, float z) { rime_body_set_rotation(w_, id, w, x, y, z); }
    void rotation(uint32_t id, float out4[4]) const { rime_body_get_rotation(w_, id, out4); }
    void set_velocity(uint32_t id, const Vec3& v) { rime_body_set_velocity(w_, id, v.x, v.y, v.z); }
    Vec3 velocity(uint32_t id) const {
        float v[3];
        rime_body_get_velocity(w_, id, v);
        return {v[0], v[1], v[2]};
    }
    void set_angular_velocity(uint32_t id, const Vec3& w) { rime_body_set_angular_velocity(w_, id, w.x, w.y, w.z); }
    Vec3 angular_velocity(uint32_t id) const {
        float v[3];
        rime_body_get_angular_velocity(w_, id, v);
        return {v[0], v[1], v[2]};
    }

    void set_friction(uint32_t id, float v) { rime_body_set_friction(w_, id, v); }
    float friction(uint32_t id) const { return rime_body_get_friction(w_, id); }
    void set_restitution(uint32_t id, float v) { rime_body_set_restitution(w_, id, v); }
    float restitution(uint32_t id) const { return rime_body_get_restitution(w_, id); }
    void set_linear_damping(uint32_t id, float v) { rime_body_set_linear_damping(w_, id, v); }
    void set_angular_damping(uint32_t id, float v) { rime_body_set_angular_damping(w_, id, v); }
    void set_gravity_scale(uint32_t id, float v) { rime_body_set_gravity_scale(w_, id, v); }
    void set_charge(uint32_t id, float v) { rime_body_set_charge(w_, id, v); }
    float charge(uint32_t id) const { return rime_body_get_charge(w_, id); }
    void set_drag(uint32_t id, float coefficient, float area) { rime_body_set_drag(w_, id, coefficient, area); }
    float drag_coefficient(uint32_t id) const { return rime_body_get_drag_coefficient(w_, id); }
    float drag_area(uint32_t id) const { return rime_body_get_drag_area(w_, id); }
    void set_static_friction(uint32_t id, float v) { rime_body_set_static_friction(w_, id, v); }
    float static_friction(uint32_t id) const { return rime_body_get_static_friction(w_, id); }
    void set_rolling_friction(uint32_t id, float v) { rime_body_set_rolling_friction(w_, id, v); }
    float rolling_friction(uint32_t id) const { return rime_body_get_rolling_friction(w_, id); }
    void set_ccd_enabled(uint32_t id, bool enabled) { rime_body_set_ccd_enabled(w_, id, enabled ? 1u : 0u); }
    bool ccd_enabled(uint32_t id) const { return rime_body_get_ccd_enabled(w_, id) != 0; }

    /* 0.6.0: sensors, filters, AABB query, raycast and point query */
    void set_sensor(uint32_t id, bool sensor) { rime_body_set_sensor(w_, id, sensor ? 1u : 0u); }
    bool is_sensor(uint32_t id) const { return rime_body_is_sensor(w_, id) != 0; }
    void set_filter(uint32_t id, uint32_t group, uint32_t mask) { rime_body_set_filter(w_, id, group, mask); }
    uint32_t filter_group(uint32_t id) const { return rime_body_get_filter_group(w_, id); }
    uint32_t filter_mask(uint32_t id) const { return rime_body_get_filter_mask(w_, id); }
    void aabb(uint32_t id, float out6[6]) const { rime_body_get_aabb(w_, id, out6); }
    bool raycast(const Vec3& origin, const Vec3& dir, float max_t, RimeRayHit& out) const {
        return rime_world_raycast(w_, origin.x, origin.y, origin.z, dir.x, dir.y, dir.z, max_t, &out) != 0;
    }
    bool point_query(const Vec3& point, RimePointHit& out) const {
        return rime_world_point_query(w_, point.x, point.y, point.z, &out) != 0;
    }

    /* 0.7.0: realistic physics fields, materials, spring joints */
    void set_wind(const Vec3& v) { rime_world_set_wind(w_, v.x, v.y, v.z); }
    Vec3 wind() const { float v[3]; rime_world_get_wind(w_, v); return {v[0], v[1], v[2]}; }
    void set_air_viscosity(float v) { rime_world_set_air_viscosity(w_, v); }
    float air_viscosity() const { return rime_world_get_air_viscosity(w_); }
    void set_magnus_enabled(bool e) { rime_world_set_magnus_enabled(w_, e ? 1u : 0u); }
    bool magnus_enabled() const { return rime_world_get_magnus_enabled(w_) != 0; }
    void set_magnus_coefficient(float v) { rime_world_set_magnus_coefficient(w_, v); }
    float magnus_coefficient() const { return rime_world_get_magnus_coefficient(w_); }
    void set_atmosphere_enabled(bool e) { rime_world_set_atmosphere_enabled(w_, e ? 1u : 0u); }
    bool atmosphere_enabled() const { return rime_world_get_atmosphere_enabled(w_) != 0; }
    void set_fluid_viscosity(float v) { rime_world_set_fluid_viscosity(w_, v); }
    float fluid_viscosity() const { return rime_world_get_fluid_viscosity(w_); }
    void set_fluid_flow(const Vec3& v) { rime_world_set_fluid_flow(w_, v.x, v.y, v.z); }
    Vec3 fluid_flow() const { float v[3]; rime_world_get_fluid_flow(w_, v); return {v[0], v[1], v[2]}; }
    void set_added_mass_enabled(bool e) { rime_world_set_added_mass_enabled(w_, e ? 1u : 0u); }
    bool added_mass_enabled() const { return rime_world_get_added_mass_enabled(w_) != 0; }
    void set_frame_omega(const Vec3& v) { rime_world_set_frame_omega(w_, v.x, v.y, v.z); }
    Vec3 frame_omega() const { float v[3]; rime_world_get_frame_omega(w_, v); return {v[0], v[1], v[2]}; }
    void set_frame_origin(const Vec3& v) { rime_world_set_frame_origin(w_, v.x, v.y, v.z); }
    Vec3 frame_origin() const { float v[3]; rime_world_get_frame_origin(w_, v); return {v[0], v[1], v[2]}; }
    void set_fixed_substeps(uint32_t n) { rime_world_set_fixed_substeps(w_, n); }
    uint32_t fixed_substeps() const { return rime_world_get_fixed_substeps(w_); }

    void set_motion_optimization_enabled(bool e) { rime_world_set_motion_optimization_enabled(w_, e ? 1u : 0u); }
    bool motion_optimization_enabled() const { return rime_world_get_motion_optimization_enabled(w_) != 0; }
    void set_max_speed(float v) { rime_world_set_max_speed(w_, v); }
    float max_speed() const { return rime_world_get_max_speed(w_); }
    void set_gyroscopic_enabled(bool e) { rime_world_set_gyroscopic_enabled(w_, e ? 1u : 0u); }
    bool gyroscopic_enabled() const { return rime_world_get_gyroscopic_enabled(w_) != 0; }
    void set_bernoulli_enabled(bool e) { rime_world_set_bernoulli_enabled(w_, e ? 1u : 0u); }
    bool bernoulli_enabled() const { return rime_world_get_bernoulli_enabled(w_) != 0; }
    void set_flow_gradient(const Vec3& v) { rime_world_set_flow_gradient(w_, v.x, v.y, v.z); }
    Vec3 flow_gradient() const { float v[3]; rime_world_get_flow_gradient(w_, v); return {v[0], v[1], v[2]}; }
    void set_gas_temperature(float k) { rime_world_set_gas_temperature(w_, k); }
    float gas_temperature() const { return rime_world_get_gas_temperature(w_); }
    void set_thermal_enabled(bool e) { rime_world_set_thermal_enabled(w_, e ? 1u : 0u); }
    bool thermal_enabled() const { return rime_world_get_thermal_enabled(w_) != 0; }
    void set_ambient_temperature(float k) { rime_world_set_ambient_temperature(w_, k); }
    float ambient_temperature() const { return rime_world_get_ambient_temperature(w_); }
    void set_radiation_enabled(bool e) { rime_world_set_radiation_enabled(w_, e ? 1u : 0u); }
    bool radiation_enabled() const { return rime_world_get_radiation_enabled(w_) != 0; }

    bool set_material(uint32_t id, RimeMaterial preset) { return rime_body_set_material(w_, id, static_cast<uint32_t>(preset)) != 0; }
    RimeMaterial material(uint32_t id) const { return static_cast<RimeMaterial>(rime_body_get_material(w_, id)); }
    void set_restitution_threshold(uint32_t id, float v) { rime_body_set_restitution_threshold(w_, id, v); }
    float restitution_threshold(uint32_t id) const { return rime_body_get_restitution_threshold(w_, id); }
    void set_restitution_decay(uint32_t id, float v) { rime_body_set_restitution_decay(w_, id, v); }
    float restitution_decay(uint32_t id) const { return rime_body_get_restitution_decay(w_, id); }
    void set_stribeck_velocity(uint32_t id, float v) { rime_body_set_stribeck_velocity(w_, id, v); }
    float stribeck_velocity(uint32_t id) const { return rime_body_get_stribeck_velocity(w_, id); }
    void set_magnus_factor(uint32_t id, float v) { rime_body_set_magnus_factor(w_, id, v); }
    float magnus_factor(uint32_t id) const { return rime_body_get_magnus_factor(w_, id); }

    void set_temperature(uint32_t id, float k) { rime_body_set_temperature(w_, id, k); }
    float temperature(uint32_t id) const { return rime_body_get_temperature(w_, id); }
    void set_heat_capacity(uint32_t id, float v) { rime_body_set_heat_capacity(w_, id, v); }
    float heat_capacity(uint32_t id) const { return rime_body_get_heat_capacity(w_, id); }
    void set_heat_transfer(uint32_t id, float v) { rime_body_set_heat_transfer(w_, id, v); }
    float heat_transfer(uint32_t id) const { return rime_body_get_heat_transfer(w_, id); }
    void set_emissivity(uint32_t id, float v) { rime_body_set_emissivity(w_, id, v); }
    float emissivity(uint32_t id) const { return rime_body_get_emissivity(w_, id); }
    float kinetic_energy(uint32_t id) const { return rime_body_kinetic_energy(w_, id); }

    uint32_t add_spring_joint(uint32_t a, uint32_t b, const Vec3& local_a, const Vec3& local_b,
                              float length, float stiffness, float damping,
                              float hardening = 0.0f, float break_distance = 0.0f) {
        return rime_world_add_spring_joint(w_, a, b, local_a.x, local_a.y, local_a.z,
                                           local_b.x, local_b.y, local_b.z,
                                           length, stiffness, damping, hardening, break_distance);
    }
    bool remove_spring_joint(uint32_t handle) { return rime_world_remove_spring_joint(w_, handle) != 0; }
    uint32_t spring_count() const { return rime_world_spring_count(w_); }
    std::vector<RimeSpringInfo> springs() const {
        std::vector<RimeSpringInfo> out;
        uint32_t n = rime_world_spring_count(w_);
        out.reserve(n);
        for (uint32_t i = 0; i < n; ++i) {
            RimeSpringInfo info;
            if (rime_world_get_spring_info(w_, i, &info)) out.push_back(info);
        }
        return out;
    }

    uint32_t add_distance_joint(uint32_t a, uint32_t b, const Vec3& local_a, const Vec3& local_b,
                                float length, float compliance = 0.0f, float damping = 0.0f) {
        return rime_world_add_distance_joint(w_, a, b, local_a.x, local_a.y, local_a.z,
                                             local_b.x, local_b.y, local_b.z, length, compliance, damping);
    }
    bool remove_distance_joint(uint32_t handle) { return rime_world_remove_distance_joint(w_, handle) != 0; }
    uint32_t joint_count() const { return rime_world_joint_count(w_); }
    std::vector<RimeJointInfo> joints() const {
        std::vector<RimeJointInfo> out;
        uint32_t n = rime_world_joint_count(w_);
        out.reserve(n);
        for (uint32_t i = 0; i < n; ++i) {
            RimeJointInfo info;
            if (rime_world_get_joint_info(w_, i, &info)) out.push_back(info);
        }
        return out;
    }

    void apply_impulse(uint32_t id, const Vec3& impulse, const Vec3& point) {
        rime_body_apply_impulse(w_, id, impulse.x, impulse.y, impulse.z, point.x, point.y, point.z);
    }
    void apply_force(uint32_t id, const Vec3& force, const Vec3& point) {
        rime_body_apply_force(w_, id, force.x, force.y, force.z, point.x, point.y, point.z);
    }

    void set_user_data(uint32_t id, uint64_t data) { rime_body_set_user_data(w_, id, data); }
    uint64_t user_data(uint32_t id) const { return rime_body_get_user_data(w_, id); }
    float mass(uint32_t id) const { return rime_body_get_mass(w_, id); }
    bool is_sleeping(uint32_t id) const { return rime_body_is_sleeping(w_, id) != 0; }
    void wake(uint32_t id) { rime_body_wake(w_, id); }

    std::vector<RimeContact> events() const {
        std::vector<RimeContact> out;
        uint32_t n = rime_world_event_count(w_);
        out.reserve(n);
        for (uint32_t i = 0; i < n; ++i) {
            RimeContact c;
            if (rime_world_get_event(w_, i, &c)) out.push_back(c);
        }
        return out;
    }

    std::vector<RimeContact> contacts() const {
        std::vector<RimeContact> out;
        uint32_t n = rime_world_contact_count(w_);
        out.reserve(n);
        for (uint32_t i = 0; i < n; ++i) {
            RimeContact c;
            if (rime_world_get_contact(w_, i, &c)) out.push_back(c);
        }
        return out;
    }

    // ============ 0.9.0 新增 ============

    uint32_t add_capsule(float radius, float half_height, float density, const Vec3& pos, uint32_t kind) {
        return rime_world_add_capsule(w_, radius, half_height, density, pos.x, pos.y, pos.z,
                                      1.0f, 0.0f, 0.0f, 0.0f, kind);
    }

    uint32_t add_capsule(float radius, float half_height, float density, const Vec3& pos,
                         const Quat& rot, uint32_t kind) {
        return rime_world_add_capsule(w_, radius, half_height, density, pos.x, pos.y, pos.z,
                                      rot.w, rot.x, rot.y, rot.z, kind);
    }

    uint32_t add_fixed_joint(uint32_t a, uint32_t b, const Vec3& la, const Vec3& lb) {
        return rime_world_add_fixed_joint(w_, a, b, la.x, la.y, la.z, lb.x, lb.y, lb.z);
    }

    uint32_t add_ball_socket_joint(uint32_t a, uint32_t b, const Vec3& la, const Vec3& lb) {
        return rime_world_add_ball_socket_joint(w_, a, b, la.x, la.y, la.z, lb.x, lb.y, lb.z);
    }

    uint32_t remove_rigid_joint(uint32_t handle) { return rime_world_remove_rigid_joint(w_, handle); }
    uint32_t rigid_joint_count() const { return rime_world_rigid_joint_count(w_); }

    std::vector<RimeRigidJointInfo> rigid_joints() const {
        std::vector<RimeRigidJointInfo> out;
        uint32_t n = rime_world_rigid_joint_count(w_);
        out.reserve(n);
        for (uint32_t i = 0; i < n; ++i) {
            RimeRigidJointInfo info;
            if (rime_world_rigid_joint_info(w_, i, &info)) out.push_back(info);
        }
        return out;
    }

    std::vector<RimeRayHit> raycast_all(const Vec3& origin, const Vec3& dir, float max_t) const {
        return raycast_all(origin, dir, max_t, 16);
    }

    std::vector<RimeRayHit> raycast_all(const Vec3& origin, const Vec3& dir, float max_t, uint32_t cap) const {
        std::vector<RimeRayHit> out(cap);
        uint32_t n = rime_world_raycast_all(w_, origin.x, origin.y, origin.z,
                                            dir.x, dir.y, dir.z, max_t, out.data(), cap);
        out.resize(n);
        return out;
    }

    std::vector<uint32_t> overlap_sphere(const Vec3& center, float radius, uint32_t cap = 32) const {
        std::vector<uint32_t> out(cap);
        uint32_t n = rime_world_overlap_sphere(w_, center.x, center.y, center.z, radius, out.data(), cap);
        out.resize(n);
        return out;
    }

    std::vector<uint32_t> overlap_aabb(const Vec3& lo, const Vec3& hi, uint32_t cap = 32) const {
        std::vector<uint32_t> out(cap);
        uint32_t n = rime_world_overlap_aabb(w_, lo.x, lo.y, lo.z, hi.x, hi.y, hi.z, out.data(), cap);
        out.resize(n);
        return out;
    }

    std::vector<RimeEventInfo> event_infos() const {
        std::vector<RimeEventInfo> out;
        uint32_t n = rime_world_event_info_count(w_);
        out.reserve(n);
        for (uint32_t i = 0; i < n; ++i) {
            RimeEventInfo e;
            if (rime_world_event_info(w_, i, &e)) out.push_back(e);
        }
        return out;
    }

    std::vector<uint8_t> snapshot() const {
        std::vector<uint8_t> buf(rime_world_snapshot_size(w_));
        rime_world_snapshot(w_, buf.data(), (uint32_t) buf.size());
        return buf;
    }

    bool restore(const std::vector<uint8_t>& data) {
        return rime_world_restore(w_, data.data(), (uint32_t) data.size()) != 0;
    }

    void set_field_cutoff(float cutoff) { rime_world_set_field_cutoff(w_, cutoff); }
    float field_cutoff() const { return rime_world_get_field_cutoff(w_); }
    bool last_step_dt_clamped() const { return rime_world_last_step_dt_clamped(w_) != 0; }


    // ============ 1.0.0 新增：完整形状族 / 铰链滑动关节 / 并行 / 调试 / 原点重定位 ============

    uint32_t add_cylinder(float radius, float half_height, float density, const Vec3& pos, RimeBodyKind kind) {
        return add_cylinder(radius, half_height, density, pos, {1.0f, 0.0f, 0.0f, 0.0f}, kind);
    }
    uint32_t add_cylinder(float radius, float half_height, float density, const Vec3& pos, const Quat& rot, RimeBodyKind kind) {
        return rime_world_add_cylinder(w_, radius, half_height, density, pos.x, pos.y, pos.z,
                                       rot.w, rot.x, rot.y, rot.z, static_cast<uint32_t>(kind));
    }

    uint32_t add_hull_asset(const std::vector<float>& points_xyz) {
        if (points_xyz.empty()) return 0;
        return rime_world_add_hull_asset(w_, points_xyz.data(), static_cast<uint32_t>(points_xyz.size() / 3));
    }
    uint32_t add_hull(uint32_t hull_id, float density, const Vec3& pos, RimeBodyKind kind, const Quat& rot = {1.0f, 0.0f, 0.0f, 0.0f}) {
        return rime_world_add_hull(w_, hull_id, density, pos.x, pos.y, pos.z,
                                   rot.w, rot.x, rot.y, rot.z, static_cast<uint32_t>(kind));
    }

    uint32_t add_mesh_asset(const std::vector<float>& vertices_xyz, const std::vector<uint32_t>& indices) {
        if (vertices_xyz.empty() || indices.empty()) return 0;
        return rime_world_add_mesh_asset(w_, vertices_xyz.data(), static_cast<uint32_t>(vertices_xyz.size() / 3),
                                         indices.data(), static_cast<uint32_t>(indices.size()));
    }
    uint32_t add_mesh(uint32_t mesh_id, const Vec3& pos, RimeBodyKind kind = RIME_STATIC, const Quat& rot = {1.0f, 0.0f, 0.0f, 0.0f}) {
        return rime_world_add_mesh(w_, mesh_id, pos.x, pos.y, pos.z,
                                   rot.w, rot.x, rot.y, rot.z, static_cast<uint32_t>(kind));
    }

    uint32_t add_compound_asset(const std::vector<float>& parts) {
        if (parts.empty() || parts.size() % 11 != 0) return 0;
        return rime_world_add_compound_asset(w_, parts.data(), static_cast<uint32_t>(parts.size() / 11));
    }
    uint32_t add_compound(uint32_t comp_id, const Vec3& half, float density, const Vec3& pos,
                          RimeBodyKind kind, const Quat& rot = {1.0f, 0.0f, 0.0f, 0.0f}) {
        return rime_world_add_compound(w_, comp_id, half.x, half.y, half.z, density,
                                       pos.x, pos.y, pos.z, rot.w, rot.x, rot.y, rot.z, static_cast<uint32_t>(kind));
    }

    uint32_t add_hinge_joint(uint32_t a, uint32_t b, const Vec3& la, const Vec3& lb, const Vec3& axis_a) {
        return rime_world_add_hinge_joint(w_, a, b, la.x, la.y, la.z, lb.x, lb.y, lb.z, axis_a.x, axis_a.y, axis_a.z);
    }
    bool configure_hinge(uint32_t handle, bool limit_enabled, float min_angle, float max_angle,
                         bool motor_enabled, float motor_speed, float motor_max_torque) {
        return rime_world_configure_hinge(w_, handle, limit_enabled ? 1u : 0u, min_angle, max_angle,
                                          motor_enabled ? 1u : 0u, motor_speed, motor_max_torque) != 0;
    }
    bool remove_hinge_joint(uint32_t handle) { return rime_world_remove_hinge_joint(w_, handle) != 0; }
    uint32_t hinge_joint_count() const { return rime_world_hinge_joint_count(w_); }

    uint32_t add_slider_joint(uint32_t a, uint32_t b, const Vec3& la, const Vec3& lb, const Vec3& axis_a) {
        return rime_world_add_slider_joint(w_, a, b, la.x, la.y, la.z, lb.x, lb.y, lb.z, axis_a.x, axis_a.y, axis_a.z);
    }
    bool configure_slider(uint32_t handle, bool limit_enabled, float min_pos, float max_pos,
                          bool motor_enabled, float motor_speed, float motor_max_force) {
        return rime_world_configure_slider(w_, handle, limit_enabled ? 1u : 0u, min_pos, max_pos,
                                           motor_enabled ? 1u : 0u, motor_speed, motor_max_force) != 0;
    }
    bool remove_slider_joint(uint32_t handle) { return rime_world_remove_slider_joint(w_, handle) != 0; }
    uint32_t slider_joint_count() const { return rime_world_slider_joint_count(w_); }

    void set_parallel(bool enabled, uint32_t threads = 0) { rime_world_set_parallel(w_, enabled ? 1u : 0u, threads); }
    void rebase(const Vec3& origin) { rime_world_rebase(w_, origin.x, origin.y, origin.z); }

    std::vector<float> debug_lines(uint32_t cap_floats = 4096) const {
        if (cap_floats == 0) return {};
        std::vector<float> out(cap_floats);
        uint32_t n = rime_world_debug_lines(w_, out.data(), cap_floats);
        out.resize(n);
        return out;
    }

private:
    RimeWorld* w_;
};

}

#endif
