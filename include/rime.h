#ifndef RIME_H
#define RIME_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RIME_VERSION_MAJOR 1
#define RIME_VERSION_MINOR 0
#define RIME_VERSION_PATCH 0

/* C ABI 版本：0.9.x = 9。同一 ABI 版本内导出函数保持向后兼容。 */
#define RIME_ABI_VERSION 10

typedef enum RimeBodyKind {
    RIME_DYNAMIC = 0,
    RIME_STATIC = 1,
    RIME_KINEMATIC = 2
} RimeBodyKind;

/* 0.7.0: 真实材料预设 */
typedef enum RimeMaterial {
    RIME_MATERIAL_CUSTOM = 0,
    RIME_MATERIAL_STEEL = 1,
    RIME_MATERIAL_ALUMINUM = 2,
    RIME_MATERIAL_RUBBER = 3,
    RIME_MATERIAL_WOOD = 4,
    RIME_MATERIAL_GLASS = 5,
    RIME_MATERIAL_ICE = 6,
    RIME_MATERIAL_CONCRETE = 7,
    RIME_MATERIAL_PLASTIC = 8,
    RIME_MATERIAL_LEATHER = 9,
    RIME_MATERIAL_TENNIS_BALL = 10,
    RIME_MATERIAL_BOWLING_BALL = 11,
    RIME_MATERIAL_CORK = 12
} RimeMaterial;

typedef struct RimeWorld RimeWorld;

typedef struct RimeContact {
    uint32_t body_a;
    uint32_t body_b;
    float nx;
    float ny;
    float nz;
    float px;
    float py;
    float pz;
    float penetration;
    float normal_impulse;
    float tangent_impulse;
} RimeContact;

typedef struct RimeJointInfo {
    uint32_t body_a;
    uint32_t body_b;
    float length;
    float distance;
} RimeJointInfo;

/* 0.6.0: raycast, point query, sensor bodies and collision filters */
typedef struct RimeRayHit {
    uint32_t handle;
    float t;
    float px;
    float py;
    float pz;
    float nx;
    float ny;
    float nz;
} RimeRayHit;

typedef struct RimePointHit {
    uint32_t handle;
    float distance;
    float px;
    float py;
    float pz;
    float nx;
    float ny;
    float nz;
} RimePointHit;

const char* rime_version(void);

RimeWorld* rime_world_create(void);
void rime_world_destroy(RimeWorld* world);
void rime_world_set_gravity(RimeWorld* world, float x, float y, float z);
void rime_world_get_gravity(RimeWorld* world, float* out3);
void rime_world_set_solver(RimeWorld* world, uint32_t velocity_iterations, uint32_t position_iterations);
void rime_world_set_sleep_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_sleep_enabled(RimeWorld* world);
void rime_world_set_warm_start_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_warm_start_enabled(RimeWorld* world);

/* 0.5.0: classical field forces, drag and buoyancy */
void rime_world_set_newtonian_gravity_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_newtonian_gravity_enabled(RimeWorld* world);
void rime_world_set_electromagnetic_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_electromagnetic_enabled(RimeWorld* world);
void rime_world_set_magnetic_field(RimeWorld* world, float x, float y, float z);
void rime_world_get_magnetic_field(RimeWorld* world, float* out3);
void rime_world_set_fluid(RimeWorld* world, float density, float level);
float rime_world_get_fluid_density(RimeWorld* world);
float rime_world_get_fluid_level(RimeWorld* world);
void rime_world_set_air_density(RimeWorld* world, float density);
float rime_world_get_air_density(RimeWorld* world);
void rime_world_step(RimeWorld* world, float dt);

uint32_t rime_world_add_sphere(RimeWorld* world, float radius, float density, float px, float py, float pz, uint32_t kind);
uint32_t rime_world_add_box(RimeWorld* world, float hx, float hy, float hz, float density, float px, float py, float pz, float qw, float qx, float qy, float qz, uint32_t kind);
uint32_t rime_world_remove_body(RimeWorld* world, uint32_t id);

uint32_t rime_body_exists(RimeWorld* world, uint32_t id);
uint32_t rime_world_body_count(RimeWorld* world);
size_t rime_world_memory_usage(RimeWorld* world);

uint32_t rime_world_event_count(RimeWorld* world);
uint32_t rime_world_get_event(RimeWorld* world, uint32_t index, RimeContact* out);
uint32_t rime_world_contact_count(RimeWorld* world);
uint32_t rime_world_get_contact(RimeWorld* world, uint32_t index, RimeContact* out);

void rime_body_set_position(RimeWorld* world, uint32_t id, float x, float y, float z);
void rime_body_get_position(RimeWorld* world, uint32_t id, float* out3);
void rime_body_set_rotation(RimeWorld* world, uint32_t id, float qw, float qx, float qy, float qz);
void rime_body_get_rotation(RimeWorld* world, uint32_t id, float* out4);
void rime_body_set_velocity(RimeWorld* world, uint32_t id, float vx, float vy, float vz);
void rime_body_get_velocity(RimeWorld* world, uint32_t id, float* out3);
void rime_body_set_angular_velocity(RimeWorld* world, uint32_t id, float wx, float wy, float wz);
void rime_body_get_angular_velocity(RimeWorld* world, uint32_t id, float* out3);

void rime_body_set_friction(RimeWorld* world, uint32_t id, float friction);
float rime_body_get_friction(RimeWorld* world, uint32_t id);
void rime_body_set_restitution(RimeWorld* world, uint32_t id, float restitution);
float rime_body_get_restitution(RimeWorld* world, uint32_t id);
void rime_body_set_linear_damping(RimeWorld* world, uint32_t id, float damping);
void rime_body_set_angular_damping(RimeWorld* world, uint32_t id, float damping);
void rime_body_set_gravity_scale(RimeWorld* world, uint32_t id, float scale);
void rime_body_set_charge(RimeWorld* world, uint32_t id, float charge);
float rime_body_get_charge(RimeWorld* world, uint32_t id);
void rime_body_set_drag(RimeWorld* world, uint32_t id, float coefficient, float area);
float rime_body_get_drag_coefficient(RimeWorld* world, uint32_t id);
float rime_body_get_drag_area(RimeWorld* world, uint32_t id);

void rime_body_apply_impulse(RimeWorld* world, uint32_t id, float ix, float iy, float iz, float px, float py, float pz);
void rime_body_apply_force(RimeWorld* world, uint32_t id, float fx, float fy, float fz, float px, float py, float pz);

void rime_body_set_user_data(RimeWorld* world, uint32_t id, uint64_t data);
uint64_t rime_body_get_user_data(RimeWorld* world, uint32_t id);
float rime_body_get_mass(RimeWorld* world, uint32_t id);
uint32_t rime_body_is_sleeping(RimeWorld* world, uint32_t id);
void rime_body_wake(RimeWorld* world, uint32_t id);

/* 0.3.0: 静/动摩擦分离、滚动阻力、连续碰撞检测（CCD）与距离关节 */
void rime_body_set_static_friction(RimeWorld* world, uint32_t id, float friction);
float rime_body_get_static_friction(RimeWorld* world, uint32_t id);
void rime_body_set_rolling_friction(RimeWorld* world, uint32_t id, float crr);
float rime_body_get_rolling_friction(RimeWorld* world, uint32_t id);
void rime_body_set_ccd_enabled(RimeWorld* world, uint32_t id, uint32_t enabled);
uint32_t rime_body_get_ccd_enabled(RimeWorld* world, uint32_t id);

uint32_t rime_world_add_distance_joint(RimeWorld* world, uint32_t a, uint32_t b,
    float lax, float lay, float laz, float lbx, float lby, float lbz,
    float length, float compliance, float damping);
uint32_t rime_world_remove_distance_joint(RimeWorld* world, uint32_t handle);
uint32_t rime_world_joint_count(RimeWorld* world);
uint32_t rime_world_get_joint_info(RimeWorld* world, uint32_t index, RimeJointInfo* out);

/* 0.6.0: sensor bodies, collision filters, AABB query, raycast and point query */
void rime_body_set_sensor(RimeWorld* world, uint32_t id, uint32_t sensor);
uint32_t rime_body_is_sensor(RimeWorld* world, uint32_t id);
void rime_body_set_filter(RimeWorld* world, uint32_t id, uint32_t group, uint32_t mask);
uint32_t rime_body_get_filter_group(RimeWorld* world, uint32_t id);
uint32_t rime_body_get_filter_mask(RimeWorld* world, uint32_t id);
void rime_body_get_aabb(RimeWorld* world, uint32_t id, float* out6);
uint32_t rime_world_raycast(RimeWorld* world, float ox, float oy, float oz,
    float dx, float dy, float dz, float max_t, RimeRayHit* out);
uint32_t rime_world_point_query(RimeWorld* world, float x, float y, float z, RimePointHit* out);

/* ============ 0.9.0 新增：胶囊体 / 刚性关节 / 扩展查询 / 事件 / 快照 ============ */

/* 胶囊体：沿局部 Y 轴，radius 为截面半径，half_height 为圆柱段半长 */
uint32_t rime_world_add_capsule(RimeWorld* world, float radius, float half_height, float density,
                                float px, float py, float pz,
                                float qw, float qx, float qy, float qz, uint32_t kind);

/* 刚性关节：0 = Fixed（锁定相对位姿），1 = BallSocket（锚点对齐，自由旋转） */
uint32_t rime_world_add_fixed_joint(RimeWorld* world, uint32_t a, uint32_t b,
                                    float lax, float lay, float laz,
                                    float lbx, float lby, float lbz);
uint32_t rime_world_add_ball_socket_joint(RimeWorld* world, uint32_t a, uint32_t b,
                                          float lax, float lay, float laz,
                                          float lbx, float lby, float lbz);
uint32_t rime_world_remove_rigid_joint(RimeWorld* world, uint32_t handle);
uint32_t rime_world_rigid_joint_count(RimeWorld* world);

typedef struct RimeRigidJointInfo {
    uint32_t body_a;
    uint32_t body_b;
    uint32_t kind; /* 0 = fixed, 1 = ball socket */
    float position_error;
    float rotation_error;
} RimeRigidJointInfo;

uint32_t rime_world_rigid_joint_info(RimeWorld* world, uint32_t i, RimeRigidJointInfo* out);

/* 多命中射线：返回写入 out 的数量（不超过 cap），按距离升序 */
uint32_t rime_world_raycast_all(RimeWorld* world, float ox, float oy, float oz,
                                float dx, float dy, float dz, float max_t,
                                RimeRayHit* out, uint32_t cap);

/* 重叠查询：返回写入 out 的刚体句柄数 */
uint32_t rime_world_overlap_sphere(RimeWorld* world, float x, float y, float z, float radius,
                                   uint32_t* out, uint32_t cap);
uint32_t rime_world_overlap_aabb(RimeWorld* world, float minx, float miny, float minz,
                                 float maxx, float maxy, float maxz,
                                 uint32_t* out, uint32_t cap);

/* 碰撞事件流：kind 0 = begin（含接触几何），1 = end（仅刚体对） */
#define RIME_EVENT_BEGIN 0
#define RIME_EVENT_END 1

typedef struct RimeEventInfo {
    uint32_t kind;
    uint32_t body_a;
    uint32_t body_b;
    float nx;
    float ny;
    float nz;
    float px;
    float py;
    float pz;
    float normal_impulse;
} RimeEventInfo;

uint32_t rime_world_event_info_count(RimeWorld* world);
uint32_t rime_world_event_info(RimeWorld* world, uint32_t i, RimeEventInfo* out);

/* 世界快照：完整序列化刚体/关节/弹簧/参数，用于回滚、回放与存档 */
uint32_t rime_world_snapshot_size(RimeWorld* world);
uint32_t rime_world_snapshot(RimeWorld* world, uint8_t* buf, uint32_t cap);
uint32_t rime_world_restore(RimeWorld* world, const uint8_t* buf, uint32_t len);

/* 牛顿引力 / 库仑力的作用距离截断（>0 生效，0 不截断） */
void rime_world_set_field_cutoff(RimeWorld* world, float cutoff);
float rime_world_get_field_cutoff(RimeWorld* world);

/* 上一次 step 的 dt 钳制诊断 */
uint32_t rime_world_last_step_dt_clamped(RimeWorld* world);
void rime_world_last_step_dt(RimeWorld* world, float* out);

/* C ABI 版本查询 */
uint32_t rime_abi_version(void);

/* 0.7.0: 真实物理场、空气动力学、流体粘滞、旋转参考系、材料库与弹簧关节 */
typedef struct RimeSpringInfo {
    uint32_t body_a;
    uint32_t body_b;
    float length;
    float distance;
    float force;
} RimeSpringInfo;

void rime_world_set_wind(RimeWorld* world, float x, float y, float z);
void rime_world_get_wind(RimeWorld* world, float* out3);
void rime_world_set_air_viscosity(RimeWorld* world, float viscosity);
float rime_world_get_air_viscosity(RimeWorld* world);
void rime_world_set_magnus_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_magnus_enabled(RimeWorld* world);
void rime_world_set_magnus_coefficient(RimeWorld* world, float coefficient);
float rime_world_get_magnus_coefficient(RimeWorld* world);
void rime_world_set_atmosphere_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_atmosphere_enabled(RimeWorld* world);
void rime_world_set_fluid_viscosity(RimeWorld* world, float viscosity);
float rime_world_get_fluid_viscosity(RimeWorld* world);
void rime_world_set_fluid_flow(RimeWorld* world, float x, float y, float z);
void rime_world_get_fluid_flow(RimeWorld* world, float* out3);
void rime_world_set_added_mass_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_added_mass_enabled(RimeWorld* world);
void rime_world_set_frame_omega(RimeWorld* world, float x, float y, float z);
void rime_world_get_frame_omega(RimeWorld* world, float* out3);
void rime_world_set_frame_origin(RimeWorld* world, float x, float y, float z);
void rime_world_get_frame_origin(RimeWorld* world, float* out3);
void rime_world_set_fixed_substeps(RimeWorld* world, uint32_t substeps);
uint32_t rime_world_get_fixed_substeps(RimeWorld* world);

uint32_t rime_body_set_material(RimeWorld* world, uint32_t id, uint32_t preset);
uint32_t rime_body_get_material(RimeWorld* world, uint32_t id);
void rime_body_set_restitution_threshold(RimeWorld* world, uint32_t id, float threshold);
float rime_body_get_restitution_threshold(RimeWorld* world, uint32_t id);
void rime_body_set_restitution_decay(RimeWorld* world, uint32_t id, float decay);
float rime_body_get_restitution_decay(RimeWorld* world, uint32_t id);
void rime_body_set_stribeck_velocity(RimeWorld* world, uint32_t id, float velocity);
float rime_body_get_stribeck_velocity(RimeWorld* world, uint32_t id);
void rime_body_set_magnus_factor(RimeWorld* world, uint32_t id, float factor);
float rime_body_get_magnus_factor(RimeWorld* world, uint32_t id);

uint32_t rime_world_add_spring_joint(RimeWorld* world, uint32_t a, uint32_t b,
    float lax, float lay, float laz, float lbx, float lby, float lbz,
    float length, float stiffness, float damping, float hardening, float break_distance);
uint32_t rime_world_remove_spring_joint(RimeWorld* world, uint32_t handle);
uint32_t rime_world_spring_count(RimeWorld* world);
uint32_t rime_world_get_spring_info(RimeWorld* world, uint32_t index, RimeSpringInfo* out);

/* 0.8.0: 移动实体动作优化与 5 个新增物理定律 */
void rime_world_set_motion_optimization_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_motion_optimization_enabled(RimeWorld* world);
void rime_world_set_max_speed(RimeWorld* world, float speed);
float rime_world_get_max_speed(RimeWorld* world);
void rime_world_set_gyroscopic_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_gyroscopic_enabled(RimeWorld* world);
void rime_world_set_bernoulli_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_bernoulli_enabled(RimeWorld* world);
void rime_world_set_flow_gradient(RimeWorld* world, float x, float y, float z);
void rime_world_get_flow_gradient(RimeWorld* world, float* out3);
void rime_world_set_gas_temperature(RimeWorld* world, float kelvin);
float rime_world_get_gas_temperature(RimeWorld* world);
void rime_world_set_thermal_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_thermal_enabled(RimeWorld* world);
void rime_world_set_ambient_temperature(RimeWorld* world, float kelvin);
float rime_world_get_ambient_temperature(RimeWorld* world);
void rime_world_set_radiation_enabled(RimeWorld* world, uint32_t enabled);
uint32_t rime_world_get_radiation_enabled(RimeWorld* world);
void rime_body_set_temperature(RimeWorld* world, uint32_t id, float kelvin);
float rime_body_get_temperature(RimeWorld* world, uint32_t id);
void rime_body_set_heat_capacity(RimeWorld* world, uint32_t id, float capacity);
float rime_body_get_heat_capacity(RimeWorld* world, uint32_t id);
void rime_body_set_heat_transfer(RimeWorld* world, uint32_t id, float coeff);
float rime_body_get_heat_transfer(RimeWorld* world, uint32_t id);
void rime_body_set_emissivity(RimeWorld* world, uint32_t id, float eps);
float rime_body_get_emissivity(RimeWorld* world, uint32_t id);
float rime_body_kinetic_energy(RimeWorld* world, uint32_t id);

/* ============ 1.0.0 新增：完整形状族 / 铰链滑动关节 / 并行 / 调试 / 原点重定位 ============ */

/* 圆柱：沿局部 Y 轴 */
uint32_t rime_world_add_cylinder(RimeWorld* world, float radius, float half_height, float density,
                                 float px, float py, float pz,
                                 float qw, float qx, float qy, float qz, uint32_t kind);

/* 凸包资产：points_xyz 扁平三元组，返回资产 id（>=1） */
uint32_t rime_world_add_hull_asset(RimeWorld* world, const float* points_xyz, uint32_t count);
uint32_t rime_world_add_hull(RimeWorld* world, uint32_t hull_id, float density,
                             float px, float py, float pz,
                             float qw, float qx, float qy, float qz, uint32_t kind);

/* 静态三角网格资产 */
uint32_t rime_world_add_mesh_asset(RimeWorld* world, const float* vertices_xyz, uint32_t vertex_count,
                                   const uint32_t* indices, uint32_t index_count);
uint32_t rime_world_add_mesh(RimeWorld* world, uint32_t mesh_id,
                             float px, float py, float pz,
                             float qw, float qx, float qy, float qz, uint32_t kind);

/* 复合形状资产：每部件 11 个 float = [类型, a, b, c, px, py, pz, qw, qx, qy, qz]
 * 类型：0 球(a=r) / 1 盒(a,b,c=half) / 2 胶囊(a=r,b=hh) / 3 圆柱(a=r,b=hh) / 4 凸包(a=id) */
uint32_t rime_world_add_compound_asset(RimeWorld* world, const float* parts, uint32_t count);
uint32_t rime_world_add_compound(RimeWorld* world, uint32_t comp_id,
                                 float halfx, float halfy, float halfz, float density,
                                 float px, float py, float pz,
                                 float qw, float qx, float qy, float qz, uint32_t kind);

/* 铰链关节（锚点 + 轴，可配限位与马达） */
uint32_t rime_world_add_hinge_joint(RimeWorld* world, uint32_t a, uint32_t b,
                                    float lax, float lay, float laz,
                                    float lbx, float lby, float lbz,
                                    float ax, float ay, float az);
uint32_t rime_world_configure_hinge(RimeWorld* world, uint32_t handle,
                                    uint32_t limit_enabled, float min_angle, float max_angle,
                                    uint32_t motor_enabled, float motor_speed, float motor_max_torque);
uint32_t rime_world_remove_hinge_joint(RimeWorld* world, uint32_t handle);
uint32_t rime_world_hinge_joint_count(RimeWorld* world);

/* 滑动关节（沿轴平移，可配行程限位与马达） */
uint32_t rime_world_add_slider_joint(RimeWorld* world, uint32_t a, uint32_t b,
                                     float lax, float lay, float laz,
                                     float lbx, float lby, float lbz,
                                     float ax, float ay, float az);
uint32_t rime_world_configure_slider(RimeWorld* world, uint32_t handle,
                                     uint32_t limit_enabled, float min_pos, float max_pos,
                                     uint32_t motor_enabled, float motor_speed, float motor_max_force);
uint32_t rime_world_remove_slider_joint(RimeWorld* world, uint32_t handle);
uint32_t rime_world_slider_joint_count(RimeWorld* world);

/* 岛屿并行求解（与串行逐位一致）：threads=0 自动取核数 */
void rime_world_set_parallel(RimeWorld* world, uint32_t enabled, uint32_t threads);

/* 浮点原点重定位：全部坐标平移 -origin */
void rime_world_rebase(RimeWorld* world, float x, float y, float z);

/* 调试线框：每 6 个 float 一条线段；返回写入 float 数 */
uint32_t rime_world_debug_lines(RimeWorld* world, float* out, uint32_t cap_floats);

#ifdef __cplusplus
}
#endif

#endif
