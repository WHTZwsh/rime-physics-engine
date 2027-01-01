#include "rime.h"
#include <math.h>
#include <stdio.h>

int main(void) {
    RimeWorld* w = rime_world_create();
    rime_world_set_sleep_enabled(w, 0);
    uint32_t floor = rime_world_add_box(w, 50.0f, 0.5f, 50.0f, 1000.0f, 0.0f, -0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, RIME_STATIC);
    rime_body_set_restitution(w, floor, 0.0f);
    uint32_t ball = rime_world_add_sphere(w, 0.5f, 1000.0f, 0.0f, 4.0f, 0.0f, RIME_DYNAMIC);
    rime_body_set_restitution(w, ball, 0.9f);
    rime_body_set_linear_damping(w, ball, 0.0f);
    rime_body_set_angular_damping(w, ball, 0.0f);

    float peak = 0.0f;
    float prev_vy = 0.0f;
    int bounces = 0;
    for (int i = 0; i < 1200; ++i) {
        rime_world_step(w, 1.0f / 240.0f);
        float p[3];
        rime_body_get_position(w, ball, p);
        float v[3];
        rime_body_get_velocity(w, ball, v);
        if (v[1] > 0.0f && p[1] > peak) peak = p[1];
        if (prev_vy < 0.0f && v[1] > 0.0f) {
            bounces++;
            printf("bounce %d: upward speed %.3f m/s\n", bounces, v[1]);
            if (bounces >= 3) break;
        }
        prev_vy = v[1];
    }
    printf("apex after bounce: %.3f m (theory %.3f m)\n", peak, 0.5 + 0.81 * 3.5);
    printf("version=%s bodies=%u contacts=%u memory=%zu bytes\n", rime_version(), rime_world_body_count(w), rime_world_contact_count(w), rime_world_memory_usage(w));
    rime_world_destroy(w);

    RimeWorld* w2 = rime_world_create();
    rime_world_set_gravity(w2, 0.0f, 0.0f, 0.0f);
    rime_world_set_sleep_enabled(w2, 0);
    uint32_t wall = rime_world_add_box(w2, 0.1f, 5.0f, 5.0f, 1000.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, RIME_STATIC);
    rime_body_set_restitution(w2, wall, 1.0f);
    uint32_t fast = rime_world_add_sphere(w2, 0.2f, 1.0f, -1.0f, 0.0f, 0.0f, RIME_DYNAMIC);
    rime_body_set_restitution(w2, fast, 1.0f);
    rime_body_set_linear_damping(w2, fast, 0.0f);
    rime_body_set_ccd_enabled(w2, fast, 1);
    rime_body_set_rolling_friction(w2, fast, 0.02f);
    rime_body_set_static_friction(w2, fast, 0.8f);
    rime_body_set_velocity(w2, fast, 200.0f, 0.0f, 0.0f);
    for (int i = 0; i < 4; ++i) rime_world_step(w2, 1.0f / 60.0f);
    float fp[3], fv[3];
    rime_body_get_position(w2, fast, fp);
    rime_body_get_velocity(w2, fast, fv);
    printf("ccd x=%.3f vx=%.3f ccd=%u crr=%.2f static=%.2f\n", fp[0], fv[0],
           rime_body_get_ccd_enabled(w2, fast), rime_body_get_rolling_friction(w2, fast),
           rime_body_get_static_friction(w2, fast));
    int ok = fp[0] < -0.15f && fv[0] < 0.0f && rime_body_get_ccd_enabled(w2, fast) == 1;

    uint32_t j1 = rime_world_add_sphere(w2, 0.3f, 1.0f, -1.0f, 4.0f, 0.0f, RIME_DYNAMIC);
    uint32_t j2 = rime_world_add_sphere(w2, 0.3f, 1.0f, 1.0f, 4.0f, 0.0f, RIME_DYNAMIC);
    uint32_t jh = rime_world_add_distance_joint(w2, j1, j2, 0, 0, 0, 0, 0, 0, 2.0f, 0.0f, 0.05f);
    RimeJointInfo ji;
    int got = rime_world_get_joint_info(w2, 0, &ji);
    printf("joint handle=%u count=%u got=%d length=%.2f distance=%.2f\n",
           jh, rime_world_joint_count(w2), got, ji.length, ji.distance);
    ok = ok && jh != 0 && got == 1 && fabsf(ji.distance - 2.0f) < 0.05f
         && rime_world_remove_distance_joint(w2, jh) == 1 && rime_world_joint_count(w2) == 0;

    /* 0.7.0: 真实物理场、材料库与弹簧关节 */
    rime_world_set_wind(w2, 1.0f, 0.0f, 0.0f);
    rime_world_set_magnus_enabled(w2, 1);
    rime_world_set_fixed_substeps(w2, 4);
    float wind[3];
    rime_world_get_wind(w2, wind);
    uint32_t rball = rime_world_add_sphere(w2, 0.034f, 362.0f, 0.0f, 2.0f, 0.0f, RIME_DYNAMIC);
    uint32_t ranch = rime_world_add_sphere(w2, 0.05f, 1000.0f, -1.0f, 2.0f, 0.0f, RIME_STATIC);
    int mat = rime_body_set_material(w2, rball, RIME_MATERIAL_TENNIS_BALL);
    uint32_t sh = rime_world_add_spring_joint(w2, ranch, rball, 0, 0, 0, 0, 0, 0, 0.5f, 20.0f, 0.4f, 0.0f, 0.0f);
    for (int i = 0; i < 30; ++i) rime_world_step(w2, 1.0f / 120.0f);
    RimeSpringInfo si;
    int sgot = rime_world_get_spring_info(w2, 0, &si);
    printf("realism: wind=%.1f magnus=%u substeps=%u material=%u spring=%u count=%u force=%.2f\n",
           wind[0], rime_world_get_magnus_enabled(w2), rime_world_get_fixed_substeps(w2),
           rime_body_get_material(w2, rball), sh, rime_world_spring_count(w2), sgot ? si.force : 0.0f);
    ok = ok && mat == 1 && rime_body_get_material(w2, rball) == RIME_MATERIAL_TENNIS_BALL
         && rime_world_get_magnus_enabled(w2) == 1 && rime_world_get_fixed_substeps(w2) == 4
         && fabsf(wind[0] - 1.0f) < 1e-5f && sh != 0 && sgot == 1
         && rime_world_remove_spring_joint(w2, sh) == 1 && rime_world_spring_count(w2) == 0;
    rime_world_destroy(w2);

    /* 0.8.0: 移动实体动作优化与 5 个新增物理定律 */
    RimeWorld* w3 = rime_world_create();
    rime_world_set_motion_optimization_enabled(w3, 1);
    rime_world_set_max_speed(w3, 30.0f);
    rime_world_set_gyroscopic_enabled(w3, 1);
    rime_world_set_bernoulli_enabled(w3, 1);
    rime_world_set_flow_gradient(w3, 0.0f, 2.0f, 0.0f);
    rime_world_set_gas_temperature(w3, 300.0f);
    rime_world_set_thermal_enabled(w3, 1);
    rime_world_set_ambient_temperature(w3, 280.0f);
    rime_world_set_radiation_enabled(w3, 1);
    uint32_t ob = rime_world_add_sphere(w3, 0.25f, 1000.0f, 0.0f, 10.0f, 0.0f, RIME_DYNAMIC);
    rime_body_set_velocity(w3, ob, 20.0f, 0.0f, 0.0f);
    rime_body_set_temperature(w3, ob, 400.0f);
    rime_body_set_heat_capacity(w3, ob, 10.0f);
    rime_body_set_heat_transfer(w3, ob, 0.5f);
    rime_body_set_emissivity(w3, ob, 0.8f);
    for (int i = 0; i < 60; ++i) rime_world_step(w3, 1.0f / 60.0f);
    float ov[3], fg[3];
    rime_body_get_velocity(w3, ob, ov);
    rime_world_get_flow_gradient(w3, fg);
    float temp = rime_body_get_temperature(w3, ob);
    float ke = rime_body_kinetic_energy(w3, ob);
    printf("optimization: motion=%u speed=%.2f gyro=%u bernoulli=%u gasT=%.1f thermal=%u temp=%.2f ke=%.2f\n",
           rime_world_get_motion_optimization_enabled(w3), sqrtf(ov[0] * ov[0] + ov[1] * ov[1] + ov[2] * ov[2]),
           rime_world_get_gyroscopic_enabled(w3), rime_world_get_bernoulli_enabled(w3),
           rime_world_get_gas_temperature(w3), rime_world_get_thermal_enabled(w3), temp, ke);
    ok = ok && rime_world_get_motion_optimization_enabled(w3) == 1
         && rime_world_get_max_speed(w3) == 30.0f && rime_world_get_gyroscopic_enabled(w3) == 1
         && rime_world_get_bernoulli_enabled(w3) == 1 && fg[1] == 2.0f
         && rime_world_get_gas_temperature(w3) == 300.0f
         && rime_world_get_thermal_enabled(w3) == 1 && rime_world_get_radiation_enabled(w3) == 1
         && fabsf(rime_body_get_temperature(w3, ob) - 400.0f) > 1e-3f && temp < 400.0f && temp > 280.0f
         && sqrtf(ov[0] * ov[0] + ov[1] * ov[1] + ov[2] * ov[2]) <= 30.001f && ke > 0.0f;
    rime_world_destroy(w3);
    return (bounces >= 3 && ok) ? 0 : 1;
}
