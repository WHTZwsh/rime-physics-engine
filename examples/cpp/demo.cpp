#include "rime.hpp"
#include <cmath>
#include <cstdio>

int main() {
    rime::World w;
    uint32_t floor = w.add_box({50.0f, 0.5f, 50.0f}, 1000.0f, {0.0f, -0.5f, 0.0f}, RIME_STATIC);
    w.set_friction(floor, 0.6f);
    uint32_t ball = w.add_sphere(0.25f, 1000.0f, {0.0f, 0.25f, 0.0f});
    w.set_friction(ball, 0.6f);
    w.set_restitution(ball, 0.0f);
    w.set_linear_damping(ball, 0.0f);
    w.set_angular_damping(ball, 0.0f);
    w.set_velocity(ball, {5.0f, 0.0f, 0.0f});
    for (int i = 0; i < 360; ++i) w.step(1.0f / 120.0f);
    rime::Vec3 v = w.velocity(ball);
    rime::Vec3 omega = w.angular_velocity(ball);
    printf("rime %s\n", rime_version());
    printf("rolling speed=%.3f m/s (theory 5*5/7=%.3f)\n", v.x, 25.0f / 7.0f);
    printf("omega_z=%.3f rad/s (rolling condition -v/r=%.3f)\n", omega.z, -v.x / 0.25f);
    printf("contacts=%zu events=%zu bodies=%u memory=%zu bytes\n", w.contacts().size(), w.events().size(), w.body_count(), w.memory_usage());
    bool base_ok = std::fabs(v.x - 25.0f / 7.0f) < 0.35f && std::fabs(omega.z + v.x / 0.25f) < 0.6f;

    rime::World w2({0.0f, 0.0f, 0.0f});
    w2.set_sleep_enabled(false);
    uint32_t wall = w2.add_box({0.1f, 5.0f, 5.0f}, 1000.0f, {0.0f, 0.0f, 0.0f}, RIME_STATIC);
    w2.set_restitution(wall, 1.0f);
    uint32_t fast = w2.add_sphere(0.2f, 1.0f, {-1.0f, 0.0f, 0.0f});
    w2.set_restitution(fast, 1.0f);
    w2.set_linear_damping(fast, 0.0f);
    w2.set_ccd_enabled(fast, true);
    w2.set_rolling_friction(fast, 0.02f);
    w2.set_static_friction(fast, 0.8f);
    w2.set_velocity(fast, {200.0f, 0.0f, 0.0f});
    for (int i = 0; i < 4; ++i) w2.step(1.0f / 60.0f);
    rime::Vec3 fp = w2.position(fast);
    rime::Vec3 fv = w2.velocity(fast);
    printf("ccd x=%.3f vx=%.3f ccd=%d crr=%.2f static=%.2f\n", fp.x, fv.x,
           w2.ccd_enabled(fast), w2.rolling_friction(fast), w2.static_friction(fast));
    uint32_t j1 = w2.add_sphere(0.3f, 1.0f, {-1.0f, 4.0f, 0.0f});
    uint32_t j2 = w2.add_sphere(0.3f, 1.0f, {1.0f, 4.0f, 0.0f});
    uint32_t jh = w2.add_distance_joint(j1, j2, {0, 0, 0}, {0, 0, 0}, 2.0f, 0.0f, 0.05f);
    auto joints = w2.joints();
    printf("joint handle=%u count=%zu distance=%.3f\n", jh, joints.size(), joints.empty() ? 0.0f : joints[0].distance);
    bool algo_ok = fp.x < -0.15f && fv.x < 0.0f && w2.ccd_enabled(fast)
                   && jh != 0 && joints.size() == 1 && std::fabs(joints[0].distance - 2.0f) < 0.05f
                   && w2.remove_distance_joint(jh) && w2.joint_count() == 0;
    /* 0.7.0: 真实物理场、材料库与弹簧关节 */
    w2.set_wind({1.0f, 0.0f, 0.0f});
    w2.set_magnus_enabled(true);
    w2.set_fixed_substeps(4);
    uint32_t rball = w2.add_sphere(0.034f, 362.0f, {0.0f, 2.0f, 0.0f});
    uint32_t ranch = w2.add_sphere(0.05f, 1000.0f, {-1.0f, 2.0f, 0.0f}, RIME_STATIC);
    bool mat_ok = w2.set_material(rball, RIME_MATERIAL_TENNIS_BALL)
                  && w2.material(rball) == RIME_MATERIAL_TENNIS_BALL;
    uint32_t sh = w2.add_spring_joint(ranch, rball, {0, 0, 0}, {0, 0, 0}, 0.5f, 20.0f, 0.4f);
    for (int i = 0; i < 30; ++i) w2.step(1.0f / 120.0f);
    auto springs = w2.springs();
    printf("realism: wind=%.1f magnus=%d substeps=%u material=%u spring=%u count=%zu force=%.2f\n",
           w2.wind().x, w2.magnus_enabled(), w2.fixed_substeps(), w2.material(rball),
           sh, springs.size(), springs.empty() ? 0.0f : springs[0].force);
    bool realism_ok = mat_ok && w2.magnus_enabled() && w2.fixed_substeps() == 4
                      && std::fabs(w2.wind().x - 1.0f) < 1e-5f && sh != 0 && springs.size() == 1
                      && w2.remove_spring_joint(sh) && w2.spring_count() == 0;
    /* 0.8.0: 移动实体动作优化与 5 个新增物理定律 */
    rime::World w3({0.0f, 0.0f, 0.0f});
    w3.set_motion_optimization_enabled(true);
    w3.set_max_speed(30.0f);
    w3.set_gyroscopic_enabled(true);
    w3.set_bernoulli_enabled(true);
    w3.set_flow_gradient({0.0f, 2.0f, 0.0f});
    w3.set_gas_temperature(300.0f);
    w3.set_thermal_enabled(true);
    w3.set_ambient_temperature(280.0f);
    w3.set_radiation_enabled(true);
    uint32_t ob = w3.add_sphere(0.25f, 1000.0f, {0.0f, 10.0f, 0.0f});
    w3.set_velocity(ob, {20.0f, 0.0f, 0.0f});
    w3.set_temperature(ob, 400.0f);
    w3.set_heat_capacity(ob, 10.0f);
    w3.set_heat_transfer(ob, 0.5f);
    w3.set_emissivity(ob, 0.8f);
    for (int i = 0; i < 60; ++i) w3.step(1.0f / 60.0f);
    float temp = w3.temperature(ob);
    float ke = w3.kinetic_energy(ob);
    rime::Vec3 ov = w3.velocity(ob);
    float speed = std::sqrt(ov.x * ov.x + ov.y * ov.y + ov.z * ov.z);
    printf("optimization: motion=%d speed=%.2f gyro=%d bernoulli=%d gasT=%.1f thermal=%d temp=%.2f ke=%.2f\n",
           w3.motion_optimization_enabled(), speed, w3.gyroscopic_enabled(),
           w3.bernoulli_enabled(), w3.gas_temperature(), w3.thermal_enabled(), temp, ke);
    bool opt_ok = w3.motion_optimization_enabled() && w3.max_speed() == 30.0f
                  && w3.gyroscopic_enabled() && w3.bernoulli_enabled()
                  && std::fabs(w3.flow_gradient().y - 2.0f) < 1e-6f
                  && w3.gas_temperature() == 300.0f && w3.thermal_enabled()
                  && w3.radiation_enabled() && temp < 400.0f && temp > 280.0f
                  && speed <= 30.001f && ke > 0.0f;
    return base_ok && algo_ok && realism_ok && opt_ok ? 0 : 1;
}
