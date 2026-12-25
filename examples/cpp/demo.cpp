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
    return std::fabs(v.x - 25.0f / 7.0f) < 0.35f && std::fabs(omega.z + v.x / 0.25f) < 0.6f ? 0 : 1;
}
