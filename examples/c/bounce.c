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
    return bounces >= 3 ? 0 : 1;
}
