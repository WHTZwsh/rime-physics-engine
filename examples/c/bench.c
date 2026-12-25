#include "rime.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

static double now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}

static unsigned int rng_state = 123456789u;
static float frand(void) {
    rng_state = rng_state * 1664525u + 1013904223u;
    return (float)((rng_state >> 8) & 0xFFFF) / 65536.0f;
}

static void run_scene(int spheres, int boxes, int steps) {
    RimeWorld* w = rime_world_create();
    rime_world_set_gravity(w, 0.0f, -9.81f, 0.0f);
    uint32_t floor = rime_world_add_box(w, 30.0f, 0.5f, 30.0f, 1000.0f, 0.0f, -0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, RIME_STATIC);
    rime_body_set_friction(w, floor, 0.7f);
    rime_world_add_box(w, 0.5f, 8.0f, 30.0f, 1000.0f, -10.5f, 8.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, RIME_STATIC);
    rime_world_add_box(w, 0.5f, 8.0f, 30.0f, 1000.0f, 10.5f, 8.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, RIME_STATIC);
    int total = spheres + boxes;
    for (int i = 0; i < spheres; i++) {
        float x = (frand() - 0.5f) * 18.0f;
        float z = (frand() - 0.5f) * 18.0f;
        float y = 1.0f + (i / 20) * 0.8f + frand();
        uint32_t b = rime_world_add_sphere(w, 0.25f + frand() * 0.2f, 80.0f, x, y, z, RIME_DYNAMIC);
        rime_body_set_friction(w, b, 0.6f);
    }
    for (int i = 0; i < boxes; i++) {
        float x = (frand() - 0.5f) * 18.0f;
        float z = (frand() - 0.5f) * 18.0f;
        float y = 1.0f + (i / 20) * 0.9f + frand();
        float qw = frand() - 0.5f, qx = frand() - 0.5f, qy = frand() - 0.5f, qz = frand() - 0.5f;
        float s = 0.25f + frand() * 0.25f;
        uint32_t b = rime_world_add_box(w, s, s * 0.8f, s, 80.0f, x, y, z, qw, qx, qy, qz, RIME_DYNAMIC);
        rime_body_set_friction(w, b, 0.6f);
    }
    for (int i = 0; i < 30; i++) {
        rime_world_step(w, 1.0f / 60.0f);
    }
    double t0 = now_ms();
    for (int i = 0; i < steps; i++) {
        rime_world_step(w, 1.0f / 60.0f);
    }
    double elapsed = now_ms() - t0;
    double sim_seconds = steps / 60.0;
    printf("bodies=%d (%d spheres, %d boxes) steps=%d time=%.1f ms avg=%.3f ms/step realtime_x%.0f contacts=%u events=%u memory=%zu bytes\n",
           total, spheres, boxes, steps, elapsed, elapsed / steps, sim_seconds * 1000.0 / elapsed,
           rime_world_contact_count(w), rime_world_event_count(w), rime_world_memory_usage(w));
    rime_world_destroy(w);
}

int main(void) {
    run_scene(40, 20, 600);
    run_scene(200, 100, 300);
    run_scene(600, 200, 120);
    return 0;
}
