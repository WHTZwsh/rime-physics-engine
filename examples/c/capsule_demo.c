/* 0.9.0 新能力冒烟示例：胶囊体、刚性关节、多命中射线、重叠查询、事件流与快照恢复 */
#include <rime.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

int main(void) {
    printf("abi version %u, engine %s\n", rime_abi_version(), rime_version());
    RimeWorld* w = rime_world_create();

    /* 地面 + 落下的胶囊 + 与之固定的配重 */
    uint32_t floor_id = rime_world_add_box(w, 20, 0.5f, 20, 1000, 0, -0.5f, 0, 1, 0, 0, 0, RIME_STATIC);
    uint32_t cap = rime_world_add_capsule(w, 0.3f, 0.4f, 8, 0, 2.0f, 0, 1, 0, 0, 0, RIME_DYNAMIC);
    uint32_t weight = rime_world_add_box(w, 0.2f, 0.2f, 0.2f, 8, 0, 3.0f, 0, 1, 0, 0, 0, RIME_DYNAMIC);
    uint32_t joint = rime_world_add_fixed_joint(w, cap, weight, 0, 0.5f, 0, 0, -0.75f, 0);
    printf("capsule=%u weight=%u fixed_joint=%u\n", cap, weight, joint);
    (void)floor_id;

    for (int i = 0; i < 120; ++i) rime_world_step(w, 1.0f / 60.0f);
    RimeRigidJointInfo ji;
    if (rime_world_rigid_joint_info(w, 0, &ji)) {
        printf("fixed joint drift: pos %.4f rot %.4f\n", ji.position_error, ji.rotation_error);
    }

    /* 多命中射线：穿过两个物体 */
    RimeRayHit hits[8];
    uint32_t n = rime_world_raycast_all(w, -5, 2, 0, 1, 0, 0, 100, hits, 8);
    printf("raycast_all hits=%u", n);
    for (uint32_t k = 0; k < n; ++k) printf(" [body %u t %.3f]", hits[k].handle, hits[k].t);
    printf("\n");

    /* 重叠查询 */
    uint32_t near_ids[8];
    uint32_t m = rime_world_overlap_sphere(w, 0, 0.3f, 0, 1.2f, near_ids, 8);
    printf("overlap_sphere count=%u first=%u\n", m, m ? near_ids[0] : 0);

    /* 事件流 */
    uint32_t ev = rime_world_event_info_count(w);
    (void)ev;

    /* 快照 -> 恢复到新世界 */
    uint32_t size = rime_world_snapshot_size(w);
    uint8_t* buf = malloc(size);
    uint32_t written = rime_world_snapshot(w, buf, size);
    printf("snapshot %u/%u bytes\n", written, size);
    RimeWorld* w2 = rime_world_create();
    printf("restore ok=%u\n", rime_world_restore(w2, buf, written));
    free(buf);

    /* 继续模拟 60 步验证恢复后的世界是活的 */
    for (int i = 0; i < 60; ++i) rime_world_step(w2, 1.0f / 60.0f);
    float pos3[3];
    rime_body_get_position(w2, cap, pos3);
    printf("restored capsule y after 60 steps: %.4f\n", pos3[1]);
    rime_world_destroy(w);
    rime_world_destroy(w2);
    printf("capsule demo done\n");
    return 0;
}
