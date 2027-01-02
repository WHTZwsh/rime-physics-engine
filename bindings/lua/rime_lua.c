#include <lua.h>
#include <lauxlib.h>
#include <stdlib.h>
#include <string.h>
#include "rime.h"

#define WORLD_MT "rime.world"

typedef struct LuaWorld {
    RimeWorld* w;
} LuaWorld;

static LuaWorld* check_world(lua_State* L) {
    return (LuaWorld*)luaL_checkudata(L, 1, WORLD_MT);
}

static int l_version(lua_State* L) {
    lua_pushstring(L, rime_version());
    return 1;
}

static int l_new_world(lua_State* L) {
    LuaWorld* lw = (LuaWorld*)lua_newuserdatauv(L, sizeof(LuaWorld), 0);
    lw->w = rime_world_create();
    if (!lw->w) {
        lua_pushnil(L);
        return 1;
    }
    luaL_setmetatable(L, WORLD_MT);
    return 1;
}

static int l_world_gc(lua_State* L) {
    LuaWorld* lw = check_world(L);
    if (lw->w) {
        rime_world_destroy(lw->w);
        lw->w = NULL;
    }
    return 0;
}

static int l_set_gravity(lua_State* L) {
    rime_world_set_gravity(check_world(L)->w, (float)luaL_checknumber(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4));
    return 0;
}

static int l_get_gravity(lua_State* L) {
    float g[3];
    rime_world_get_gravity(check_world(L)->w, g);
    lua_pushnumber(L, g[0]);
    lua_pushnumber(L, g[1]);
    lua_pushnumber(L, g[2]);
    return 3;
}

static int l_set_solver(lua_State* L) {
    rime_world_set_solver(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (uint32_t)luaL_checkinteger(L, 3));
    return 0;
}

static int l_set_sleep_enabled(lua_State* L) {
    rime_world_set_sleep_enabled(check_world(L)->w, lua_toboolean(L, 2) ? 1u : 0u);
    return 0;
}

static int l_get_sleep_enabled(lua_State* L) {
    lua_pushboolean(L, rime_world_get_sleep_enabled(check_world(L)->w) != 0);
    return 1;
}

static int l_set_warm_start_enabled(lua_State* L) {
    rime_world_set_warm_start_enabled(check_world(L)->w, lua_toboolean(L, 2) ? 1u : 0u);
    return 0;
}

static int l_get_warm_start_enabled(lua_State* L) {
    lua_pushboolean(L, rime_world_get_warm_start_enabled(check_world(L)->w) != 0);
    return 1;
}

static int l_set_newtonian_gravity_enabled(lua_State* L) {
    rime_world_set_newtonian_gravity_enabled(check_world(L)->w, lua_toboolean(L, 2) ? 1u : 0u);
    return 0;
}

static int l_get_newtonian_gravity_enabled(lua_State* L) {
    lua_pushboolean(L, rime_world_get_newtonian_gravity_enabled(check_world(L)->w) != 0);
    return 1;
}

static int l_set_electromagnetic_enabled(lua_State* L) {
    rime_world_set_electromagnetic_enabled(check_world(L)->w, lua_toboolean(L, 2) ? 1u : 0u);
    return 0;
}

static int l_get_electromagnetic_enabled(lua_State* L) {
    lua_pushboolean(L, rime_world_get_electromagnetic_enabled(check_world(L)->w) != 0);
    return 1;
}

static int l_set_magnetic_field(lua_State* L) {
    rime_world_set_magnetic_field(check_world(L)->w, (float)luaL_checknumber(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4));
    return 0;
}

static int l_get_magnetic_field(lua_State* L) {
    float f[3];
    rime_world_get_magnetic_field(check_world(L)->w, f);
    lua_pushnumber(L, f[0]);
    lua_pushnumber(L, f[1]);
    lua_pushnumber(L, f[2]);
    return 3;
}

static int l_set_fluid(lua_State* L) {
    rime_world_set_fluid(check_world(L)->w, (float)luaL_checknumber(L, 2), (float)luaL_checknumber(L, 3));
    return 0;
}

static int l_get_fluid_density(lua_State* L) {
    lua_pushnumber(L, rime_world_get_fluid_density(check_world(L)->w));
    return 1;
}

static int l_get_fluid_level(lua_State* L) {
    lua_pushnumber(L, rime_world_get_fluid_level(check_world(L)->w));
    return 1;
}

static int l_set_air_density(lua_State* L) {
    rime_world_set_air_density(check_world(L)->w, (float)luaL_checknumber(L, 2));
    return 0;
}

static int l_get_air_density(lua_State* L) {
    lua_pushnumber(L, rime_world_get_air_density(check_world(L)->w));
    return 1;
}

static int l_step(lua_State* L) {
    rime_world_step(check_world(L)->w, (float)luaL_checknumber(L, 2));
    return 0;
}

static int l_add_sphere(lua_State* L) {
    uint32_t id = rime_world_add_sphere(
        check_world(L)->w,
        (float)luaL_checknumber(L, 2),
        (float)luaL_checknumber(L, 3),
        (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5),
        (float)luaL_checknumber(L, 6),
        (uint32_t)luaL_optinteger(L, 7, RIME_DYNAMIC));
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_add_box(lua_State* L) {
    uint32_t id = rime_world_add_box(
        check_world(L)->w,
        (float)luaL_checknumber(L, 2),
        (float)luaL_checknumber(L, 3),
        (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5),
        (float)luaL_checknumber(L, 6),
        (float)luaL_checknumber(L, 7),
        (float)luaL_checknumber(L, 8),
        (float)luaL_optnumber(L, 9, 1.0),
        (float)luaL_optnumber(L, 10, 0.0),
        (float)luaL_optnumber(L, 11, 0.0),
        (float)luaL_optnumber(L, 12, 0.0),
        (uint32_t)luaL_optinteger(L, 13, RIME_DYNAMIC));
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_add_capsule(lua_State* L) {
    uint32_t id = rime_world_add_capsule(
        check_world(L)->w,
        (float)luaL_checknumber(L, 2),
        (float)luaL_checknumber(L, 3),
        (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5),
        (float)luaL_checknumber(L, 6),
        (float)luaL_checknumber(L, 7),
        (float)luaL_optnumber(L, 8, 1.0),
        (float)luaL_optnumber(L, 9, 0.0),
        (float)luaL_optnumber(L, 10, 0.0),
        (float)luaL_optnumber(L, 11, 0.0),
        (uint32_t)luaL_optinteger(L, 12, RIME_DYNAMIC));
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_add_fixed_joint(lua_State* L) {
    uint32_t id = rime_world_add_fixed_joint(
        check_world(L)->w,
        (uint32_t)luaL_checkinteger(L, 2),
        (uint32_t)luaL_checkinteger(L, 3),
        (float)luaL_optnumber(L, 4, 0.0),
        (float)luaL_optnumber(L, 5, 0.0),
        (float)luaL_optnumber(L, 6, 0.0),
        (float)luaL_optnumber(L, 7, 0.0),
        (float)luaL_optnumber(L, 8, 0.0),
        (float)luaL_optnumber(L, 9, 0.0));
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_add_ball_socket_joint(lua_State* L) {
    uint32_t id = rime_world_add_ball_socket_joint(
        check_world(L)->w,
        (uint32_t)luaL_checkinteger(L, 2),
        (uint32_t)luaL_checkinteger(L, 3),
        (float)luaL_optnumber(L, 4, 0.0),
        (float)luaL_optnumber(L, 5, 0.0),
        (float)luaL_optnumber(L, 6, 0.0),
        (float)luaL_optnumber(L, 7, 0.0),
        (float)luaL_optnumber(L, 8, 0.0),
        (float)luaL_optnumber(L, 9, 0.0));
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_remove_rigid_joint(lua_State* L) {
    lua_pushboolean(L, rime_world_remove_rigid_joint(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)) != 0);
    return 1;
}

static int l_rigid_joint_count(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_world_rigid_joint_count(check_world(L)->w));
    return 1;
}

static int l_raycast_all(lua_State* L) {
    uint32_t cap = (uint32_t)luaL_optinteger(L, 9, 16);
    if (cap == 0 || cap > 256) cap = 16;
    RimeRayHit* hits = (RimeRayHit*)calloc(cap, sizeof(RimeRayHit));
    if (!hits) {
        lua_pushnil(L);
        return 1;
    }
    uint32_t n = rime_world_raycast_all(check_world(L)->w,
        (float)luaL_checknumber(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5), (float)luaL_checknumber(L, 6), (float)luaL_checknumber(L, 7),
        (float)luaL_checknumber(L, 8), hits, cap);
    lua_newtable(L);
    for (uint32_t k = 0; k < n; ++k) {
        lua_newtable(L);
        lua_pushinteger(L, (lua_Integer)hits[k].handle);
        lua_setfield(L, -2, "handle");
        lua_pushnumber(L, (lua_Number)hits[k].t);
        lua_setfield(L, -2, "t");
        lua_pushnumber(L, (lua_Number)hits[k].px);
        lua_setfield(L, -2, "px");
        lua_pushnumber(L, (lua_Number)hits[k].py);
        lua_setfield(L, -2, "py");
        lua_pushnumber(L, (lua_Number)hits[k].pz);
        lua_setfield(L, -2, "pz");
        lua_pushnumber(L, (lua_Number)hits[k].nx);
        lua_setfield(L, -2, "nx");
        lua_pushnumber(L, (lua_Number)hits[k].ny);
        lua_setfield(L, -2, "ny");
        lua_pushnumber(L, (lua_Number)hits[k].nz);
        lua_setfield(L, -2, "nz");
        lua_rawseti(L, -2, (lua_Integer)(k + 1));
    }
    free(hits);
    return 1;
}

static int l_overlap_sphere(lua_State* L) {
    uint32_t cap = (uint32_t)luaL_optinteger(L, 6, 16);
    if (cap == 0 || cap > 256) cap = 16;
    uint32_t* ids = (uint32_t*)calloc(cap, sizeof(uint32_t));
    if (!ids) {
        lua_pushnil(L);
        return 1;
    }
    uint32_t n = rime_world_overlap_sphere(check_world(L)->w,
        (float)luaL_checknumber(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5), ids, cap);
    lua_newtable(L);
    for (uint32_t k = 0; k < n; ++k) {
        lua_pushinteger(L, (lua_Integer)ids[k]);
        lua_rawseti(L, -2, (lua_Integer)(k + 1));
    }
    free(ids);
    return 1;
}

static int l_event_info_count(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_world_event_info_count(check_world(L)->w));
    return 1;
}

static int l_event_info(lua_State* L) {
    RimeEventInfo e;
    if (!rime_world_event_info(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), &e)) {
        lua_pushnil(L);
        return 1;
    }
    lua_newtable(L);
    lua_pushinteger(L, (lua_Integer)e.kind);
    lua_setfield(L, -2, "kind");
    lua_pushinteger(L, (lua_Integer)e.body_a);
    lua_setfield(L, -2, "body_a");
    lua_pushinteger(L, (lua_Integer)e.body_b);
    lua_setfield(L, -2, "body_b");
    lua_pushnumber(L, (lua_Number)e.normal_impulse);
    lua_setfield(L, -2, "normal_impulse");
    return 1;
}

static int l_snapshot(lua_State* L) {
    uint32_t size = rime_world_snapshot_size(check_world(L)->w);
    if (size == 0) {
        lua_pushnil(L);
        return 1;
    }
    uint8_t* buf = (uint8_t*)malloc(size);
    if (!buf) {
        lua_pushnil(L);
        return 1;
    }
    uint32_t written = rime_world_snapshot(check_world(L)->w, buf, size);
    if (written != size) {
        free(buf);
        lua_pushnil(L);
        return 1;
    }
    lua_pushlstring(L, (const char*)buf, size);
    free(buf);
    return 1;
}

static int l_restore(lua_State* L) {
    size_t len = 0;
    const char* data = luaL_checklstring(L, 2, &len);
    lua_pushboolean(L, rime_world_restore(check_world(L)->w, (const uint8_t*)data, (uint32_t)len) != 0);
    return 1;
}

static int l_abi_version(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_abi_version());
    return 1;
}

static int l_remove_body(lua_State* L) {
    lua_pushboolean(L, rime_world_remove_body(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)) != 0);
    return 1;
}

static int l_exists(lua_State* L) {
    lua_pushboolean(L, rime_body_exists(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)) != 0);
    return 1;
}

static int l_body_count(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_world_body_count(check_world(L)->w));
    return 1;
}

static int l_memory_usage(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_world_memory_usage(check_world(L)->w));
    return 1;
}

static int push_contact(lua_State* L, const RimeContact* c) {
    lua_createtable(L, 0, 11);
    lua_pushinteger(L, (lua_Integer)c->body_a);
    lua_setfield(L, -2, "a");
    lua_pushinteger(L, (lua_Integer)c->body_b);
    lua_setfield(L, -2, "b");
    lua_pushnumber(L, c->nx);
    lua_setfield(L, -2, "nx");
    lua_pushnumber(L, c->ny);
    lua_setfield(L, -2, "ny");
    lua_pushnumber(L, c->nz);
    lua_setfield(L, -2, "nz");
    lua_pushnumber(L, c->px);
    lua_setfield(L, -2, "px");
    lua_pushnumber(L, c->py);
    lua_setfield(L, -2, "py");
    lua_pushnumber(L, c->pz);
    lua_setfield(L, -2, "pz");
    lua_pushnumber(L, c->penetration);
    lua_setfield(L, -2, "penetration");
    lua_pushnumber(L, c->normal_impulse);
    lua_setfield(L, -2, "normal_impulse");
    lua_pushnumber(L, c->tangent_impulse);
    lua_setfield(L, -2, "tangent_impulse");
    return 1;
}

static int l_event_count(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_world_event_count(check_world(L)->w));
    return 1;
}

static int l_get_event(lua_State* L) {
    RimeContact c;
    if (!rime_world_get_event(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), &c)) {
        lua_pushnil(L);
        return 1;
    }
    return push_contact(L, &c);
}

static int l_contact_count(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_world_contact_count(check_world(L)->w));
    return 1;
}

static int l_get_contact(lua_State* L) {
    RimeContact c;
    if (!rime_world_get_contact(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), &c)) {
        lua_pushnil(L);
        return 1;
    }
    return push_contact(L, &c);
}

static int l_set_position(lua_State* L) {
    rime_body_set_position(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4), (float)luaL_checknumber(L, 5));
    return 0;
}

static int l_get_position(lua_State* L) {
    float v[3];
    rime_body_get_position(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), v);
    lua_pushnumber(L, v[0]);
    lua_pushnumber(L, v[1]);
    lua_pushnumber(L, v[2]);
    return 3;
}

static int l_set_rotation(lua_State* L) {
    rime_body_set_rotation(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4), (float)luaL_checknumber(L, 5), (float)luaL_checknumber(L, 6));
    return 0;
}

static int l_get_rotation(lua_State* L) {
    float v[4];
    rime_body_get_rotation(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), v);
    lua_pushnumber(L, v[0]);
    lua_pushnumber(L, v[1]);
    lua_pushnumber(L, v[2]);
    lua_pushnumber(L, v[3]);
    return 4;
}

static int l_set_velocity(lua_State* L) {
    rime_body_set_velocity(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4), (float)luaL_checknumber(L, 5));
    return 0;
}

static int l_get_velocity(lua_State* L) {
    float v[3];
    rime_body_get_velocity(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), v);
    lua_pushnumber(L, v[0]);
    lua_pushnumber(L, v[1]);
    lua_pushnumber(L, v[2]);
    return 3;
}

static int l_set_angular_velocity(lua_State* L) {
    rime_body_set_angular_velocity(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4), (float)luaL_checknumber(L, 5));
    return 0;
}

static int l_get_angular_velocity(lua_State* L) {
    float v[3];
    rime_body_get_angular_velocity(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), v);
    lua_pushnumber(L, v[0]);
    lua_pushnumber(L, v[1]);
    lua_pushnumber(L, v[2]);
    return 3;
}

static int l_set_friction(lua_State* L) {
    rime_body_set_friction(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3));
    return 0;
}

static int l_get_friction(lua_State* L) {
    lua_pushnumber(L, rime_body_get_friction(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}

static int l_set_restitution(lua_State* L) {
    rime_body_set_restitution(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3));
    return 0;
}

static int l_get_restitution(lua_State* L) {
    lua_pushnumber(L, rime_body_get_restitution(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}

static int l_set_linear_damping(lua_State* L) {
    rime_body_set_linear_damping(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3));
    return 0;
}

static int l_set_angular_damping(lua_State* L) {
    rime_body_set_angular_damping(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3));
    return 0;
}

static int l_set_gravity_scale(lua_State* L) {
    rime_body_set_gravity_scale(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3));
    return 0;
}

static int l_set_charge(lua_State* L) {
    rime_body_set_charge(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3));
    return 0;
}

static int l_get_charge(lua_State* L) {
    lua_pushnumber(L, rime_body_get_charge(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}

static int l_set_drag(lua_State* L) {
    rime_body_set_drag(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4));
    return 0;
}

static int l_get_drag_coefficient(lua_State* L) {
    lua_pushnumber(L, rime_body_get_drag_coefficient(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}

static int l_get_drag_area(lua_State* L) {
    lua_pushnumber(L, rime_body_get_drag_area(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}

static int l_apply_impulse(lua_State* L) {
    rime_body_apply_impulse(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2),
        (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4), (float)luaL_checknumber(L, 5),
        (float)luaL_checknumber(L, 6), (float)luaL_checknumber(L, 7), (float)luaL_checknumber(L, 8));
    return 0;
}

static int l_apply_force(lua_State* L) {
    rime_body_apply_force(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2),
        (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4), (float)luaL_checknumber(L, 5),
        (float)luaL_checknumber(L, 6), (float)luaL_checknumber(L, 7), (float)luaL_checknumber(L, 8));
    return 0;
}

static int l_set_user_data(lua_State* L) {
    rime_body_set_user_data(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (uint64_t)luaL_checkinteger(L, 3));
    return 0;
}

static int l_get_user_data(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_body_get_user_data(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}

static int l_get_mass(lua_State* L) {
    lua_pushnumber(L, rime_body_get_mass(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}

static int l_is_sleeping(lua_State* L) {
    lua_pushboolean(L, rime_body_is_sleeping(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)) != 0);
    return 1;
}

static int l_wake(lua_State* L) {
    rime_body_wake(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2));
    return 0;
}

static int l_set_static_friction(lua_State* L) {
    rime_body_set_static_friction(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3));
    return 0;
}

static int l_get_static_friction(lua_State* L) {
    lua_pushnumber(L, rime_body_get_static_friction(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}

static int l_set_rolling_friction(lua_State* L) {
    rime_body_set_rolling_friction(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3));
    return 0;
}

static int l_get_rolling_friction(lua_State* L) {
    lua_pushnumber(L, rime_body_get_rolling_friction(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}

static int l_set_ccd_enabled(lua_State* L) {
    rime_body_set_ccd_enabled(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), lua_toboolean(L, 3) ? 1u : 0u);
    return 0;
}

static int l_get_ccd_enabled(lua_State* L) {
    lua_pushboolean(L, rime_body_get_ccd_enabled(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)) != 0);
    return 1;
}

static int l_set_sensor(lua_State* L) {
    rime_body_set_sensor(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), lua_toboolean(L, 3) ? 1u : 0u);
    return 0;
}

static int l_is_sensor(lua_State* L) {
    lua_pushboolean(L, rime_body_is_sensor(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)) != 0);
    return 1;
}

static int l_set_filter(lua_State* L) {
    rime_body_set_filter(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2),
        (uint32_t)luaL_optnumber(L, 3, 1.0), (uint32_t)luaL_optnumber(L, 4, 65535.0));
    return 0;
}

static int l_get_filter_group(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_body_get_filter_group(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}

static int l_get_filter_mask(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_body_get_filter_mask(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}

static int l_get_aabb(lua_State* L) {
    float out[6];
    rime_body_get_aabb(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), out);
    for (int i = 0; i < 6; i++) {
        lua_pushnumber(L, (lua_Number)out[i]);
    }
    return 6;
}

static int l_raycast(lua_State* L) {
    RimeRayHit hit;
    uint32_t ok = rime_world_raycast(check_world(L)->w,
        (float)luaL_checknumber(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5), (float)luaL_checknumber(L, 6), (float)luaL_checknumber(L, 7),
        (float)luaL_checknumber(L, 8), &hit);
    if (!ok) {
        lua_pushnil(L);
        return 1;
    }
    lua_newtable(L);
    lua_pushinteger(L, (lua_Integer)hit.handle);
    lua_setfield(L, -2, "handle");
    lua_pushnumber(L, (lua_Number)hit.t);
    lua_setfield(L, -2, "t");
    lua_pushnumber(L, (lua_Number)hit.px);
    lua_setfield(L, -2, "px");
    lua_pushnumber(L, (lua_Number)hit.py);
    lua_setfield(L, -2, "py");
    lua_pushnumber(L, (lua_Number)hit.pz);
    lua_setfield(L, -2, "pz");
    lua_pushnumber(L, (lua_Number)hit.nx);
    lua_setfield(L, -2, "nx");
    lua_pushnumber(L, (lua_Number)hit.ny);
    lua_setfield(L, -2, "ny");
    lua_pushnumber(L, (lua_Number)hit.nz);
    lua_setfield(L, -2, "nz");
    return 1;
}

static int l_point_query(lua_State* L) {
    RimePointHit hit;
    uint32_t ok = rime_world_point_query(check_world(L)->w,
        (float)luaL_checknumber(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4), &hit);
    if (!ok) {
        lua_pushnil(L);
        return 1;
    }
    lua_newtable(L);
    lua_pushinteger(L, (lua_Integer)hit.handle);
    lua_setfield(L, -2, "handle");
    lua_pushnumber(L, (lua_Number)hit.distance);
    lua_setfield(L, -2, "distance");
    lua_pushnumber(L, (lua_Number)hit.px);
    lua_setfield(L, -2, "px");
    lua_pushnumber(L, (lua_Number)hit.py);
    lua_setfield(L, -2, "py");
    lua_pushnumber(L, (lua_Number)hit.pz);
    lua_setfield(L, -2, "pz");
    lua_pushnumber(L, (lua_Number)hit.nx);
    lua_setfield(L, -2, "nx");
    lua_pushnumber(L, (lua_Number)hit.ny);
    lua_setfield(L, -2, "ny");
    lua_pushnumber(L, (lua_Number)hit.nz);
    lua_setfield(L, -2, "nz");
    return 1;
}

static int l_add_distance_joint(lua_State* L) {
    uint32_t handle = rime_world_add_distance_joint(check_world(L)->w,
        (uint32_t)luaL_checkinteger(L, 2), (uint32_t)luaL_checkinteger(L, 3),
        (float)luaL_optnumber(L, 5, 0.0), (float)luaL_optnumber(L, 6, 0.0), (float)luaL_optnumber(L, 7, 0.0),
        (float)luaL_optnumber(L, 8, 0.0), (float)luaL_optnumber(L, 9, 0.0), (float)luaL_optnumber(L, 10, 0.0),
        (float)luaL_checknumber(L, 4), (float)luaL_optnumber(L, 11, 0.0), (float)luaL_optnumber(L, 12, 0.0));
    lua_pushinteger(L, (lua_Integer)handle);
    return 1;
}

static int l_remove_distance_joint(lua_State* L) {
    lua_pushboolean(L, rime_world_remove_distance_joint(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)) != 0);
    return 1;
}

static int l_joint_count(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_world_joint_count(check_world(L)->w));
    return 1;
}

static int l_get_joint_info(lua_State* L) {
    RimeJointInfo info;
    if (!rime_world_get_joint_info(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), &info)) {
        lua_pushnil(L);
        return 1;
    }
    lua_createtable(L, 0, 4);
    lua_pushinteger(L, (lua_Integer)info.body_a);
    lua_setfield(L, -2, "a");
    lua_pushinteger(L, (lua_Integer)info.body_b);
    lua_setfield(L, -2, "b");
    lua_pushnumber(L, info.length);
    lua_setfield(L, -2, "length");
    lua_pushnumber(L, info.distance);
    lua_setfield(L, -2, "distance");
    return 1;
}

/* 0.7.0: 真实物理场、材料库与弹簧关节 */
#define RIME_LUA_WORLD_FN(name, cfn) \
    static int l_##name(lua_State* L) { cfn(check_world(L)->w, (float)luaL_checknumber(L, 2)); return 0; }
#define RIME_LUA_WORLD_GET_FN(name, cfn) \
    static int l_##name(lua_State* L) { lua_pushnumber(L, cfn(check_world(L)->w)); return 1; }
#define RIME_LUA_WORLD_BOOL_FN(name, cfn) \
    static int l_##name(lua_State* L) { cfn(check_world(L)->w, lua_toboolean(L, 2) ? 1u : 0u); return 0; }
#define RIME_LUA_WORLD_BOOL_GET_FN(name, cfn) \
    static int l_##name(lua_State* L) { lua_pushboolean(L, cfn(check_world(L)->w) != 0); return 1; }
#define RIME_LUA_BODY_FN(name, cfn) \
    static int l_##name(lua_State* L) { cfn(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), (float)luaL_checknumber(L, 3)); return 0; }
#define RIME_LUA_BODY_GET_FN(name, cfn) \
    static int l_##name(lua_State* L) { lua_pushnumber(L, cfn(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2))); return 1; }
#define RIME_LUA_VEC3_SET(name, cfn) \
    static int l_##name(lua_State* L) { cfn(check_world(L)->w, (float)luaL_checknumber(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4)); return 0; }
#define RIME_LUA_VEC3_GET(name, cfn) \
    static int l_##name(lua_State* L) { float v[3]; cfn(check_world(L)->w, v); lua_pushnumber(L, v[0]); lua_pushnumber(L, v[1]); lua_pushnumber(L, v[2]); return 3; }

RIME_LUA_VEC3_SET(set_wind, rime_world_set_wind)
RIME_LUA_VEC3_GET(get_wind, rime_world_get_wind)
RIME_LUA_WORLD_FN(set_air_viscosity, rime_world_set_air_viscosity)
RIME_LUA_WORLD_GET_FN(get_air_viscosity, rime_world_get_air_viscosity)
RIME_LUA_WORLD_BOOL_FN(set_magnus_enabled, rime_world_set_magnus_enabled)
RIME_LUA_WORLD_BOOL_GET_FN(get_magnus_enabled, rime_world_get_magnus_enabled)
RIME_LUA_WORLD_FN(set_magnus_coefficient, rime_world_set_magnus_coefficient)
RIME_LUA_WORLD_GET_FN(get_magnus_coefficient, rime_world_get_magnus_coefficient)
RIME_LUA_WORLD_BOOL_FN(set_atmosphere_enabled, rime_world_set_atmosphere_enabled)
RIME_LUA_WORLD_BOOL_GET_FN(get_atmosphere_enabled, rime_world_get_atmosphere_enabled)
RIME_LUA_WORLD_FN(set_fluid_viscosity, rime_world_set_fluid_viscosity)
RIME_LUA_WORLD_GET_FN(get_fluid_viscosity, rime_world_get_fluid_viscosity)
RIME_LUA_VEC3_SET(set_fluid_flow, rime_world_set_fluid_flow)
RIME_LUA_VEC3_GET(get_fluid_flow, rime_world_get_fluid_flow)
RIME_LUA_WORLD_BOOL_FN(set_added_mass_enabled, rime_world_set_added_mass_enabled)
RIME_LUA_WORLD_BOOL_GET_FN(get_added_mass_enabled, rime_world_get_added_mass_enabled)
RIME_LUA_VEC3_SET(set_frame_omega, rime_world_set_frame_omega)
RIME_LUA_VEC3_GET(get_frame_omega, rime_world_get_frame_omega)
RIME_LUA_VEC3_SET(set_frame_origin, rime_world_set_frame_origin)
RIME_LUA_VEC3_GET(get_frame_origin, rime_world_get_frame_origin)
static int l_set_fixed_substeps(lua_State* L) {
    rime_world_set_fixed_substeps(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2));
    return 0;
}
static int l_get_fixed_substeps(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_world_get_fixed_substeps(check_world(L)->w));
    return 1;
}
static int l_set_material(lua_State* L) {
    lua_pushboolean(L, rime_body_set_material(check_world(L)->w,
        (uint32_t)luaL_checkinteger(L, 2), (uint32_t)luaL_checkinteger(L, 3)) != 0);
    return 1;
}
static int l_get_material(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_body_get_material(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)));
    return 1;
}
RIME_LUA_BODY_FN(set_restitution_threshold, rime_body_set_restitution_threshold)
RIME_LUA_BODY_GET_FN(get_restitution_threshold, rime_body_get_restitution_threshold)
RIME_LUA_BODY_FN(set_restitution_decay, rime_body_set_restitution_decay)
RIME_LUA_BODY_GET_FN(get_restitution_decay, rime_body_get_restitution_decay)
RIME_LUA_BODY_FN(set_stribeck_velocity, rime_body_set_stribeck_velocity)
RIME_LUA_BODY_GET_FN(get_stribeck_velocity, rime_body_get_stribeck_velocity)
RIME_LUA_BODY_FN(set_magnus_factor, rime_body_set_magnus_factor)
RIME_LUA_BODY_GET_FN(get_magnus_factor, rime_body_get_magnus_factor)

/* 0.8.0: motion optimization, 5 physical laws and thermal state */
RIME_LUA_WORLD_BOOL_FN(set_motion_optimization_enabled, rime_world_set_motion_optimization_enabled)
RIME_LUA_WORLD_BOOL_GET_FN(get_motion_optimization_enabled, rime_world_get_motion_optimization_enabled)
RIME_LUA_WORLD_FN(set_max_speed, rime_world_set_max_speed)
RIME_LUA_WORLD_GET_FN(get_max_speed, rime_world_get_max_speed)
RIME_LUA_WORLD_BOOL_FN(set_gyroscopic_enabled, rime_world_set_gyroscopic_enabled)
RIME_LUA_WORLD_BOOL_GET_FN(get_gyroscopic_enabled, rime_world_get_gyroscopic_enabled)
RIME_LUA_WORLD_BOOL_FN(set_bernoulli_enabled, rime_world_set_bernoulli_enabled)
RIME_LUA_WORLD_BOOL_GET_FN(get_bernoulli_enabled, rime_world_get_bernoulli_enabled)
RIME_LUA_VEC3_SET(set_flow_gradient, rime_world_set_flow_gradient)
RIME_LUA_VEC3_GET(get_flow_gradient, rime_world_get_flow_gradient)
RIME_LUA_WORLD_FN(set_gas_temperature, rime_world_set_gas_temperature)
RIME_LUA_WORLD_GET_FN(get_gas_temperature, rime_world_get_gas_temperature)
RIME_LUA_WORLD_BOOL_FN(set_thermal_enabled, rime_world_set_thermal_enabled)
RIME_LUA_WORLD_BOOL_GET_FN(get_thermal_enabled, rime_world_get_thermal_enabled)
RIME_LUA_WORLD_FN(set_ambient_temperature, rime_world_set_ambient_temperature)
RIME_LUA_WORLD_GET_FN(get_ambient_temperature, rime_world_get_ambient_temperature)
RIME_LUA_WORLD_BOOL_FN(set_radiation_enabled, rime_world_set_radiation_enabled)
RIME_LUA_WORLD_BOOL_GET_FN(get_radiation_enabled, rime_world_get_radiation_enabled)
RIME_LUA_BODY_FN(set_temperature, rime_body_set_temperature)
RIME_LUA_BODY_GET_FN(get_temperature, rime_body_get_temperature)
RIME_LUA_BODY_FN(set_heat_capacity, rime_body_set_heat_capacity)
RIME_LUA_BODY_GET_FN(get_heat_capacity, rime_body_get_heat_capacity)
RIME_LUA_BODY_FN(set_heat_transfer, rime_body_set_heat_transfer)
RIME_LUA_BODY_GET_FN(get_heat_transfer, rime_body_get_heat_transfer)
RIME_LUA_BODY_FN(set_emissivity, rime_body_set_emissivity)
RIME_LUA_BODY_GET_FN(get_emissivity, rime_body_get_emissivity)
RIME_LUA_BODY_GET_FN(get_kinetic_energy, rime_body_kinetic_energy)

static int l_add_spring_joint(lua_State* L) {
    RimeWorld* w = check_world(L)->w;
    uint32_t h = rime_world_add_spring_joint(w,
        (uint32_t)luaL_checkinteger(L, 2), (uint32_t)luaL_checkinteger(L, 3),
        (float)luaL_optnumber(L, 4, 0.0), (float)luaL_optnumber(L, 5, 0.0), (float)luaL_optnumber(L, 6, 0.0),
        (float)luaL_optnumber(L, 7, 0.0), (float)luaL_optnumber(L, 8, 0.0), (float)luaL_optnumber(L, 9, 0.0),
        (float)luaL_checknumber(L, 10), (float)luaL_checknumber(L, 11), (float)luaL_checknumber(L, 12),
        (float)luaL_optnumber(L, 13, 0.0), (float)luaL_optnumber(L, 14, 0.0));
    lua_pushinteger(L, (lua_Integer)h);
    return 1;
}
static int l_remove_spring_joint(lua_State* L) {
    lua_pushboolean(L, rime_world_remove_spring_joint(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)) != 0);
    return 1;
}
static int l_spring_count(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_world_spring_count(check_world(L)->w));
    return 1;
}
static int l_get_spring_info(lua_State* L) {
    RimeSpringInfo info;
    if (!rime_world_get_spring_info(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2), &info)) {
        lua_pushnil(L);
        return 1;
    }
    lua_createtable(L, 0, 5);
    lua_pushinteger(L, (lua_Integer)info.body_a); lua_setfield(L, -2, "a");
    lua_pushinteger(L, (lua_Integer)info.body_b); lua_setfield(L, -2, "b");
    lua_pushnumber(L, info.length); lua_setfield(L, -2, "length");
    lua_pushnumber(L, info.distance); lua_setfield(L, -2, "distance");
    lua_pushnumber(L, info.force); lua_setfield(L, -2, "force");
    return 1;
}


// ============ 1.0.0 新增：完整形状族 / 铰链滑动关节 / 并行 / 调试 / 原点重定位 / 补齐 0.9 查询 ============

static int l_set_field_cutoff(lua_State* L) {
    rime_world_set_field_cutoff(check_world(L)->w, (float)luaL_checknumber(L, 2));
    return 0;
}

static int l_get_field_cutoff(lua_State* L) {
    lua_pushnumber(L, rime_world_get_field_cutoff(check_world(L)->w));
    return 1;
}

static int l_last_step_dt_clamped(lua_State* L) {
    lua_pushboolean(L, rime_world_last_step_dt_clamped(check_world(L)->w) != 0);
    return 1;
}

static int l_overlap_aabb(lua_State* L) {
    uint32_t cap = (uint32_t)luaL_optinteger(L, 9, 32);
    if (cap == 0 || cap > 512) cap = 32;
    uint32_t* ids = (uint32_t*)calloc(cap, sizeof(uint32_t));
    if (!ids) { lua_pushnil(L); return 1; }
    uint32_t n = rime_world_overlap_aabb(check_world(L)->w,
        (float)luaL_checknumber(L, 2), (float)luaL_checknumber(L, 3), (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5), (float)luaL_checknumber(L, 6), (float)luaL_checknumber(L, 7),
        ids, cap);
    lua_createtable(L, (int)n, 0);
    for (uint32_t i = 0; i < n; ++i) {
        lua_pushinteger(L, (lua_Integer)ids[i]);
        lua_rawseti(L, -2, (int)i + 1);
    }
    free(ids);
    return 1;
}

static int l_add_cylinder(lua_State* L) {
    uint32_t id = rime_world_add_cylinder(
        check_world(L)->w,
        (float)luaL_checknumber(L, 2),
        (float)luaL_checknumber(L, 3),
        (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5),
        (float)luaL_checknumber(L, 6),
        (float)luaL_checknumber(L, 7),
        (float)luaL_optnumber(L, 8, 1.0),
        (float)luaL_optnumber(L, 9, 0.0),
        (float)luaL_optnumber(L, 10, 0.0),
        (float)luaL_optnumber(L, 11, 0.0),
        (uint32_t)luaL_optinteger(L, 12, RIME_DYNAMIC));
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_add_hull_asset(lua_State* L) {
    luaL_checktype(L, 2, LUA_TTABLE);
    size_t n = lua_rawlen(L, 2);
    if (n < 12 || (n % 3) != 0 || n > 12288) { lua_pushinteger(L, 0); return 1; }
    float* pts = (float*)malloc(n * sizeof(float));
    if (!pts) { lua_pushinteger(L, 0); return 1; }
    for (size_t i = 0; i < n; ++i) {
        lua_rawgeti(L, 2, (lua_Integer)i + 1);
        pts[i] = (float)lua_tonumber(L, -1);
        lua_pop(L, 1);
    }
    uint32_t id = rime_world_add_hull_asset(check_world(L)->w, pts, (uint32_t)(n / 3));
    free(pts);
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_add_hull(lua_State* L) {
    uint32_t id = rime_world_add_hull(
        check_world(L)->w,
        (uint32_t)luaL_checkinteger(L, 2),
        (float)luaL_checknumber(L, 3),
        (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5),
        (float)luaL_checknumber(L, 6),
        (float)luaL_optnumber(L, 7, 1.0),
        (float)luaL_optnumber(L, 8, 0.0),
        (float)luaL_optnumber(L, 9, 0.0),
        (float)luaL_optnumber(L, 10, 0.0),
        (uint32_t)luaL_optinteger(L, 11, RIME_DYNAMIC));
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_add_mesh_asset(lua_State* L) {
    luaL_checktype(L, 2, LUA_TTABLE);
    luaL_checktype(L, 3, LUA_TTABLE);
    size_t vn = lua_rawlen(L, 2);
    size_t in = lua_rawlen(L, 3);
    if (vn < 9 || (vn % 3) != 0 || in < 3 || (in % 3) != 0) { lua_pushinteger(L, 0); return 1; }
    float* verts = (float*)malloc(vn * sizeof(float));
    uint32_t* idx = (uint32_t*)malloc(in * sizeof(uint32_t));
    if (!verts || !idx) { free(verts); free(idx); lua_pushinteger(L, 0); return 1; }
    for (size_t i = 0; i < vn; ++i) {
        lua_rawgeti(L, 2, (lua_Integer)i + 1);
        verts[i] = (float)lua_tonumber(L, -1);
        lua_pop(L, 1);
    }
    for (size_t i = 0; i < in; ++i) {
        lua_rawgeti(L, 3, (lua_Integer)i + 1);
        lua_Integer v = lua_tointeger(L, -1);
        idx[i] = v < 0 ? 0u : (uint32_t)v;
        lua_pop(L, 1);
    }
    uint32_t id = rime_world_add_mesh_asset(check_world(L)->w, verts, (uint32_t)(vn / 3), idx, (uint32_t)in);
    free(verts);
    free(idx);
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_add_mesh(lua_State* L) {
    uint32_t id = rime_world_add_mesh(
        check_world(L)->w,
        (uint32_t)luaL_checkinteger(L, 2),
        (float)luaL_checknumber(L, 3),
        (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5),
        (float)luaL_optnumber(L, 6, 1.0),
        (float)luaL_optnumber(L, 7, 0.0),
        (float)luaL_optnumber(L, 8, 0.0),
        (float)luaL_optnumber(L, 9, 0.0),
        (uint32_t)luaL_optinteger(L, 10, RIME_STATIC));
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_add_compound_asset(lua_State* L) {
    luaL_checktype(L, 2, LUA_TTABLE);
    size_t n = lua_rawlen(L, 2);
    if (n < 11 || (n % 11) != 0 || n > 11 * 64) { lua_pushinteger(L, 0); return 1; }
    float* parts = (float*)malloc(n * sizeof(float));
    if (!parts) { lua_pushinteger(L, 0); return 1; }
    for (size_t i = 0; i < n; ++i) {
        lua_rawgeti(L, 2, (lua_Integer)i + 1);
        parts[i] = (float)lua_tonumber(L, -1);
        lua_pop(L, 1);
    }
    uint32_t id = rime_world_add_compound_asset(check_world(L)->w, parts, (uint32_t)(n / 11));
    free(parts);
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_add_compound(lua_State* L) {
    uint32_t id = rime_world_add_compound(
        check_world(L)->w,
        (uint32_t)luaL_checkinteger(L, 2),
        (float)luaL_checknumber(L, 3),
        (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5),
        (float)luaL_checknumber(L, 6),
        (float)luaL_checknumber(L, 7),
        (float)luaL_checknumber(L, 8),
        (float)luaL_checknumber(L, 9),
        (float)luaL_optnumber(L, 10, 1.0),
        (float)luaL_optnumber(L, 11, 0.0),
        (float)luaL_optnumber(L, 12, 0.0),
        (float)luaL_optnumber(L, 13, 0.0),
        (uint32_t)luaL_optinteger(L, 14, RIME_DYNAMIC));
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_add_hinge_joint(lua_State* L) {
    uint32_t id = rime_world_add_hinge_joint(
        check_world(L)->w,
        (uint32_t)luaL_checkinteger(L, 2),
        (uint32_t)luaL_checkinteger(L, 3),
        (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5),
        (float)luaL_checknumber(L, 6),
        (float)luaL_checknumber(L, 7),
        (float)luaL_checknumber(L, 8),
        (float)luaL_checknumber(L, 9),
        (float)luaL_checknumber(L, 10),
        (float)luaL_checknumber(L, 11),
        (float)luaL_checknumber(L, 12));
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_configure_hinge(lua_State* L) {
    uint32_t ok = rime_world_configure_hinge(
        check_world(L)->w,
        (uint32_t)luaL_checkinteger(L, 2),
        lua_toboolean(L, 3) ? 1u : 0u,
        (float)luaL_optnumber(L, 4, 0.0),
        (float)luaL_optnumber(L, 5, 0.0),
        lua_toboolean(L, 6) ? 1u : 0u,
        (float)luaL_optnumber(L, 7, 0.0),
        (float)luaL_optnumber(L, 8, 0.0));
    lua_pushboolean(L, ok != 0);
    return 1;
}

static int l_remove_hinge_joint(lua_State* L) {
    lua_pushboolean(L, rime_world_remove_hinge_joint(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)) != 0);
    return 1;
}

static int l_hinge_joint_count(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_world_hinge_joint_count(check_world(L)->w));
    return 1;
}

static int l_add_slider_joint(lua_State* L) {
    uint32_t id = rime_world_add_slider_joint(
        check_world(L)->w,
        (uint32_t)luaL_checkinteger(L, 2),
        (uint32_t)luaL_checkinteger(L, 3),
        (float)luaL_checknumber(L, 4),
        (float)luaL_checknumber(L, 5),
        (float)luaL_checknumber(L, 6),
        (float)luaL_checknumber(L, 7),
        (float)luaL_checknumber(L, 8),
        (float)luaL_checknumber(L, 9),
        (float)luaL_checknumber(L, 10),
        (float)luaL_checknumber(L, 11),
        (float)luaL_checknumber(L, 12));
    lua_pushinteger(L, (lua_Integer)id);
    return 1;
}

static int l_configure_slider(lua_State* L) {
    uint32_t ok = rime_world_configure_slider(
        check_world(L)->w,
        (uint32_t)luaL_checkinteger(L, 2),
        lua_toboolean(L, 3) ? 1u : 0u,
        (float)luaL_optnumber(L, 4, 0.0),
        (float)luaL_optnumber(L, 5, 0.0),
        lua_toboolean(L, 6) ? 1u : 0u,
        (float)luaL_optnumber(L, 7, 0.0),
        (float)luaL_optnumber(L, 8, 0.0));
    lua_pushboolean(L, ok != 0);
    return 1;
}

static int l_remove_slider_joint(lua_State* L) {
    lua_pushboolean(L, rime_world_remove_slider_joint(check_world(L)->w, (uint32_t)luaL_checkinteger(L, 2)) != 0);
    return 1;
}

static int l_slider_joint_count(lua_State* L) {
    lua_pushinteger(L, (lua_Integer)rime_world_slider_joint_count(check_world(L)->w));
    return 1;
}

static int l_set_parallel(lua_State* L) {
    rime_world_set_parallel(check_world(L)->w,
        lua_toboolean(L, 2) ? 1u : 0u,
        (uint32_t)luaL_optinteger(L, 3, 0));
    return 0;
}

static int l_rebase(lua_State* L) {
    rime_world_rebase(check_world(L)->w,
        (float)luaL_checknumber(L, 2),
        (float)luaL_checknumber(L, 3),
        (float)luaL_checknumber(L, 4));
    return 0;
}

static int l_debug_lines(lua_State* L) {
    uint32_t cap = (uint32_t)luaL_optinteger(L, 2, 4096);
    if (cap < 6) cap = 4096;
    if (cap > 262144) cap = 262144;
    float* buf = (float*)malloc((size_t)cap * sizeof(float));
    if (!buf) { lua_pushnil(L); return 1; }
    uint32_t n = rime_world_debug_lines(check_world(L)->w, buf, cap);
    if (n >= cap) {
        uint32_t cap2 = cap * 2;
        float* buf2 = (float*)realloc(buf, (size_t)cap2 * sizeof(float));
        if (buf2) {
            buf = buf2;
            n = rime_world_debug_lines(check_world(L)->w, buf, cap2);
            cap = cap2;
        }
    }
    if (n > cap) n = cap;
    lua_createtable(L, (int)n, 0);
    for (uint32_t i = 0; i < n; ++i) {
        lua_pushnumber(L, buf[i]);
        lua_rawseti(L, -2, (int)i + 1);
    }
    free(buf);
    return 1;
}

static const luaL_Reg world_methods[] = {
    {"set_gravity", l_set_gravity},
    {"get_gravity", l_get_gravity},
    {"set_solver", l_set_solver},
    {"set_sleep_enabled", l_set_sleep_enabled},
    {"get_sleep_enabled", l_get_sleep_enabled},
    {"set_warm_start_enabled", l_set_warm_start_enabled},
    {"get_warm_start_enabled", l_get_warm_start_enabled},
    {"set_newtonian_gravity_enabled", l_set_newtonian_gravity_enabled},
    {"get_newtonian_gravity_enabled", l_get_newtonian_gravity_enabled},
    {"set_electromagnetic_enabled", l_set_electromagnetic_enabled},
    {"get_electromagnetic_enabled", l_get_electromagnetic_enabled},
    {"set_magnetic_field", l_set_magnetic_field},
    {"get_magnetic_field", l_get_magnetic_field},
    {"set_fluid", l_set_fluid},
    {"get_fluid_density", l_get_fluid_density},
    {"get_fluid_level", l_get_fluid_level},
    {"set_air_density", l_set_air_density},
    {"get_air_density", l_get_air_density},
    {"step", l_step},
    {"add_sphere", l_add_sphere},
    {"add_box", l_add_box},
    {"add_capsule", l_add_capsule},
    {"add_fixed_joint", l_add_fixed_joint},
    {"add_ball_socket_joint", l_add_ball_socket_joint},
    {"remove_rigid_joint", l_remove_rigid_joint},
    {"rigid_joint_count", l_rigid_joint_count},
    {"raycast_all", l_raycast_all},
    {"overlap_sphere", l_overlap_sphere},
    {"event_info_count", l_event_info_count},
    {"event_info", l_event_info},
    {"snapshot", l_snapshot},
    {"restore", l_restore},
    {"remove_body", l_remove_body},
    {"exists", l_exists},
    {"body_count", l_body_count},
    {"memory_usage", l_memory_usage},
    {"event_count", l_event_count},
    {"get_event", l_get_event},
    {"contact_count", l_contact_count},
    {"get_contact", l_get_contact},
    {"set_position", l_set_position},
    {"get_position", l_get_position},
    {"set_rotation", l_set_rotation},
    {"get_rotation", l_get_rotation},
    {"set_velocity", l_set_velocity},
    {"get_velocity", l_get_velocity},
    {"set_angular_velocity", l_set_angular_velocity},
    {"get_angular_velocity", l_get_angular_velocity},
    {"set_friction", l_set_friction},
    {"get_friction", l_get_friction},
    {"set_restitution", l_set_restitution},
    {"get_restitution", l_get_restitution},
    {"set_linear_damping", l_set_linear_damping},
    {"set_angular_damping", l_set_angular_damping},
    {"set_gravity_scale", l_set_gravity_scale},
    {"set_charge", l_set_charge},
    {"get_charge", l_get_charge},
    {"set_drag", l_set_drag},
    {"get_drag_coefficient", l_get_drag_coefficient},
    {"get_drag_area", l_get_drag_area},
    {"apply_impulse", l_apply_impulse},
    {"apply_force", l_apply_force},
    {"set_user_data", l_set_user_data},
    {"get_user_data", l_get_user_data},
    {"get_mass", l_get_mass},
    {"is_sleeping", l_is_sleeping},
    {"wake", l_wake},
    {"set_static_friction", l_set_static_friction},
    {"get_static_friction", l_get_static_friction},
    {"set_rolling_friction", l_set_rolling_friction},
    {"get_rolling_friction", l_get_rolling_friction},
    {"set_ccd_enabled", l_set_ccd_enabled},
    {"get_ccd_enabled", l_get_ccd_enabled},
    {"set_sensor", l_set_sensor},
    {"is_sensor", l_is_sensor},
    {"set_filter", l_set_filter},
    {"get_filter_group", l_get_filter_group},
    {"get_filter_mask", l_get_filter_mask},
    {"get_aabb", l_get_aabb},
    {"raycast", l_raycast},
    {"point_query", l_point_query},
    {"add_distance_joint", l_add_distance_joint},
    {"remove_distance_joint", l_remove_distance_joint},
    {"joint_count", l_joint_count},
    {"get_joint_info", l_get_joint_info},
    {"set_wind", l_set_wind},
    {"get_wind", l_get_wind},
    {"set_air_viscosity", l_set_air_viscosity},
    {"get_air_viscosity", l_get_air_viscosity},
    {"set_magnus_enabled", l_set_magnus_enabled},
    {"get_magnus_enabled", l_get_magnus_enabled},
    {"set_magnus_coefficient", l_set_magnus_coefficient},
    {"get_magnus_coefficient", l_get_magnus_coefficient},
    {"set_atmosphere_enabled", l_set_atmosphere_enabled},
    {"get_atmosphere_enabled", l_get_atmosphere_enabled},
    {"set_fluid_viscosity", l_set_fluid_viscosity},
    {"get_fluid_viscosity", l_get_fluid_viscosity},
    {"set_fluid_flow", l_set_fluid_flow},
    {"get_fluid_flow", l_get_fluid_flow},
    {"set_added_mass_enabled", l_set_added_mass_enabled},
    {"get_added_mass_enabled", l_get_added_mass_enabled},
    {"set_frame_omega", l_set_frame_omega},
    {"get_frame_omega", l_get_frame_omega},
    {"set_frame_origin", l_set_frame_origin},
    {"get_frame_origin", l_get_frame_origin},
    {"set_fixed_substeps", l_set_fixed_substeps},
    {"get_fixed_substeps", l_get_fixed_substeps},
    {"set_material", l_set_material},
    {"get_material", l_get_material},
    {"set_restitution_threshold", l_set_restitution_threshold},
    {"get_restitution_threshold", l_get_restitution_threshold},
    {"set_restitution_decay", l_set_restitution_decay},
    {"get_restitution_decay", l_get_restitution_decay},
    {"set_stribeck_velocity", l_set_stribeck_velocity},
    {"get_stribeck_velocity", l_get_stribeck_velocity},
    {"set_magnus_factor", l_set_magnus_factor},
    {"get_magnus_factor", l_get_magnus_factor},
    {"add_spring_joint", l_add_spring_joint},
    {"remove_spring_joint", l_remove_spring_joint},
    {"spring_count", l_spring_count},
    {"get_spring_info", l_get_spring_info},
    {"set_motion_optimization_enabled", l_set_motion_optimization_enabled},
    {"get_motion_optimization_enabled", l_get_motion_optimization_enabled},
    {"set_max_speed", l_set_max_speed},
    {"get_max_speed", l_get_max_speed},
    {"set_gyroscopic_enabled", l_set_gyroscopic_enabled},
    {"get_gyroscopic_enabled", l_get_gyroscopic_enabled},
    {"set_bernoulli_enabled", l_set_bernoulli_enabled},
    {"get_bernoulli_enabled", l_get_bernoulli_enabled},
    {"set_flow_gradient", l_set_flow_gradient},
    {"get_flow_gradient", l_get_flow_gradient},
    {"set_gas_temperature", l_set_gas_temperature},
    {"get_gas_temperature", l_get_gas_temperature},
    {"set_thermal_enabled", l_set_thermal_enabled},
    {"get_thermal_enabled", l_get_thermal_enabled},
    {"set_ambient_temperature", l_set_ambient_temperature},
    {"get_ambient_temperature", l_get_ambient_temperature},
    {"set_radiation_enabled", l_set_radiation_enabled},
    {"get_radiation_enabled", l_get_radiation_enabled},
    {"set_temperature", l_set_temperature},
    {"get_temperature", l_get_temperature},
    {"set_heat_capacity", l_set_heat_capacity},
    {"get_heat_capacity", l_get_heat_capacity},
    {"set_heat_transfer", l_set_heat_transfer},
    {"get_heat_transfer", l_get_heat_transfer},
    {"set_emissivity", l_set_emissivity},
    {"get_emissivity", l_get_emissivity},
    {"get_kinetic_energy", l_get_kinetic_energy},
    {"set_field_cutoff", l_set_field_cutoff},
    {"get_field_cutoff", l_get_field_cutoff},
    {"last_step_dt_clamped", l_last_step_dt_clamped},
    {"overlap_aabb", l_overlap_aabb},
    {"add_cylinder", l_add_cylinder},
    {"add_hull_asset", l_add_hull_asset},
    {"add_hull", l_add_hull},
    {"add_mesh_asset", l_add_mesh_asset},
    {"add_mesh", l_add_mesh},
    {"add_compound_asset", l_add_compound_asset},
    {"add_compound", l_add_compound},
    {"add_hinge_joint", l_add_hinge_joint},
    {"configure_hinge", l_configure_hinge},
    {"remove_hinge_joint", l_remove_hinge_joint},
    {"hinge_joint_count", l_hinge_joint_count},
    {"add_slider_joint", l_add_slider_joint},
    {"configure_slider", l_configure_slider},
    {"remove_slider_joint", l_remove_slider_joint},
    {"slider_joint_count", l_slider_joint_count},
    {"set_parallel", l_set_parallel},
    {"rebase", l_rebase},
    {"debug_lines", l_debug_lines},
    {NULL, NULL},
};

int luaopen_rime(lua_State* L) {
    luaL_newmetatable(L, WORLD_MT);
    lua_pushcfunction(L, l_world_gc);
    lua_setfield(L, -2, "__gc");
    lua_newtable(L);
    luaL_setfuncs(L, world_methods, 0);
    lua_setfield(L, -2, "__index");
    lua_pop(L, 1);

    lua_newtable(L);
    lua_pushcfunction(L, l_version);
    lua_setfield(L, -2, "version");
    lua_pushcfunction(L, l_abi_version);
    lua_setfield(L, -2, "abi_version");
    lua_pushcfunction(L, l_new_world);
    lua_setfield(L, -2, "new_world");
    {
        static const struct { const char* name; int value; } constants[] = {
            {"DYNAMIC", RIME_DYNAMIC}, {"STATIC", RIME_STATIC}, {"KINEMATIC", RIME_KINEMATIC},
            {"MATERIAL_CUSTOM", RIME_MATERIAL_CUSTOM}, {"MATERIAL_STEEL", RIME_MATERIAL_STEEL},
            {"MATERIAL_ALUMINUM", RIME_MATERIAL_ALUMINUM}, {"MATERIAL_RUBBER", RIME_MATERIAL_RUBBER},
            {"MATERIAL_WOOD", RIME_MATERIAL_WOOD}, {"MATERIAL_GLASS", RIME_MATERIAL_GLASS},
            {"MATERIAL_ICE", RIME_MATERIAL_ICE}, {"MATERIAL_CONCRETE", RIME_MATERIAL_CONCRETE},
            {"MATERIAL_PLASTIC", RIME_MATERIAL_PLASTIC}, {"MATERIAL_LEATHER", RIME_MATERIAL_LEATHER},
            {"MATERIAL_TENNIS_BALL", RIME_MATERIAL_TENNIS_BALL},
            {"MATERIAL_BOWLING_BALL", RIME_MATERIAL_BOWLING_BALL},
            {"MATERIAL_CORK", RIME_MATERIAL_CORK},
        };
        size_t i;
        for (i = 0; i < sizeof(constants) / sizeof(constants[0]); ++i) {
            lua_pushinteger(L, constants[i].value);
            lua_setfield(L, -2, constants[i].name);
        }
    }
    return 1;
}
