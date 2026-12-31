#include <lua.h>
#include <lauxlib.h>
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
    lua_pushcfunction(L, l_new_world);
    lua_setfield(L, -2, "new_world");
    return 1;
}
