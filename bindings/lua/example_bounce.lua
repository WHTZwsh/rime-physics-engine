local rime = require("rime")

local w = rime.new_world()
w:set_sleep_enabled(false)
local floor = w:add_box(50, 0.5, 50, 1000, 0, -0.5, 0, 1, 0, 0, 0, 1)
w:set_friction(floor, 0.6)
local ball = w:add_sphere(0.25, 1000, 0, 0.25, 0)
w:set_friction(ball, 0.6)
w:set_restitution(ball, 0)
w:set_linear_damping(ball, 0)
w:set_angular_damping(ball, 0)
w:set_velocity(ball, 5, 0, 0)

local events = 0
for i = 1, 360 do
    w:step(1 / 120)
    events = events + w:event_count()
end
local vx, vy, vz = w:get_velocity(ball)
local wx, wy, wz = w:get_angular_velocity(ball)
local theory = 25 / 7
print(string.format("rime-lua %s rolling vx=%.3f (theory %.3f) wz=%.3f mass=%.4f", rime.version(), vx, theory, wz, w:get_mass(ball)))
print(string.format("events=%d contacts=%d bodies=%d memory=%d bytes", events, w:contact_count(), w:body_count(), w:memory_usage()))
assert(math.abs(vx - theory) < 0.35, "vx=" .. vx)
assert(math.abs(wz + vx / 0.25) < 0.6, "wz=" .. wz)
assert(w:contact_count() >= 1)

local bouncer = w:add_sphere(0.3, 1000, 1, 5, 2)
w:set_restitution(bouncer, 0.85)
w:set_user_data(bouncer, 99)
local hit = false
for i = 1, 480 do
    w:step(1 / 240)
    for e = 0, w:event_count() - 1 do
        local ev = w:get_event(e)
        if ev and (ev.a == bouncer or ev.b == bouncer) and ev.normal_impulse > 0 then
            hit = true
        end
    end
end
print("bouncer hit=" .. tostring(hit) .. " user_data=" .. tostring(w:get_user_data(bouncer)) .. " exists=" .. tostring(w:exists(bouncer)))
assert(hit and w:get_user_data(bouncer) == 99)
assert(w:remove_body(bouncer) and not w:exists(bouncer))

local j1 = w:add_sphere(0.3, 1, -1, 4, 0)
local j2 = w:add_sphere(0.3, 1, 1, 4, 0)
local jh = w:add_distance_joint(j1, j2, 2)
assert(jh ~= 0 and w:joint_count() == 1)
local ji = w:get_joint_info(0)
assert(ji and math.abs(ji.distance - 2) < 0.05)
assert(w:remove_distance_joint(jh) and w:joint_count() == 0)
w:set_static_friction(j1, 0.8)
w:set_rolling_friction(j1, 0.02)
w:set_ccd_enabled(j1, true)
assert(math.abs(w:get_static_friction(j1) - 0.8) < 1e-6)
assert(math.abs(w:get_rolling_friction(j1) - 0.02) < 1e-6)
assert(w:get_ccd_enabled(j1))
print(string.format("0.7.0 algorithms: joint distance=%.3f ccd=true rolling=0.02 static=0.8", ji.distance))

-- 0.7.0: 真实物理场、材料库与弹簧关节
w:set_wind(1, 0, 0)
w:set_magnus_enabled(true)
w:set_fixed_substeps(4)
local rball = w:add_sphere(0.034, 362, 0, 2, 0)
local ranch = w:add_sphere(0.05, 1000, -1, 2, 0, rime.STATIC)
assert(w:set_material(rball, rime.MATERIAL_TENNIS_BALL))
assert(w:get_material(rball) == rime.MATERIAL_TENNIS_BALL)
local sh = w:add_spring_joint(ranch, rball, 0, 0, 0, 0, 0, 0, 0.5, 20, 0.4)
assert(sh ~= 0 and w:spring_count() == 1)
for _ = 1, 30 do w:step(1 / 120) end
local si = w:get_spring_info(0)
assert(si ~= nil)
local wx, wy, wz = w:get_wind()
print(string.format("realism: wind=%.1f magnus=%s substeps=%d material=%d spring=%d force=%.2f",
        wx, tostring(w:get_magnus_enabled()), w:get_fixed_substeps(), w:get_material(rball), sh, si.force))
assert(wx == 1 and w:get_magnus_enabled() and w:get_fixed_substeps() == 4)
assert(w:remove_spring_joint(sh) and w:spring_count() == 0)

-- 0.8.0: 移动实体动作优化与 5 个新增物理定律
local w3 = rime.new_world()
w3:set_motion_optimization_enabled(true)
w3:set_max_speed(30)
w3:set_gyroscopic_enabled(true)
w3:set_bernoulli_enabled(true)
w3:set_flow_gradient(0, 2, 0)
w3:set_gas_temperature(300)
w3:set_thermal_enabled(true)
w3:set_ambient_temperature(280)
w3:set_radiation_enabled(true)
local ob = w3:add_sphere(0.25, 1000, 0, 10, 0)
w3:set_velocity(ob, 20, 0, 0)
w3:set_temperature(ob, 400)
w3:set_heat_capacity(ob, 10)
w3:set_heat_transfer(ob, 0.5)
w3:set_emissivity(ob, 0.8)
for _ = 1, 60 do w3:step(1 / 60) end
local vx, vy, vz = w3:get_velocity(ob)
local speed = math.sqrt(vx * vx + vy * vy + vz * vz)
local temp = w3:get_temperature(ob)
local ke = w3:get_kinetic_energy(ob)
local _, fgy = w3:get_flow_gradient()
print(string.format("optimization: motion=%s speed=%.2f gyro=%s bernoulli=%s gasT=%.1f thermal=%s temp=%.2f ke=%.2f",
        tostring(w3:get_motion_optimization_enabled()), speed, tostring(w3:get_gyroscopic_enabled()),
        tostring(w3:get_bernoulli_enabled()), w3:get_gas_temperature(), tostring(w3:get_thermal_enabled()), temp, ke))
assert(w3:get_motion_optimization_enabled() and w3:get_max_speed() == 30)
assert(w3:get_gyroscopic_enabled() and w3:get_bernoulli_enabled() and fgy == 2)
assert(w3:get_gas_temperature() == 300 and w3:get_thermal_enabled() and w3:get_radiation_enabled())
assert(temp > 280 and temp < 400 and speed <= 30.001 and ke > 0)
print("lua binding OK")
