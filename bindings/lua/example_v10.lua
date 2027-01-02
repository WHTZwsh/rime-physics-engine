-- 1.0.0 冒烟：凸体形状族 / 三角网格 / 复合 / 铰链与滑块 / 并行 / 重定位 / 调试线框
local rime = require("rime")
print("engine", rime.version(), "abi", rime.abi_version())
assert(rime.abi_version() == 10, "abi should be 10")

local w = rime.new_world()
w:set_sleep_enabled(false)
local floor = w:add_box(20, 0.5, 20, 1000, 0, -0.5, 0, 1, 0, 0, 0, rime.STATIC)
w:set_restitution(floor, 0)

-- 圆柱 / 凸包 / 复合
local cyl = w:add_cylinder(0.3, 0.5, 5, 0, 1.5, 0, 1, 0, 0, 0, rime.DYNAMIC)
assert(cyl > 0, "add_cylinder")
w:set_restitution(cyl, 0)
local pts = {
  -0.4,-0.4,-0.4, 0.4,-0.4,-0.4, 0.4,0.4,-0.4, -0.4,0.4,-0.4,
  -0.4,-0.4,0.4, 0.4,-0.4,0.4, 0.4,0.4,0.4, -0.4,0.4,0.4 }
local hid = w:add_hull_asset(pts)
assert(hid > 0, "add_hull_asset")
local hull = w:add_hull(hid, 5, 2, 1.2, 0, 1, 0, 0, 0, rime.DYNAMIC)
assert(hull > 0, "add_hull")
w:set_restitution(hull, 0)
local parts = {
  0, 0.25, 0, 0, -0.6, 0, 0, 1, 0, 0, 0,
  0, 0.25, 0, 0,  0.6, 0, 0, 1, 0, 0, 0,
  1, 0.45, 0.08, 0.08, 0, 0, 0, 1, 0, 0, 0 }
local cid = w:add_compound_asset(parts)
assert(cid > 0, "add_compound_asset")
local comp = w:add_compound(cid, 1.0, 0.35, 0.2, 5, -2, 1.2, 0, 1, 0, 0, 0, rime.DYNAMIC)
assert(comp > 0, "add_compound")
w:set_restitution(comp, 0)

-- 三角网格地面 y=3 托住球
local verts = { -20,0,-20, 20,0,20, 20,0,-20, -20,0,-20, -20,0,20, 20,0,20 }
local tri = { 0,1,2, 3,4,5 }
local mid = w:add_mesh_asset(verts, tri)
assert(mid > 0, "add_mesh_asset")
local mesh = w:add_mesh(mid, 0, 3, 0, 1, 0, 0, 0, rime.STATIC)
assert(mesh > 0, "add_mesh")
local ball = w:add_sphere(0.3, 5, 6, 5, 0, rime.DYNAMIC)
w:set_restitution(ball, 0)

-- 铰链摆动与滑块限位
local anchor = w:add_box(0.3, 0.3, 0.3, 0, 0, 8.5, 0, 1, 0, 0, 0, rime.STATIC)
local arm = w:add_box(0.6, 0.1, 0.1, 5, 0.6, 4.8, 0)
local hj = w:add_hinge_joint(anchor, arm, 0, -3.5, 0, -0.6, 0.2, 0, 0, 0, 1)
assert(hj > 0 and w:hinge_joint_count() == 1, "hinge")
local slid = w:add_box(0.2, 0.2, 0.2, 5, 0, 4.8, 3)
local sj = w:add_slider_joint(anchor, slid, 0, -3.5, 3, 0, 0.2, 0, 0, 1, 0)
assert(sj > 0 and w:slider_joint_count() == 1, "slider")
assert(w:configure_slider(sj, true, -1.2, 0, false, 0, 0), "configure_slider")
assert(not w:configure_hinge(hj, true, 2, 1, false, 0, 0), "invalid hinge range must reject")

local min_y = 1e9
for i = 1, 240 do
  w:step(1 / 60)
  local ap = { w:get_position(arm) }
  if ap[2] < min_y then min_y = ap[2] end
end
local cp = { w:get_position(cyl) }
local hp = { w:get_position(hull) }
local mp = { w:get_position(comp) }
local bp = { w:get_position(ball) }
local sp = { w:get_position(slid) }
print(string.format("cyl=%.3f hull=%.3f compound=%.3f meshBall=%.3f hingeMinY=%.3f sliderY=%.3f",
    cp[2], hp[2], mp[2], bp[2], min_y, sp[2]))
assert(cp[2] > 0.45 and cp[2] < 0.58, "cylinder rest y " .. cp[2])
assert(hp[2] > 0.35 and hp[2] < 0.48, "hull rest y " .. hp[2])
assert(mp[2] > 0.18 and mp[2] < 0.42, "compound rest y " .. mp[2])
assert(bp[2] > 3.26 and bp[2] < 3.36, "sphere on mesh y " .. bp[2])
assert(min_y < 4.7, "pendulum should swing, min_y=" .. min_y)
assert(math.abs(sp[2] - 3.6) < 0.12, "slider limit y " .. sp[2])

assert(w:remove_hinge_joint(hj) and w:hinge_joint_count() == 0, "remove hinge")
assert(w:remove_slider_joint(sj) and w:slider_joint_count() == 0, "remove slider")

local lines = w:debug_lines(8192)
assert(#lines >= 6 and #lines % 6 == 0, "debug_lines len " .. #lines)
local hits = w:overlap_aabb(-3, -1, -3, 3, 2, 3, 32)
assert(#hits >= 3, "overlap_aabb hits " .. #hits)
w:set_parallel(true, 2)
local before = { w:get_position(cyl) }
w:rebase(10, 0, 0)
local after = { w:get_position(cyl) }
assert(math.abs((before[1] - 10) - after[1]) < 1e-3, "rebase")
w:rebase(-10, 0, 0)
for i = 1, 30 do w:step(1 / 60) end
local cp2 = { w:get_position(cyl) }
assert(cp2[2] > 0.4 and cp2[2] < 0.65, "stable after rebase/parallel " .. cp2[2])
w:set_field_cutoff(25)
assert(w:get_field_cutoff() == 25, "field cutoff")
assert(not w:last_step_dt_clamped(), "dt not clamped")
print("debug lines floats:", #lines, "overlap_aabb:", #hits, "lua v10 example OK")
