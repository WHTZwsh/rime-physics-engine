import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rime


def main():
    with rime.World() as w:
        w.set_sleep_enabled(False)
        floor = w.add_box(50.0, 0.5, 50.0, 1000.0, 0.0, -0.5, 0.0, kind=rime.RIME_STATIC)
        w.set_friction(floor, 0.6)
        ball = w.add_sphere(0.25, 1000.0, 0.0, 0.25, 0.0)
        w.set_friction(ball, 0.6)
        w.set_restitution(ball, 0.0)
        w.set_linear_damping(ball, 0.0)
        w.set_angular_damping(ball, 0.0)
        w.set_velocity(ball, 5.0, 0.0, 0.0)
        hits = 0
        for _ in range(360):
            w.step(1.0 / 120.0)
            hits += len(w.events())
        vx, _, _ = w.velocity(ball)
        wx, wy, wz = w.angular_velocity(ball)
        theory = 5.0 * 5.0 / 7.0
        print("rime-python", rime.version(), "rolling vx=%.3f (theory %.3f) wz=%.3f mass=%.4f kg" % (vx, theory, wz, w.mass(ball)))
        print("events=%d contacts=%d bodies=%d memory=%d bytes" % (hits, w.contact_count(), w.body_count(), w.memory_usage()))
        assert abs(vx - theory) < 0.35, vx
        assert abs(wz + vx / 0.25) < 0.6, wz
        assert w.contact_count() >= 1

        drop = w.add_sphere(0.5, 1000.0, 0.0, 6.0, 3.0)
        w.set_restitution(drop, 0.9)
        w.set_linear_damping(drop, 0.0)
        w.set_angular_damping(drop, 0.0)
        w.set_user_data(drop, 42)
        before = len(w.events())
        bounced = False
        for _ in range(480):
            w.step(1.0 / 240.0)
            for ev in w.events():
                if (ev["body_a"] == drop or ev["body_b"] == drop) and ev["normal_impulse"] > 0:
                    bounced = True
        print("drop bounced=%s user_data=%d exists=%s" % (bounced, w.user_data(drop), w.exists(drop)))
        assert bounced and w.user_data(drop) == 42
        w.remove_body(drop)
        assert not w.exists(drop)

        j1 = w.add_sphere(0.3, 1.0, -1.0, 4.0, 0.0)
        j2 = w.add_sphere(0.3, 1.0, 1.0, 4.0, 0.0)
        jh = w.add_distance_joint(j1, j2, 2.0)
        assert jh != 0 and w.joint_count() == 1
        info = w.get_joint_info(0)
        assert info is not None and abs(info["distance"] - 2.0) < 0.05, info
        assert w.remove_distance_joint(jh) and w.joint_count() == 0
        w.set_static_friction(j1, 0.8)
        w.set_rolling_friction(j1, 0.02)
        w.set_ccd_enabled(j1, True)
        assert abs(w.static_friction(j1) - 0.8) < 1e-6
        assert abs(w.rolling_friction(j1) - 0.02) < 1e-6
        assert w.ccd_enabled(j1)
        print("0.7.0 algorithms: joint=%s ccd=%s rolling=%.2f static=%.2f" % (
            info, w.ccd_enabled(j1), w.rolling_friction(j1), w.static_friction(j1)))

        # 0.7.0: 真实物理场、材料库与弹簧关节
        w.set_wind(1.0, 0.0, 0.0)
        w.set_magnus_enabled(True)
        w.set_fixed_substeps(4)
        rball = w.add_sphere(0.034, 362.0, 0.0, 2.0, 0.0)
        ranch = w.add_sphere(0.05, 1000.0, -1.0, 2.0, 0.0, rime.RIME_STATIC)
        assert w.set_material(rball, rime.RIME_MATERIAL_TENNIS_BALL)
        assert w.material(rball) == rime.RIME_MATERIAL_TENNIS_BALL
        sh = w.add_spring_joint(ranch, rball, 0.5, 20.0, 0.4)
        assert sh != 0 and w.spring_count() == 1
        for _ in range(30):
            w.step(1.0 / 120.0)
        si = w.get_spring_info(0)
        assert si is not None
        print("realism: wind=%s magnus=%s substeps=%d material=%d spring=%d force=%.2f" % (
            w.wind(), w.magnus_enabled(), w.fixed_substeps(), w.material(rball), sh, si["force"]))
        assert w.wind() == (1.0, 0.0, 0.0) and w.magnus_enabled() and w.fixed_substeps() == 4
        assert w.remove_spring_joint(sh) and w.spring_count() == 0

        # 0.8.0: 移动实体动作优化与 5 个新增物理定律
        w3 = rime.World()
        w3.set_motion_optimization_enabled(True)
        w3.set_max_speed(30.0)
        w3.set_gyroscopic_enabled(True)
        w3.set_bernoulli_enabled(True)
        w3.set_flow_gradient(0.0, 2.0, 0.0)
        w3.set_gas_temperature(300.0)
        w3.set_thermal_enabled(True)
        w3.set_ambient_temperature(280.0)
        w3.set_radiation_enabled(True)
        ob = w3.add_sphere(0.25, 1000.0, 0.0, 10.0, 0.0)
        w3.set_velocity(ob, 20.0, 0.0, 0.0)
        w3.set_temperature(ob, 400.0)
        w3.set_heat_capacity(ob, 10.0)
        w3.set_heat_transfer(ob, 0.5)
        w3.set_emissivity(ob, 0.8)
        for _ in range(60):
            w3.step(1.0 / 60.0)
        v = w3.velocity(ob)
        speed = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
        temp = w3.temperature(ob)
        ke = w3.kinetic_energy(ob)
        print("optimization: motion=%s speed=%.2f gyro=%s bernoulli=%s gasT=%.1f thermal=%s temp=%.2f ke=%.2f" % (
            w3.motion_optimization_enabled(), speed, w3.gyroscopic_enabled(),
            w3.bernoulli_enabled(), w3.gas_temperature(), w3.thermal_enabled(), temp, ke))
        assert w3.motion_optimization_enabled() and w3.max_speed() == 30.0
        assert w3.gyroscopic_enabled() and w3.bernoulli_enabled() and w3.flow_gradient() == (0.0, 2.0, 0.0)
        assert w3.gas_temperature() == 300.0 and w3.thermal_enabled() and w3.radiation_enabled()
        assert 280.0 < temp < 400.0 and speed <= 30.001 and ke > 0.0
    print("python binding OK")


if __name__ == "__main__":
    main()
