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
    print("python binding OK")


if __name__ == "__main__":
    main()
