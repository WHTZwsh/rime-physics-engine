import com.rime.physics.RimeContact;
import com.rime.physics.RimeJoint;
import com.rime.physics.RimeSpringInfo;
import com.rime.physics.RimeWorld;

public final class RimeDemo {
    public static void main(String[] args) {
        try (RimeWorld w = new RimeWorld()) {
            w.setSleepEnabled(false);
            int floor = w.addBox(50f, 0.5f, 50f, 1000f, 0f, -0.5f, 0f, RimeWorld.STATIC);
            w.setFriction(floor, 0.6f);
            int ball = w.addSphere(0.25f, 1000f, 0f, 0.25f, 0f);
            w.setFriction(ball, 0.6f);
            w.setRestitution(ball, 0f);
            w.setLinearDamping(ball, 0f);
            w.setAngularDamping(ball, 0f);
            w.setVelocity(ball, 5f, 0f, 0f);
            int events = 0;
            for (int i = 0; i < 360; i++) {
                w.step(1f / 120f);
                events += w.eventCount();
            }
            float[] v = w.getVelocity(ball);
            float[] omega = w.getAngularVelocity(ball);
            float theory = 25f / 7f;
            System.out.printf("rime-java %s rolling vx=%.3f (theory %.3f) wz=%.3f mass=%.4f%n", RimeWorld.version(), v[0], theory, omega[2], w.getMass(ball));
            System.out.printf("events=%d contacts=%d bodies=%d memory=%d bytes%n", events, w.contactCount(), w.bodyCount(), w.memoryUsage());
            if (Math.abs(v[0] - theory) > 0.35f) throw new AssertionError("vx=" + v[0]);
            if (Math.abs(omega[2] + v[0] / 0.25f) > 0.6f) throw new AssertionError("wz=" + omega[2]);

            int bouncer = w.addSphere(0.3f, 1000f, 1f, 5f, 2f);
            w.setRestitution(bouncer, 0.85f);
            w.setUserData(bouncer, 777L);
            boolean hit = false;
            for (int i = 0; i < 480; i++) {
                w.step(1f / 240f);
                for (int e = 0; e < w.eventCount(); e++) {
                    RimeContact c = w.getEvent(e);
                    if (c != null && (c.bodyA == bouncer || c.bodyB == bouncer) && c.normalImpulse > 0f) hit = true;
                }
            }
            System.out.println("bouncer hit=" + hit + " userData=" + w.getUserData(bouncer) + " exists=" + w.exists(bouncer));
            if (!hit || w.getUserData(bouncer) != 777L) throw new AssertionError("event or user data failed");
            if (!w.removeBody(bouncer) || w.exists(bouncer)) throw new AssertionError("remove failed");

            int j1 = w.addSphere(0.3f, 1f, -1f, 4f, 0f);
            int j2 = w.addSphere(0.3f, 1f, 1f, 4f, 0f);
            int jh = w.addDistanceJoint(j1, j2, 2f);
            if (jh == 0 || w.jointCount() != 1) throw new AssertionError("joint creation failed");
            RimeJoint ji = w.getJointInfo(0);
            if (ji == null || Math.abs(ji.distance - 2f) > 0.05f) throw new AssertionError("joint info failed");
            if (!w.removeDistanceJoint(jh) || w.jointCount() != 0) throw new AssertionError("joint removal failed");
            w.setStaticFriction(j1, 0.8f);
            w.setRollingFriction(j1, 0.02f);
            w.setCcdEnabled(j1, true);
            if (Math.abs(w.getStaticFriction(j1) - 0.8f) > 1e-6f || Math.abs(w.getRollingFriction(j1) - 0.02f) > 1e-6f || !w.getCcdEnabled(j1)) {
                throw new AssertionError("0.3.0 body parameters failed");
            }
            System.out.println("0.7.0 algorithms: joint=" + ji + " ccd=true rolling=0.02 static=0.8");

            // 0.7.0: 真实物理场、材料库与弹簧关节
            w.setWind(1f, 0f, 0f);
            w.setMagnusEnabled(true);
            w.setFixedSubsteps(4);
            int rball = w.addSphere(0.034f, 362f, 0f, 2f, 0f);
            int ranch = w.addSphere(0.05f, 1000f, -1f, 2f, 0f, RimeWorld.STATIC);
            if (!w.setMaterial(rball, RimeWorld.MATERIAL_TENNIS_BALL)
                    || w.getMaterial(rball) != RimeWorld.MATERIAL_TENNIS_BALL) {
                throw new AssertionError("material preset failed");
            }
            int sh = w.addSpringJoint(ranch, rball, 0.5f, 20f, 0.4f);
            if (sh == 0 || w.springCount() != 1) throw new AssertionError("spring creation failed");
            for (int i = 0; i < 30; ++i) w.step(1f / 120f);
            RimeSpringInfo si = w.getSpringInfo(0);
            if (si == null) throw new AssertionError("spring info failed");
            float[] wind = w.getWind();
            System.out.println("realism: wind=" + wind[0] + " magnus=" + w.isMagnusEnabled()
                    + " substeps=" + w.getFixedSubsteps() + " material=" + w.getMaterial(rball)
                    + " spring=" + sh + " force=" + si.force);
            if (Math.abs(wind[0] - 1f) > 1e-5f || !w.isMagnusEnabled() || w.getFixedSubsteps() != 4
                    || !w.removeSpringJoint(sh) || w.springCount() != 0) {
                throw new AssertionError("0.7.0 realism failed");
            }
        }
        System.out.println("java binding OK");
    }
}
