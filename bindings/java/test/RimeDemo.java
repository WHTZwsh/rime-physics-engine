import com.rime.physics.RimeContact;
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
        }
        System.out.println("java binding OK");
    }
}
