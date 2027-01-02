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

            // 0.8.0: 移动实体动作优化与 5 个新增物理定律
            try (RimeWorld w3 = new RimeWorld()) {
                w3.setMotionOptimizationEnabled(true);
                w3.setMaxSpeed(30f);
                w3.setGyroscopicEnabled(true);
                w3.setBernoulliEnabled(true);
                w3.setFlowGradient(0f, 2f, 0f);
                w3.setGasTemperature(300f);
                w3.setThermalEnabled(true);
                w3.setAmbientTemperature(280f);
                w3.setRadiationEnabled(true);
                int ob = w3.addSphere(0.25f, 1000f, 0f, 10f, 0f);
                w3.setVelocity(ob, 20f, 0f, 0f);
                w3.setTemperature(ob, 400f);
                w3.setHeatCapacity(ob, 10f);
                w3.setHeatTransfer(ob, 0.5f);
                w3.setEmissivity(ob, 0.8f);
                for (int i = 0; i < 60; ++i) w3.step(1f / 60f);
                float[] ov = w3.getVelocity(ob);
                double speed = Math.sqrt(ov[0] * ov[0] + ov[1] * ov[1] + ov[2] * ov[2]);
                float temp = w3.getTemperature(ob);
                float ke = w3.getKineticEnergy(ob);
                System.out.printf("optimization: motion=%s speed=%.2f gyro=%s bernoulli=%s gasT=%.1f thermal=%s temp=%.2f ke=%.2f%n",
                        w3.isMotionOptimizationEnabled(), speed, w3.isGyroscopicEnabled(),
                        w3.isBernoulliEnabled(), w3.getGasTemperature(), w3.isThermalEnabled(), temp, ke);
                if (!w3.isMotionOptimizationEnabled() || w3.getMaxSpeed() != 30f
                        || !w3.isGyroscopicEnabled() || !w3.isBernoulliEnabled()
                        || w3.getFlowGradient()[1] != 2f || w3.getGasTemperature() != 300f
                        || !w3.isThermalEnabled() || !w3.isRadiationEnabled()
                        || !(temp > 280f && temp < 400f) || speed > 30.001 || ke <= 0f) {
                    throw new AssertionError("0.8.0 optimization failed");
                }
            }
        }

        // ============ 0.9.0 新能力验证 ============
        try (RimeWorld w = new RimeWorld()) {
            if (w.abiVersion() != 9) {
                throw new AssertionError("abi version mismatch");
            }
            if (!RimeWorld.version().startsWith("0.9")) {
                throw new AssertionError("version should be 0.9.x: " + RimeWorld.version());
            }
            w.addBox(20f, 0.5f, 20f, 1000f, 0f, -0.5f, 0f, RimeWorld.STATIC);
            // 锚点初始对齐（避免给关节注入持续的位置/角度应力）
            int cap = w.addCapsule(0.3f, 0.4f, 8f, 0f, 2.0f, 0f, RimeWorld.DYNAMIC);
            int other = w.addBox(0.2f, 0.2f, 0.2f, 8f, 0f, 2.9f, 0f, RimeWorld.DYNAMIC);
            if (cap == 0 || other == 0) throw new AssertionError("addCapsule failed");
            int fj = w.addFixedJoint(cap, other, 0f, 0.5f, 0f, 0f, -0.4f, 0f);
            // 球窝关节连接独立的一对刚体（同一刚体挂多个应力关节会互相拉扯）
            int pend = w.addCapsule(0.2f, 0.25f, 8f, -1.2f, 2.5f, 0f, RimeWorld.DYNAMIC);
            int bs = w.addBallSocketJoint(pend, other, 0.9f, 0f, 0f, -0.9f, 0f, 0f);
            if (fj == 0 || bs == 0 || pend == 0) throw new AssertionError("add joint failed");
            if (w.rigidJointCount() != 2) throw new AssertionError("rigid joint count");
            float[] ji = w.rigidJointInfo(0);
            if (ji == null || ji[2] != 0f) throw new AssertionError("fixed joint info");
            for (int i = 0; i < 120; ++i) w.step(1f / 60f);
            ji = w.rigidJointInfo(0);
            if (!(ji[3] < 0.05f && ji[4] < 0.06f)) {
                throw new AssertionError("fixed joint drift " + ji[3] + " / " + ji[4]);
            }
            float[] hits = w.raycastAll(-5f, 0f, 0f, 1f, 0f, 0f, 100f, 8);
            if (hits.length < 8) throw new AssertionError("raycast_all expected at least 1 hit");
            int[] near = w.overlapSphere(0f, 1.2f, 0f, 1.2f, 8);
            if (near.length < 1) throw new AssertionError("overlap_sphere");
            int[] box = w.overlapAabb(-1f, -1f, -1f, 3f, 3f, 3f, 8);
            if (box.length < 1) throw new AssertionError("overlap_aabb");
            byte[] snap = w.snapshot();
            if (snap.length < 300) throw new AssertionError("snapshot size " + snap.length);
            try (RimeWorld w2 = new RimeWorld()) {
                if (!w2.restore(snap)) throw new AssertionError("restore failed");
                if (w2.rigidJointCount() != 2 || w2.bodyCount() != w.bodyCount()) {
                    throw new AssertionError("restore state mismatch");
                }
                for (int i = 0; i < 60; ++i) w2.step(1f / 60f);
            }
            w.setFieldCutoff(25f);
            if (w.getFieldCutoff() != 25f) throw new AssertionError("field cutoff");
            w.removeRigidJoint(bs);
            if (w.rigidJointCount() != 1) throw new AssertionError("remove rigid joint");
            System.out.printf("capsule+joint drift pos=%.4f rot=%.4f, raycast t=%.3f, snapshot=%d bytes%n",
                    ji[3], ji[4], hits[1], snap.length);
        }
        System.out.println("java binding OK");
    }
}
