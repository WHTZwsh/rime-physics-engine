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
            if (w.abiVersion() != 10) {
                throw new AssertionError("abi version mismatch");
            }
            if (!RimeWorld.version().startsWith("1.0")) {
                throw new AssertionError("version should be 1.0.x: " + RimeWorld.version());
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

        // ============ 1.0.0 新能力验证 ============
        try (RimeWorld w = new RimeWorld()) {
            w.setSleepEnabled(false);
            int floor = w.addBox(20f, 0.5f, 20f, 1000f, 0f, -0.5f, 0f, RimeWorld.STATIC);
            w.setRestitution(floor, 0f);

            // 圆柱 / 凸包 / 复合 落地
            int cyl = w.addCylinder(0.3f, 0.5f, 5f, 0f, 1.5f, 0f, RimeWorld.DYNAMIC);
            if (cyl == 0) throw new AssertionError("addCylinder failed");
            w.setRestitution(cyl, 0f);
            float[] pts = {
                -0.4f, -0.4f, -0.4f, 0.4f, -0.4f, -0.4f, 0.4f, 0.4f, -0.4f, -0.4f, 0.4f, -0.4f,
                -0.4f, -0.4f, 0.4f, 0.4f, -0.4f, 0.4f, 0.4f, 0.4f, 0.4f, -0.4f, 0.4f, 0.4f};
            int hid = w.addHullAsset(pts);
            int hull = w.addHull(hid, 5f, 2f, 1.2f, 0f, RimeWorld.DYNAMIC);
            if (hid == 0 || hull == 0) throw new AssertionError("addHull failed");
            w.setRestitution(hull, 0f);
            float[] parts = {
                0f, 0.25f, 0f, 0f, -0.6f, 0f, 0f, 1f, 0f, 0f, 0f,
                0f, 0.25f, 0f, 0f, 0.6f, 0f, 0f, 1f, 0f, 0f, 0f,
                1f, 0.45f, 0.08f, 0.08f, 0f, 0f, 0f, 1f, 0f, 0f, 0f};
            int cid = w.addCompoundAsset(parts);
            int comp = w.addCompound(cid, 1f, 0.35f, 0.2f, 5f, -2f, 1.2f, 0f, RimeWorld.DYNAMIC);
            if (cid == 0 || comp == 0) throw new AssertionError("addCompound failed");
            w.setRestitution(comp, 0f);

            // 三角网格地面（y=3，单面朝上）托住球
            float[] verts = {
                -20f, 0f, -20f, 20f, 0f, 20f, 20f, 0f, -20f,
                -20f, 0f, -20f, -20f, 0f, 20f, 20f, 0f, 20f};
            int[] tri = {0, 1, 2, 3, 4, 5};
            int mid = w.addMeshAsset(verts, tri);
            int mesh = w.addMesh(mid, 0f, 3f, 0f, RimeWorld.STATIC);
            if (mid == 0 || mesh == 0) throw new AssertionError("addMesh failed");
            int ball = w.addSphere(0.3f, 5f, 6f, 5f, 0f, RimeWorld.DYNAMIC);
            w.setRestitution(ball, 0f);

            // 铰链摆动（Z 轴）与滑块限位（Y 轴，行程 [-1.2, 0]）
            int anchor = w.addBox(0.3f, 0.3f, 0.3f, 0f, 0f, 8.5f, 0f, RimeWorld.STATIC);
            int arm = w.addBox(0.6f, 0.1f, 0.1f, 5f, 0.6f, 4.8f, 0f, RimeWorld.DYNAMIC);
            int hj = w.addHingeJoint(anchor, arm, 0f, -3.5f, 0f, -0.6f, 0.2f, 0f, 0f, 0f, 1f);
            if (hj == 0 || w.hingeJointCount() != 1) throw new AssertionError("addHingeJoint failed");
            int slid = w.addBox(0.2f, 0.2f, 0.2f, 5f, 0f, 4.8f, 3f, RimeWorld.DYNAMIC);
            int sj = w.addSliderJoint(anchor, slid, 0f, -3.5f, 3f, 0f, 0.2f, 0f, 0f, 1f, 0f);
            if (sj == 0 || w.sliderJointCount() != 1) throw new AssertionError("addSliderJoint failed");
            if (!w.configureSlider(sj, true, -1.2f, 0f, false, 0f, 0f)) throw new AssertionError("configureSlider failed");
            if (w.configureHinge(hj, true, 2f, 1f, false, 0f, 0f)) throw new AssertionError("invalid hinge limit not rejected");

            float minY = 1e9f;
            for (int i = 0; i < 240; ++i) {
                w.step(1f / 60f);
                float[] ap = w.getPosition(arm);
                if (ap[1] < minY) minY = ap[1];
            }
            float[] cp = w.getPosition(cyl);
            float[] hp = w.getPosition(hull);
            float[] mp = w.getPosition(comp);
            float[] bp = w.getPosition(ball);
            float[] slp = w.getPosition(slid);
            if (!(cp[1] > 0.45f && cp[1] < 0.58f)) throw new AssertionError("cylinder rest y " + cp[1]);
            if (!(hp[1] > 0.35f && hp[1] < 0.48f)) throw new AssertionError("hull rest y " + hp[1]);
            if (!(mp[1] > 0.18f && mp[1] < 0.42f)) throw new AssertionError("compound rest y " + mp[1]);
            if (!(bp[1] > 3.26f && bp[1] < 3.36f)) throw new AssertionError("sphere on mesh y " + bp[1]);
            if (minY > 4.7f) throw new AssertionError("pendulum did not swing, minY=" + minY);
            if (Math.abs(slp[1] - 3.6f) > 0.12f) throw new AssertionError("slider limit y=" + slp[1]);
            if (Math.abs(slp[2] - 3f) > 0.05f) throw new AssertionError("slider lateral drift z=" + slp[2]);

            // 移除关节
            if (!w.removeHingeJoint(hj) || w.hingeJointCount() != 0) throw new AssertionError("removeHingeJoint");
            if (!w.removeSliderJoint(sj) || w.sliderJointCount() != 0) throw new AssertionError("removeSliderJoint");

            // 调试线框 / 并行切换 / 原点重定位
            float[] lines = w.debugLines(8192);
            if (lines.length < 6 || lines.length % 6 != 0) throw new AssertionError("debugLines len " + lines.length);
            w.setParallel(true, 2);
            float[] before = w.getPosition(cyl);
            w.rebase(10f, 0f, 0f);
            float[] after = w.getPosition(cyl);
            if (Math.abs((before[0] - 10f) - after[0]) > 1e-3f) {
                throw new AssertionError("rebase x mismatch " + before[0] + " -> " + after[0]);
            }
            w.rebase(-10f, 0f, 0f);
            float[] after2 = w.getPosition(cyl);
            if (Math.abs(after2[0] - before[0]) > 1e-3f) throw new AssertionError("rebase restore mismatch");
            for (int i = 0; i < 30; ++i) w.step(1f / 60f);
            float[] cp2 = w.getPosition(cyl);
            if (!(cp2[1] > 0.4f && cp2[1] < 0.65f)) throw new AssertionError("unstable after rebase/parallel: " + cp2[1]);
            System.out.printf("v1.0: cyl=%.3f hull=%.3f compound=%.3f meshBall=%.3f hingeMinY=%.3f sliderY=%.3f lines=%d%n",
                    cp[1], hp[1], mp[1], bp[1], minY, slp[1], lines.length);
        }
        System.out.println("java binding OK");
    }
}
