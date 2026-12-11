package frc.robot.sim;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringArrayPublisher;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.subsystems.JetsonDepthVision;
import frc.robot.subsystems.MiniPcVision;

/**
 * ★ NEW (sim only) — the AprilTag coprocessors: the Mini PC (MiniPc_Component/) and the
 * Jetson's optional tag camera (Jetson_Component/).
 *
 * Publishes EXACTLY what the real services publish, so the robot code's MiniPcVision
 * runs unchanged:
 *   /<root>/status/cameras      string[]
 *   /<root>/status/heartbeat    int
 *   /<root>/<camera>/botpose    [x, y, z, roll, pitch, yaw, tagCount, avgTagDistance,
 *                                ambiguity, latencyMs, multiTag, reprojErrorPx] or [] (no tags)
 *
 * The pose comes from the TRUTH at capture time (now - latency), so the vision
 * corrects the drifting estimate just like on the field. A tag counts as seen when it is
 * inside the camera's field of view and range and faces the camera. Mount error
 * (where the camera really is vs. where the code thinks) biases the pose the same way
 * it would on the robot.
 *
 * Settings (/Sim/Control/cam/<key>/..., key = minipc | jetson): enabled, noise (× model),
 * latencyMs, dropPct, mountErrX, mountErrY, mountErrYawDeg.
 *
 * Robot → UI (/Sim/Vision/...):
 *   cams       {group 0=minipc 1=jetson 2=depth, x, y, yawRad, hfovRad, range, enabled} per camera
 *   camNames   string[] "minipc/front", ...
 *   visible    {cameraIndex, tagId} per tag seen this loop
 *   reported   {cameraIndex, x, y, θ} per camera that reported a pose this loop
 */
public class CoprocessorSim {
    static final String[] KEYS = { "minipc", "jetson", "depth" };

    /** One simulated tag camera. */
    static final class Cam {
        final int group;
        final String name;
        final double[] mount; // {x, y, z, yawDeg, pitchUpDeg, hfovDeg, vfovDeg, range}
        DoubleArrayPublisher botpose;

        Cam(int group, String name, double[] mount) {
            this.group = group;
            this.name = name;
            this.mount = mount;
        }

        Transform3d transform(double errX, double errY, double errYawDeg) {
            return new Transform3d(new Translation3d(mount[0] + errX, mount[1] + errY, mount[2]),
                new Rotation3d(0, -Math.toRadians(mount[4]), Math.toRadians(mount[3] + errYawDeg)));
        }

        Transform2d transform2d(double errX, double errY, double errYawDeg) {
            return new Transform2d(mount[0] + errX, mount[1] + errY, Rotation2d.fromDegrees(mount[3] + errYawDeg));
        }
    }

    private final SimNT nt;
    private final WorldModel world;
    private final List<Cam> cams = new ArrayList<>();
    private final Random random = new Random(9520);
    private final IntegerPublisher[] heartbeats = new IntegerPublisher[2];
    private int heartbeat = 0;
    private int loops = 0;
    /** Publishers that are set once must stay referenced or their topics disappear. */
    private final List<Object> keep = new ArrayList<>();

    public CoprocessorSim(SimNT nt, WorldModel world) {
        this.nt = nt;
        this.world = world;
        NetworkTableInstance inst = NetworkTableInstance.getDefault();
        String[] roots = { MiniPcVision.ROOT_TABLE, JetsonDepthVision.ROOT_TABLE };
        String[][] names = { SimRobotConstants.kMiniPcCameraNames, SimRobotConstants.kJetsonCameraNames };
        double[][][] mounts = { SimRobotConstants.kMiniPcCameraMounts, SimRobotConstants.kJetsonCameraMounts };
        for (int g = 0; g < 2; g++) {
            NetworkTable root = inst.getTable(roots[g]);
            StringArrayPublisher list = root.getSubTable("status").getStringArrayTopic("cameras").publish();
            list.set(names[g]);
            heartbeats[g] = root.getSubTable("status").getIntegerTopic("heartbeat").publish();
            keep.add(list);
            for (int i = 0; i < names[g].length; i++) {
                Cam c = new Cam(g, names[g][i], mounts[g][i]);
                c.botpose = root.getSubTable(c.name).getDoubleArrayTopic("botpose")
                    .publish(PubSubOption.keepDuplicates(true), PubSubOption.sendAll(true));
                cams.add(c);
            }
        }
    }

    /** Run every loop: publish each enabled camera's pose (or [] when it sees no tags). */
    public void update(AprilTagFieldLayout layout) {
        loops++;
        double now = Timer.getFPGATimestamp();
        if (loops % 25 == 0) {
            heartbeat++;
            for (IntegerPublisher h : heartbeats) h.set(heartbeat);
        }

        List<Double> visible = new ArrayList<>();
        List<Double> reported = new ArrayList<>();
        List<Double> camInfo = new ArrayList<>();
        List<String> camNames = new ArrayList<>();

        for (int ci = 0; ci < cams.size(); ci++) {
            Cam c = cams.get(ci);
            String key = KEYS[c.group];
            boolean enabled = nt.setting("cam/" + key + "/enabled", c.group == 0 ? 1 : 0) > 0.5;
            addCamInfo(camInfo, camNames, c.group, key + "/" + c.name, c.mount, enabled);
            if (!enabled) continue;

            double noise = nt.setting("cam/" + key + "/noise", 1);
            double latencyMs = nt.setting("cam/" + key + "/latencyMs", 30);
            double dropPct = nt.setting("cam/" + key + "/dropPct", 0);
            double ex = nt.setting("cam/" + key + "/mountErrX", 0);
            double ey = nt.setting("cam/" + key + "/mountErrY", 0);
            double eyaw = nt.setting("cam/" + key + "/mountErrYawDeg", 0);
            if (random.nextDouble() * 100 < dropPct) continue;

            Pose2d truth = world.truthAt(now - latencyMs / 1000.0);
            Pose3d camPose = new Pose3d(truth).transformBy(c.transform(ex, ey, eyaw));
            int count = 0;
            double sumDist = 0;
            for (var tag : layout.getTags()) {
                Pose3d rel = tag.pose.relativeTo(camPose);
                double x = rel.getX(), y = rel.getY(), z = rel.getZ();
                double d = Math.sqrt(x * x + y * y + z * z);
                if (x < 0.1 || d > c.mount[7]) continue;
                if (Math.abs(Math.atan2(y, x)) > Math.toRadians(c.mount[5]) / 2) continue;
                if (Math.abs(Math.atan2(z, x)) > Math.toRadians(c.mount[6]) / 2) continue;
                // The tag's face (+X) must point back at the camera (within ~75°).
                Translation3d normal = new Translation3d(1, 0, 0).rotateBy(rel.getRotation());
                double facing = (normal.getX() * x + normal.getY() * y + normal.getZ() * z) / d;
                if (facing > -0.26) continue;
                count++;
                sumDist += d;
                visible.add((double) ci);
                visible.add((double) tag.ID);
            }
            if (count == 0) {
                c.botpose.set(new double[0]);
                continue;
            }
            double avg = sumDist / count;
            // Where the code thinks the robot is: the real camera pose with the ASSUMED mount undone.
            Pose2d cam2d = truth.transformBy(c.transform2d(ex, ey, eyaw));
            Pose2d robot = cam2d.transformBy(c.transform2d(0, 0, 0).inverse());
            double sxy = noise * Math.max(0.01, 0.015 * avg * avg / Math.sqrt(count));
            double sth = noise * Math.toRadians(count > 1 ? 0.5 : 2.0) * Math.max(1, avg / 2);
            double x = robot.getX() + random.nextGaussian() * sxy;
            double y = robot.getY() + random.nextGaussian() * sxy;
            double th = robot.getRotation().getRadians() + random.nextGaussian() * sth;
            c.botpose.set(new double[] { x, y, 0, 0, 0, th, count, avg, count > 1 ? 0 : 0.1,
                latencyMs, count > 1 ? 1 : 0, 0.3 * noise });
            reported.add((double) ci);
            reported.add(x);
            reported.add(y);
            reported.add(th);
        }

        // The depth camera is drawn too (its cone), although DepthCameraSim does its work.
        boolean depthOn = nt.setting("cam/depth/enabled", 1) > 0.5;
        addCamInfo(camInfo, camNames, 2, "depth", SimRobotConstants.kDepthCameraMount, depthOn);

        nt.array("Vision/cams", camInfo.stream().mapToDouble(Double::doubleValue).toArray());
        nt.strings("Vision/camNames", camNames.toArray(new String[0]));
        nt.array("Vision/visible", visible.stream().mapToDouble(Double::doubleValue).toArray());
        nt.array("Vision/reported", reported.stream().mapToDouble(Double::doubleValue).toArray());
    }

    private static void addCamInfo(List<Double> out, List<String> names, int group, String name, double[] m,
                                   boolean enabled) {
        names.add(name);
        out.add((double) group);
        out.add(m[0]);
        out.add(m[1]);
        out.add(Math.toRadians(m[3]));
        out.add(Math.toRadians(m[5]));
        out.add(m[7]);
        out.add(enabled ? 1.0 : 0.0);
    }
}
