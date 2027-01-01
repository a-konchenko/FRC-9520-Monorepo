package frc.robot.sim;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import com.limelightvision.sim.LimelightHardware;
import com.limelightvision.sim.LimelightSim;

import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

import frc.robot.subsystems.SystemcoreVision;

/**
 * ★ NEW (sim only) — the AprilTag cameras in the Systemcore's USB ports.
 *
 * One LimelightSim (Limelight's own camera simulator) per row of SystemcoreVision.CAMERAS. It
 * publishes what the real camera would, so the robot code's SystemcoreVision runs unchanged.
 *
 * The cameras look from the TRUTH, so vision corrects the drifting estimate just like on the
 * field. Mount error (where the camera really is vs. where the table says) biases the pose the
 * same way it would on the robot.
 *
 * Settings (/Sim/Control/cam/systemcore/...): enabled, noise (× normal), latencyMs, dropPct,
 * mountErrX, mountErrY, mountErrYawDeg.
 *
 * Robot → UI (/Sim/Vision/...):
 *   cams       {group 0=systemcore 1=depth, x, y, yawRad, hfovRad, range, enabled} per camera
 *   camNames   string[] "systemcore/front-left", ...
 *   visible    {cameraIndex, tagId} per tag seen in the latest picture
 *   reported   {cameraIndex, x, y, θ} per camera whose pose the robot code just used
 */
public class SystemcoreCameraSim {
    /** LimelightSim's normal pixel noise. */
    private static final double kPixelNoise = 0.25;

    private record Cam(SystemcoreVision.Camera info, LimelightSim sim) {}

    private final SimNT nt;
    private final WorldModel world;
    private final SystemcoreVision vision;
    private final List<Cam> cams = new ArrayList<>();
    private final Random random = new Random(9520);

    public SystemcoreCameraSim(SimNT nt, WorldModel world, SystemcoreVision vision) {
        this.nt = nt;
        this.world = world;
        this.vision = vision;
        var hardware = new LimelightHardware(SimRobotConstants.kTagCameraWidthPx, SimRobotConstants.kTagCameraHeightPx,
            SimRobotConstants.kTagCameraHfovDeg, SimRobotConstants.kTagCameraFps);
        for (var c : SystemcoreVision.CAMERAS) {
            cams.add(new Cam(c, new LimelightSim(c.port(), hardware)
                .withMaxRangeMeters(SimRobotConstants.kTagCameraRangeM).withSeed(9520 + cams.size())));
        }
    }

    /** The UI switched fields: the cameras look for that field's tags (none on B8). */
    public void setField(Field field) { vision.setField(field); }

    /** Run every loop. */
    public void update() {
        boolean enabled = setting("enabled", 1) > 0.5;
        double noise = setting("noise", 1);
        double latencyMs = setting("latencyMs", 30);
        double dropPct = setting("dropPct", 0);
        double ex = setting("mountErrX", 0), ey = setting("mountErrY", 0), eyaw = setting("mountErrYawDeg", 0);

        Pose3d truth = new Pose3d(world.getTruth());
        List<Double> visible = new ArrayList<>(), reported = new ArrayList<>(), camInfo = new ArrayList<>();
        List<String> names = new ArrayList<>();
        for (int i = 0; i < cams.size(); i++) {
            Cam c = cams.get(i);
            Pose3d mount = c.info.mount();
            addCamInfo(camInfo, names, 0, "systemcore/" + c.info.name(), mount.getX(), mount.getY(),
                mount.getRotation().getZ(), SimRobotConstants.kTagCameraHfovDeg, SimRobotConstants.kTagCameraRangeM, enabled);
            c.sim.setConnected(enabled);
            c.sim.withPixelNoise(kPixelNoise * noise).withCaptureLatencyMillis(0, 0)
                .withTargetingLatencyMillis(latencyMs, latencyMs);
            if (random.nextDouble() * 100 >= dropPct) c.sim.update(seenFrom(truth, mount, ex, ey, eyaw));
            if (!enabled) continue;

            for (int id : c.sim.getVisibleTagIds()) {
                visible.add((double) i);
                visible.add((double) id);
            }
            final double index = i;
            vision.latestPose(c.info.name()).ifPresent(p -> {
                reported.add(index);
                reported.add(p.getX());
                reported.add(p.getY());
                reported.add(p.getRotation().getRadians());
            });
        }

        // The depth camera is drawn too (its cone), although DepthCameraSim does its work.
        double[] d = SimRobotConstants.kDepthCameraMount;
        addCamInfo(camInfo, names, 1, "depth", d[0], d[1], Math.toRadians(d[3]), d[5], d[7],
            nt.setting("cam/depth/enabled", 1) > 0.5);

        nt.array("Vision/cams", flat(camInfo));
        nt.strings("Vision/camNames", names.toArray(new String[0]));
        nt.array("Vision/visible", flat(visible));
        nt.array("Vision/reported", flat(reported));
    }

    private double setting(String name, double defaultValue) { return nt.setting("cam/systemcore/" + name, defaultValue); }

    /**
     * LimelightSim puts the camera at robot pose + the table's mount. To have it look from where a
     * misplaced camera really is, give it the robot pose that lands the table's mount there.
     */
    static Pose3d seenFrom(Pose3d truth, Pose3d mount, double errX, double errY, double errYawDeg) {
        if (errX == 0 && errY == 0 && errYawDeg == 0) return truth;
        var r = mount.getRotation();
        Pose3d actual = new Pose3d(mount.getX() + errX, mount.getY() + errY, mount.getZ(),
            new Rotation3d(r.getX(), r.getY(), r.getZ() + Math.toRadians(errYawDeg)));
        return truth.transformBy(asTransform(actual)).transformBy(asTransform(mount).inverse());
    }

    private static Transform3d asTransform(Pose3d p) { return new Transform3d(p.getTranslation(), p.getRotation()); }

    private static double[] flat(List<Double> list) { return list.stream().mapToDouble(Double::doubleValue).toArray(); }

    private static void addCamInfo(List<Double> out, List<String> names, int group, String name, double x, double y,
                                   double yawRad, double hfovDeg, double range, boolean enabled) {
        names.add(name);
        out.addAll(List.of((double) group, x, y, yawRad, Math.toRadians(hfovDeg), range, enabled ? 1.0 : 0.0));
    }
}
