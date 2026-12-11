package frc.robot.sim;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringArrayPublisher;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.subsystems.JetsonDepthVision;

/**
 * ★ NEW (sim only) — the Jetson's depth camera (ZED X Mini / Orbbec) with the YOLO
 * game-piece detector and the obstacle grid (Jetson_Component/).
 *
 * Publishes EXACTLY the real service's topics, so JetsonDepthVision runs unchanged
 * (all robot-relative, WPILib axes, see Jetson_Component/jetson_vision/nt_depth.py):
 *   /JetsonVision/depth/pieces/data        7 per piece: classId, confidence, x, y, z, distance, angleDeg
 *   /JetsonVision/depth/obstacles/boxes    6 per obstacle: minX, minY, maxX, maxY, height, distance
 *   /JetsonVision/depth/obstacles/sectors  nearest distance per slice of the view, right → left
 *   /JetsonVision/depth/status/...         connected, fps, latencyMs, heartbeat
 *
 * What the camera sees is worked out 2-D from the TRUTH at capture time: game pieces
 * and the sides of other robots inside the field of view and range, hidden when another
 * robot is in the way. The field walls are reported too (the real camera sees them),
 * so the robot code's wall filter is exercised.
 *
 * Settings (/Sim/Control/cam/depth/...): enabled, noise, latencyMs, dropPct, mountErrX,
 * mountErrY, mountErrYawDeg — the same as the tag cameras.
 */
public class DepthCameraSim {
    private static final double kStep = 0.05;     // perimeter sample spacing (m)
    private static final double kObstacleHeight = 0.6;
    private static final double kWallHeight = 0.5;
    private static final int kSectors = 9;

    private final SimNT nt;
    private final WorldModel world;
    private final SimWorldObjects objects;
    private final Random random = new Random(20);
    private final double[] mount = SimRobotConstants.kDepthCameraMount;

    private final BooleanPublisher connected;
    private final DoublePublisher fps, latency, nearest;
    private final IntegerPublisher heartbeat;
    private final DoubleArrayPublisher pieces, boxes, sectors, angles;
    private final StringArrayPublisher classes;
    private int seq = 0;
    private int loops = 0;

    public DepthCameraSim(SimNT nt, WorldModel world, SimWorldObjects objects) {
        this.nt = nt;
        this.world = world;
        this.objects = objects;
        NetworkTable t = NetworkTableInstance.getDefault().getTable(JetsonDepthVision.ROOT_TABLE)
            .getSubTable(JetsonDepthVision.DEPTH_NAME);
        var fast = new PubSubOption[] { PubSubOption.keepDuplicates(true) };
        NetworkTable s = t.getSubTable("status"), p = t.getSubTable("pieces"), o = t.getSubTable("obstacles");
        connected = s.getBooleanTopic("connected").publish();
        fps = s.getDoubleTopic("fps").publish();
        latency = s.getDoubleTopic("latencyMs").publish(fast);
        heartbeat = s.getIntegerTopic("heartbeat").publish(fast);
        pieces = p.getDoubleArrayTopic("data").publish(fast);
        classes = p.getStringArrayTopic("classes").publish();
        boxes = o.getDoubleArrayTopic("boxes").publish(fast);
        sectors = o.getDoubleArrayTopic("sectors").publish(fast);
        angles = o.getDoubleArrayTopic("sectorAnglesDeg").publish();
        nearest = o.getDoubleTopic("nearest").publish(fast);
        classes.set(new String[] { "fuel" });
        double half = mount[5] / 2, width = mount[5] / kSectors;
        double[] a = new double[kSectors];
        for (int i = 0; i < kSectors; i++) a[i] = mount[3] - half + width * (i + 0.5);
        angles.set(a);
    }

    public void update(double fieldLength, double fieldWidth) {
        boolean enabled = nt.setting("cam/depth/enabled", 1) > 0.5;
        connected.set(enabled);
        if (!enabled) {
            fps.set(0);
            return;
        }
        // The real camera runs ~30 fps; the robot loop is 50 Hz: publish 3 of every 5 loops.
        if (loops++ % 5 % 2 == 1) return;
        fps.set(30);

        double noise = nt.setting("cam/depth/noise", 1);
        double latencyMs = nt.setting("cam/depth/latencyMs", 60);
        double dropPct = nt.setting("cam/depth/dropPct", 0);
        double ex = nt.setting("cam/depth/mountErrX", 0);
        double ey = nt.setting("cam/depth/mountErrY", 0);
        double eyaw = nt.setting("cam/depth/mountErrYawDeg", 0);
        if (random.nextDouble() * 100 < dropPct) return;

        double now = Timer.getFPGATimestamp();
        Pose2d truth = world.truthAt(now - latencyMs / 1000.0);
        Transform2d assumed = new Transform2d(mount[0], mount[1], Rotation2d.fromDegrees(mount[3]));
        Pose2d cam = truth.transformBy(new Transform2d(mount[0] + ex, mount[1] + ey,
            Rotation2d.fromDegrees(mount[3] + eyaw)));
        double halfFov = Math.toRadians(mount[5]) / 2, range = mount[7];

        List<double[][]> quads = new ArrayList<>();
        for (var o : objects.obstacles()) quads.add(o.corners());

        // ── Game pieces ──
        // Candidates: inside the view and range, not behind another robot. Nearest first.
        List<double[]> cand = new ArrayList<>(); // {relX, relY, distance, angle}
        for (Translation2d piece : objects.pieces()) {
            Translation2d rel = piece.minus(cam.getTranslation()).rotateBy(cam.getRotation().unaryMinus());
            double d = rel.getNorm();
            if (d < SimRobotConstants.kDepthMinRangeM || d > SimRobotConstants.kDepthPieceRangeM) continue;
            double ang = Math.atan2(rel.getY(), rel.getX());
            if (Math.abs(ang) > halfFov) continue;
            if (occluded(cam, piece, d, quads)) continue;
            cand.add(new double[] { rel.getX(), rel.getY(), d, ang });
        }
        cand.sort((a, b) -> Double.compare(a[2], b[2]));
        List<double[]> found = new ArrayList<>();
        for (int i = 0; i < cand.size() && found.size() < SimRobotConstants.kDepthMaxDetections; i++) {
            double[] c = cand.get(i);
            double d = c[2];
            if (hiddenByNearerBall(cand, i, mount[2])) continue;
            if (random.nextDouble() < 0.03 * d) continue; // the detector misses some far ones
            Translation2d rel = new Translation2d(c[0], c[1]);
            double sigma = noise * (0.01 + 0.008 * d * d);
            Translation2d noisy = new Translation2d(rel.getX() + random.nextGaussian() * sigma,
                rel.getY() + random.nextGaussian() * sigma);
            Translation2d robotRel = toRobot(assumed, noisy);
            found.add(new double[] { 0, 0.85 - 0.05 * d, robotRel.getX(), robotRel.getY(),
                SimRobotConstants.kPieceDiameterM / 2, robotRel.getNorm(),
                Math.toDegrees(Math.atan2(robotRel.getY(), robotRel.getX())) });
        }
        found.sort((a, b) -> Double.compare(a[5], b[5]));
        double[] pieceData = new double[found.size() * 7];
        for (int i = 0; i < found.size(); i++) System.arraycopy(found.get(i), 0, pieceData, i * 7, 7);

        // ── Obstacles: visible parts of other robots and the walls ──
        double[] sector = new double[kSectors];
        java.util.Arrays.fill(sector, range);
        List<double[]> boxList = new ArrayList<>();
        for (double[][] q : quads) {
            List<Translation2d> pts = new ArrayList<>();
            for (int i = 0; i < 4; i++) sampleSegment(q[i], q[(i + 1) % 4], pts);
            addBox(boxList, visiblePoints(cam, assumed, pts, quads, halfFov, range, noise, sector), kObstacleHeight);
        }
        double o = 0.04; // wall thickness: the face is the field edge, the rest is outside
        double[][][] walls = {
            {{-o, -o}, {fieldLength + o, -o}}, {{fieldLength + o, -o}, {fieldLength + o, fieldWidth + o}},
            {{fieldLength + o, fieldWidth + o}, {-o, fieldWidth + o}}, {{-o, fieldWidth + o}, {-o, -o}}};
        for (double[][] w : walls) {
            List<Translation2d> pts = new ArrayList<>();
            sampleSegment(w[0], w[1], pts);
            addBox(boxList, visiblePoints(cam, assumed, pts, quads, halfFov, range, noise, sector), kWallHeight);
        }
        boxList.sort((a, b) -> Double.compare(a[5], b[5]));
        double[] boxData = new double[boxList.size() * 6];
        for (int i = 0; i < boxList.size(); i++) System.arraycopy(boxList.get(i), 0, boxData, i * 6, 6);
        double near = range;
        for (double s : sector) near = Math.min(near, s);

        // Robot code subtracts latencyMs from the publish time to get the capture time.
        seq++;
        heartbeat.set(seq);
        latency.set(latencyMs);
        pieces.set(pieceData);
        boxes.set(boxData);
        sectors.set(sector);
        nearest.set(near);
    }

    /**
     * True if nearer balls hide most of ball i. The camera is higher than the balls, so it sees
     * over a nearer ball: the part of ball i above the line from the camera over the nearer
     * ball's top is visible. YOLO needs about 40% of the ball.
     */
    private static boolean hiddenByNearerBall(List<double[]> cand, int i, double camHeight) {
        double h = SimRobotConstants.kPieceDiameterM, r = h / 2;
        double[] c = cand.get(i);
        for (int j = 0; j < i; j++) {
            double[] o = cand.get(j);
            if (o[2] > c[2] - r) break; // sorted: the rest aren't in front of it
            double overlap = Math.asin(Math.min(1, r / o[2])) + Math.asin(Math.min(1, r / c[2]));
            if (Math.abs(Math.IEEEremainder(c[3] - o[3], 2 * Math.PI)) > 0.7 * overlap) continue;
            double graze = camHeight - (camHeight - h) * c[2] / o[2]; // the sightline's height at ball i
            double visible = (h - Math.max(0, graze)) / h;
            if (visible < 0.4) return true;
        }
        return false;
    }

    /** Camera-frame point → robot frame, using the mount the robot code BELIEVES. */
    private static Translation2d toRobot(Transform2d assumed, Translation2d camRel) {
        return camRel.rotateBy(assumed.getRotation()).plus(assumed.getTranslation());
    }

    private static void sampleSegment(double[] a, double[] b, List<Translation2d> out) {
        double len = Math.hypot(b[0] - a[0], b[1] - a[1]);
        int n = Math.max(1, (int) Math.ceil(len / kStep));
        for (int i = 0; i <= n; i++) {
            double t = (double) i / n;
            out.add(new Translation2d(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])));
        }
    }

    /** Points of one object the camera can see, robot-relative; also updates the sector distances. */
    private List<Translation2d> visiblePoints(Pose2d cam, Transform2d assumed, List<Translation2d> pts,
                                              List<double[][]> quads, double halfFov, double range,
                                              double noise, double[] sector) {
        List<Translation2d> out = new ArrayList<>();
        for (Translation2d p : pts) {
            Translation2d rel = p.minus(cam.getTranslation()).rotateBy(cam.getRotation().unaryMinus());
            double d = rel.getNorm();
            if (d < 0.25 || d > range) continue;
            double ang = Math.atan2(rel.getY(), rel.getX());
            if (Math.abs(ang) > halfFov) continue;
            if (occluded(cam, p, d - 0.03, quads)) continue; // its own front face hides its back
            double sigma = noise * (0.005 + 0.005 * d * d);
            Translation2d noisy = new Translation2d(rel.getX() + random.nextGaussian() * sigma,
                rel.getY() + random.nextGaussian() * sigma);
            Translation2d r = toRobot(assumed, noisy);
            out.add(r);
            // Sectors: slices of the view, right → left, by angle in the robot frame.
            double angDeg = Math.toDegrees(Math.atan2(r.getY(), r.getX()));
            int i = (int) Math.floor((angDeg - (mount[3] - mount[5] / 2)) / (mount[5] / kSectors));
            if (i >= 0 && i < kSectors) sector[i] = Math.min(sector[i], r.getNorm());
        }
        return out;
    }

    private static void addBox(List<double[]> out, List<Translation2d> pts, double height) {
        if (pts.size() < 2) return;
        double lx = 1e9, ly = 1e9, hx = -1e9, hy = -1e9, d = 1e9;
        for (Translation2d p : pts) {
            lx = Math.min(lx, p.getX()); ly = Math.min(ly, p.getY());
            hx = Math.max(hx, p.getX()); hy = Math.max(hy, p.getY());
            d = Math.min(d, p.getNorm());
        }
        out.add(new double[] { lx, ly, hx, hy, height, d });
    }

    /** True if another robot is between the camera and a point {@code dist} away. */
    private static boolean occluded(Pose2d cam, Translation2d p, double dist, List<double[][]> quads) {
        double dx = p.getX() - cam.getX(), dy = p.getY() - cam.getY(), n = Math.hypot(dx, dy);
        if (n < 1e-9) return false;
        dx /= n;
        dy /= n;
        for (double[][] q : quads) {
            if (SimWorldObjects.rayHit(cam.getX(), cam.getY(), dx, dy, q) < dist) return true;
        }
        return false;
    }
}
