package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;
import java.util.Set;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.pathfinding.Pathfinding;

import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringArraySubscriber;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Game pieces and obstacles from the Jetson's depth camera (Jetson_Component/).
 *
 * <p>The Jetson reports everything robot-relative. This class turns it into field
 * coordinates using the drivetrain's pose at the moment the frame was captured, then:
 * <ul>
 *   <li>keeps a short memory of obstacles (the camera only sees forward),
 *   <li>during autonomous, sends them to PathPlanner's pathfinder so on-the-fly paths
 *       (AutoBuilder.pathfindToPose) route around them,
 *   <li>during autonomous, slows / stops PathPlanner path following when an obstacle is
 *       in the robot's way (see {@link #pathSpeedScale}),
 *   <li>offers the nearest game piece and a command to drive to it.
 * </ul>
 */
public class JetsonDepthVision extends SubsystemBase {
    public static final String ROOT_TABLE = "JetsonVision";
    public static final String DEPTH_NAME = "depth";

    // --- tuning ---
    /** How long an obstacle is remembered after it was last seen (s). */
    private static final double kObstacleMemorySeconds = 1.0;
    /** Extra margin added around each obstacle for the pathfinder (m). */
    private static final double kObstacleInflation = 0.15;
    /** How often obstacles are pushed to PathPlanner (s). Each push can trigger a replan. */
    private static final double kPathfinderUpdatePeriod = 0.25;
    /** Path following: full speed until an obstacle is this close ahead (m, from the bumper). */
    private static final double kSlowDistance = 1.2;
    /** Path following: stop when an obstacle is this close ahead (m, from the bumper). */
    private static final double kStopDistance = 0.3;
    /** Robot size with bumpers (m), for the "in the way" corridor. Match the Jetson settings. */
    private static final double kRobotLength = 0.9;
    private static final double kRobotWidth = 0.9;
    /** Game pieces older than this are dropped (s). */
    private static final double kPieceTimeoutSeconds = 0.5;

    /** A game piece on the field. */
    public record GamePiece(int classId, String name, double confidence, Translation2d fieldPosition,
                            double distance, double timestamp) {}

    /** An obstacle as an axis-aligned field box. */
    public record Obstacle(Translation2d min, Translation2d max, double seenAt) {}

    private final CommandSwerveDrivetrain m_drivetrain;
    private final DoubleArraySubscriber m_pieces;
    private final StringArraySubscriber m_classes;
    private final DoubleArraySubscriber m_boxes;
    private final DoubleSubscriber m_latencyMs;

    private List<GamePiece> m_gamePieces = List.of();
    private final List<Obstacle> m_obstacles = new ArrayList<>();
    private boolean m_avoidance = true;
    private double m_lastPathfinderUpdate = 0;
    private boolean m_pathfinderHasObstacles = false;

    public JetsonDepthVision(CommandSwerveDrivetrain drivetrain) {
        this(drivetrain, ROOT_TABLE, DEPTH_NAME);
    }

    public JetsonDepthVision(CommandSwerveDrivetrain drivetrain, String rootTable, String depthName) {
        m_drivetrain = drivetrain;
        NetworkTable t = NetworkTableInstance.getDefault().getTable(rootTable).getSubTable(depthName);
        m_pieces = t.getSubTable("pieces").getDoubleArrayTopic("data").subscribe(new double[0]);
        m_classes = t.getSubTable("pieces").getStringArrayTopic("classes").subscribe(new String[0]);
        m_boxes = t.getSubTable("obstacles").getDoubleArrayTopic("boxes").subscribe(new double[0]);
        m_latencyMs = t.getSubTable("status").getDoubleTopic("latencyMs").subscribe(0);
        drivetrain.setPathSpeedScaler(this::pathSpeedScale);
    }

    /** Turn obstacle avoidance (pathfinder obstacles + path slow-down) on or off. */
    public void setAvoidanceEnabled(boolean enabled) { m_avoidance = enabled; }

    // ------------------------------------------------------------------ update
    @Override
    public void periodic() {
        double now = Timer.getFPGATimestamp();
        double latency = m_latencyMs.get() / 1000.0;

        TimestampedDoubleArray pieces = m_pieces.getAtomic();
        if (pieces.timestamp != 0) {
            double capture = pieces.timestamp / 1e6 - latency;
            Pose2d robot = poseAt(capture);
            String[] names = m_classes.get();
            List<GamePiece> list = new ArrayList<>();
            double[] v = pieces.value;
            for (int i = 0; i + 7 <= v.length; i += 7) {
                int cls = (int) v[i];
                Translation2d field = robot.transformBy(
                    new Transform2d(v[i + 2], v[i + 3], Rotation2d.kZero)).getTranslation();
                list.add(new GamePiece(cls, cls < names.length ? names[cls] : Integer.toString(cls), v[i + 1],
                    field, v[i + 5], capture));
            }
            m_gamePieces = Collections.unmodifiableList(list);
        }

        TimestampedDoubleArray boxes = m_boxes.getAtomic();
        if (boxes.timestamp != 0 && boxes.timestamp / 1e6 > newestObstacleTime()) {
            double capture = boxes.timestamp / 1e6 - latency;
            Pose2d robot = poseAt(capture);
            double[] v = boxes.value;
            List<Obstacle> fresh = new ArrayList<>();
            for (int i = 0; i + 6 <= v.length; i += 6) {
                fresh.add(toField(robot, v[i], v[i + 1], v[i + 2], v[i + 3], boxes.timestamp / 1e6));
            }
            // New sightings replace overlapping old ones; the rest (e.g. now out of view) expire on their own.
            m_obstacles.removeIf(old -> fresh.stream().anyMatch(n -> overlaps(old, n)));
            m_obstacles.addAll(fresh);
        }
        m_obstacles.removeIf(o -> now - o.seenAt() > kObstacleMemorySeconds);

        updatePathfinder(now);
    }

    private double newestObstacleTime() {
        double t = 0;
        for (Obstacle o : m_obstacles) t = Math.max(t, o.seenAt());
        return t;
    }

    private static boolean overlaps(Obstacle a, Obstacle b) {
        double m = 0.1; // treat touching / jittering boxes as the same object
        return a.min().getX() <= b.max().getX() + m && b.min().getX() <= a.max().getX() + m
            && a.min().getY() <= b.max().getY() + m && b.min().getY() <= a.max().getY() + m;
    }

    private Pose2d poseAt(double fpgaTime) {
        return m_drivetrain.samplePoseAt(fpgaTime).orElse(m_drivetrain.getState().Pose);
    }

    private static Obstacle toField(Pose2d robot, double minX, double minY, double maxX, double maxY, double seen) {
        double lx = Double.MAX_VALUE, ly = Double.MAX_VALUE, hx = -Double.MAX_VALUE, hy = -Double.MAX_VALUE;
        for (double[] c : new double[][] {{minX, minY}, {minX, maxY}, {maxX, minY}, {maxX, maxY}}) {
            Translation2d p = new Translation2d(c[0], c[1]).rotateBy(robot.getRotation()).plus(robot.getTranslation());
            lx = Math.min(lx, p.getX()); ly = Math.min(ly, p.getY());
            hx = Math.max(hx, p.getX()); hy = Math.max(hy, p.getY());
        }
        return new Obstacle(new Translation2d(lx, ly), new Translation2d(hx, hy), seen);
    }

    private void updatePathfinder(double now) {
        boolean active = m_avoidance && DriverStation.isAutonomousEnabled();
        if (!active) {
            if (m_pathfinderHasObstacles) {
                Pathfinding.setDynamicObstacles(List.of(), m_drivetrain.getState().Pose.getTranslation());
                m_pathfinderHasObstacles = false;
            }
            return;
        }
        if (now - m_lastPathfinderUpdate < kPathfinderUpdatePeriod) return;
        m_lastPathfinderUpdate = now;
        List<Pair<Translation2d, Translation2d>> list = new ArrayList<>();
        Translation2d pad = new Translation2d(kObstacleInflation, kObstacleInflation);
        for (Obstacle o : m_obstacles) list.add(Pair.of(o.min().minus(pad), o.max().plus(pad)));
        Pathfinding.setDynamicObstacles(list, m_drivetrain.getState().Pose.getTranslation());
        m_pathfinderHasObstacles = !list.isEmpty();
    }

    // -------------------------------------------------------- path slow-down
    /**
     * Scale (0..1) for PathPlanner's translation output: 1 = clear, 0 = obstacle right in
     * front of where the robot is driving. Only active in autonomous.
     */
    public double pathSpeedScale(ChassisSpeeds robotRelative) {
        if (!m_avoidance || !DriverStation.isAutonomousEnabled() || m_obstacles.isEmpty()) return 1.0;
        double speed = Math.hypot(robotRelative.vxMetersPerSecond, robotRelative.vyMetersPerSecond);
        if (speed < 0.05) return 1.0;
        double dx = robotRelative.vxMetersPerSecond / speed, dy = robotRelative.vyMetersPerSecond / speed;
        // Half the robot's extent along / across the travel direction.
        double halfAlong = Math.abs(dx) * kRobotLength / 2 + Math.abs(dy) * kRobotWidth / 2;
        double halfAcross = Math.abs(dy) * kRobotLength / 2 + Math.abs(dx) * kRobotWidth / 2;
        Pose2d robot = m_drivetrain.getState().Pose;
        double nearest = Double.MAX_VALUE;
        for (Obstacle o : m_obstacles) {
            // Sample the box every 10 cm (boxes are small grid blobs).
            for (double x = o.min().getX(); x <= o.max().getX() + 1e-6; x += 0.1) {
                for (double y = o.min().getY(); y <= o.max().getY() + 1e-6; y += 0.1) {
                    Translation2d p = new Translation2d(x, y).minus(robot.getTranslation())
                        .rotateBy(robot.getRotation().unaryMinus());
                    double along = p.getX() * dx + p.getY() * dy;
                    double across = Math.abs(-p.getX() * dy + p.getY() * dx);
                    if (along > 0 && across < halfAcross + 0.1) nearest = Math.min(nearest, along - halfAlong);
                }
            }
        }
        if (nearest == Double.MAX_VALUE) return 1.0;
        return Math.max(0.0, Math.min(1.0, (nearest - kStopDistance) / (kSlowDistance - kStopDistance)));
    }

    // -------------------------------------------------------------- queries
    /** Game pieces seen in the last {@value #kPieceTimeoutSeconds} s, nearest first, in field coordinates. */
    public List<GamePiece> getGamePieces() {
        double now = Timer.getFPGATimestamp();
        return m_gamePieces.stream().filter(g -> now - g.timestamp() < kPieceTimeoutSeconds + 0.1).toList();
    }

    public Optional<GamePiece> getNearestGamePiece() {
        return getGamePieces().stream().findFirst();
    }

    /** Current obstacle memory, in field coordinates. */
    public List<Obstacle> getObstacles() { return List.copyOf(m_obstacles); }

    /**
     * Pathfind to the nearest visible game piece, arriving facing it and stopping
     * {@code standoffMeters} short of its center (so the intake meets it). Does nothing if none is seen.
     */
    public Command driveToNearestGamePiece(PathConstraints constraints, double standoffMeters) {
        return Commands.defer(() -> {
            Optional<GamePiece> piece = getNearestGamePiece();
            if (piece.isEmpty() || !AutoBuilder.isConfigured()) return Commands.none();
            Translation2d target = piece.get().fieldPosition();
            Translation2d from = m_drivetrain.getState().Pose.getTranslation();
            Rotation2d heading = target.minus(from).getAngle();
            Translation2d stop = target.minus(new Translation2d(standoffMeters, heading));
            return AutoBuilder.pathfindToPose(new Pose2d(stop, heading), constraints, 0.0);
        }, Set.of(m_drivetrain));
    }
}
