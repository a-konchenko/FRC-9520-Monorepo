package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;
import java.util.Set;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.pathfinding.Pathfinding;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.util.Pair;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.DoubleSubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.NetworkTablesJNI;
import org.wpilib.networktables.StringArraySubscriber;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.TimestampedDoubleArray;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;

import frc.robot.PathPlannerSupport;
import frc.robot.autonomy.CollisionPredictor;
import frc.robot.autonomy.CollisionPredictor.Box;
import frc.robot.autonomy.GamePieceMap;

/**
 * Game pieces and obstacles from the Jetson's depth camera (Jetson_Component/).
 *
 * <p>The Jetson reports everything robot-relative. This class turns it into field
 * coordinates using the drivetrain's pose at the moment the frame was captured, then:
 * <ul>
 *   <li>keeps a short memory of obstacles (the camera only sees forward), ignoring the
 *       field walls;
 *   <li>estimates a collision probability for each obstacle from the robot's pose and
 *       velocity ({@link CollisionPredictor});
 *   <li>during autonomous, steers PathPlanner path following around obstacles (or slows /
 *       stops when there is no way around) and sends the obstacles to PathPlanner's
 *       pathfinder so on-the-fly paths route around them;
 *   <li>remembers game pieces ({@link GamePieceMap}) and picks the densest reachable
 *       cluster as the next target ({@link #bestTarget}).
 * </ul>
 *
 * <p>Everything it decides is published under {@code /Autonomy/} so the simulator and
 * dashboards can draw it:
 * <ul>
 *   <li>{@code obstacles}: 9 per obstacle: centerX, centerY, halfX, halfY, angleRad, vx, vy
 *       (estimated, m/s), collisionProbability (0..1, at the current velocity),
 *       timeToCollision (s, -1 = never)
 *   <li>{@code pieces}: 3 per remembered piece: x, y, density
 *   <li>{@code target}: pieceX, pieceY, clusterX, clusterY, density (empty = none)
 *   <li>{@code avoidance}: requestedVx, requestedVy, chosenVx, chosenVy, requestedRisk,
 *       chosenRisk, deflectionDeg, speedScale, active (empty = not avoiding this loop)
 *   <li>{@code state}: what CollectGamePiecesCommand is doing (seek / scan / explore / idle)
 *   <li>{@code route}: x, y per corner of the route it is following (empty = none)
 * </ul>
 */
public class JetsonDepthVision extends SubsystemBase {
    public static final String ROOT_TABLE = "JetsonVision";
    public static final String DEPTH_NAME = "depth";

    // --- tuning ---
    /** How long an obstacle is remembered after it was last seen (s). */
    private static final double kObstacleMemorySeconds = 1.0;
    /** How often obstacles are pushed to PathPlanner (s). Each push can trigger a replan. */
    private static final double kPathfinderUpdatePeriod = 0.25;
    /** Boxes whose center is within this of the field edge (or outside it) are the wall (m). See isWall. */
    private static final double kWallMargin = 0.20;
    /** Depth camera horizontal half field of view, and the range pieces are reliably seen in. */
    private static final double kCameraHalfFovRad = Math.toRadians(80.0 / 2.0);
    private static final double kPieceMinRange = 0.5;
    private static final double kPieceMaxRange = 4.0;
    /** Obstacles are tracked up to this speed (m/s); faster apparent motion is a different object. */
    private static final double kMaxObstacleSpeed = 4.0;
    /** Slower apparent obstacle motion is treated as standing still (m/s): box centers jitter. */
    private static final double kMinObstacleSpeed = 0.6;
    /** Obstacle velocity is fitted over this much history (s)... */
    private static final double kTrackSeconds = 0.6;
    /** ...and only once there is at least this much (s)... */
    private static final double kMinTrackSpan = 0.3;
    /** ...and only if the sightings fit a straight line this well (RMS, m). */
    private static final double kMaxTrackResidual = 0.05;
    /** Pieces this close to the robot center are under the bumpers / in the intake (m). */
    private static final double kPieceUnderRobotRadius = 0.35;

    /** A game piece seen in the latest frame, in field coordinates. */
    public record GamePiece(int classId, String name, double confidence, Translation2d fieldPosition,
                            double distance, double timestamp) {}

    /**
     * An obstacle on the field: the camera's robot-relative box, placed with the robot's pose
     * (so it keeps its orientation; see {@link Box}).
     */
    public record Obstacle(Box box, double seenAt, double capturedAt, List<double[]> track) {
            /** Field-axis-aligned bounds, lower corner. */
        public Translation2d min() { double[] b = box.bounds(); return new Translation2d(b[0], b[1]); }
        /** Field-axis-aligned bounds, upper corner. */
        public Translation2d max() { double[] b = box.bounds(); return new Translation2d(b[2], b[3]); }
    }

    private final CommandSwerveDrivetrain m_drivetrain;
    private final DoubleArraySubscriber m_pieces;
    private final StringArraySubscriber m_classes;
    private final DoubleArraySubscriber m_boxes;
    private final DoubleSubscriber m_latencyMs;

    private final CollisionPredictor m_predictor = new CollisionPredictor(new CollisionPredictor.Config());
    private final GamePieceMap m_map = new GamePieceMap();
    private final double m_fieldLength;
    private final double m_fieldWidth;

    private List<GamePiece> m_gamePieces = List.of();
    private double m_lastPiecesTime = 0;
    private final List<Obstacle> m_obstacles = new ArrayList<>();
    private double m_lastBoxesTime = 0;
    private boolean m_avoidance = true;
    private double m_lastPathfinderUpdate = 0;
    private boolean m_pathfinderHasObstacles = false;
    private int m_avoidSide = 0;
    private CollisionPredictor.Result m_lastAvoid = null;
    private double m_lastAvoidTime = 0;
    private double[] m_lastDesired = {0, 0};

    // /Autonomy telemetry
    private final DoubleArrayPublisher m_pubObstacles, m_pubPieces, m_pubTarget, m_pubAvoid, m_pubRoute;
    private final StringPublisher m_pubState;

    public JetsonDepthVision(CommandSwerveDrivetrain drivetrain) {
        this(drivetrain, ROOT_TABLE, DEPTH_NAME);
    }

    public JetsonDepthVision(CommandSwerveDrivetrain drivetrain, String rootTable, String depthName) {
        m_drivetrain = drivetrain;
        NetworkTableInstance nt = NetworkTableInstance.getDefault();
        NetworkTable t = nt.getTable(rootTable).getSubTable(depthName);
        m_pieces = t.getSubTable("pieces").getDoubleArrayTopic("data").subscribe(new double[0]);
        m_classes = t.getSubTable("pieces").getStringArrayTopic("classes").subscribe(new String[0]);
        m_boxes = t.getSubTable("obstacles").getDoubleArrayTopic("boxes").subscribe(new double[0]);
        m_latencyMs = t.getSubTable("status").getDoubleTopic("latencyMs").subscribe(0);

        double length = 16.54, width = 8.07;
        try {
            Field layout = Field.loadField(Fields.FRC_2026_REBUILT_ANDY_MARK);
            length = layout.getFieldLength();
            width = layout.getFieldWidth();
        } catch (Exception e) {
            DriverStationErrors.reportWarning("JetsonDepthVision: no field layout, using default size", false);
        }
        m_fieldLength = length;
        m_fieldWidth = width;

        NetworkTable a = nt.getTable("Autonomy");
        m_pubObstacles = a.getDoubleArrayTopic("obstacles").publish();
        m_pubPieces = a.getDoubleArrayTopic("pieces").publish();
        m_pubTarget = a.getDoubleArrayTopic("target").publish();
        m_pubAvoid = a.getDoubleArrayTopic("avoidance").publish();
        m_pubState = a.getStringTopic("state").publish();
        m_pubRoute = a.getDoubleArrayTopic("route").publish();
        m_pubState.set("idle");

        // PathPlanner only creates its pathfinder when a pathfinding command is built; make sure
        // it exists before obstacles are pushed to it (works without a navgrid.json too).
        if (PathPlannerSupport.AVAILABLE) Pathfinding.ensureInitialized();
        drivetrain.setPathSpeedFilter(this::filterPathSpeeds);
    }

    /** Turn obstacle avoidance (steering, slow-down, pathfinder obstacles) on or off. */
    public void setAvoidanceEnabled(boolean enabled) { m_avoidance = enabled; }

    public CollisionPredictor predictor() { return m_predictor; }

    public GamePieceMap pieceMap() { return m_map; }

    /** Shown in the simulator / dashboards (e.g. "seek", "scan", "explore"). */
    public void setAutonomyState(String state) { m_pubState.set(state); }

    /** The route an autonomy command is following (corners, ending at its goal), for dashboards. */
    public void setRoute(List<Translation2d> route) {
        double[] v = new double[route.size() * 2];
        for (int i = 0; i < route.size(); i++) {
            v[2 * i] = route.get(i).getX();
            v[2 * i + 1] = route.get(i).getY();
        }
        m_pubRoute.set(v);
    }

    // ------------------------------------------------------------------ update
    @Override
    public void periodic() {
        double now = Timer.getMonotonicTimestamp();
        double latency = m_latencyMs.get() / 1000.0;
        Pose2d current = m_drivetrain.getState().Pose;

        TimestampedDoubleArray pieces = m_pieces.getAtomic();
        if (pieces.timestamp != 0) {
            double capture = ntToMonotonicSeconds(pieces.timestamp) - latency;
            if (capture > m_lastPiecesTime) {
                m_lastPiecesTime = capture;
                Pose2d robot = poseAt(capture);
                String[] names = m_classes.get();
                List<GamePiece> list = new ArrayList<>();
                List<Translation2d> seen = new ArrayList<>();
                double[] v = pieces.value;
                for (int i = 0; i + 7 <= v.length; i += 7) {
                    int cls = (int) v[i];
                    Translation2d field = robot.transformBy(
                        new Transform2d(v[i + 2], v[i + 3], Rotation2d.ZERO)).getTranslation();
                    if (!onField(field, 0)) continue;
                    list.add(new GamePiece(cls, cls < names.length ? names[cls] : Integer.toString(cls), v[i + 1],
                        field, v[i + 5], capture));
                    seen.add(field);
                }
                m_gamePieces = Collections.unmodifiableList(list);
                m_map.addObservations(seen, now);
                List<Box> blockers = new ArrayList<>(m_obstacles.size());
                for (Obstacle o : m_obstacles) if (!isWall(o)) blockers.add(o.box());
                m_map.markMissing(robot, kCameraHalfFovRad, kPieceMinRange, kPieceMaxRange, seen, blockers);
            }
        }
        m_map.removeNear(current.getTranslation(), kPieceUnderRobotRadius);
        m_map.prune(now);

        TimestampedDoubleArray boxes = m_boxes.getAtomic();
        if (boxes.timestamp != 0) {
            double capture = ntToMonotonicSeconds(boxes.timestamp) - latency;
            if (capture > m_lastBoxesTime) {
                m_lastBoxesTime = capture;
                Pose2d robot = poseAt(capture);
                double[] v = boxes.value;
                for (int i = 0; i + 6 <= v.length; i += 6) {
                    Obstacle o = toField(robot, v[i], v[i + 1], v[i + 2], v[i + 3], now, capture);
                    if (!isWall(o)) remember(o, now);
                }
            }
        }
        m_obstacles.removeIf(o -> now - o.seenAt() > kObstacleMemorySeconds);

        updatePathfinder(now);
        publish(current, now);
    }

    private boolean onField(Translation2d p, double margin) {
        return p.getX() > margin && p.getX() < m_fieldLength - margin
            && p.getY() > margin && p.getY() < m_fieldWidth - margin;
    }

    /**
     * The field walls show up as obstacles; the pathfinder already knows about them. A box
     * is the wall if its center is at / past the edge, or it reaches outside the field (a
     * robot on the field can't; the wall and anything merged into it does).
     */
    private boolean isWall(Obstacle o) {
        if (!onField(new Translation2d(o.box().centerX(), o.box().centerY()), kWallMargin)) return true;
        double out = 0.05;
        return o.min().getX() < -out || o.min().getY() < -out
            || o.max().getX() > m_fieldLength + out || o.max().getY() > m_fieldWidth + out;
    }

    private static boolean overlaps(Obstacle a, Obstacle b) {
        double m = 0.1; // treat touching / jittering boxes as the same object
        return a.min().getX() <= b.max().getX() + m && b.min().getX() <= a.max().getX() + m
            && a.min().getY() <= b.max().getY() + m && b.min().getY() <= a.max().getY() + m;
    }

    /**
     * Convert an NT timestamp (nanoseconds, NT clock) to WPILib monotonic seconds. On the robot the two
     * clocks are normally the same; measuring the offset keeps this right if they are not
     * (some simulators / NT clients).
     */
    public static double ntToMonotonicSeconds(long ntNanos) {
        long offset = NetworkTablesJNI.now() - RobotController.getMonotonicTime();
        return (ntNanos - offset) / 1e9;
    }

    private Pose2d poseAt(double fpgaTime) {
        return m_drivetrain.samplePoseAt(fpgaTime).orElse(m_drivetrain.getState().Pose);
    }

    private static Obstacle toField(Pose2d robot, double minX, double minY, double maxX, double maxY, double seen,
                                    double captured) {
        Translation2d center = new Translation2d((minX + maxX) / 2, (minY + maxY) / 2)
            .rotateBy(robot.getRotation()).plus(robot.getTranslation());
        return new Obstacle(new Box(center.getX(), center.getY(), (maxX - minX) / 2, (maxY - minY) / 2,
            robot.getRotation().getRadians()), seen, captured,
            List.<double[]>of(new double[] {captured, center.getX(), center.getY()}));
    }

    /**
     * Merge a sighting into the obstacle memory. Up close another robot only partly fits in
     * the camera's view, so a sighting may be a small piece of something remembered: it then
     * just keeps that memory fresh. A sighting replaces old ones it overlaps only when it is
     * at least as complete a view. Old ones not seen again expire on their own.
     */
    private void remember(Obstacle o, double now) {
        Obstacle prev = previousSighting(o);
        if (prev != null) o = withVelocity(o, prev);
        double area = o.box().halfX() * o.box().halfY();
        boolean partOfKnown = false;
        for (int k = m_obstacles.size() - 1; k >= 0; k--) {
            Obstacle old = m_obstacles.get(k);
            if (!overlaps(old, o)) continue;
            if (area >= 0.6 * old.box().halfX() * old.box().halfY()) {
                m_obstacles.remove(k); // as good a view: replaced
            } else if (fractionInside(o.box(), old.box()) >= 0.6) {
                m_obstacles.set(k, new Obstacle(old.box(), now, old.capturedAt(), old.track()));
                partOfKnown = true;
            }
        }
        if (!partOfKnown) m_obstacles.add(o);
    }

    /** Share of {@code a}'s sample points (corners, edge middles, center) inside {@code b} (grown 10 cm). */
    private static double fractionInside(Box a, Box b) {
        double ca = Math.cos(a.angle()), sa = Math.sin(a.angle());
        double cb = Math.cos(b.angle()), sb = Math.sin(b.angle());
        int inside = 0, n = 0;
        for (int i = -1; i <= 1; i++) {
            for (int j = -1; j <= 1; j++) {
                double lx = i * a.halfX(), ly = j * a.halfY();
                double x = a.centerX() + ca * lx - sa * ly - b.centerX();
                double y = a.centerY() + sa * lx + ca * ly - b.centerY();
                n++;
                if (Math.abs(cb * x + sb * y) <= b.halfX() + 0.1 && Math.abs(-sb * x + cb * y) <= b.halfY() + 0.1) inside++;
            }
        }
        return (double) inside / n;
    }

    /** The remembered obstacle this sighting most likely is (nearest center, within reach), or null. */
    private Obstacle previousSighting(Obstacle o) {
        Obstacle best = null;
        double bestD = Double.MAX_VALUE;
        for (Obstacle old : m_obstacles) {
            double dt = o.capturedAt() - old.capturedAt();
            if (dt < 0.01) continue;
            double d = Math.hypot(o.box().centerX() - old.box().centerX(), o.box().centerY() - old.box().centerY());
            if (d < Math.min(kMaxObstacleSpeed * dt + 0.2, 1.0) && d < bestD) { bestD = d; best = old; }
        }
        return best;
    }

    /**
     * Velocity: a straight-line fit of the obstacle's center over its recent sightings
     * ({@value #kTrackSeconds} s). Frames are only ~30 ms apart and the box center jitters
     * (and shifts when the camera sees a different side), so frame-to-frame differences are
     * useless; the fit needs at least {@value #kMinTrackSpan} s of history.
     */
    private static Obstacle withVelocity(Obstacle o, Obstacle prev) {
        List<double[]> track = new ArrayList<>();
        for (double[] p : prev.track()) if (o.capturedAt() - p[0] <= kTrackSeconds) track.add(p);
        track.addAll(o.track());
        double vx = 0, vy = 0;
        double span = track.get(track.size() - 1)[0] - track.get(0)[0];
        if (track.size() >= 4 && span >= kMinTrackSpan) {
            double mt = 0, mx = 0, my = 0;
            for (double[] p : track) { mt += p[0]; mx += p[1]; my += p[2]; }
            mt /= track.size(); mx /= track.size(); my /= track.size();
            double stt = 0, stx = 0, sty = 0;
            for (double[] p : track) {
                double dt = p[0] - mt;
                stt += dt * dt; stx += dt * (p[1] - mx); sty += dt * (p[2] - my);
            }
            vx = stx / stt;
            vy = sty / stt;
            // Something really moving follows the line; a jump (the camera now sees another side
            // of a parked robot) doesn't. Only trust a good fit.
            double res = 0;
            for (double[] p : track) {
                double dt = p[0] - mt;
                res += Math.pow(p[1] - mx - vx * dt, 2) + Math.pow(p[2] - my - vy * dt, 2);
            }
            if (Math.sqrt(res / track.size()) > kMaxTrackResidual) {
                vx = 0;
                vy = 0;
            }
            double speed = Math.hypot(vx, vy);
            if (speed > kMaxObstacleSpeed) { vx *= kMaxObstacleSpeed / speed; vy *= kMaxObstacleSpeed / speed; }
        }
        return new Obstacle(o.box().withVelocity(vx, vy), o.seenAt(), o.capturedAt(), List.copyOf(track));
    }

    private boolean avoidanceActive() {
        return m_avoidance && RobotState.isAutonomousEnabled();
    }

    private void updatePathfinder(double now) {
        if (!avoidanceActive()) {
            if (m_pathfinderHasObstacles) {
                pushToPathfinder(List.of());
                m_pathfinderHasObstacles = false;
            }
            return;
        }
        if (now - m_lastPathfinderUpdate < kPathfinderUpdatePeriod) return;
        m_lastPathfinderUpdate = now;
        List<Pair<Translation2d, Translation2d>> list = new ArrayList<>();
        // PathPlanner plans the robot center and doesn't inflate dynamic obstacles: add the robot's size.
        double r = clearance();
        Translation2d pad = new Translation2d(r, r);
        for (Obstacle o : m_obstacles) list.add(Pair.of(o.min().minus(pad), o.max().plus(pad)));
        if (list.isEmpty() && !m_pathfinderHasObstacles) return;
        pushToPathfinder(list);
        m_pathfinderHasObstacles = !list.isEmpty();
    }

    private void pushToPathfinder(List<Pair<Translation2d, Translation2d>> list) {
        if (!PathPlannerSupport.AVAILABLE) return;
        try {
            Pathfinding.setDynamicObstacles(list, m_drivetrain.getState().Pose.getTranslation());
        } catch (RuntimeException e) { // never let vision take the robot code down
            DriverStationErrors.reportError("JetsonDepthVision: pathfinder update failed: " + e, false);
        }
    }

    // ------------------------------------------------------------- avoidance
    /** How far the robot center must stay from an obstacle: robot radius + margin (m). */
    public double clearance() {
        return m_predictor.config().robotRadius + m_predictor.config().margin;
    }

    public double fieldLength() { return m_fieldLength; }

    public double fieldWidth() { return m_fieldWidth; }

    /**
     * Obstacles to plan around: only in autonomous with avoidance on (like {@link #avoid}).
     * A moving obstacle also blocks where it will be over the next second, so routes don't
     * cut across its path.
     */
    public List<Box> planningObstacles() {
        if (!avoidanceActive()) return List.of();
        List<Box> out = new ArrayList<>();
        for (Box b : obstacleBoxes()) {
            out.add(b);
            if (b.vx() == 0 && b.vy() == 0) continue;
            for (double t : new double[] {0.33, 0.67, 1.0}) {
                out.add(new Box(b.centerX() + b.vx() * t, b.centerY() + b.vy() * t, b.halfX(), b.halfY(), b.angle()));
            }
        }
        return out;
    }

    /** Current obstacles as predictor boxes. */
    public List<Box> obstacleBoxes() {
        List<Box> out = new ArrayList<>(m_obstacles.size());
        for (Obstacle o : m_obstacles) out.add(predictionBox(o));
        return out;
    }

    /**
     * The obstacle as the predictor should see it now: slow apparent motion is jitter, not
     * motion; a moving one has moved on since it was seen (it may be out of view by now).
     */
    private static Box predictionBox(Obstacle o) {
        Box b = o.box();
        if (Math.hypot(b.vx(), b.vy()) < kMinObstacleSpeed) return b.withVelocity(0, 0);
        double age = Math.max(0, Timer.getMonotonicTimestamp() - o.capturedAt());
        return new Box(b.centerX() + b.vx() * age, b.centerY() + b.vy() * age, b.halfX(), b.halfY(), b.angle(),
            b.vx(), b.vy());
    }

    /**
     * Collision-aware version of a requested field-relative velocity (blue-origin field
     * coordinates): unchanged when clear, otherwise steered around / slowed for obstacles.
     * Only changes anything in autonomous with avoidance enabled.
     */
    public CollisionPredictor.Result avoid(Pose2d robot, double vx, double vy) {
        m_lastDesired = new double[] {vx, vy};
        List<Box> boxes = avoidanceActive() ? obstacleBoxes() : List.of();
        CollisionPredictor.Result r = m_predictor.avoid(robot.getX(), robot.getY(), vx, vy, boxes, m_avoidSide);
        m_avoidSide = r.side();
        m_lastAvoid = r;
        m_lastAvoidTime = Timer.getMonotonicTimestamp();
        return r;
    }

    /** PathPlanner output filter (robot-relative): steer around / slow for obstacles in auto. */
    public ChassisVelocities filterPathSpeeds(ChassisVelocities robotRelative) {
        if (!avoidanceActive() || m_obstacles.isEmpty()) {
            m_avoidSide = 0;
            return robotRelative;
        }
        Pose2d robot = m_drivetrain.getState().Pose;
        ChassisVelocities field = robotRelative.toFieldRelative(robot.getRotation());
        CollisionPredictor.Result r = avoid(robot, field.vx, field.vy);
        if (!r.modified()) return robotRelative;
        return new ChassisVelocities(r.vx(), r.vy(), robotRelative.omega)
            .toRobotRelative(robot.getRotation());
    }

    private void publish(Pose2d robot, double now) {
        ChassisVelocities rs = m_drivetrain.getState().Velocity;
        ChassisVelocities fs = rs.toFieldRelative(robot.getRotation());
        double[] obs = new double[m_obstacles.size() * 9];
        int i = 0;
        for (Obstacle o : m_obstacles) {
            Box b = predictionBox(o);
            CollisionPredictor.Risk risk = m_predictor.risk(robot.getX(), robot.getY(),
                fs.vx, fs.vy, b);
            obs[i++] = b.centerX(); obs[i++] = b.centerY();
            obs[i++] = b.halfX(); obs[i++] = b.halfY(); obs[i++] = b.angle();
            obs[i++] = b.vx(); obs[i++] = b.vy();
            obs[i++] = risk.probability();
            obs[i++] = Double.isInfinite(risk.timeToCollision()) ? -1 : risk.timeToCollision();
        }
        m_pubObstacles.set(obs);

        var list = m_map.pieces();
        double[] pcs = new double[list.size() * 3];
        i = 0;
        for (var p : list) {
            pcs[i++] = p.position().getX(); pcs[i++] = p.position().getY(); pcs[i++] = m_map.density(p.position());
        }
        m_pubPieces.set(pcs);

        m_pubTarget.set(bestTarget().map(t -> new double[] {
            t.piece().getX(), t.piece().getY(), t.clusterCenter().getX(), t.clusterCenter().getY(), t.density()
        }).orElse(new double[0]));

        var r = m_lastAvoid;
        boolean fresh = r != null && now - m_lastAvoidTime < 0.1;
        m_pubAvoid.set(fresh ? new double[] {
            m_lastDesired[0], m_lastDesired[1], r.vx(), r.vy(), r.requestedRisk(), r.chosenRisk(),
            Math.toDegrees(r.deflectionRad()), r.speedScale(), r.modified() ? 1 : 0
        } : new double[0]);
    }

    // -------------------------------------------------------------- queries
    /** Game pieces in the latest camera frame (if recent), in field coordinates. */
    public List<GamePiece> getGamePieces() {
        double now = Timer.getMonotonicTimestamp();
        return now - m_lastPiecesTime < 0.6 ? m_gamePieces : List.of();
    }

    public Optional<GamePiece> getNearestGamePiece() {
        return getGamePieces().stream().min((a, b) -> Double.compare(a.distance(), b.distance()));
    }

    /** Best piece to go for: in the densest cluster that is not too far away. */
    public Optional<GamePieceMap.Target> bestTarget() {
        return m_map.bestTarget(m_drivetrain.getState().Pose.getTranslation());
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
            if (piece.isEmpty()) return Commands.none();
            return pathfindTo(piece.get().fieldPosition(), constraints, standoffMeters);
        }, Set.of(m_drivetrain));
    }

    /**
     * Pathfind to the best piece in the densest remembered cluster (see {@link #bestTarget}),
     * arriving facing it {@code standoffMeters} short. Does nothing if no piece is remembered.
     */
    public Command driveToBestCluster(PathConstraints constraints, double standoffMeters) {
        return Commands.defer(() -> bestTarget()
            .map(t -> pathfindTo(t.piece(), constraints, standoffMeters))
            .orElse(Commands.none()), Set.of(m_drivetrain));
    }

    private Command pathfindTo(Translation2d target, PathConstraints constraints, double standoffMeters) {
        if (!PathPlannerSupport.AVAILABLE || !AutoBuilder.isConfigured()) return Commands.none();
        Pose2d robot = m_drivetrain.getState().Pose;
        // Already on top of the target: keep the current heading.
        Rotation2d heading = target.minus(robot.getTranslation()).getAngle().orElse(robot.getRotation());
        Translation2d stop = target.minus(new Translation2d(standoffMeters, heading));
        return AutoBuilder.pathfindToPose(new Pose2d(stop, heading), constraints, 0.0);
    }
}
