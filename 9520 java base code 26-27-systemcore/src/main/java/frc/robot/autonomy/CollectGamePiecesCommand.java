package frc.robot.autonomy;

import java.util.List;
import java.util.Optional;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.ctre.phoenix6.swerve.SwerveRequest.TargetDirectionPerspectiveValue;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;

import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.JetsonDepthVision;

/**
 * Autonomous game-piece collection with the depth camera.
 *
 * <ul>
 *   <li><b>SEEK</b>: drive to the best piece (in the densest reachable cluster, see
 *       {@link GamePieceMap}), facing it so the camera keeps it in view. The route goes
 *       around every known obstacle ({@link GridPlanner}); the velocity toward the route's
 *       next corner then goes through {@link CollisionPredictor}, so the robot also steers
 *       around (or stops for) moving and newly seen obstacles. When the intake reaches the
 *       piece it is counted and forgotten, and the next target is picked.
 *   <li><b>SCAN</b>: nothing remembered: turn in place for one revolution to look around.
 *   <li><b>EXPLORE</b>: still nothing: drive to the next search waypoint (with avoidance),
 *       then scan again.
 * </ul>
 *
 * <p>Waypoints are given for the blue alliance and mirrored for red (rotational symmetry).
 * The command ends after {@code maxPieces} pieces (or never, if 0); give it a timeout or
 * let auto end it. It doesn't run the intake: run your intake command alongside it.
 */
public class CollectGamePiecesCommand extends Command {
    public enum State { SEEK, SCAN, EXPLORE }

    /** Tuning. Speeds in m/s, rad/s; distances in m. */
    public static final class Config {
        public double maxSpeed = 2.5;
        /** Slower while exploring: the camera only sees ahead, so give it time to spot things. */
        public double exploreSpeed = 1.5;
        public double maxAccel = 3.0;
        /** Speed per meter of remaining distance (slows down on arrival). */
        public double kP = 2.0;
        /** Distance from the robot center to the front of the intake (half the bumper length + a bit). */
        public double intakeReach = 0.50;
        /** Drive this far past first contact so the intake takes it in. */
        public double overdrive = 0.15;
        public double headingKP = 6.0;
        public double maxTurnRate = Math.toRadians(360);
        public double scanRate = Math.toRadians(150);
        /** A waypoint counts as reached within this distance. */
        public double waypointTolerance = 0.4;
        /** Route planning grid resolution (m). */
        public double gridCell = 0.15;
        /** Half the robot width with bumpers (m). */
        public double robotHalfWidth = 0.45;
        /** The planner keeps the robot center this much farther from walls than half the robot width (m). */
        public double wallMargin = 0.05;
        /** Give up on a target that gets no closer for this long (s), e.g. blocked. */
        public double stuckSeconds = 3.0;
        /** Blue-alliance search waypoints (field coordinates). */
        public List<Translation2d> waypoints = List.of(
            new Translation2d(7.0, 6.2), new Translation2d(7.0, 4.0), new Translation2d(7.0, 1.9),
            new Translation2d(5.6, 1.9), new Translation2d(5.6, 6.2));
    }

    private final CommandSwerveDrivetrain m_drive;
    private final JetsonDepthVision m_vision;
    private final Config m_cfg;
    private final int m_maxPieces;

    // Phoenix's "RedAlliance" perspective = +X of our (blue-origin) poses, see CommandSwerveDrivetrain.
    private final SwerveRequest.FieldCentricFacingAngle m_facing = new SwerveRequest.FieldCentricFacingAngle()
        .withForwardPerspective(ForwardPerspectiveValue.RedAlliance)
        .withTargetDirectionPerspective(TargetDirectionPerspectiveValue.RedAlliance)
        .withDriveRequestType(DriveRequestType.Velocity);
    private final GridPlanner m_planner;
    private List<Translation2d> m_route = List.of();
    private final SwerveRequest.FieldCentric m_spin = new SwerveRequest.FieldCentric()
        .withForwardPerspective(ForwardPerspectiveValue.RedAlliance)
        .withDriveRequestType(DriveRequestType.Velocity);

    private State m_state;
    private int m_collected;
    private int m_waypoint;
    private double m_vx, m_vy;
    private double m_scanTurned, m_lastHeading;
    private Translation2d m_target;
    private double m_bestDist, m_bestDistTime;
    private double m_lastTime;

    public CollectGamePiecesCommand(CommandSwerveDrivetrain drive, JetsonDepthVision vision, Config cfg, int maxPieces) {
        m_drive = drive;
        m_vision = vision;
        m_cfg = cfg;
        m_maxPieces = maxPieces;
        m_facing.withHeadingPID(cfg.headingKP, 0, 0).withMaxAbsRotationalRate(cfg.maxTurnRate);
        m_planner = new GridPlanner(vision.fieldLength(), vision.fieldWidth(), cfg.gridCell);
        addRequirements(drive);
    }

    public CollectGamePiecesCommand(CommandSwerveDrivetrain drive, JetsonDepthVision vision) {
        this(drive, vision, new Config(), 0);
    }

    public int collected() { return m_collected; }

    public State state() { return m_state; }

    @Override
    public void initialize() {
        m_collected = 0;
        m_waypoint = 0;
        m_vx = m_vy = 0;
        m_target = null;
        m_lastTime = Timer.getMonotonicTimestamp();
        setState(State.SEEK);
    }

    private void setState(State s) {
        m_state = s;
        m_scanTurned = 0;
        m_lastHeading = m_drive.getState().Pose.getRotation().getRadians();
        m_vision.setAutonomyState(s.name().toLowerCase());
    }

    @Override
    public void execute() {
        double now = Timer.getMonotonicTimestamp();
        double dt = Math.max(0.005, Math.min(0.1, now - m_lastTime));
        m_lastTime = now;
        Pose2d pose = m_drive.getState().Pose;

        // A remembered piece always wins: SCAN / EXPLORE stop as soon as one is seen.
        Optional<GamePieceMap.Target> target = m_vision.bestTarget();
        if (target.isPresent() && m_state != State.SEEK) setState(State.SEEK);

        switch (m_state) {
            case SEEK -> {
                if (target.isEmpty()) { setState(State.SCAN); stop(); return; }
                Translation2d piece = target.get().piece();
                if (m_target == null || m_target.getDistance(piece) > 1.0) { // a different target
                    m_target = piece;
                    m_bestDist = Double.MAX_VALUE;
                    m_bestDistTime = now;
                }
                m_target = piece;
                Translation2d toPiece = piece.minus(pose.getTranslation());
                double dist = toPiece.getNorm();
                Rotation2d face = toPiece.getAngle().orElse(pose.getRotation());
                if (dist < m_cfg.intakeReach - m_cfg.overdrive / 2) {
                    // The intake is on it: count it, forget it, go for the next one.
                    m_collected++;
                    m_vision.pieceMap().removeNear(piece, 0.3);
                    m_target = null;
                    return;
                }
                if (dist < m_bestDist - 0.05) { m_bestDist = dist; m_bestDistTime = now; }
                else if (now - m_bestDistTime > m_cfg.stuckSeconds) {
                    // Can't get to it (blocked): forget it, another target will be picked.
                    m_vision.pieceMap().removeNear(piece, 0.3);
                    m_target = null;
                    return;
                }
                // Drive the intake onto the piece (a bit past contact; slowing down on the way).
                double remaining = Math.max(0.3, dist - m_cfg.intakeReach + m_cfg.overdrive);
                Translation2d goal = pose.getTranslation().plus(toPiece.div(dist).times(remaining));
                driveToward(pose, goal, face, m_cfg.maxSpeed, dt);
            }
            case SCAN -> {
                double h = pose.getRotation().getRadians();
                m_scanTurned += Math.abs(Math.IEEEremainder(h - m_lastHeading, 2 * Math.PI));
                m_lastHeading = h;
                if (m_scanTurned >= 2 * Math.PI) { setState(State.EXPLORE); return; }
                // Turn in place, but get out of the way of anything driving at us.
                CollisionPredictor.Result r = m_vision.avoid(pose, 0, 0);
                limitAccel(r.vx(), r.vy(), dt);
                m_drive.setControl(m_spin.withVelocityX(m_vx).withVelocityY(m_vy).withRotationalRate(m_cfg.scanRate));
            }
            case EXPLORE -> {
                if (m_cfg.waypoints.isEmpty()) { setState(State.SCAN); return; }
                Translation2d wp = allianceFlip(m_cfg.waypoints.get(m_waypoint % m_cfg.waypoints.size()));
                Translation2d to = wp.minus(pose.getTranslation());
                if (to.getNorm() < m_cfg.waypointTolerance) {
                    m_waypoint++;
                    setState(State.SCAN);
                    return;
                }
                driveToward(pose, wp, to.getAngle().orElse(pose.getRotation()), m_cfg.exploreSpeed, dt);
            }
        }
    }

    /**
     * Drive to {@code goal} (field, blue origin): plan around known obstacles, head for the
     * route's next corner, slow down near the goal, then reactive avoidance and an
     * acceleration limit.
     */
    private void driveToward(Pose2d pose, Translation2d goal, Rotation2d face, double maxSpeed, double dt) {
        Translation2d here = pose.getTranslation();
        double wallClearance = m_cfg.robotHalfWidth + m_cfg.wallMargin;
        m_route = m_planner.plan(here, goal, m_vision.planningObstacles(), m_vision.clearance(), wallClearance);
        m_vision.setRoute(m_route);
        Translation2d next = m_route.isEmpty() ? goal : m_route.get(0);
        double toGoal = m_route.isEmpty() ? here.getDistance(goal) : routeLength(here, m_route);
        Translation2d offset = next.minus(here);
        double d = offset.getNorm();
        double speed = Math.min(maxSpeed, m_cfg.kP * toGoal);
        double vx = d > 1e-6 ? offset.getX() / d * speed : 0;
        double vy = d > 1e-6 ? offset.getY() / d * speed : 0;

        CollisionPredictor.Result r = m_vision.avoid(pose, vx, vy);
        limitAccel(r.vx(), r.vy(), dt);
        m_drive.setControl(m_facing.withVelocityX(m_vx).withVelocityY(m_vy).withTargetDirection(face));
    }

    /** Move the commanded velocity toward (vx, vy), at most maxAccel. */
    private void limitAccel(double vx, double vy, double dt) {
        double dvx = vx - m_vx, dvy = vy - m_vy, dv = Math.hypot(dvx, dvy), maxDv = m_cfg.maxAccel * dt;
        if (dv > maxDv) { dvx *= maxDv / dv; dvy *= maxDv / dv; }
        m_vx += dvx;
        m_vy += dvy;
    }

    /** The current planned route (corners, ending at the goal), for telemetry. */
    public List<Translation2d> route() { return m_route; }

    private static double routeLength(Translation2d from, List<Translation2d> route) {
        double len = 0;
        for (Translation2d p : route) {
            len += from.getDistance(p);
            from = p;
        }
        return len;
    }

    private void stop() {
        m_vx = m_vy = 0;
        m_drive.setControl(m_spin.withVelocityX(0).withVelocityY(0).withRotationalRate(0));
    }

    private Translation2d allianceFlip(Translation2d blue) {
        if (MatchState.getAlliance().orElse(Alliance.BLUE) != Alliance.RED) return blue;
        // The 2026 field is rotationally symmetric (same flip as the PathPlanner setup).
        return new Translation2d(m_vision.fieldLength() - blue.getX(), m_vision.fieldWidth() - blue.getY());
    }

    @Override
    public boolean isFinished() {
        return m_maxPieces > 0 && m_collected >= m_maxPieces;
    }

    @Override
    public void end(boolean interrupted) {
        m_vision.setAutonomyState("idle");
        m_vision.setRoute(List.of());
        stop();
    }
}
