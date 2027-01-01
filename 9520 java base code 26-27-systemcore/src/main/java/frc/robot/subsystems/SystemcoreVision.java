package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Optional;

import com.limelightvision.FieldMap;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.PoseEstimate;
import com.limelightvision.PoseEstimateConfig;
import com.limelightvision.PoseEstimateType;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Timer;

/**
 * AprilTag cameras plugged into the Systemcore's own USB ports. They correct the drivetrain's
 * estimated position, which PathPlanner and the other autos drive by.
 *
 * <p>The Systemcore runs Limelight's vision software itself, one instance per USB port. The port
 * decides the name ("limelightsc0" to "limelightsc3"), so cameras of the same model can't be mixed
 * up while each one stays in its port. {@link #CAMERAS} says which camera is in which port.
 *
 * <p>The simulator runs this same class: sim-ui's SystemcoreCameraSim publishes what the real
 * cameras would.
 *
 * <p>Which pose is used (Limelight computes two for every picture):
 * <ul>
 *   <li><b>MegaTag1</b> (position and heading from the tags): while disabled, so the robot learns
 *       where it is before auto, and whenever our heading is found to be wrong. Its heading only
 *       counts with two or more tags.
 *   <li><b>MegaTag2</b> (position from the tags, heading from the robot): while enabled. Steadier,
 *       but only right if the robot's heading is.
 * </ul>
 */
public class SystemcoreVision extends SubsystemBase {
    /** One camera: the USB port it is in, our name for it, and where it sits on the robot. */
    public record Camera(String port, String name, Pose3d mount) {}

    /**
     * SET THIS TO TRUE once the positions in {@link #CAMERAS} are measured on the real robot. While
     * false, the real robot only displays the camera poses: wrong mounts would put it in the wrong
     * place. (The simulator always uses them; its cameras sit exactly where the table says.)
     */
    public static final boolean kMountsMeasured = false;

    /**
     * The cameras, one per USB port. TO MEASURE, from the robot's center on the floor to the lens:
     * forward, left, up (m), then pitch (degrees, + = tilted UP) and yaw (degrees, + = turned left).
     * Delete the line of a camera that isn't on the robot.
     */
    public static final List<Camera> CAMERAS = List.of(
        new Camera(Limelight.SYSTEMCORE_USB0, "front-left",  mount( 0.30,  0.30, 0.45, 15,   45)),
        new Camera(Limelight.SYSTEMCORE_USB1, "front-right", mount( 0.30, -0.30, 0.45, 15,  -45)),
        new Camera(Limelight.SYSTEMCORE_USB2, "back-left",   mount(-0.30,  0.30, 0.45, 15,  135)),
        new Camera(Limelight.SYSTEMCORE_USB3, "back-right",  mount(-0.30, -0.30, 0.45, 15, -135)));

    // --- tuning ---
    /** Ignore poses from tags farther away than this on average (m). */
    private static final double kMaxTagDistance = 7.0;
    /** ...or from one single tag farther than this (m): its direction is too uncertain. */
    private static final double kMaxSingleTagDistance = 4.0;
    /** Ignore poses this far outside the field (m). */
    private static final double kFieldMargin = 0.5;
    /** Heading trust with two or more tags: standard deviation per meter of tag distance (rad). */
    private static final double kHeadingStdDevPerMeter = 0.1;
    /** Two or more tags disagreeing with our heading by more than this means it is wrong (rad). */
    private static final double kMaxHeadingError = Math.toRadians(5);
    /** Warn about a camera that is silent this long after startup (s). */
    private static final double kStartupSeconds = 15.0;

    /** What this class needs from the drivetrain (an interface, so it can be tested without one). */
    interface PoseEstimator {
        Pose2d pose();

        /** Where the robot was at a WPILib monotonic time (s). */
        Pose2d poseAt(double seconds);

        void addVisionMeasurement(Pose2d pose, double seconds, Matrix<N3, N1> stdDevs);
    }

    private static final class Cam {
        final Camera info;
        final Limelight limelight;
        boolean wasConnected = true;
        Pose2d lastPose = null;
        double lastPoseTime = 0;

        Cam(Camera info) {
            this.info = info;
            limelight = new Limelight(info.port(), info.mount()).withTelemetryPath("SystemcoreVision/" + info.name());
        }
    }

    private final PoseEstimator m_robot;
    private final boolean m_fuse;
    private final List<Cam> m_cams = new ArrayList<>();
    private final double m_startTime = Timer.getMonotonicTimestamp();
    private boolean m_headingGood = false;
    private double m_ignoreBefore = 0;

    public SystemcoreVision(CommandSwerveDrivetrain drivetrain) {
        this(new PoseEstimator() {
            @Override public Pose2d pose() { return drivetrain.getState().Pose; }

            @Override public Pose2d poseAt(double seconds) { return drivetrain.samplePoseAt(seconds).orElseGet(this::pose); }

            @Override public void addVisionMeasurement(Pose2d pose, double seconds, Matrix<N3, N1> stdDevs) {
                drivetrain.addVisionMeasurement(pose, seconds, stdDevs);
            }
        }, CAMERAS, shouldFuse(RobotBase.isSimulation(), kMountsMeasured));
    }

    SystemcoreVision(PoseEstimator robot, List<Camera> cameras, boolean fuse) {
        m_robot = robot;
        m_fuse = fuse;
        for (Camera c : cameras) m_cams.add(new Cam(c));
        // The same field as the PathPlanner setup in CommandSwerveDrivetrain.
        setField(blueOrigin(Field.loadField(Fields.FRC_2026_REBUILT_ANDY_MARK)));
        if (!m_fuse) {
            DriverStationErrors.reportWarning("SystemcoreVision: camera positions are not measured yet, so the cameras "
                + "do NOT correct the robot's position. See kMountsMeasured in SystemcoreVision.java", false);
        }
    }

    /** Whether camera poses may move the robot's estimated position. */
    static boolean shouldFuse(boolean simulation, boolean mountsMeasured) { return simulation || mountsMeasured; }

    private static Pose3d mount(double forward, double left, double up, double pitchUpDeg, double yawDeg) {
        // WPILib's pitch is positive DOWN.
        return new Pose3d(forward, left, up, new Rotation3d(0, -Math.toRadians(pitchUpDeg), Math.toRadians(yawDeg)));
    }

    // ------------------------------------------------------------------ field
    /**
     * Give all cameras this field's AprilTag positions. It replaces the map set in the cameras' web
     * page, so every camera and the robot code always use the same one.
     *
     * @param field tag layout with its origin at the blue corner
     */
    public void setField(Field field) {
        Limelight.setSharedMap(FieldMap.fromString(fieldMapJson(field)));
        double length = field.getFieldLength(), width = field.getFieldWidth();
        for (Cam c : m_cams) {
            c.limelight.withPoseEstimateConfigMT1(limits(PoseEstimateConfig.defaultMT1(), length, width)
                .withMaxSingleTagDistance(kMaxSingleTagDistance));
            c.limelight.withPoseEstimateConfigMT2(limits(PoseEstimateConfig.defaultMT2(), length, width));
        }
    }

    private static PoseEstimateConfig limits(PoseEstimateConfig config, double length, double width) {
        return config.withMaxAvgTagDistance(kMaxTagDistance).withFieldBounds(length, width).withFieldBoundsMargin(kFieldMargin);
    }

    private static Field blueOrigin(Field field) {
        field.setOrigin(Field.OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);
        return field;
    }

    /** A Limelight .fmap: tag positions from the CENTER of the field, as row-major 4x4 matrices (mm tag size). */
    static String fieldMapJson(Field field) {
        StringBuilder s = new StringBuilder(String.format(Locale.ROOT,
            "{\"type\":\"frc\",\"fieldlength\":%.6f,\"fieldwidth\":%.6f,\"fiducials\":[",
            field.getFieldLength(), field.getFieldWidth()));
        String separator = "";
        for (var tag : field.getTags()) {
            Pose3d p = field.getTagPose(tag.getID()).orElseThrow();
            Matrix<N3, N3> r = p.getRotation().toMatrix();
            s.append(separator).append(String.format(Locale.ROOT,
                "{\"family\":\"apriltag3_36h11_classic\",\"id\":%d,\"size\":165.1,\"unique\":1,\"transform\":"
                    + "[%.9f,%.9f,%.9f,%.6f,%.9f,%.9f,%.9f,%.6f,%.9f,%.9f,%.9f,%.6f,0,0,0,1]}",
                tag.getID(),
                r.get(0, 0), r.get(0, 1), r.get(0, 2), p.getX() - field.getFieldLength() / 2,
                r.get(1, 0), r.get(1, 1), r.get(1, 2), p.getY() - field.getFieldWidth() / 2,
                r.get(2, 0), r.get(2, 1), r.get(2, 2), p.getZ()));
            separator = ",";
        }
        return s.append("]}").toString();
    }

    // ------------------------------------------------------------------ update
    /**
     * Ignore pictures taken before now. The simulator calls this when it moves the robot to another
     * place: pictures still on their way show the old one.
     */
    public void ignoreOlderPictures() {
        m_ignoreBefore = Timer.getMonotonicTimestamp();
        m_headingGood = false;
    }

    @Override
    public void periodic() {
        Limelight.setSharedRobotOrientation(m_robot.pose().getRotation()); // for MegaTag2
        double now = Timer.getMonotonicTimestamp();
        for (Cam c : m_cams) {
            for (LimelightResults frame : c.limelight.readResultsQueue()) process(c, frame, now);
            checkConnection(c, now);
            c.limelight.logTelemetry();
        }
    }

    private void process(Cam c, LimelightResults frame, double now) {
        PoseEstimate mt1 = c.limelight.getPoseEstimate(PoseEstimateType.MT1_WPIBLUE, frame);
        PoseEstimate mt2 = c.limelight.getPoseEstimate(PoseEstimateType.MT2_WPIBLUE, frame);
        double captured = JetsonDepthVision.ntToMonotonicSeconds(Math.round(mt1.timestampSeconds * 1e9));
        if (captured < m_ignoreBefore) return;
        boolean mt1Heading = mt1.isValid() && mt1.fieldedTagCount >= 2;
        Rotation2d heading = m_robot.poseAt(captured).getRotation();
        if (mt1Heading) m_headingGood = headingsMatch(mt1.pose.getRotation(), heading);

        // MegaTag2's pose has the heading it was computed with. Just after our heading was reset, that
        // is still the old one, and the position would be wrong.
        boolean useMt2 = RobotState.isEnabled() && m_headingGood && headingsMatch(mt2.pose.getRotation(), heading);
        PoseEstimate e = useMt2 ? mt2 : mt1;
        if (!e.isValid()) return;
        c.lastPose = e.pose;
        c.lastPoseTime = now;
        if (!m_fuse) return;
        double theta = !useMt2 && mt1Heading
            ? kHeadingStdDevPerMeter * Math.max(1, mt1.avgTagDistanceMeters) : PoseEstimateConfig.UNTRUSTED;
        m_robot.addVisionMeasurement(e.pose, captured, VecBuilder.fill(e.stdDevs.get(0), e.stdDevs.get(1), theta));
    }

    private static boolean headingsMatch(Rotation2d a, Rotation2d b) {
        return Math.abs(a.minus(b).getRadians()) < kMaxHeadingError;
    }

    private void checkConnection(Cam c, double now) {
        boolean connected = c.limelight.isConnected();
        if (!connected && now - m_startTime < kStartupSeconds) return; // still starting
        if (connected != c.wasConnected) {
            String camera = "SystemcoreVision: camera " + c.info.name() + " (" + c.info.port() + ") ";
            DriverStationErrors.reportWarning(camera + (connected ? "is back" : "is not sending pictures"), false);
        }
        c.wasConnected = connected;
    }

    /** Where the camera with this name last said the robot is, if it did in the last 0.1 s. */
    public Optional<Pose2d> latestPose(String cameraName) {
        double now = Timer.getMonotonicTimestamp();
        return m_cams.stream()
            .filter(c -> c.info.name().equals(cameraName) && c.lastPose != null && now - c.lastPoseTime < 0.1)
            .map(c -> c.lastPose).findFirst();
    }
}
