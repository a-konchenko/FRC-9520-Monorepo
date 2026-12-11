package frc.robot.subsystems;

import java.util.HashMap;
import java.util.Map;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringArraySubscriber;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Feeds robot poses from the mini PC vision service (MiniPc_Component/) into the
 * swerve pose estimator.
 *
 * <p>Cameras are discovered from /MiniPCVision/status/cameras, so cameras added
 * or renamed in Vision-ui need no robot code change. Each camera publishes
 * /MiniPCVision/&lt;camera&gt;/botpose = [x, y, z, roll, pitch, yaw, tagCount,
 * avgTagDistance, ambiguity, latencyMs, multiTag, reprojErrorPx] (meters, radians);
 * an empty array means no accepted pose this frame.
 */
public class MiniPcVision extends SubsystemBase {
    public static final String ROOT_TABLE = "MiniPCVision";

    // Trust: standard deviations in meters / radians at 1 m from the tags.
    // They grow with distance squared and shrink with more tags.
    private static final double kSingleTagXyStdDev = 0.9;
    private static final double kMultiTagXyStdDev = 0.3;
    private static final double kMultiTagThetaStdDev = 0.6;
    private static final double kSingleTagThetaStdDev = 9999; // trust the gyro, not one tag

    private final CommandSwerveDrivetrain m_drivetrain;
    private final NetworkTable m_table;
    private final StringArraySubscriber m_cameraNames;
    private final Map<String, DoubleArraySubscriber> m_botposeSubs = new HashMap<>();
    private boolean m_enabled = true;

    public MiniPcVision(CommandSwerveDrivetrain drivetrain) {
        this(drivetrain, ROOT_TABLE);
    }

    /**
     * @param rootTable NT root the coprocessor publishes under: "MiniPCVision" for the mini PC,
     *     "JetsonVision" for the Jetson (its USB tag cameras and its depth camera's tags).
     */
    public MiniPcVision(CommandSwerveDrivetrain drivetrain, String rootTable) {
        m_drivetrain = drivetrain;
        m_table = NetworkTableInstance.getDefault().getTable(rootTable);
        m_cameraNames = m_table.getSubTable("status").getStringArrayTopic("cameras").subscribe(new String[0]);
    }

    /** Turn vision updates on or off (e.g. while testing odometry alone). */
    public void setEnabled(boolean enabled) { m_enabled = enabled; }

    @Override
    public void periodic() {
        for (String name : m_cameraNames.get()) {
            m_botposeSubs.computeIfAbsent(name, n -> m_table.getSubTable(n).getDoubleArrayTopic("botpose")
                // keepDuplicates + sendAll: get every frame, not only the latest
                .subscribe(new double[0], PubSubOption.keepDuplicates(true), PubSubOption.sendAll(true)));
        }
        for (DoubleArraySubscriber sub : m_botposeSubs.values()) {
            for (TimestampedDoubleArray m : sub.readQueue()) {
                if (m_enabled) addMeasurement(m);
            }
        }
    }

    private void addMeasurement(TimestampedDoubleArray m) {
        double[] v = m.value;
        if (v.length < 12) return; // empty = no pose this frame
        Pose2d pose = new Pose2d(v[0], v[1], new Rotation2d(v[5]));
        int tagCount = (int) v[6];
        double avgDist = v[7];
        double latencySeconds = v[9] / 1000.0;
        boolean multiTag = v[10] > 0.5;

        // m.timestamp is when the mini PC published it, converted by NT to the robot's NT
        // clock. latencyMs covers capture -> publish, so this is when the image was taken.
        double captureTime = ntToFpgaSeconds(m.timestamp) - latencySeconds;

        double scale = Math.max(1.0, avgDist * avgDist) / Math.max(1, tagCount);
        double xy = (multiTag ? kMultiTagXyStdDev : kSingleTagXyStdDev) * scale;
        double theta = multiTag ? kMultiTagThetaStdDev * scale : kSingleTagThetaStdDev;
        m_drivetrain.addVisionMeasurement(pose, captureTime, VecBuilder.fill(xy, xy, theta));
    }

    /**
     * Convert an NT timestamp (microseconds, NT clock) to FPGA seconds. On the robot the two
     * clocks are normally the same; measuring the offset keeps this right if they are not
     * (some simulators / NT clients).
     */
    public static double ntToFpgaSeconds(long ntMicros) {
        long offset = NetworkTablesJNI.now() - RobotController.getFPGATime();
        return (ntMicros - offset) / 1e6;
    }
}
