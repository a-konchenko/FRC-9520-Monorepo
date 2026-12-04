package frc.robot.sim;

import java.util.ArrayList;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;

/**
 * ★ NEW (sim only) — the field the simulator runs on. Two are built in:
 *
 *  REBUILT_2026 ("2026", the default): the 2026 game field. Size and AprilTags
 *    come from WPILib's AndyMark layout. The web UI draws the field elements
 *    itself (sim-ui/src/field/field-2026.json).
 *
 *  B8 ("b8"): Team 9520's practice space, a 15 ft × 11 ft rectangle with no
 *    AprilTags or elements. The robot starts in the middle facing +X.
 *
 * This robot code has no cameras and no game pieces, so the Java side only
 * needs each field's size, tags (drawn by the UI) and start pose. Field
 * elements, sightline blocking and FUEL bouncing were removed with the
 * camera and FUEL sims (listed as unavailable in the UI).
 *
 * The web UI picks the field (/Sim/Control/field → SimManager.setField).
 */
public class FieldModel {
    public static final String REBUILT_2026 = "2026";
    public static final String B8 = "b8";
    /** B8: 15 ft × 11 ft, exactly (same numbers as sim-ui/src/field/field-b8.json). */
    static final double kB8LengthM = Units.feetToMeters(15.0);
    static final double kB8WidthM  = Units.feetToMeters(11.0);

    public final String id;
    /** For the console and the UI. */
    public final String name;
    public final AprilTagFieldLayout tags;
    public final double length;
    public final double width;
    private final Pose2d defaultStart;

    /** The 2026 game field. */
    public FieldModel() {
        this(REBUILT_2026);
    }

    /** @param id {@link #REBUILT_2026} or {@link #B8} */
    public FieldModel(String id) {
        this.id = id;
        if (B8.equals(id)) {
            name   = "B8 practice field";
            length = kB8LengthM;
            width  = kB8WidthM;
            tags   = new AprilTagFieldLayout(new ArrayList<>(), length, width); // no tags yet
            defaultStart = new Pose2d(length / 2, width / 2, Rotation2d.kZero); // the middle, facing +X
        } else if (REBUILT_2026.equals(id)) {
            name   = "2026 REBUILT (AndyMark)";
            tags   = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);
            length = tags.getFieldLength();
            width  = tags.getFieldWidth();
            double[] s = SimRobotConstants.kDefaultStartPose;
            defaultStart = new Pose2d(s[0], s[1], Rotation2d.fromRadians(s[2]));
        } else {
            throw new IllegalArgumentException("Unknown field '" + id + "' (use \"" + REBUILT_2026 + "\" or \"" + B8 + "\")");
        }
    }

    /** Where the robot is put when the sim starts or the field is switched. */
    public Pose2d defaultStartPose() { return defaultStart; }
}
