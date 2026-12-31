package frc.robot.sim;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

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
 * The Java side needs each field's size, tags (the coprocessor camera sims
 * use them; the UI draws them) and start pose, plus the element boxes FUEL
 * bounces off (HUBs, TOWERs, OUTPOSTs) and is staged in (DEPOTs), copied from
 * sim-ui/src/field/field-2026.json. Robots have no field-element physics:
 * they drive through HUBs and BUMPs, sightlines aren't blocked and the depth
 * camera doesn't see the elements.
 *
 * The web UI picks the field (/Sim/Control/field → SimManager.setField).
 */
public class FieldModel {
    public static final String REBUILT_2026 = "2026";
    public static final String B8 = "b8";
    /** B8: 15 ft × 11 ft, exactly (same numbers as sim-ui/src/field/field-b8.json). */
    static final double kB8LengthM = 15.0 * 0.3048;
    static final double kB8WidthM  = 11.0 * 0.3048;

    public final String id;
    /** For the console and the UI. */
    public final String name;
    public final Field tags;
    public final double length;
    public final double width;
    private final Pose2d defaultStart;
    /** Bounding box {minX, minY, maxX, maxY} of each element FieldFuel uses, by id (e.g. "blue-depot"). */
    private final Map<String, double[]> boxes = new HashMap<>();
    /** Boxes FUEL bounces off: HUBs, TOWERs and OUTPOSTs. BUMPs and TRENCHes let it roll over / under. */
    public final List<double[]> fuelSolids = new ArrayList<>();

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
            tags   = new Field(name, "", "", null, length, width, "", new ArrayList<>()); // no tags yet
            defaultStart = new Pose2d(length / 2, width / 2, Rotation2d.ZERO); // the middle, facing +X
        } else if (REBUILT_2026.equals(id)) {
            name   = "2026 REBUILT (AndyMark)";
            tags   = loadTags(Fields.FRC_2026_REBUILT_ANDY_MARK);
            length = tags.getFieldLength();
            width  = tags.getFieldWidth();
            double[] s = SimRobotConstants.kDefaultStartPose;
            defaultStart = new Pose2d(s[0], s[1], Rotation2d.fromRadians(s[2]));
            // AndyMark field, from sim-ui/src/field/field-2026.json (bounding boxes, m)
            element("blue-hub",     4.0146, 3.4246, 5.2084, 4.6184, true);
            element("red-hub",     11.3096, 3.4246, 12.5034, 4.6184, true);
            element("blue-tower",   0.0,    3.4507, 1.1476, 4.4413, true);
            element("red-tower",   15.3704, 3.6017, 16.518, 4.5923, true);
            element("blue-outpost", 0.0,    0.4123, 0.15,   1.3217, true);
            element("red-outpost", 16.368,  6.7213, 16.518, 7.6307, true);
            element("blue-depot",   0.0,    5.4266, 0.6858, 6.4934, false);
            element("red-depot",   15.8322, 1.5496, 16.518, 2.6164, false);
        } else {
            throw new IllegalArgumentException("Unknown field '" + id + "' (use \"" + REBUILT_2026 + "\" or \"" + B8 + "\")");
        }
    }

    /**
     * A WPILib tag layout in the blue-origin coordinates the robot code and the UI use. WPILib 2027
     * stores tags from the field center: read them with getTagPose(id), NOT tag.getPose().
     */
    static Field loadTags(Fields layout) {
        Field f = Field.loadField(layout);
        f.setOrigin(Field.OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);
        return f;
    }

    private void element(String id, double x0, double y0, double x1, double y1, boolean fuelSolid) {
        double[] b = { x0, y0, x1, y1 };
        boxes.put(id, b);
        if (fuelSolid) fuelSolids.add(b);
    }

    /** Where the robot is put when the sim starts or the field is switched. */
    public Pose2d defaultStartPose() { return defaultStart; }

    /** True on the game field (FUEL is staged); false on the empty practice field. */
    public boolean hasGamePieces() { return REBUILT_2026.equals(id); }

    /** Bounding box {minX, minY, maxX, maxY} of an element (e.g. "red-depot"), or null if unknown. */
    public double[] box(String id) { return boxes.get(id); }
}
