package org.wpilib.math.util;

/**
 * TEMPORARY, simulator only. The PathPlannerLib alpha calls this class, which WPILib 2027 beta removed.
 * Only the one method PathPlannerLib uses is here. Not for robot code: use WPILib's own UnitConversions.
 *
 * <p>Delete this folder together with the TEMPORARY block in build.gradle.
 */
public final class Units {
    private Units() {}

    public static double degreesToRadians(double degrees) {
        return Math.toRadians(degrees);
    }
}
