package org.wpilib.math.util;

/**
 * TEMPORARY. The PathPlannerLib alpha calls this class, which WPILib 2027 beta removed.
 * Only the one method PathPlannerLib uses is here. Not for robot code: use WPILib's own UnitConversions.
 *
 * <p>To remove: see "TEMPORARY: PATHPLANNER WORKAROUND" in build.gradle.
 */
public final class Units {
    private Units() {}

    public static double degreesToRadians(double degrees) {
        return Math.toRadians(degrees);
    }
}
