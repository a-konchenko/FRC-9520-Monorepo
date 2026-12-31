package frc.robot;

/**
 * Whether PathPlannerLib is installed. It has no release for WPILib 2027 beta yet, so the code that
 * uses it is compiled (see the TEMPORARY block in build.gradle) but skipped while the library is missing.
 * Installing its vendordep turns everything back on; nothing here needs to change.
 *
 * <p>Check {@link #AVAILABLE} before running any code that uses a com.pathplanner class.
 */
public final class PathPlannerSupport {
    public static final boolean AVAILABLE = isInstalled();

    private PathPlannerSupport() {}

    private static boolean isInstalled() {
        try {
            Class.forName("com.pathplanner.lib.auto.AutoBuilder", false, PathPlannerSupport.class.getClassLoader());
            return true;
        } catch (ClassNotFoundException e) {
            return false;
        }
    }
}
