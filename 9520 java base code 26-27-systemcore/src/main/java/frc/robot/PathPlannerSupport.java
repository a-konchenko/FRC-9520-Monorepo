package frc.robot;

/**
 * Whether PathPlannerLib is installed. Until its WPILib 2027 beta release, it comes from the temporary
 * workaround in build.gradle ("TEMPORARY: PATHPLANNER WORKAROUND"). Without the library, the code that
 * uses it is skipped instead of crashing.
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
