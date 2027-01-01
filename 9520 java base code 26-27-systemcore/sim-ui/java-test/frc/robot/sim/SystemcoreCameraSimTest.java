package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;

/** The "mount error" sliders must move the camera itself by that much. */
class SystemcoreCameraSimTest {
    private final Pose3d truth = new Pose3d(new Pose2d(3, 4, Rotation2d.fromDegrees(90)));
    private final Pose3d mount = new Pose3d(0.3, 0.3, 0.45, new Rotation3d(0, Math.toRadians(-15), Math.toRadians(45)));

    @Test
    void noErrorIsTheTruth() {
        assertEquals(truth, SystemcoreCameraSim.seenFrom(truth, mount, 0, 0, 0));
    }

    @Test
    void forwardErrorMovesTheRobotForward() {
        Pose3d p = SystemcoreCameraSim.seenFrom(truth, mount, 0.1, 0, 0); // robot faces +Y
        assertEquals(3.0, p.getX(), 1e-9);
        assertEquals(4.1, p.getY(), 1e-9);
        assertEquals(0.0, p.getZ(), 1e-9);
    }

    @Test
    void yawErrorTurnsTheRobotAroundTheCamera() {
        Pose3d p = SystemcoreCameraSim.seenFrom(truth, mount, 0, 0, 5);
        assertEquals(95, Math.toDegrees(p.getRotation().getZ()), 1e-6);
        assertTrue(p.getTranslation().getDistance(truth.getTranslation()) < 0.05);
    }
}
