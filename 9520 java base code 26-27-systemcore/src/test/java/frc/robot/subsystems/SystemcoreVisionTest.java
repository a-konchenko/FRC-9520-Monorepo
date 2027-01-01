package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.*;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.limelightvision.Limelight;
import com.limelightvision.sim.LimelightHardware;
import com.limelightvision.sim.LimelightSim;

import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/** The camera table, the field map sent to the cameras, and the whole path from a (simulated) camera to the estimator. */
class SystemcoreVisionTest {
    /** Stands in for the drivetrain: a pose we choose, and a record of what vision sent. */
    private static final class FakeRobot implements SystemcoreVision.PoseEstimator {
        record Measurement(Pose2d pose, double seconds, Matrix<N3, N1> stdDevs) {}

        Pose2d pose;
        final List<Measurement> measurements = new ArrayList<>();

        FakeRobot(Pose2d pose) { this.pose = pose; }

        @Override public Pose2d pose() { return pose; }
        @Override public Pose2d poseAt(double seconds) { return pose; }
        @Override public void addVisionMeasurement(Pose2d p, double seconds, Matrix<N3, N1> stdDevs) {
            measurements.add(new Measurement(p, seconds, stdDevs));
        }
    }

    private static final Pose2d TRUTH = new Pose2d(3.0, 4.4, Rotation2d.fromDegrees(20));
    private final List<LimelightSim> sims = new ArrayList<>();

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        setEnabled(false);
        SimHooks.pauseTiming();
    }

    @AfterEach
    void tearDown() {
        sims.forEach(LimelightSim::close);
        Limelight.clearSharedMap();
        setEnabled(false);
        SimHooks.resumeTiming();
    }

    private static void setEnabled(boolean enabled) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    /** One simulated second with the robot standing at TRUTH. */
    private void run(SystemcoreVision vision) {
        if (sims.isEmpty()) {
            for (var c : SystemcoreVision.CAMERAS) {
                sims.add(new LimelightSim(c.port(), new LimelightHardware(1280, 800, 100, 30)).withSeed(1));
            }
        }
        for (int i = 0; i < 50; i++) {
            SimHooks.stepTiming(0.02);
            vision.periodic();
            for (LimelightSim s : sims) s.update(TRUTH);
        }
    }

    private static Field blueField() {
        Field f = Field.loadField(Fields.FRC_2026_REBUILT_ANDY_MARK);
        f.setOrigin(Field.OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);
        return f;
    }

    @Test
    void everyCameraHasItsOwnPortAndName() {
        Set<String> ports = new HashSet<>(), names = new HashSet<>();
        for (var c : SystemcoreVision.CAMERAS) {
            assertTrue(c.port().matches("limelightsc[0-3]"), c.port() + " is not a Systemcore USB port");
            assertTrue(ports.add(c.port()), "two cameras in port " + c.port());
            assertTrue(names.add(c.name()), "two cameras named " + c.name());
        }
    }

    @Test
    void camerasAreOnTheRobot() {
        for (var c : SystemcoreVision.CAMERAS) {
            assertTrue(Math.abs(c.mount().getX()) < 0.5 && Math.abs(c.mount().getY()) < 0.5, c.name() + " is off the robot");
            assertTrue(c.mount().getZ() > 0 && c.mount().getZ() < 0.77, c.name() + ": height must be 0 to 30 in");
        }
    }

    @Test
    void realRobotNeedsMeasuredMounts() {
        assertFalse(SystemcoreVision.shouldFuse(false, false));
        assertTrue(SystemcoreVision.shouldFuse(false, true));
        assertTrue(SystemcoreVision.shouldFuse(true, false));
    }

    @Test
    void fieldMapHasEveryTagMeasuredFromTheCenter() throws Exception {
        Field field = blueField();
        var root = new ObjectMapper().readTree(SystemcoreVision.fieldMapJson(field));
        assertEquals(field.getTags().size(), root.get("fiducials").size());
        for (var f : root.get("fiducials")) {
            var expected = field.getTagPose(f.get("id").asInt()).orElseThrow();
            var t = f.get("transform");
            assertEquals(expected.getX(), t.get(3).asDouble() + field.getFieldLength() / 2, 1e-5);
            assertEquals(expected.getY(), t.get(7).asDouble() + field.getFieldWidth() / 2, 1e-5);
            assertEquals(expected.getZ(), t.get(11).asDouble(), 1e-5);
            // First column = the direction the tag faces.
            assertEquals(Math.cos(expected.getRotation().getZ()), t.get(0).asDouble(), 1e-5);
            assertEquals(Math.sin(expected.getRotation().getZ()), t.get(4).asDouble(), 1e-5);
        }
    }

    @Test
    void disabledRobotLearnsPositionAndHeading() {
        FakeRobot robot = new FakeRobot(Pose2d.ZERO); // just booted: no idea where it is
        run(new SystemcoreVision(robot, SystemcoreVision.CAMERAS, true));
        assertFalse(robot.measurements.isEmpty(), "no camera reported a pose");
        var withHeading = robot.measurements.stream().filter(m -> m.stdDevs().get(2, 0) < 1).toList();
        assertFalse(withHeading.isEmpty(), "two or more tags should give a heading");
        for (var m : withHeading) {
            assertEquals(0, m.pose().getTranslation().getDistance(TRUTH.getTranslation()), 0.15);
            assertEquals(0, m.pose().getRotation().minus(TRUTH.getRotation()).getDegrees(), 5);
        }
    }

    @Test
    void enabledRobotKeepsItsOwnHeadingWhenItIsRight() {
        FakeRobot robot = new FakeRobot(new Pose2d(1, 1, TRUTH.getRotation())); // wrong place, right heading
        var vision = new SystemcoreVision(robot, SystemcoreVision.CAMERAS, true);
        run(vision); // disabled: finds out the heading is right
        setEnabled(true);
        robot.measurements.clear();
        run(vision);
        var steady = robot.measurements;
        assertFalse(steady.isEmpty());
        long gyroHeading = steady.stream().filter(m -> m.stdDevs().get(2, 0) > 1000).count();
        assertTrue(gyroHeading > 0.9 * steady.size(), "heading should be left to the gyro");
        double x = steady.stream().mapToDouble(m -> m.pose().getX()).average().orElseThrow();
        double y = steady.stream().mapToDouble(m -> m.pose().getY()).average().orElseThrow();
        assertEquals(TRUTH.getX(), x, 0.05);
        assertEquals(TRUTH.getY(), y, 0.05);
    }

    @Test
    void enabledRobotWithAWrongHeadingGetsItCorrected() {
        FakeRobot robot = new FakeRobot(new Pose2d(TRUTH.getTranslation(), Rotation2d.fromDegrees(90)));
        setEnabled(true);
        run(new SystemcoreVision(robot, SystemcoreVision.CAMERAS, true));
        assertTrue(robot.measurements.stream().anyMatch(m -> m.stdDevs().get(2, 0) < 1), "heading was never corrected");
        // Positions computed with the wrong heading would be meters off.
        for (var m : robot.measurements) {
            assertEquals(0, m.pose().getTranslation().getDistance(TRUTH.getTranslation()), 0.6);
        }
    }

    @Test
    void resettingTheHeadingWhileEnabledDoesNotThrowThePositionOff() {
        FakeRobot robot = new FakeRobot(new Pose2d(TRUTH.getTranslation(), TRUTH.getRotation().plus(Rotation2d.fromDegrees(180))));
        var vision = new SystemcoreVision(robot, SystemcoreVision.CAMERAS, true);
        setEnabled(true);
        run(vision);
        robot.pose = TRUTH; // pictures computed with the old heading are still on their way
        robot.measurements.clear();
        run(vision);
        assertFalse(robot.measurements.isEmpty());
        for (var m : robot.measurements) {
            assertEquals(0, m.pose().getTranslation().getDistance(TRUTH.getTranslation()), 0.6);
        }
    }

    @Test
    void timestampsAreWhenThePictureWasTaken() {
        FakeRobot robot = new FakeRobot(TRUTH);
        run(new SystemcoreVision(robot, SystemcoreVision.CAMERAS, true));
        double now = org.wpilib.system.Timer.getMonotonicTimestamp();
        for (var m : robot.measurements) assertTrue(m.seconds() < now && m.seconds() > now - 1.2, "bad time " + m.seconds());
    }

    @Test
    void picturesFromBeforeATeleportAreIgnored() {
        FakeRobot robot = new FakeRobot(TRUTH);
        var vision = new SystemcoreVision(robot, SystemcoreVision.CAMERAS, true);
        run(vision);
        vision.ignoreOlderPictures();
        double moved = org.wpilib.system.Timer.getMonotonicTimestamp();
        robot.measurements.clear();
        run(vision);
        assertFalse(robot.measurements.isEmpty());
        for (var m : robot.measurements) assertTrue(m.seconds() >= moved, "used a picture from before the move");
    }

    @Test
    void nothingIsSentWhileMountsAreNotMeasured() {
        FakeRobot robot = new FakeRobot(TRUTH);
        var vision = new SystemcoreVision(robot, SystemcoreVision.CAMERAS, false);
        run(vision);
        assertTrue(robot.measurements.isEmpty());
        assertTrue(SystemcoreVision.CAMERAS.stream().anyMatch(c -> vision.latestPose(c.name()).isPresent()),
            "the poses should still be shown");
    }
}
