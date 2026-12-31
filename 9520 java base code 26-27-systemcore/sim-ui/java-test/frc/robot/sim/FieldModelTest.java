package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

import org.wpilib.math.geometry.Pose2d;

/**
 * The fields the simulator can run on: the 2026 game field and B8, Team
 * 9520's practice space — a 15 ft × 11 ft rectangle with nothing on it yet.
 */
class FieldModelTest {
    private final FieldModel b8 = new FieldModel(FieldModel.B8);

    @Test
    void b8IsExactly15By11Feet() {
        assertEquals(15.0 * 0.3048, b8.length, 1e-9);
        assertEquals(11.0 * 0.3048, b8.width, 1e-9);
        assertEquals(4.572, b8.length, 1e-9);
        assertEquals(3.3528, b8.width, 1e-9);
        // the (empty) tag layout carries the same size, so anything reading it agrees
        assertEquals(b8.length, b8.tags.getFieldLength(), 1e-9);
        assertEquals(b8.width, b8.tags.getFieldWidth(), 1e-9);
        assertEquals(FieldModel.B8, b8.id);
    }

    @Test
    void b8HasNoTagsYet() {
        assertTrue(b8.tags.getTags().isEmpty(), "no AprilTags on B8 yet");
    }

    @Test
    void b8StartsInTheMiddleFacingPlusX() {
        Pose2d start = b8.defaultStartPose();
        assertEquals(b8.length / 2, start.getX(), 1e-9);
        assertEquals(b8.width / 2, start.getY(), 1e-9);
        assertEquals(0.0, start.getRotation().getRadians(), 1e-9);
    }

    @Test
    void the2026FieldUsesTheWpilibLayout() {
        FieldModel game = new FieldModel();
        assertEquals(FieldModel.REBUILT_2026, game.id);
        assertFalse(game.tags.getTags().isEmpty());
        assertTrue(game.length > 16 && game.width > 8);
        double[] s = SimRobotConstants.kDefaultStartPose;
        assertEquals(s[0], game.defaultStartPose().getX(), 1e-9);
        assertEquals(s[1], game.defaultStartPose().getY(), 1e-9);
    }

    /** The robot code, the coprocessors and the UI all measure from the blue corner. */
    @Test
    void tagsUseTheBlueOrigin() {
        FieldModel game = new FieldModel();
        var tag1 = game.tags.getTagPose(1).orElseThrow();
        assertEquals(11.864, tag1.getX(), 0.002);
        assertEquals(7.411, tag1.getY(), 0.002);
        assertEquals(Math.PI, Math.abs(tag1.getRotation().getZ()), 1e-6);
        for (var tag : game.tags.getTags()) {
            var p = game.tags.getTagPose(tag.getID()).orElseThrow();
            assertTrue(p.getX() >= -0.05 && p.getX() <= game.length + 0.05, "tag " + tag.getID() + " x");
            assertTrue(p.getY() >= -0.05 && p.getY() <= game.width + 0.05, "tag " + tag.getID() + " y");
        }
    }

    @Test
    void unknownFieldIsRejected() {
        assertThrows(IllegalArgumentException.class, () -> new FieldModel("mars"));
    }
}
