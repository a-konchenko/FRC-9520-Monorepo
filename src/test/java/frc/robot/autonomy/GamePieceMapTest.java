package frc.robot.autonomy;

import static org.junit.jupiter.api.Assertions.*;

import java.util.List;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

class GamePieceMapTest {
    @Test
    void mergesRepeatedSightings() {
        GamePieceMap m = new GamePieceMap();
        m.addObservations(List.of(new Translation2d(2, 2)), 0);
        m.addObservations(List.of(new Translation2d(2.1, 2)), 0.1);
        assertEquals(1, m.pieces().size());
        assertEquals(2, m.pieces().get(0).hits());
    }

    @Test
    void prefersDenseClusterOverLonePiece() {
        GamePieceMap m = new GamePieceMap();
        m.addObservations(List.of(
            new Translation2d(1.5, 0),                                   // lone piece, 1.5 m away
            new Translation2d(3.0, 2.0), new Translation2d(3.4, 2.0),    // cluster of 5, ~3.6 m away
            new Translation2d(3.2, 2.4), new Translation2d(3.0, 2.8), new Translation2d(3.4, 2.8)), 0);
        var t = m.bestTarget(new Translation2d(0, 0)).orElseThrow();
        assertTrue(t.piece().getY() > 1.5, "should pick the cluster, got " + t.piece());
        assertTrue(t.density() > 3);
    }

    @Test
    void lonePieceNearbyBeatsClusterAcrossTheField() {
        GamePieceMap m = new GamePieceMap();
        m.addObservations(List.of(new Translation2d(1, 0),
            new Translation2d(14, 0), new Translation2d(14.3, 0), new Translation2d(14, 0.3)), 0);
        assertEquals(1, m.bestTarget(new Translation2d(0, 0)).orElseThrow().piece().getX(), 1e-9);
    }

    @Test
    void forgetsMissingAndOldPieces() {
        GamePieceMap m = new GamePieceMap();
        m.addObservations(List.of(new Translation2d(2, 0), new Translation2d(0, 5)), 0);
        Pose2d cam = new Pose2d(0, 0, Rotation2d.kZero);
        for (int i = 0; i < m.maxMisses; i++) m.markMissing(cam, Math.toRadians(45), 0.5, 4, List.of());
        assertEquals(1, m.pieces().size(), "the one in view and not seen is dropped");
        m.prune(100);
        assertTrue(m.pieces().isEmpty());
    }

    @Test
    void hiddenPiecesAreNotMissing() {
        GamePieceMap m = new GamePieceMap();
        Translation2d behindRobot = new Translation2d(3, 0), behindBall = new Translation2d(2.2, 1.1);
        Translation2d front = new Translation2d(1.6, 0.8); // same bearing as behindBall, nearer
        m.addObservations(List.of(behindRobot, behindBall, front), 0);
        Pose2d cam = new Pose2d(0, 0, Rotation2d.kZero);
        var robot = new CollisionPredictor.Box(1.5, 0, 0.45, 0.45, 0.3);
        for (int i = 0; i < 2 * m.maxMisses; i++) {
            m.markMissing(cam, Math.toRadians(45), 0.5, 4, List.of(front), List.of(robot));
        }
        assertEquals(3, m.pieces().size(), "kept the one behind the robot and the one behind the nearer ball");
        for (int i = 0; i < m.maxMisses; i++) m.markMissing(cam, Math.toRadians(45), 0.5, 4, List.of(front), List.of());
        assertEquals(2, m.pieces().size(), "with nothing in the way, the one at (3, 0) is missing");
    }
}
