package frc.robot.autonomy;

import static org.junit.jupiter.api.Assertions.*;

import java.util.List;

import org.junit.jupiter.api.Test;

import frc.robot.autonomy.CollisionPredictor.Box;

class CollisionPredictorTest {
    private final CollisionPredictor p = new CollisionPredictor(new CollisionPredictor.Config());

    @Test
    void timeToEnterHeadOn() {
        Box b = Box.aabb(2, -0.5, 3, 0.5);
        assertEquals(1.0, CollisionPredictor.timeToEnter(0, 0, 2, 0, b), 1e-9);
        assertEquals(Double.POSITIVE_INFINITY, CollisionPredictor.timeToEnter(0, 0, -2, 0, b));
        assertEquals(Double.POSITIVE_INFINITY, CollisionPredictor.timeToEnter(0, 2, 2, 0, b)); // passes beside
    }

    @Test
    void insideMovingAwayIsSafe() {
        Box b = Box.aabb(-1, -1, 1, 1);
        assertEquals(0.0, CollisionPredictor.timeToEnter(0.5, 0, -1, 0, b));
        assertEquals(Double.POSITIVE_INFINITY, CollisionPredictor.timeToEnter(0.5, 0, 1, 0, b));
    }

    @Test
    void riskFallsWithDistance() {
        Box b = Box.aabb(2, -0.3, 2.5, 0.3);
        double near = p.risk(0, 0, 3, 0, b).probability();
        double far = p.risk(-6, 0, 3, 0, b).probability();
        assertEquals(1.0, near, 1e-9);
        assertEquals(0.0, far, 1e-9);
        assertEquals(0.0, p.risk(0, 0, 0, 3, b).probability(), 1e-9); // driving sideways, away
    }

    @Test
    void clearPathIsUnchanged() {
        var r = p.avoid(0, 0, 2, 0, List.of(Box.aabb(2, 3, 3, 4)), 0);
        assertFalse(r.modified());
        assertEquals(2, r.vx(), 1e-9);
    }

    @Test
    void steersAroundObstacleAhead() {
        Box b = Box.aabb(1.8, -0.3, 2.4, 0.3);
        var r = p.avoid(0, 0, 2, 0, List.of(b), 0);
        assertTrue(r.requestedRisk() > 0.5);
        assertTrue(r.modified());
        assertTrue(r.chosenRisk() < r.requestedRisk());
        assertTrue(r.vx() > 0, "still makes progress");
        assertNotEquals(0, r.side());
        // Sticks with the same side next time.
        var again = p.avoid(0, 0, 2, 0, List.of(b), r.side());
        assertEquals(r.side(), again.side());
    }

    @Test
    void stopsWhenBoxedIn() {
        // Walls all around the front half.
        List<Box> walls = List.of(Box.aabb(0.7, -2, 1.0, 2), Box.aabb(-2, 0.7, 1.0, 1.0), Box.aabb(-2, -1.0, 1.0, -0.7));
        var r = p.avoid(0, 0, 2, 0, walls, 0);
        assertEquals(0, Math.hypot(r.vx(), r.vy()), 1e-9);
    }

    @Test
    void rotatedBoxKeepsItsShape() {
        // A thin wall rotated 45°, 2 m ahead: a ray along y = 0 hits it, one passing 1 m to the side doesn't
        // (its axis-aligned bounds would say it does).
        Box b = new Box(2, 0, 0.6, 0.05, Math.PI / 4);
        assertTrue(CollisionPredictor.timeToEnter(0, 0, 1, 0, b) < 2);
        assertEquals(Double.POSITIVE_INFINITY, CollisionPredictor.timeToEnter(0, 0.42, 1, 0, Box.aabb(-1, -1, 1, -0.5)));
        double[] bb = b.bounds();
        assertTrue(bb[3] - bb[1] > 0.8);
        assertEquals(Double.POSITIVE_INFINITY, CollisionPredictor.timeToEnter(1.4, -0.75, 1, 0, b));
    }

    @Test
    void movingObstacleIsRiskyEvenWhenStandingStill() {
        // A robot 2 m away driving at us at 2 m/s.
        Box coming = new Box(2.5, 0, 0.45, 0.45, 0, -2, 0);
        assertTrue(p.risk(0, 0, 0, 0, coming).probability() > 0.9);
        assertEquals(0.0, p.risk(0, 0, 0, 0, coming.withVelocity(0, 0)).probability(), 1e-9);
        var r = p.avoid(0, 0, 0, 0, List.of(coming), 0);
        assertTrue(r.modified(), "should get out of the way");
        assertTrue(r.chosenRisk() < 0.5);
    }

    @Test
    void backsOffWhenAlreadyTooClose() {
        // 0.2 m from a robot's bumper (inside the safety margin), asked to drive into it.
        Box b = Box.aabb(1.0, -0.45, 1.9, 0.45);
        var r = p.avoid(0.4, 0, 1.5, 0, List.of(b), 0);
        assertTrue(r.vx() < 0, "should back away, got " + r);
    }
}
