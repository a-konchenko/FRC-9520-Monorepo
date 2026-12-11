package frc.robot.autonomy;

import static org.junit.jupiter.api.Assertions.*;

import java.util.List;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Translation2d;

import frc.robot.autonomy.CollisionPredictor.Box;

class GridPlannerTest {
    private final GridPlanner planner = new GridPlanner(16.54, 8.07, 0.15);
    private static final double R = 0.74; // robot radius + margin

    /** No point along the route comes within {@code r} of the box's edge. */
    private static void assertClear(Translation2d start, List<Translation2d> route, Box box, double r) {
        Translation2d from = start;
        for (Translation2d to : route) {
            for (int k = 0; k <= 50; k++) {
                Translation2d p = from.interpolate(to, k / 50.0);
                // A stationary point gets 0 only when it is inside the box.
                assertNotEquals(0.0, CollisionPredictor.timeToEnter(p.getX(), p.getY(), 0, 0, box.inflate(r)),
                    "route enters the obstacle at " + p);
            }
            from = to;
        }
    }

    @Test
    void straightLineWhenClear() {
        var route = planner.plan(new Translation2d(2, 2), new Translation2d(6, 2), List.of(Box.aabb(3, 5, 4, 6)), R, 0.45);
        assertEquals(List.of(new Translation2d(6, 2)), route);
    }

    @Test
    void goesAroundAnLShapedPocket() {
        // Two robots forming an L between the start and the goal (the sim's scenario 1).
        Box a = new Box(5.6, 5.5, 0.45, 0.45, 0), b = new Box(6.4, 4.2, 0.45, 0.45, Math.PI / 2);
        Translation2d start = new Translation2d(4.3, 3.6), goal = new Translation2d(7.5, 5.8);
        var route = planner.plan(start, goal, List.of(a, b), R, 0.45);
        assertTrue(route.size() >= 2, "needs at least one corner: " + route);
        assertEquals(goal, route.get(route.size() - 1));
        // Allow the half-cell grid rounding.
        assertClear(start, route.subList(0, route.size() - 1), a, R - 0.11);
        assertClear(start, route.subList(0, route.size() - 1), b, R - 0.11);
    }

    @Test
    void escapesWhenStartingTooClose() {
        Box a = Box.aabb(5, 3, 6, 5);
        var route = planner.plan(new Translation2d(4.5, 4), new Translation2d(2, 4), List.of(a), R, 0.45);
        assertFalse(route.isEmpty());
    }

    @Test
    void noRouteWhenWalledOff() {
        Box wall = Box.aabb(8, -1, 8.3, 9);
        assertTrue(planner.plan(new Translation2d(4, 4), new Translation2d(12, 4), List.of(wall), R, 0.45).isEmpty());
    }
}
