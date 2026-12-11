package frc.robot.autonomy;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.PriorityQueue;

import edu.wpi.first.math.geometry.Translation2d;

import frc.robot.autonomy.CollisionPredictor.Box;

/**
 * Shortest route around the obstacles the depth camera has seen (A* on a grid).
 *
 * <p>Reactive avoidance ({@link CollisionPredictor}) handles what is right in front of
 * the robot, but can't find its way out of a pocket (two robots forming an L between us
 * and the target). This plans a route around everything known, every loop (well under
 * a millisecond on a 0.15 m grid), and the robot drives toward the route's next corner.
 *
 * <p>The robot center is planned as a point, so obstacles are inflated by the robot
 * radius plus a margin; cells near the field walls are blocked the same way. The start
 * and goal are always allowed (the robot may already be inside an inflated area, and a
 * piece may lie against a wall or another robot).
 *
 * <p>No WPILib runtime dependencies beyond geometry, so it is unit tested.
 */
public final class GridPlanner {
    private final double m_cell;
    private final double m_length, m_width;
    private final int m_nx, m_ny;
    private final boolean[] m_blocked;

    /**
     * @param fieldLength field size (m)
     * @param fieldWidth field size (m)
     * @param cellSize grid resolution (m)
     */
    public GridPlanner(double fieldLength, double fieldWidth, double cellSize) {
        m_cell = cellSize;
        m_length = fieldLength;
        m_width = fieldWidth;
        m_nx = (int) Math.ceil(fieldLength / cellSize);
        m_ny = (int) Math.ceil(fieldWidth / cellSize);
        m_blocked = new boolean[m_nx * m_ny];
    }

    /**
     * Plan from {@code start} to {@code goal}.
     *
     * @param obstacles known obstacles
     * @param inflation added around each obstacle (robot radius + margin, m)
     * @param wallClearance cells closer than this to the field edge are blocked (m)
     * @return corner points from start (excluded) to goal (included); empty if there is no
     *     route; just the goal if the straight line is clear
     */
    public List<Translation2d> plan(Translation2d start, Translation2d goal, List<Box> obstacles,
                                    double inflation, double wallClearance) {
        Arrays.fill(m_blocked, false);
        for (int ix = 0; ix < m_nx; ix++) {
            for (int iy = 0; iy < m_ny; iy++) {
                double x = (ix + 0.5) * m_cell, y = (iy + 0.5) * m_cell;
                if (x < wallClearance || y < wallClearance || x > m_length - wallClearance || y > m_width - wallClearance) {
                    m_blocked[ix * m_ny + iy] = true;
                }
            }
        }
        for (Box b : obstacles) markBox(b.inflate(inflation));

        int s = index(start), g = index(goal);
        if (s < 0 || g < 0) return List.of(goal);
        boolean startBlocked = m_blocked[s];
        m_blocked[s] = false;
        m_blocked[g] = false;
        if (lineClear(start, goal, s, g)) return List.of(goal);

        int[] came = new int[m_blocked.length];
        double[] cost = new double[m_blocked.length];
        Arrays.fill(came, -1);
        Arrays.fill(cost, Double.POSITIVE_INFINITY);
        boolean[] closed = new boolean[m_blocked.length];
        // Robot already inside an inflated area: it may cross blocked cells, but only on the way out.
        boolean[] escaping = new boolean[m_blocked.length];
        escaping[s] = startBlocked;
        cost[s] = 0;
        PriorityQueue<double[]> open = new PriorityQueue<>((a, b) -> Double.compare(a[0], b[0]));
        open.add(new double[] {heuristic(s, g), s});
        while (!open.isEmpty()) {
            int c = (int) open.poll()[1];
            if (closed[c]) continue;
            closed[c] = true;
            if (c == g) break;
            int cx = c / m_ny, cy = c % m_ny;
            for (int dx = -1; dx <= 1; dx++) {
                for (int dy = -1; dy <= 1; dy++) {
                    if (dx == 0 && dy == 0) continue;
                    int x = cx + dx, y = cy + dy;
                    if (x < 0 || y < 0 || x >= m_nx || y >= m_ny) continue;
                    int n = x * m_ny + y;
                    boolean esc = escaping[c];
                    if (m_blocked[n] && !esc) continue;
                    // Diagonal moves may not cut a blocked corner.
                    if (dx != 0 && dy != 0 && !esc
                        && (m_blocked[cx * m_ny + y] || m_blocked[x * m_ny + cy])) continue;
                    double step = (dx != 0 && dy != 0 ? Math.sqrt(2) : 1) * (m_blocked[n] ? 3 : 1);
                    double nc = cost[c] + step;
                    if (nc < cost[n]) {
                        cost[n] = nc;
                        came[n] = c;
                        escaping[n] = esc && m_blocked[n];
                        open.add(new double[] {nc + heuristic(n, g), n});
                    }
                }
            }
        }
        if (came[g] < 0) return List.of();

        List<Integer> cells = new ArrayList<>();
        for (int c = g; c != -1; c = came[c]) cells.add(c);
        Collections.reverse(cells);
        // String pulling: keep only the corners needed to stay clear.
        List<Translation2d> out = new ArrayList<>();
        Translation2d from = start;
        int fromCell = s;
        int i = 1;
        while (i < cells.size()) {
            int j = i;
            while (j + 1 < cells.size() && lineClear(from, center(cells.get(j + 1)), fromCell, cells.get(j + 1))) j++;
            if (j == cells.size() - 1) break;
            Translation2d corner = center(cells.get(j));
            out.add(corner);
            from = corner;
            fromCell = cells.get(j);
            i = j + 1;
        }
        out.add(goal);
        return out;
    }

    private void markBox(Box b) {
        double[] bb = b.bounds();
        int x0 = Math.max(0, (int) Math.floor(bb[0] / m_cell)), x1 = Math.min(m_nx - 1, (int) Math.floor(bb[2] / m_cell));
        int y0 = Math.max(0, (int) Math.floor(bb[1] / m_cell)), y1 = Math.min(m_ny - 1, (int) Math.floor(bb[3] / m_cell));
        double c = Math.cos(b.angle()), s = Math.sin(b.angle());
        for (int ix = x0; ix <= x1; ix++) {
            for (int iy = y0; iy <= y1; iy++) {
                double dx = (ix + 0.5) * m_cell - b.centerX(), dy = (iy + 0.5) * m_cell - b.centerY();
                if (Math.abs(c * dx + s * dy) <= b.halfX() && Math.abs(-s * dx + c * dy) <= b.halfY()) {
                    m_blocked[ix * m_ny + iy] = true;
                }
            }
        }
    }

    /** True if no blocked cell (other than the two ends) lies on the segment. */
    private boolean lineClear(Translation2d a, Translation2d b, int ca, int cb) {
        double d = a.getDistance(b);
        int n = Math.max(1, (int) Math.ceil(d / (m_cell / 2)));
        for (int k = 1; k < n; k++) {
            double t = (double) k / n;
            int c = index(a.interpolate(b, t));
            if (c >= 0 && c != ca && c != cb && m_blocked[c]) return false;
        }
        return true;
    }

    private int index(Translation2d p) {
        int ix = (int) Math.floor(p.getX() / m_cell), iy = (int) Math.floor(p.getY() / m_cell);
        if (ix < 0 || iy < 0 || ix >= m_nx || iy >= m_ny) return -1;
        return ix * m_ny + iy;
    }

    private Translation2d center(int c) {
        return new Translation2d((c / m_ny + 0.5) * m_cell, (c % m_ny + 0.5) * m_cell);
    }

    private double heuristic(int a, int b) {
        int dx = Math.abs(a / m_ny - b / m_ny), dy = Math.abs(a % m_ny - b % m_ny);
        return Math.max(dx, dy) + (Math.sqrt(2) - 1) * Math.min(dx, dy);
    }
}
