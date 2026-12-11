package frc.robot.sim;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * ★ NEW (sim only) — things on the field besides our robot: game pieces (FUEL) and
 * other robots (obstacles). The depth camera sim sees them; collisions with other
 * robots are counted.
 *
 * The pieces are balls in a {@link FieldFuel}. With the FUEL sim on (world/fuel) they
 * roll and are pushed around by every robot's bumpers, and switching it on stages the
 * match FUEL (NEUTRAL ZONE, DEPOTs, OUTPOST CHUTEs). With it off they lie still and
 * robots drive through them. There is no shooter and no real intake: the only way a
 * ball leaves the floor is the "pickup" stand-in (counted as collected).
 *
 * Robot → UI:
 *   /Sim/World/pieces     {x, y} per piece on the floor
 *   /Sim/World/obstacles  {x, y, thetaRad, length, width, moving 0/1} per robot
 *   /Sim/World/stats      {collected, collisions, inContact 0/1, minClearanceM (-1 = none)}
 *   /Sim/World/fuel       {fuel sim on 0/1, on the floor, blue CHUTE, red CHUTE}
 * UI → robot (/Sim/Control/world/...):
 *   pickup (setting, 1 = collect pieces the intake strip touches), moving (setting, 1 = obstacles patrol)
 *   fuel (setting, 1 = FUEL physics + match staging; turning it on restages, off clears the floor)
 *   scatter [count, clusters] · addPiece [x, y] · clearPieces []
 *   restageFuel [] · releaseChute [red 0/1]
 *   addObstacle [x, y, thetaRad] · clearObstacles [] · resetStats []
 *   scenario [n] — 1 = robot placed, a lone piece, a cluster behind two robots (scripts/autonomy-test.ts)
 */
public class SimWorldObjects {
    /** Another robot. Patrols back and forth along its heading when "moving" is on. */
    public static final class Obstacle {
        double x, y, theta;
        /** Pose at the start of this loop (the FUEL physics needs the move). */
        double px, py, ptheta;
        final double length, width;
        final double startX, startY;
        double phase;

        Obstacle(double x, double y, double theta, double size) {
            this.x = px = startX = x;
            this.y = py = startY = y;
            this.theta = ptheta = theta;
            this.length = this.width = size;
        }

        public Pose2d pose() { return new Pose2d(x, y, Rotation2d.fromRadians(theta)); }
        public double length() { return length; }
        public double width() { return width; }

        /** Corners in field coordinates (counter-clockwise). */
        public double[][] corners() { return SimWorldObjects.corners(x, y, theta, length, width); }
    }

    private final SimNT nt;
    private FieldModel field;
    private FieldFuel fuel;
    /** Last world/fuel value seen (null = not read yet, so the first read stages / clears). */
    private Boolean fuelOn = null;
    private Pose2d lastTruth = null;
    private final List<Obstacle> obstacles = new ArrayList<>();
    private final Random random = new Random(9520);
    private int collected = 0;
    private int collisions = 0;
    private boolean inContact = false;
    private double minClearance = -1;

    public SimWorldObjects(SimNT nt, FieldModel field) {
        this.nt = nt;
        setField(field);
    }

    /** New field: empty, and the FUEL is staged again (if on) at the next update. */
    public void setField(FieldModel field) {
        this.field = field;
        fuel = new FieldFuel(field);
        fuelOn = null;
        lastTruth = null;
        obstacles.clear();
        resetStats();
    }

    /** Every ball on the floor (a fresh list). */
    public List<Translation2d> pieces() {
        List<Translation2d> out = new ArrayList<>(fuel.onField());
        for (int i = 0; i < fuel.onField(); i++) out.add(new Translation2d(fuel.x(i), fuel.y(i)));
        return out;
    }

    public FieldFuel fuel() { return fuel; }

    public List<Obstacle> obstacles() { return obstacles; }

    /** Clear everything (field switch). */
    public void clear() {
        fuel.clear();
        obstacles.clear();
        resetStats();
    }

    public void resetStats() {
        collected = 0;
        collisions = 0;
        inContact = false;
        minClearance = -1;
    }

    /** Read UI actions, move obstacles, pick up pieces, count collisions, publish. */
    public void update(Pose2d truth, double dt, double fieldLength, double fieldWidth,
                       java.util.function.Consumer<Pose2d> placeRobot) {
        boolean on = nt.setting("world/fuel", 1) > 0.5;
        if (fuelOn == null || on != fuelOn) {
            if (on) stageMatchFuel();
            else fuel.clear();
            fuelOn = on;
        }
        readActions(fieldLength, fieldWidth, placeRobot);

        // Patrol: 1.5 m each way along the obstacle's heading at ~1 m/s.
        boolean moving = nt.setting("world/moving", 0) > 0.5;
        for (Obstacle o : obstacles) {
            o.px = o.x;
            o.py = o.y;
            o.ptheta = o.theta;
            if (!moving) continue;
            o.phase += dt;
            double s = 1.5 * Math.sin(o.phase * 0.67);
            o.x = o.startX + s * Math.cos(o.theta);
            o.y = o.startY + s * Math.sin(o.theta);
        }

        double len = SimRobotConstants.kLengthWithBumpersM, wid = SimRobotConstants.kWidthWithBumpersM;
        double[][] robot = corners(truth.getX(), truth.getY(), truth.getRotation().getRadians(), len, wid);

        // FUEL: our robot first (its strip in front of the bumper is the pickup stand-in), then the others.
        Pose2d from = lastTruth != null ? lastTruth : truth;
        lastTruth = truth;
        List<FieldFuel.RobotBody> bodies = new ArrayList<>();
        bodies.add(new FieldFuel.RobotBody(from.getX(), from.getY(), from.getRotation().getRadians(),
            truth.getX(), truth.getY(), truth.getRotation().getRadians(), len, wid,
            SimRobotConstants.kIntakeDepthM, SimRobotConstants.kIntakeWidthM));
        for (Obstacle o : obstacles) {
            bodies.add(new FieldFuel.RobotBody(o.px, o.py, o.ptheta, o.x, o.y, o.theta, o.length, o.width, 0, 0));
        }
        boolean pickup = nt.setting("world/pickup", 1) > 0.5;
        collected += fuel.step(dt, bodies, pickup ? Integer.MAX_VALUE : 0, on);

        // Collisions (counted once per contact) and the closest approach.
        boolean contact = false;
        double clearance = Double.MAX_VALUE;
        for (Obstacle o : obstacles) {
            double[][] c = o.corners();
            if (intersects(robot, c)) contact = true;
            else clearance = Math.min(clearance, distance(robot, c));
        }
        if (contact) clearance = 0;
        if (contact && !inContact) collisions++;
        inContact = contact;
        if (!obstacles.isEmpty()) minClearance = minClearance < 0 ? clearance : Math.min(minClearance, clearance);

        publish();
    }

    private void readActions(double fieldLength, double fieldWidth, java.util.function.Consumer<Pose2d> placeRobot) {
        double[] a;
        if ((a = nt.action("world/scatter")) != null) {
            int count = a.length > 0 ? (int) a[0] : 24;
            int clusters = a.length > 1 ? (int) a[1] : 4;
            scatter(count, clusters, fieldLength, fieldWidth);
        }
        if ((a = nt.action("world/addPiece")) != null && a.length >= 2) fuel.add(a[0], a[1], 0, 0);
        if (nt.action("world/clearPieces") != null) fuel.clear();
        if (nt.action("world/restageFuel") != null) stageMatchFuel();
        if ((a = nt.action("world/releaseChute")) != null) fuel.releaseChute(a.length > 0 && a[0] > 0.5);
        if ((a = nt.action("world/addObstacle")) != null && a.length >= 2) {
            obstacles.add(new Obstacle(a[0], a[1], a.length > 2 ? a[2] : 0, SimRobotConstants.kObstacleRobotSizeM));
        }
        if (nt.action("world/clearObstacles") != null) obstacles.clear();
        if (nt.action("world/resetStats") != null) resetStats();
        if ((a = nt.action("world/scenario")) != null) scenario(a.length > 0 ? (int) a[0] : 1, placeRobot);
    }

    /**
     * The match FUEL (GM 6.3.4): 24 in each DEPOT, 24 in each OUTPOST CHUTE and the rest of
     * the 504 in the NEUTRAL ZONE. No robot has a preload (the sim has no shooter / intake),
     * so the preloads go to the NEUTRAL ZONE too: 408 there. None on the practice field.
     */
    private void stageMatchFuel() {
        long seed = (long) nt.setting("seed", 9520);
        if (!field.hasGamePieces()) {
            fuel.clear();
            return;
        }
        int depots = 2 * SimRobotConstants.kFuelPerDepot, chutes = 2 * SimRobotConstants.kFuelPerChute;
        fuel.restage(seed, SimRobotConstants.kFuelTotal - depots - chutes,
            SimRobotConstants.kFuelPerDepot, SimRobotConstants.kFuelPerChute);
    }

    /** Random clusters in the neutral zone (the middle of the field). */
    private void scatter(int count, int clusters, double fieldLength, double fieldWidth) {
        clusters = Math.max(1, clusters);
        for (int c = 0; c < clusters; c++) {
            double cx = fieldLength / 2 + (random.nextDouble() - 0.5) * 4.0;
            double cy = 1.0 + random.nextDouble() * (fieldWidth - 2.0);
            int n = count / clusters + (c < count % clusters ? 1 : 0);
            for (int i = 0; i < n; i++) {
                fuel.add(cx + random.nextGaussian() * 0.35, cy + random.nextGaussian() * 0.35, 0, 0);
            }
        }
    }

    /**
     * Fixed test setups, in the neutral zone (robots have no HUB / BUMP physics, so stay
     * clear of them). The floor is cleared first, match FUEL included. 1: the robot is put at (5.8, 5.5) facing +X; a lone piece close by, a
     * cluster of 6 farther away and two robots parked in the straight-line way to the
     * cluster, forming an L (they patrol when "moving" is on).
     */
    private void scenario(int n, java.util.function.Consumer<Pose2d> placeRobot) {
        fuel.clear();
        obstacles.clear();
        resetStats();
        lastTruth = null; // the robot is teleported: it doesn't push anything on the way
        if (n == 1) {
            placeRobot.accept(new Pose2d(5.8, 5.5, Rotation2d.kZero));
            fuel.add(7.0, 3.0, 0, 0); // lone piece
            double[][] cluster = {{9.7, 5.5}, {10.0, 5.7}, {9.8, 5.9}, {10.1, 5.3}, {10.3, 5.8}, {9.9, 5.2}};
            for (double[] p : cluster) fuel.add(p[0], p[1], 0, 0);
            obstacles.add(new Obstacle(8.0, 5.5, 0, SimRobotConstants.kObstacleRobotSizeM));
            obstacles.add(new Obstacle(8.8, 4.2, Math.PI / 2, SimRobotConstants.kObstacleRobotSizeM));
        }
    }

    private void publish() {
        nt.array("World/pieces", fuel.positions());
        nt.array("World/fuel", new double[] { fuelOn != null && fuelOn ? 1 : 0, fuel.onField(),
            fuel.inChute(false), fuel.inChute(true) });
        boolean moving = nt.setting("world/moving", 0) > 0.5;
        double[] o = new double[obstacles.size() * 6];
        for (int i = 0; i < obstacles.size(); i++) {
            Obstacle b = obstacles.get(i);
            o[6 * i] = b.x; o[6 * i + 1] = b.y; o[6 * i + 2] = b.theta;
            o[6 * i + 3] = b.length; o[6 * i + 4] = b.width; o[6 * i + 5] = moving ? 1 : 0;
        }
        nt.array("World/obstacles", o);
        nt.array("World/stats", new double[] { collected, collisions, inContact ? 1 : 0,
            minClearance == Double.MAX_VALUE ? -1 : minClearance });
    }

    // ── geometry ─────────────────────────────────────────────────────────────
    static double[][] corners(double x, double y, double theta, double length, double width) {
        double c = Math.cos(theta), s = Math.sin(theta), hl = length / 2, hw = width / 2;
        double[][] local = {{hl, hw}, {-hl, hw}, {-hl, -hw}, {hl, -hw}};
        double[][] out = new double[4][2];
        for (int i = 0; i < 4; i++) {
            out[i][0] = x + local[i][0] * c - local[i][1] * s;
            out[i][1] = y + local[i][0] * s + local[i][1] * c;
        }
        return out;
    }

    /** Separating-axis test for two convex quads. */
    static boolean intersects(double[][] a, double[][] b) {
        for (double[][] poly : new double[][][] {a, b}) {
            for (int i = 0; i < 4; i++) {
                double[] p = poly[i], q = poly[(i + 1) % 4];
                double nx = q[1] - p[1], ny = p[0] - q[0];
                double minA = Double.MAX_VALUE, maxA = -Double.MAX_VALUE, minB = Double.MAX_VALUE, maxB = -Double.MAX_VALUE;
                for (double[] v : a) { double d = v[0] * nx + v[1] * ny; minA = Math.min(minA, d); maxA = Math.max(maxA, d); }
                for (double[] v : b) { double d = v[0] * nx + v[1] * ny; minB = Math.min(minB, d); maxB = Math.max(maxB, d); }
                if (maxA < minB || maxB < minA) return false;
            }
        }
        return true;
    }

    /** Distance between two non-intersecting convex quads. */
    static double distance(double[][] a, double[][] b) {
        double d = Double.MAX_VALUE;
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                d = Math.min(d, pointSegment(a[i], b[j], b[(j + 1) % 4]));
                d = Math.min(d, pointSegment(b[i], a[j], a[(j + 1) % 4]));
            }
        }
        return d;
    }

    static double pointSegment(double[] p, double[] a, double[] b) {
        double dx = b[0] - a[0], dy = b[1] - a[1];
        double t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / Math.max(1e-12, dx * dx + dy * dy);
        t = Math.max(0, Math.min(1, t));
        return Math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy);
    }

    /**
     * Distance along a ray (origin, unit direction) to where it enters the quad, or +inf.
     * Used for occlusion by the depth camera sim.
     */
    static double rayHit(double ox, double oy, double dx, double dy, double[][] quad) {
        double best = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 4; i++) {
            double[] p = quad[i], q = quad[(i + 1) % 4];
            double ex = q[0] - p[0], ey = q[1] - p[1];
            double den = dx * ey - dy * ex;
            if (Math.abs(den) < 1e-12) continue;
            double t = ((p[0] - ox) * ey - (p[1] - oy) * ex) / den;
            double u = ((p[0] - ox) * dy - (p[1] - oy) * dx) / den;
            if (t > 1e-6 && u >= 0 && u <= 1) best = Math.min(best, t);
        }
        return best;
    }
}
