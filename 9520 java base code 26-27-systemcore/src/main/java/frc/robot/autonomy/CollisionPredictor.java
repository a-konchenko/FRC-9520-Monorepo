package frc.robot.autonomy;

import java.util.ArrayList;
import java.util.List;

/**
 * Predicts collisions with obstacles and picks a safer velocity (field frame).
 *
 * <p>Obstacles are oriented boxes in field coordinates (the Jetson depth camera reports
 * robot-relative boxes; keeping their orientation avoids growing them when the robot is
 * turned). The robot is treated as a circle of {@link Config#robotRadius} (half its
 * bumper diagonal), so each box is inflated by that radius plus a safety margin and the
 * robot center becomes a point. For a velocity, the time until that point enters an
 * inflated box is the time-to-collision (TTC).
 *
 * <p>Collision probability per obstacle (0..1):
 * <ul>
 *   <li>1 when the TTC is under {@link Config#criticalTime}, falling linearly to 0 at
 *       {@link Config#horizon};
 *   <li>half that for "near misses": paths that only clip the box inflated by an extra
 *       {@link Config#uncertainty} (the obstacle's measured position is noisy).
 * </ul>
 *
 * <p>Avoidance ({@link #avoid}): if the requested velocity is risky, try headings to
 * either side (up to 90 degrees) at a few speeds, and pick the one that best trades off
 * risk against progress in the requested direction. Sliding sideways along an obstacle
 * beats stopping; stopping happens only when every direction is likely to hit. It sticks
 * to the side it chose last time so it doesn't flip back and forth in front of an obstacle.
 *
 * <p>No WPILib dependencies, so it can be unit tested and reused anywhere.
 */
public final class CollisionPredictor {
    /**
     * An obstacle: a box in field coordinates (m) with center, half sizes along its own
     * x / y axes, its rotation (rad, counter-clockwise from the field x axis) and its
     * velocity (m/s, field; 0 for things that don't move).
     */
    public record Box(double centerX, double centerY, double halfX, double halfY, double angle,
                      double vx, double vy) {
        /** A box that isn't moving. */
        public Box(double centerX, double centerY, double halfX, double halfY, double angle) {
            this(centerX, centerY, halfX, halfY, angle, 0, 0);
        }

        /** An axis-aligned box from its corners. */
        public static Box aabb(double minX, double minY, double maxX, double maxY) {
            return new Box((minX + maxX) / 2, (minY + maxY) / 2, (maxX - minX) / 2, (maxY - minY) / 2, 0);
        }

        public Box inflate(double r) { return new Box(centerX, centerY, halfX + r, halfY + r, angle, vx, vy); }

        public Box withVelocity(double newVx, double newVy) {
            return new Box(centerX, centerY, halfX, halfY, angle, newVx, newVy);
        }

        /** Field-axis-aligned bounds {minX, minY, maxX, maxY} (e.g. for PathPlanner). */
        public double[] bounds() {
            double c = Math.abs(Math.cos(angle)), s = Math.abs(Math.sin(angle));
            double ex = c * halfX + s * halfY, ey = s * halfX + c * halfY;
            return new double[] {centerX - ex, centerY - ey, centerX + ex, centerY + ey};
        }
    }

    /** Collision estimate for one obstacle, for the requested velocity. */
    public record Risk(Box box, double timeToCollision, double probability) {}

    /** What {@link #avoid} decided. Velocities are field-relative (m/s). */
    public record Result(double vx, double vy, double requestedRisk, double chosenRisk,
                         double deflectionRad, double speedScale, int side, boolean modified, List<Risk> risks) {}

    public static final class Config {
        /** Half the robot's bumper diagonal (m). */
        public double robotRadius = Math.hypot(0.9, 0.9) / 2;
        /** Extra clearance kept from every obstacle (m). */
        public double margin = 0.10;
        /** Obstacle position uncertainty used for near misses (m). */
        public double uncertainty = 0.25;
        /** Probability 1 below this time-to-collision (s). */
        public double criticalTime = 0.6;
        /** Probability 0 beyond this time-to-collision (s). */
        public double horizon = 2.0;
        /** Below this risk the requested velocity is used unchanged. */
        public double riskThreshold = 0.05;
        /** How much risk costs compared with losing progress. */
        public double riskWeight = 2.0;
        /** Cost per radian of turning away from the requested direction. */
        public double deviationWeight = 0.05;
        /** Cost of stopping: higher than any safe detour, lower than a likely collision. */
        public double stopCost = 0.4;
        /** Cost of switching to the other side of an obstacle. */
        public double sideSwitchCost = 0.25;
        /** Candidate heading offsets (deg) and speed fractions tried when avoiding. */
        public double[] offsetsDeg = {0, 15, -15, 30, -30, 45, -45, 60, -60, 75, -75, 90, -90};
        public double[] speedFractions = {1.0, 0.66, 0.33};
        /** Standing still and something is coming (or too close): get out of the way at this speed (m/s). */
        public double evadeSpeed = 1.5;
    }

    private final Config cfg;

    public CollisionPredictor(Config cfg) { this.cfg = cfg; }

    public Config config() { return cfg; }

    /**
     * Time (s) until a point at (x, y) moving with (vx, vy) enters the box (which moves with
     * its own velocity); 0 if it is already inside and moving deeper; +inf if it never does
     * (or is leaving).
     */
    public static double timeToEnter(double x, double y, double vx, double vy, Box b) {
        // Work in the box's frame: centered, axis-aligned, not moving.
        double c = Math.cos(b.angle()), s = Math.sin(b.angle());
        double dx = x - b.centerX(), dy = y - b.centerY();
        double rvx = vx - b.vx(), rvy = vy - b.vy();
        double px = c * dx + s * dy, py = -s * dx + c * dy;
        double ux = c * rvx + s * rvy, uy = -s * rvx + c * rvy;
        if (Math.abs(px) <= b.halfX() && Math.abs(py) <= b.halfY()) {
            // Leaving (moving away from the box center) is fine; anything else is a collision now.
            return (ux * px + uy * py) > 0 ? Double.POSITIVE_INFINITY : 0.0;
        }
        double tMin = 0, tMax = Double.POSITIVE_INFINITY;
        double[][] axes = {{px, ux, -b.halfX(), b.halfX()}, {py, uy, -b.halfY(), b.halfY()}};
        for (double[] a : axes) {
            double p = a[0], v = a[1], lo = a[2], hi = a[3];
            if (Math.abs(v) < 1e-9) {
                if (p < lo || p > hi) return Double.POSITIVE_INFINITY;
            } else {
                double t1 = (lo - p) / v, t2 = (hi - p) / v;
                tMin = Math.max(tMin, Math.min(t1, t2));
                tMax = Math.min(tMax, Math.max(t1, t2));
                if (tMin > tMax) return Double.POSITIVE_INFINITY;
            }
        }
        return tMin;
    }

    /** Probability (0..1) for a time-to-collision. */
    public double probability(double ttc) {
        if (ttc <= cfg.criticalTime) return 1.0;
        if (ttc >= cfg.horizon) return 0.0;
        return (cfg.horizon - ttc) / (cfg.horizon - cfg.criticalTime);
    }

    /** Collision estimate for one obstacle. */
    public Risk risk(double x, double y, double vx, double vy, Box b) {
        double r = cfg.robotRadius + cfg.margin;
        double ttc = timeToEnter(x, y, vx, vy, b.inflate(r));
        double p = probability(ttc);
        if (p < 1) {
            double ttcNear = timeToEnter(x, y, vx, vy, b.inflate(r + cfg.uncertainty));
            p = Math.max(p, 0.5 * probability(ttcNear));
        }
        return new Risk(b, ttc, p);
    }

    /** Highest collision probability over all obstacles. */
    public double maxRisk(double x, double y, double vx, double vy, List<Box> boxes) {
        double m = 0;
        for (Box b : boxes) m = Math.max(m, risk(x, y, vx, vy, b).probability());
        return m;
    }

    /**
     * Standing (almost) still and a moving obstacle is coming, or too close to something:
     * move in whichever direction is safest (any direction; staying put is one of the
     * options). The deflection reported is the escape direction's field angle.
     */
    private Result evade(double x, double y, double vx, double vy, List<Box> boxes, double requested,
                         List<Risk> risks) {
        double bestRisk = requested, bestVx = vx, bestVy = vy;
        for (int deg = 0; deg < 360; deg += 30) {
            double cvx = cfg.evadeSpeed * Math.cos(Math.toRadians(deg));
            double cvy = cfg.evadeSpeed * Math.sin(Math.toRadians(deg));
            double r = maxRisk(x, y, cvx, cvy, boxes);
            if (r < bestRisk - 0.05) { bestRisk = r; bestVx = cvx; bestVy = cvy; }
        }
        boolean moved = bestVx != vx || bestVy != vy;
        return new Result(bestVx, bestVy, requested, bestRisk, moved ? Math.atan2(bestVy, bestVx) : 0,
            1, 0, moved, risks);
    }

    /**
     * Choose a velocity close to the requested one with a low collision risk.
     *
     * @param x robot center, field (m)
     * @param y robot center, field (m)
     * @param vx requested field velocity (m/s)
     * @param vy requested field velocity (m/s)
     * @param boxes obstacles
     * @param lastSide side chosen last time (+1 left, -1 right, 0 none)
     */
    public Result avoid(double x, double y, double vx, double vy, List<Box> boxes, int lastSide) {
        List<Risk> risks = new ArrayList<>(boxes.size());
        double requested = 0;
        for (Box b : boxes) {
            Risk r = risk(x, y, vx, vy, b);
            risks.add(r);
            requested = Math.max(requested, r.probability());
        }
        double speed = Math.hypot(vx, vy);
        if (requested < cfg.riskThreshold) {
            return new Result(vx, vy, requested, requested, 0, 1, 0, false, risks);
        }
        if (speed < 0.05) return evade(x, y, vx, vy, boxes, requested, risks);

        double bestCost = Double.POSITIVE_INFINITY, bestVx = 0, bestVy = 0, bestRisk = 0, bestOff = 0, bestFrac = 0;
        for (double offDeg : cfg.offsetsDeg) {
            double off = Math.toRadians(offDeg);
            double c = Math.cos(off), s = Math.sin(off);
            double dirX = (vx * c - vy * s) / speed, dirY = (vx * s + vy * c) / speed;
            int side = (int) Math.signum(offDeg);
            for (double frac : cfg.speedFractions) {
                double cvx = dirX * speed * frac, cvy = dirY * speed * frac;
                double risk = maxRisk(x, y, cvx, cvy, boxes);
                double progress = (cvx * vx + cvy * vy) / (speed * speed); // 1 = as requested
                double cost = cfg.riskWeight * risk - progress + cfg.deviationWeight * Math.abs(off);
                if (lastSide != 0 && side != 0 && side != lastSide) cost += cfg.sideSwitchCost;
                if (cost < bestCost) {
                    bestCost = cost; bestVx = cvx; bestVy = cvy; bestRisk = risk; bestOff = off; bestFrac = frac;
                }
            }
        }
        // Every way forward (or around) is too risky: back off in whichever direction is safest
        // (e.g. already too close to something), else stop.
        if (bestCost > cfg.stopCost) {
            Result away = evade(x, y, 0, 0, boxes, maxRisk(x, y, 0, 0, boxes), risks);
            if (away.modified()) {
                return new Result(away.vx(), away.vy(), requested, away.chosenRisk(), away.deflectionRad(), 1,
                    lastSide, true, risks);
            }
            return new Result(0, 0, requested, maxRisk(x, y, 0, 0, boxes), 0, 0, lastSide, true, risks);
        }
        return new Result(bestVx, bestVy, requested, bestRisk, bestOff, bestFrac,
            bestOff == 0 ? lastSide : (int) Math.signum(bestOff), bestOff != 0 || bestFrac < 1, risks);
    }
}
