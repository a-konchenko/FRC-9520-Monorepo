package frc.robot.autonomy;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Memory of game pieces seen by the depth camera, in field coordinates, and the choice
 * of where to go next.
 *
 * <p>The camera only sees what is in front of it, so pieces are remembered for
 * {@link #memorySeconds}. A remembered piece that should be in view but isn't seen is
 * dropped after a few frames (someone took it), and pieces the robot drives over are
 * dropped (we took it).
 *
 * <p>Target choice ("steer toward the area with the most game pieces"): each piece gets
 * a density score, the sum of a Gaussian kernel over all pieces (itself = 1), so a piece
 * in a cluster of five scores about five. The target is the piece with the best density
 * minus a cost per meter of distance, so a big cluster a little farther away beats a
 * single piece nearby, but not one across the field.
 */
public final class GamePieceMap {
    /** A remembered piece. {@code misses} counts frames it should have been seen and wasn't. */
    public static final class Piece {
        Translation2d position;
        double lastSeen;
        int hits;
        int misses;

        Piece(Translation2d p, double t) { position = p; lastSeen = t; hits = 1; }

        public Translation2d position() { return position; }
        public double lastSeen() { return lastSeen; }
        public int hits() { return hits; }
    }

    /** Where to go: the chosen piece, its cluster's center and the cluster's density score. */
    public record Target(Translation2d piece, Translation2d clusterCenter, double density) {}

    /** Observations closer than this to a remembered piece update it (m). */
    public double mergeDistance = 0.3;
    /** Forget pieces not seen for this long (s). */
    public double memorySeconds = 8.0;
    /** Cluster size for the density score (m). */
    public double clusterSigma = 0.8;
    /** Density points a target loses per meter of distance from the robot. */
    public double distanceCost = 0.35;
    /** Drop a piece after this many frames in which it should have been seen but wasn't. */
    public int maxMisses = 4;
    /** Game piece radius (m): a piece behind a nearer one the camera sees may be hidden by it. */
    public double pieceRadius = 0.075;
    /** Bonus for the previous target, so the choice doesn't hop between pieces of a cluster. */
    public double stickiness = 0.6;

    private Translation2d m_lastTarget = null;

    private final List<Piece> pieces = new ArrayList<>();

    /** Add one camera frame's pieces (field coordinates) taken at time {@code now}. */
    public void addObservations(List<Translation2d> seen, double now) {
        for (Translation2d p : seen) {
            Piece best = null;
            double bestD = mergeDistance;
            for (Piece q : pieces) {
                double d = q.position.getDistance(p);
                if (d < bestD) { bestD = d; best = q; }
            }
            if (best == null) {
                pieces.add(new Piece(p, now));
            } else { // running average smooths camera noise
                double w = 1.0 / Math.min(best.hits + 1, 5);
                best.position = best.position.times(1 - w).plus(p.times(w));
                best.lastSeen = now;
                best.hits++;
                best.misses = 0;
            }
        }
    }

    /**
     * Count a miss for remembered pieces that are inside the camera's view but were not
     * in this frame, and drop the ones missed too often.
     *
     * @param camera camera pose on the field (heading = where it looks)
     * @param halfFovRad half the horizontal field of view
     * @param minRange closer than this the camera can't see the floor (m)
     * @param maxRange farther than this pieces are not reliably detected (m)
     */
    public void markMissing(Pose2d camera, double halfFovRad, double minRange, double maxRange,
                            List<Translation2d> seen) {
        markMissing(camera, halfFovRad, minRange, maxRange, seen, List.of());
    }

    /**
     * Like {@link #markMissing(Pose2d, double, double, double, List)}, but a piece the camera
     * couldn't have seen doesn't count as missing: one behind an obstacle box (another robot)
     * or right behind a nearer piece it did see (in a pile, the front row hides the next).
     */
    public void markMissing(Pose2d camera, double halfFovRad, double minRange, double maxRange,
                            List<Translation2d> seen, List<CollisionPredictor.Box> blockers) {
        Translation2d c = camera.getTranslation();
        pieces.removeIf(q -> {
            Translation2d rel = q.position.minus(c).rotateBy(camera.getRotation().unaryMinus());
            double d = rel.getNorm();
            boolean inView = d > minRange && d < maxRange && Math.abs(Math.atan2(rel.getY(), rel.getX())) < halfFovRad;
            if (!inView) return false;
            boolean matched = seen.stream().anyMatch(p -> p.getDistance(q.position) < mergeDistance);
            if (matched) return false;
            if (hiddenBehindPiece(c, q.position, d, seen)) return false;
            for (CollisionPredictor.Box b : blockers) if (crosses(c, q.position, b)) return false;
            return ++q.misses >= maxMisses;
        });
    }

    private boolean hiddenBehindPiece(Translation2d cam, Translation2d p, double d, List<Translation2d> seen) {
        double bearing = p.minus(cam).getAngle().orElse(Rotation2d.ZERO).getRadians();
        for (Translation2d s : seen) {
            double ds = s.getDistance(cam);
            if (ds >= d - pieceRadius) continue;
            double width = Math.asin(Math.min(1, pieceRadius / ds)) + Math.asin(Math.min(1, pieceRadius / d));
            double diff = Math.IEEEremainder(s.minus(cam).getAngle().orElse(Rotation2d.ZERO).getRadians() - bearing, 2 * Math.PI);
            if (Math.abs(diff) < width) return true;
        }
        return false;
    }

    /** True if the sightline a → b passes through the box before it gets near b. */
    static boolean crosses(Translation2d a, Translation2d b, CollisionPredictor.Box box) {
        double cos = Math.cos(box.angle()), sin = Math.sin(box.angle());
        double ax = a.getX() - box.centerX(), ay = a.getY() - box.centerY();
        double bx = b.getX() - box.centerX(), by = b.getY() - box.centerY();
        // Into the box frame
        double px = ax * cos + ay * sin, py = -ax * sin + ay * cos;
        double qx = bx * cos + by * sin, qy = -bx * sin + by * cos;
        double dx = qx - px, dy = qy - py, t0 = 0, t1 = 1;
        double[][] slabs = { { px, dx, box.halfX() }, { py, dy, box.halfY() } };
        for (double[] s : slabs) {
            if (Math.abs(s[1]) < 1e-12) {
                if (Math.abs(s[0]) > s[2]) return false;
                continue;
            }
            double ta = (-s[2] - s[0]) / s[1], tb = (s[2] - s[0]) / s[1];
            t0 = Math.max(t0, Math.min(ta, tb));
            t1 = Math.min(t1, Math.max(ta, tb));
            if (t0 > t1) return false;
        }
        // Entering the box well before the piece (a piece lying against the box is still visible)
        double len = Math.hypot(dx, dy);
        return t0 * len < len - 0.05;
    }

    /** Forget pieces within {@code radius} of a point (the robot drove over / intook them). */
    public void removeNear(Translation2d point, double radius) {
        pieces.removeIf(q -> q.position.getDistance(point) < radius);
    }

    /** Forget pieces not seen for {@link #memorySeconds}. */
    public void prune(double now) {
        pieces.removeIf(q -> now - q.lastSeen > memorySeconds);
    }

    public void clear() {
        pieces.clear();
        m_lastTarget = null;
    }

    public List<Piece> pieces() { return Collections.unmodifiableList(pieces); }

    /** Density score of a point: sum of a Gaussian kernel over all remembered pieces. */
    public double density(Translation2d at) {
        double s = 0, k = 1.0 / (2 * clusterSigma * clusterSigma);
        for (Piece q : pieces) {
            double d2 = Math.pow(q.position.getX() - at.getX(), 2) + Math.pow(q.position.getY() - at.getY(), 2);
            s += Math.exp(-d2 * k);
        }
        return s;
    }

    /** Best piece to go for from {@code robot}, or empty if nothing is remembered. */
    public Optional<Target> bestTarget(Translation2d robot) {
        Piece best = null;
        double bestUtility = Double.NEGATIVE_INFINITY, bestDensity = 0;
        for (Piece q : pieces) {
            double dens = density(q.position);
            double utility = dens - distanceCost * q.position.getDistance(robot);
            if (m_lastTarget != null && q.position.getDistance(m_lastTarget) < mergeDistance) utility += stickiness;
            if (utility > bestUtility) { bestUtility = utility; best = q; bestDensity = dens; }
        }
        if (best == null) {
            m_lastTarget = null;
            return Optional.empty();
        }
        m_lastTarget = best.position;
        // Cluster center: kernel-weighted mean around the chosen piece (for display / pathfinding).
        double sx = 0, sy = 0, sw = 0, k = 1.0 / (2 * clusterSigma * clusterSigma);
        for (Piece q : pieces) {
            double w = Math.exp(-Math.pow(q.position.getDistance(best.position), 2) * k);
            sx += w * q.position.getX(); sy += w * q.position.getY(); sw += w;
        }
        return Optional.of(new Target(best.position, new Translation2d(sx / sw, sy / sw), bestDensity));
    }
}
