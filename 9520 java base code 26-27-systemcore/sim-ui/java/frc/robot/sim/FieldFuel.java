package frc.robot.sim;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;

/**
 * ★ NEW (sim only) — the FUEL (and any other game pieces) lying on the field,
 * as 2D physics seen from above. Brought back from the old FUEL sim, without
 * the shooter, the intake and HUB scoring.
 *
 * Each ball is a 5.91 in disc:
 *   - it rolls and slows down on the carpet;
 *   - it bumps into other balls, the guardrails, the HUBs, TOWERs and OUTPOSTs;
 *   - it is pushed by the bumpers of our robot and of the other robots.
 * BUMPs and TRENCHes don't stop FUEL (it rolls over or under them). Robots are
 * moved by their TRUE pose and are not slowed down by the balls.
 *
 * The one stand-in for an intake: the first body passed to step() may take the
 * balls touching the strip in front of its bumper (SimWorldObjects' "pickup"
 * toggle, which counts them as collected). With pickups = 0 the bumper just pushes.
 *
 * Also holds the FUEL in each OUTPOST CHUTE; it rolls out onto the field when
 * the human player releases it.
 *
 * Pure Java (no NetworkTables / HAL), so it is unit-tested directly.
 */
public class FieldFuel {
    public static final double R = SimRobotConstants.kPieceDiameterM / 2;

    // ── Physics (foam ball on carpet — educated guesses) ────────────────────
    /** Bounce: 0 = dead stop, 1 = perfectly elastic. High-density foam is soft. */
    static final double kRestitution = 0.3;
    /** Rolling resistance on carpet, m/s². A ball pushed at 2 m/s rolls ~1.7 m. */
    static final double kRollingDecel = 1.2;
    static final double kSubstepS = 0.005;
    /** One CHUTE ball every this many seconds once released. */
    static final double kChuteIntervalS = 0.15;
    /** A robot "move" longer than this in one step is a teleport, not driving. */
    static final double kTeleportM = 0.5;

    private static final int MAX = 1024;
    private static final double CELL = 2 * R;

    final double[] x = new double[MAX], y = new double[MAX], vx = new double[MAX], vy = new double[MAX];
    int n = 0;

    private final double length, width;
    private final List<double[]> solids;
    private final double[] outpostBlue, outpostRed, depotBlue, depotRed;
    private final int gx, gy;
    private final int[] head, next;

    private final int[] chute = new int[2];          // 0 = blue, 1 = red
    private final boolean[] chuteOpen = new boolean[2];
    private final double[] chuteNext = new double[2];
    private double time = 0;
    private Random rng = new Random(9520);

    /**
     * A robot during one step: true pose at the start and end, bumper size, intake strip
     * (depth 0 = none).
     */
    public record RobotBody(double x0, double y0, double th0, double x1, double y1, double th1,
                            double lengthM, double widthM, double intakeDepthM, double intakeWidthM) {}

    public FieldFuel(FieldModel field) {
        this(field.length, field.width, field.fuelSolids, field.box("blue-outpost"), field.box("red-outpost"),
            field.box("blue-depot"), field.box("red-depot"));
    }

    /** Boxes are {minX, minY, maxX, maxY}; outposts / depots may be null (no CHUTE / DEPOT FUEL). */
    FieldFuel(double length, double width, List<double[]> solids, double[] outpostBlue, double[] outpostRed,
              double[] depotBlue, double[] depotRed) {
        this.length = length;
        this.width = width;
        this.solids = solids;
        this.outpostBlue = outpostBlue;
        this.outpostRed = outpostRed;
        this.depotBlue = depotBlue;
        this.depotRed = depotRed;
        gx = (int) Math.ceil(length / CELL) + 1;
        gy = (int) Math.ceil(width / CELL) + 1;
        head = new int[gx * gy];
        next = new int[MAX];
    }

    // ── Staging (start of a match) ───────────────────────────────────────────

    /**
     * Put FUEL where the field crew stages it (GM 6.3.4):
     *   - `neutral` in the NEUTRAL ZONE box (206 in × 72 in, centered on the CENTER LINE,
     *     split by a 2 in divider);
     *   - `perDepot` in each DEPOT;
     *   - `perChute` in each CHUTE.
     * Everything already on the floor is removed first.
     */
    public void restage(long seed, int neutral, int perDepot, int perChute) {
        rng = new Random(seed);
        n = 0;
        chute[0] = outpostBlue != null ? perChute : 0;
        chute[1] = outpostRed != null ? perChute : 0;
        chuteOpen[0] = chuteOpen[1] = false;
        if (neutral > 0) {
            // If the balls don't fit in one flat layer, the box grows a row at a time
            // (the real crew piles them).
            double halfDepth = 72.0 * 0.0254 / 2, halfWidth = 206.0 * 0.0254 / 2, gap = 2.0 * 0.0254;
            List<double[]> spots;
            do {
                spots = new ArrayList<>();
                hexFill(length / 2 + gap / 2, width / 2 - halfWidth, length / 2 + halfDepth, width / 2 + halfWidth, spots);
                hexFill(length / 2 - halfDepth, width / 2 - halfWidth, length / 2 - gap / 2, width / 2 + halfWidth, spots);
                halfDepth += 2 * R * 0.866;
            } while (spots.size() < neutral);
            place(spots, neutral);
        }
        for (double[] d : new double[][] { depotBlue, depotRed }) {
            if (d == null || perDepot <= 0) continue;
            List<double[]> ds = new ArrayList<>();
            hexFill(d[0], d[1], d[2], d[3], ds);
            place(ds, Math.min(perDepot, ds.size()));
        }
    }

    /** Hex-packed ball centers inside a box (1 mm between neighbours). */
    private void hexFill(double x0, double y0, double x1, double y1, List<double[]> out) {
        double s = 2 * R + 0.001, row = s * Math.sqrt(3) / 2;
        int k = 0;
        for (double cx = x0 + R; cx <= x1 - R + 1e-9; cx += row, k++) {
            for (double cy = y0 + R + (k % 2) * s / 2; cy <= y1 - R + 1e-9; cy += s) out.add(new double[] { cx, cy });
        }
    }

    /** Use `count` of the spots, picked at random (so it isn't a perfect grid). */
    private void place(List<double[]> spots, int count) {
        Collections.shuffle(spots, rng);
        for (int i = 0; i < count && i < spots.size(); i++) add(spots.get(i)[0], spots.get(i)[1], 0, 0);
    }

    // ── Balls entering / leaving the floor ───────────────────────────────────

    /** A ball lands on the field (placed by hand, a CHUTE ball). */
    public void add(double px, double py, double pvx, double pvy) {
        if (n >= MAX) return;
        x[n] = Math.max(R, Math.min(length - R, px));
        y[n] = Math.max(R, Math.min(width - R, py));
        vx[n] = pvx;
        vy[n] = pvy;
        n++;
    }

    /** Everything off the floor and out of the CHUTEs. */
    public void clear() {
        n = 0;
        chute[0] = chute[1] = 0;
        chuteOpen[0] = chuteOpen[1] = false;
    }

    /** The human player opens the CHUTE door: its FUEL rolls out onto the field, one ball at a time. */
    public void releaseChute(boolean red) {
        int a = red ? 1 : 0;
        if (chute[a] > 0 && !chuteOpen[a]) { chuteOpen[a] = true; chuteNext[a] = time; }
    }

    private void remove(int i) {
        n--;
        x[i] = x[n]; y[i] = y[n]; vx[i] = vx[n]; vy[i] = vy[n];
    }

    // ── Physics ──────────────────────────────────────────────────────────────

    /**
     * Advance by dt. With {@code physics} false the balls stay put and robots drive
     * through them (only the CHUTEs and the pickup still work). Bodies may be empty.
     * Only bodies.get(0) can pick balls up; returns how many it took (at most maxPickups).
     */
    public int step(double dt, List<RobotBody> bodies, int maxPickups, boolean physics) {
        if (dt <= 0) return 0;
        time += dt;
        releaseChutes();

        int k = bodies.size();
        double[] rvx = new double[k], rvy = new double[k], w = new double[k];
        boolean[] teleport = new boolean[k];
        for (int b = 0; b < k; b++) {
            RobotBody rb = bodies.get(b);
            // Velocity over this step (zero across a teleport: it didn't really drive there)
            teleport[b] = Math.hypot(rb.x1() - rb.x0(), rb.y1() - rb.y0()) > kTeleportM;
            if (!teleport[b]) {
                rvx[b] = (rb.x1() - rb.x0()) / dt;
                rvy[b] = (rb.y1() - rb.y0()) / dt;
                w[b] = Math.IEEEremainder(rb.th1() - rb.th0(), 2 * Math.PI) / dt;
            }
        }
        if (!physics) {
            return k > 0 ? collideRobot(bodies.get(0), 1.0, 0, 0, 0, maxPickups, false) : 0;
        }
        int steps = Math.max(1, (int) Math.ceil(dt / kSubstepS));
        double h = dt / steps;
        int picked = 0;
        for (int s = 1; s <= steps; s++) {
            integrate(h);
            for (int it = 0; it < 2; it++) collideBalls();
            for (int b = 0; b < k; b++) {
                double f = teleport[b] ? 1.0 : (double) s / steps;
                int take = b == 0 ? maxPickups - picked : 0;
                picked += collideRobot(bodies.get(b), f, rvx[b], rvy[b], w[b], take, true);
            }
            for (int i = 0; i < n; i++) collideStatic(i);
        }
        return picked;
    }

    private void releaseChutes() {
        for (int a = 0; a < 2; a++) {
            double[] o = a == 1 ? outpostRed : outpostBlue;
            while (o != null && chuteOpen[a] && chute[a] > 0 && chuteNext[a] <= time) {
                // GM 5.9.2: FUEL leaves the OUTPOST through a 31.8 in wide opening, rolling into the field
                double cy = (o[1] + o[3]) / 2, ex = a == 1 ? o[0] - R - 0.02 : o[2] + R + 0.02;
                double out = 1.5 + rng.nextDouble() * 0.6;
                add(ex, cy + (rng.nextDouble() - 0.5) * 0.6, a == 1 ? -out : out, (rng.nextDouble() - 0.5) * 0.6);
                chute[a]--;
                chuteNext[a] += kChuteIntervalS;
            }
            if (chute[a] == 0) chuteOpen[a] = false;
        }
    }

    private void integrate(double h) {
        for (int i = 0; i < n; i++) {
            double v = Math.hypot(vx[i], vy[i]);
            if (v < 1e-4) { vx[i] = vy[i] = 0; continue; }
            double k = Math.max(0, v - kRollingDecel * h) / v;
            vx[i] *= k;
            vy[i] *= k;
            x[i] += vx[i] * h;
            y[i] += vy[i] * h;
        }
    }

    /** Ball–ball contacts, found with a uniform grid (each ball only checks its 3×3 neighbour cells). */
    private void collideBalls() {
        Arrays.fill(head, -1);
        for (int i = 0; i < n; i++) {
            int c = cell(x[i], y[i]);
            next[i] = head[c];
            head[c] = i;
        }
        double d2min = 4 * R * R;
        for (int i = 0; i < n; i++) {
            int cx = cellX(x[i]), cy = cellY(y[i]);
            for (int ox = -1; ox <= 1; ox++) for (int oy = -1; oy <= 1; oy++) {
                int qx = cx + ox, qy = cy + oy;
                if (qx < 0 || qy < 0 || qx >= gx || qy >= gy) continue;
                for (int j = head[qx * gy + qy]; j >= 0; j = next[j]) {
                    if (j <= i) continue;
                    double dx = x[j] - x[i], dy = y[j] - y[i], d2 = dx * dx + dy * dy;
                    if (d2 >= d2min) continue;
                    double d = Math.sqrt(d2), nx, ny;
                    if (d < 1e-9) { nx = 1; ny = 0; d = 0; } else { nx = dx / d; ny = dy / d; }
                    double push = (2 * R - d) / 2;
                    x[i] -= nx * push; y[i] -= ny * push;
                    x[j] += nx * push; y[j] += ny * push;
                    double rel = (vx[j] - vx[i]) * nx + (vy[j] - vy[i]) * ny;
                    if (rel < 0) {
                        double imp = -(1 + kRestitution) * rel / 2; // equal masses
                        vx[i] -= imp * nx; vy[i] -= imp * ny;
                        vx[j] += imp * nx; vy[j] += imp * ny;
                    }
                }
            }
        }
    }

    private int cellX(double px) { return Math.max(0, Math.min(gx - 1, (int) (px / CELL))); }
    private int cellY(double py) { return Math.max(0, Math.min(gy - 1, (int) (py / CELL))); }
    private int cell(double px, double py) { return cellX(px) * gy + cellY(py); }

    /** Guardrails / alliance walls and the solid field elements. */
    private void collideStatic(int i) {
        if (x[i] < R)          { x[i] = R;          if (vx[i] < 0) vx[i] = -vx[i] * kRestitution; }
        if (x[i] > length - R) { x[i] = length - R; if (vx[i] > 0) vx[i] = -vx[i] * kRestitution; }
        if (y[i] < R)          { y[i] = R;          if (vy[i] < 0) vy[i] = -vy[i] * kRestitution; }
        if (y[i] > width - R)  { y[i] = width - R;  if (vy[i] > 0) vy[i] = -vy[i] * kRestitution; }
        for (double[] b : solids) {
            double qx = Math.max(b[0], Math.min(b[2], x[i])), qy = Math.max(b[1], Math.min(b[3], y[i]));
            double dx = x[i] - qx, dy = y[i] - qy, d2 = dx * dx + dy * dy;
            if (d2 >= R * R) continue;
            double nx, ny, pen;
            if (d2 > 1e-12) {               // center outside the box, edge inside the ball
                double d = Math.sqrt(d2);
                nx = dx / d; ny = dy / d; pen = R - d;
            } else {                        // center inside the box: leave by the nearest face
                double l = x[i] - b[0], r = b[2] - x[i], dn = y[i] - b[1], up = b[3] - y[i];
                double m = Math.min(Math.min(l, r), Math.min(dn, up));
                if (m == l) { nx = -1; ny = 0; } else if (m == r) { nx = 1; ny = 0; } else if (m == dn) { nx = 0; ny = -1; } else { nx = 0; ny = 1; }
                pen = m + R;
            }
            x[i] += nx * pen;
            y[i] += ny * pen;
            double vn = vx[i] * nx + vy[i] * ny;
            if (vn < 0) { vx[i] -= (1 + kRestitution) * vn * nx; vy[i] -= (1 + kRestitution) * vn * ny; }
        }
    }

    /**
     * The robot at fraction f of this step: its intake strip takes balls touching it (up to
     * `canTake`), and (with push) the bumpers push every other ball out.
     */
    private int collideRobot(RobotBody rb, double f, double rvx, double rvy, double w, int canTake, boolean push) {
        double dth = Math.IEEEremainder(rb.th1() - rb.th0(), 2 * Math.PI);
        double rx = rb.x0() + (rb.x1() - rb.x0()) * f, ry = rb.y0() + (rb.y1() - rb.y0()) * f, th = rb.th0() + dth * f;
        double c = Math.cos(th), s = Math.sin(th);
        double hl = rb.lengthM() / 2, hw = rb.widthM() / 2, iw = rb.intakeWidthM() / 2;
        double reach = Math.hypot(hl, hw) + rb.intakeDepthM() + R;
        int picked = 0;
        for (int i = 0; i < n; i++) {
            double dx = x[i] - rx, dy = y[i] - ry;
            if (Math.abs(dx) > reach || Math.abs(dy) > reach) continue;
            double lx = dx * c + dy * s, ly = -dx * s + dy * c;   // robot frame: +x forward, +y left
            // Intake: a ball touching the strip in front of the bumper
            if (picked < canTake && rb.intakeDepthM() > 0 && Math.abs(ly) <= iw
                    && lx >= hl - R && lx <= hl + rb.intakeDepthM() + R) {
                remove(i--);
                picked++;
                continue;
            }
            if (!push) continue;
            // Bumpers: push the ball out of the rectangle
            double qx = Math.max(-hl, Math.min(hl, lx)), qy = Math.max(-hw, Math.min(hw, ly));
            double ex = lx - qx, ey = ly - qy, d2 = ex * ex + ey * ey;
            if (d2 >= R * R) continue;
            double nlx, nly, pen;
            if (d2 > 1e-12) {
                double d = Math.sqrt(d2);
                nlx = ex / d; nly = ey / d; pen = R - d;
            } else {
                double front = hl - lx, back = lx + hl, left = hw - ly, right = ly + hw;
                double m = Math.min(Math.min(front, back), Math.min(left, right));
                if (m == front) { nlx = 1; nly = 0; } else if (m == back) { nlx = -1; nly = 0; } else if (m == left) { nlx = 0; nly = 1; } else { nlx = 0; nly = -1; }
                pen = m + R;
            }
            double nx = nlx * c - nly * s, ny = nlx * s + nly * c;    // back to the field frame
            x[i] += nx * pen;
            y[i] += ny * pen;
            // Bumper surface velocity at the contact: v + ω × r
            double px = rvx - w * (y[i] - ry), py = rvy + w * (x[i] - rx);
            double rel = (vx[i] - px) * nx + (vy[i] - py) * ny;
            if (rel < 0) { vx[i] -= (1 + kRestitution) * rel * nx; vy[i] -= (1 + kRestitution) * rel * ny; }
        }
        return picked;
    }

    // ── Read-only views ──────────────────────────────────────────────────────

    public int onField() { return n; }
    public int inChute(boolean red) { return chute[red ? 1 : 0]; }
    public double x(int i) { return x[i]; }
    public double y(int i) { return y[i]; }

    /** {x, y} of every ball on the floor, flat. */
    public double[] positions() {
        double[] out = new double[2 * n];
        for (int i = 0; i < n; i++) { out[2 * i] = x[i]; out[2 * i + 1] = y[i]; }
        return out;
    }
}
