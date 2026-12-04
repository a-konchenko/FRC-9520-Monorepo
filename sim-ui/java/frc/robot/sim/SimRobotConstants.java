package frc.robot.sim;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

/**
 * Physical robot numbers the simulator needs that are NOT in the robot code.
 *
 * Every value marked TO MEASURE is a placeholder guess. Measure the real
 * robot and replace it here.
 *
 * Rules referenced (2026 Game Manual, section 8):
 *   R104 ROBOT PERIMETER <= 110.0 in, height <= 30 in
 *   R402 BUMPER foam >= 2.25 in, R403 BUMPERS <= 4.0 in from the perimeter
 */
public final class SimRobotConstants {
    private SimRobotConstants() {}

    // ── Frame & bumpers ─────────────────────────────────────────────────────
    // Wheelbase is known: TunerConstants module positions = ±10 in (X), ±10 in (Y).
    /** Frame length front-to-back, without bumpers. TO MEASURE */
    public static final double kFrameLengthM   = Inches.of(26.0).in(Meters);
    /** Frame width side-to-side, without bumpers. TO MEASURE */
    public static final double kFrameWidthM    = Inches.of(26.0).in(Meters);
    /** Bumper thickness (foam + backing + fabric). TO MEASURE */
    public static final double kBumperThicknessM = Inches.of(3.25).in(Meters);

    public static final double kLengthWithBumpersM = kFrameLengthM + 2 * kBumperThicknessM;
    public static final double kWidthWithBumpersM  = kFrameWidthM  + 2 * kBumperThicknessM;

    // ── Default start pose on the 2026 field (blue alliance zone, facing red) ──
    public static final double[] kDefaultStartPose = { 3.40, 5.50, 0.0 };
}
