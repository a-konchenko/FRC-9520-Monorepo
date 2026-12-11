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

    // ── Coprocessor cameras (sim only; the real mounts live in Vision-ui) ─────
    // {x fwd, y left, z up (m), yaw, pitch (deg, + = up)}, horizontal / vertical FOV (deg), max tag range (m).
    // TO MEASURE: copy these from the "Robot → camera" transforms in Vision-ui.
    /**
     * Mini PC AprilTag cameras: name → mount. Published as /MiniPCVision/<name>/botpose.
     * Four 100° (horizontal) cameras, one on each corner of the frame, facing out along the
     * diagonals, so together they see all the way around. Height, tilt and vertical FOV TO MEASURE.
     */
    public static final String[] kMiniPcCameraNames = { "front-left", "front-right", "back-left", "back-right" };
    public static final double[][] kMiniPcCameraMounts = {
        { 0.30,  0.30, 0.45,   45, 15, 100, 75, 6.0 },
        { 0.30, -0.30, 0.45,  -45, 15, 100, 75, 6.0 },
        {-0.30,  0.30, 0.45,  135, 15, 100, 75, 6.0 },
        {-0.30, -0.30, 0.45, -135, 15, 100, 75, 6.0 },
    };
    /** Jetson AprilTag camera (optional extra). Published as /JetsonVision/<name>/botpose. */
    public static final String[] kJetsonCameraNames = { "tags" };
    public static final double[][] kJetsonCameraMounts = {
        { 0.0, 0.28, 0.45,  90, 20, 70, 50, 6.0 },
    };
    /** Jetson depth camera (ZED X Mini / Orbbec): the only one, front center, looking slightly down. */
    public static final double[] kDepthCameraMount = { 0.33, 0.0, 0.40, 0, -10, 90, 60, 6.0 };
    /** Depth camera: pieces are reported from minRange to pieceRange (m). */
    public static final double kDepthMinRangeM = 0.4;
    public static final double kDepthPieceRangeM = 4.0;
    /** Most pieces YOLO reports per frame (Jetson setting depth.gamePieces.maxDetections). */
    public static final int kDepthMaxDetections = 50;

    // ── Game pieces / other robots in the sim world ─────────────────────────
    /** 2026 FUEL: 5.91 in foam ball. */
    public static final double kPieceDiameterM = Inches.of(5.91).in(Meters);
    // 2026 Game Manual 5.10.1 / 6.3.4: 504 FUEL per match; 24 in each DEPOT,
    // 24 in each OUTPOST CHUTE, up to 8 preloaded per robot, the rest in the NEUTRAL ZONE.
    public static final int kFuelTotal = 504;
    public static final int kFuelPerDepot = 24;
    public static final int kFuelPerChute = 24;
    /** Other robots (obstacles): bumper box size. */
    public static final double kObstacleRobotSizeM = 0.9;
    /** Pickup stand-in (no real intake is simulated): pieces touching this strip in front of the bumper are collected (m). */
    public static final double kIntakeDepthM = 0.10;
    public static final double kIntakeWidthM = Inches.of(22.0).in(Meters);
}
