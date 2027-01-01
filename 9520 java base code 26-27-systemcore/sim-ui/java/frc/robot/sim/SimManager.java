package frc.robot.sim;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import frc.robot.PathPlannerSupport;
import frc.robot.RobotContainer;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.SystemcoreVision;

/**
 * ★ NEW (sim only) — owns every simulator block and the link to the web UI.
 *
 * Created by Robot only when RobotBase.isSimulation(); update() runs from
 * Robot.simulationPeriodic() every 20 ms loop, after the robot code's own
 * periodic work. Nothing in this package runs on the real roboRIO.
 *
 * Covers the drivetrain (truth vs estimate, drift, pause/step, place/kidnap,
 * test drives, hand-coded and PathPlanner autos), the cameras (AprilTag cameras in
 * the Systemcore's USB ports, the Jetson's depth camera) and a world of game pieces
 * and other robots for the depth-camera autonomy, with the FUEL physics (FieldFuel).
 * Mechanisms and FUEL scoring (shooter, intake) need robot code this project doesn't have; the UI still shows them, marked
 * unavailable (see FEATURES and sim-ui/src/features.ts).
 */
public class SimManager {
    /**
     * What this robot code supports, published as /Sim/Features. The UI marks
     * everything else (cameras, mechanisms, fuel) unavailable.
     * Add a key here when the robot code and sim gain that part.
     */
    static final String[] FEATURES = { "drive", "drift", "clock", "fields", "handCoded", "pathplanner", "cameras", "depth", "fieldFuel" };

    private final CommandSwerveDrivetrain drivetrain;
    private final DriftModel  drift = new DriftModel();
    private final WorldModel  world;
    private final SimNT       nt = new SimNT();
    @SuppressWarnings("unused") // listens to /Sim/Control/clock on its own
    private final SimClock    clock = new SimClock();
    private final SimControl  control;
    private final PathLogging pathLogging = new PathLogging(nt);
    private final PlanPreview planPreview = new PlanPreview(nt);
    /** Game pieces and other robots on the field. */
    private final SimWorldObjects objects;
    /** AprilTag cameras in the Systemcore's USB ports (publish what the real ones do). */
    private final SystemcoreCameraSim tagCameras;
    private final SystemcoreVision vision;
    /** Jetson depth camera: game pieces + obstacles (publishes /JetsonVision/depth). */
    private final DepthCameraSim depthCamera;
    /** Fields the UI can pick (/Sim/Control/field): the 2026 game field and the B8 practice space. */
    private final Map<String, FieldModel> fields = new LinkedHashMap<>();
    private FieldModel field;

    /** Random seed from the UI (drift), so two runs can be compared. */
    private long    seed     = 9520;
    private boolean placed   = false;
    private int     heartbeat = 0;
    private Command testDrive = null;
    /** Command waiting for the robot to actually be enabled before scheduling. */
    private Command pendingSchedule = null;

    public SimManager(RobotContainer container) {
        this.drivetrain = container.drivetrain;
        for (String id : new String[] { FieldModel.REBUILT_2026, FieldModel.B8 }) fields.put(id, new FieldModel(id));
        this.field      = fields.get(FieldModel.REBUILT_2026);
        this.world      = new WorldModel(drivetrain, drift);
        this.objects    = new SimWorldObjects(nt, field);
        this.control    = new SimControl(this, container, nt);
        this.vision       = container.vision;
        this.tagCameras   = new SystemcoreCameraSim(nt, world, vision);
        this.depthCamera  = new DepthCameraSim(nt, world, objects);

        publishStatic();
        System.out.println("[Sim] SimManager ready — open the web UI at http://localhost:5173");
    }

    /** Things that never change: features, robot size, module layout, tag layouts. */
    private void publishStatic() {
        nt.strings("Features", java.util.Arrays.stream(FEATURES)
            .filter(f -> PathPlannerSupport.AVAILABLE || !f.equals("pathplanner")).toArray(String[]::new));
        nt.array("Robot/size", new double[] {
            SimRobotConstants.kLengthWithBumpersM, SimRobotConstants.kWidthWithBumpersM,
            SimRobotConstants.kFrameLengthM, SimRobotConstants.kFrameWidthM,
        });
        var locs = drivetrain.getModuleLocations();
        double[] moduleXY = new double[locs.length * 2];
        for (int i = 0; i < locs.length; i++) {
            moduleXY[2 * i]     = locs[i].getX();
            moduleXY[2 * i + 1] = locs[i].getY();
        }
        nt.array("Robot/moduleLocations", moduleXY);
        nt.number("Robot/maxSpeedMps", TunerConstants.kSpeedAt12Volts.in(org.wpilib.units.Units.MetersPerSecond));

        publishTags("andymark", Fields.FRC_2026_REBUILT_ANDY_MARK);
        publishTags("welded",   Fields.FRC_2026_REBUILT_WELDED);
        publishLayout("b8", fields.get(FieldModel.B8).tags); // B8 has no tags yet: an empty array
        // The robot code (drivetrain, SystemcoreVision, Jetson) uses the AndyMark layout
        nt.string("Field/robotCodeVariant", "andymark");
    }

    /** One of the WPILib tag layouts, by name. */
    private void publishTags(String name, Fields layout) {
        try {
            publishLayout(name, FieldModel.loadTags(layout));
        } catch (Exception e) {
            System.out.println("[Sim] Could not load tag layout " + name + ": " + e.getMessage());
        }
    }

    /** Tags as flat double[]: {id, x, y, z, yawRad, pitchRad} per tag, plus the field size. */
    private void publishLayout(String name, Field layout) {
        List<Double> flat = new ArrayList<>();
        for (var tag : layout.getTags()) {
            var p = layout.getTagPose(tag.getID()).orElseThrow(); // blue origin, see FieldModel.loadTags
            flat.add((double) tag.getID());
            flat.add(p.getX());
            flat.add(p.getY());
            flat.add(p.getZ());
            flat.add(p.getRotation().getZ());
            flat.add(p.getRotation().getY());
        }
        nt.array("Field/tags/" + name, flat.stream().mapToDouble(Double::doubleValue).toArray());
        nt.array("Field/size/" + name, new double[] { layout.getFieldLength(), layout.getFieldWidth() });
    }

    /** Put the robot somewhere: the robot code's estimate AND the truth. */
    public void placeRobot(Pose2d pose) {
        placeRobot(pose, pose);
    }

    /** Estimate (what the code believes) and truth (where it really is) separately. */
    public void placeRobot(Pose2d estimate, Pose2d truth) {
        vision.ignoreOlderPictures();
        drivetrain.resetPose(estimate);
        var state = drivetrain.getStateCopy(); // read BEFORE locking (see WorldModel)
        synchronized (world.lock()) {
            world.setTruth(truth, state);
            drift.reset();
        }
    }

    public void cancelTestDrive() {
        if (testDrive != null) testDrive.cancel();
        pendingSchedule = null;
    }

    public void update() {
        if (!placed) {
            placeRobot(field.defaultStartPose());
            placed = true;
        }

        readControls();
        control.update();
        pathLogging.update();
        planPreview.update();

        // The world and the cameras (see SystemcoreCameraSim / DepthCameraSim).
        objects.update(world.getTruth(), 0.020, field.length, field.width, this::placeRobot);
        tagCameras.update();
        depthCamera.update(field.length, field.width);

        if (pendingSchedule != null && RobotState.isEnabled()) {
            CommandScheduler.getInstance().schedule(pendingSchedule);
            pendingSchedule = null;
        }

        // Truth integrates on its own 250 Hz thread (see WorldModel)
        world.setDriftEnabled(RobotState.isEnabled());

        publishState();
    }

    /**
     * Switch fields (the UI's Field dropdown): any run or test drive stops and
     * the robot is placed on that field's default start pose.
     */
    public void setField(String id) {
        FieldModel next = fields.get(id);
        if (next == null) {
            System.out.println("[Sim] Unknown field '" + id + "' — staying on " + field.name);
            return;
        }
        if (next == field) return;
        cancelTestDrive();
        control.stop();
        field = next;
        objects.setField(next);
        tagCameras.setField(next.tags);
        placeRobot(next.defaultStartPose());
        System.out.printf("[Sim] Field: %s (%.3f × %.3f m)%n", next.name, next.length, next.width);
    }

    private void readControls() {
        synchronized (world.lock()) { readDriftSettings(); }
        // The UI's Field dropdown: "2026" (game field) or "b8" (practice space)
        String wanted = nt.settingString("field", field.id);
        if (!wanted.equals(field.id)) setField(wanted);
        readActions();
    }

    private void readDriftSettings() {
        drift.wheelScalePct       = nt.setting("drift/wheelScalePct",       drift.wheelScalePct);
        drift.slipCmPerSqrtM      = nt.setting("drift/slipCmPerSqrtM",      drift.slipCmPerSqrtM);
        drift.slipAccelThreshold  = nt.setting("drift/slipAccelThreshold",  drift.slipAccelThreshold);
        drift.slipAccelMultiplier = nt.setting("drift/slipAccelMultiplier", drift.slipAccelMultiplier);
        drift.gyroBiasDegPerMin   = nt.setting("drift/gyroBiasDegPerMin",   drift.gyroBiasDegPerMin);
        drift.gyroScalePct        = nt.setting("drift/gyroScalePct",        drift.gyroScalePct);
        seed = (long) nt.setting("seed", 9520);
        drift.setSeed(seed);
    }

    private void readActions() {
        // [x, y, thetaRad] — move the robot (estimate + truth), e.g. "Place robot"
        double[] place = nt.action("placeRobot");
        if (place != null && place.length >= 3) {
            placeRobot(new Pose2d(place[0], place[1], Rotation2d.fromRadians(place[2])));
        }

        // [x, y, thetaRad] — move ONLY the truth ("kidnap"): the robot code doesn't know
        double[] kidnap = nt.action("kidnap");
        if (kidnap != null && kidnap.length >= 3) {
            world.setTruth(new Pose2d(kidnap[0], kidnap[1], Rotation2d.fromRadians(kidnap[2])));
        }

        // [pattern] — 1 = 2 m square, 2 = spin in place 2 turns
        double[] td = nt.action("testDrive");
        if (td != null) startTestDrive(td.length > 0 ? (int) td[0] : 1);

        // [] — stop everything and disable
        if (nt.action("stop") != null) {
            cancelTestDrive();
            control.stop();
            setEnabled(false, false);
        }

        // [] — snap truth back onto the estimate (clears accumulated drift)
        if (nt.action("syncTruth") != null) {
            var state = drivetrain.getStateCopy(); // read BEFORE locking (see WorldModel)
            synchronized (world.lock()) {
                world.setTruth(state.Pose, state);
                drift.reset();
            }
        }
    }

    /** Enable the robot from the sim (no Driver Station needed). */
    public void setEnabled(boolean enabled, boolean autonomous) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(autonomous ? RobotMode.AUTONOMOUS : RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    /**
     * ★ NEW (sim only) — scripted teleop drive to feel the drift without a
     * joystick. Field-centric velocities; the robot code's default drive is
     * interrupted while this runs (it requires the drivetrain).
     */
    private void startTestDrive(int pattern) {
        control.stop();
        if (testDrive != null) testDrive.cancel();
        final var req = new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
        final double v = 1.5, side = 2.0, t = side / v;
        Command c;
        if (pattern == 2) {
            c = drivetrain.applyRequest(() -> req.withVelocityX(0).withVelocityY(0).withRotationalRate(Math.PI))
                .withTimeout(4.0);
        } else {
            c = Commands.sequence(
                drivetrain.applyRequest(() -> req.withVelocityX( v).withVelocityY(0).withRotationalRate(0)).withTimeout(t),
                drivetrain.applyRequest(() -> req.withVelocityX(0).withVelocityY( v).withRotationalRate(0)).withTimeout(t),
                drivetrain.applyRequest(() -> req.withVelocityX(-v).withVelocityY(0).withRotationalRate(0)).withTimeout(t),
                drivetrain.applyRequest(() -> req.withVelocityX(0).withVelocityY(-v).withRotationalRate(0)).withTimeout(t)
            );
        }
        testDrive = Commands.sequence(
                c,
                drivetrain.applyRequest(() -> req.withVelocityX(0).withVelocityY(0).withRotationalRate(0)).withTimeout(0.5))
            .finallyDo(() -> setEnabled(false, false))
            .withName("Sim Test Drive");
        setEnabled(true, false);
        // The enable is seen by the robot code on the NEXT loop; a command
        // scheduled while still disabled would be dropped.
        pendingSchedule = testDrive;
    }

    private void publishState() {
        var state = drivetrain.getState();
        Pose2d[] pair = world.getTruthAndEstimate();
        Pose2d truth = pair[0];
        Pose2d est   = pair[1];

        nt.pose("Truth", truth);
        nt.pose("Estimate", est);
        // Truth, estimate and setpoint in ONE value, so readers never pair this
        // loop's truth with last loop's estimate (errors would look larger):
        // {truth x, y, θ, estimate x, y, θ, setpointActive 0/1, setpoint x, y, θ}
        Pose2d sp = pathLogging.getSetpoint();
        nt.array("TruthEstimate", new double[] {
            truth.getX(), truth.getY(), truth.getRotation().getRadians(),
            est.getX(), est.getY(), est.getRotation().getRadians(),
            pathLogging.isActive() ? 1 : 0, sp.getX(), sp.getY(), sp.getRotation().getRadians() });

        // Per module: {steer angle rad, wheel speed m/s} × 4 (robot frame)
        var ms = state.ModuleVelocities;
        if (ms != null) {
            double[] mod = new double[ms.length * 2];
            for (int i = 0; i < ms.length; i++) {
                mod[2 * i]     = ms[i].angle.getRadians();
                mod[2 * i + 1] = ms[i].velocity;
            }
            nt.array("Modules", mod);
        }
        nt.array("Speeds", new double[] {
            state.Velocity.vx, state.Velocity.vy, state.Velocity.omega });

        // Drift summary: {distance m, gyro error deg, localization error m, heading error deg}
        double locErr  = est.getTranslation().getDistance(truth.getTranslation());
        double headErr = est.getRotation().minus(truth.getRotation()).getDegrees();
        nt.array("Drift/state", new double[] { drift.getDistanceM(), drift.getGyroErrorDeg(), locErr, headErr });

        String mode = RobotState.isDisabled() ? "disabled"
                    : RobotState.isAutonomous() ? "auto"
                    : RobotState.isTeleop() ? "teleop" : "utility";
        nt.string("Match/mode", mode);
        nt.number("Match/time", MatchState.getMatchTime());
        nt.string("Match/alliance", MatchState.getAlliance().map(Enum::name).orElse("Unknown"));
        nt.string("Field/active", field.id);
        nt.number("Time", Timer.getMonotonicTimestamp());
        nt.number("Heartbeat", ++heartbeat);
    }
}
