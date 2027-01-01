// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.*;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Supplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathConstraints;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;

import frc.robot.autonomy.CollectGamePiecesCommand;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.JetsonDepthVision;
import frc.robot.subsystems.MiniPcVision;

public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    /** For autos: no deadband, because the speeds come from code, not a joystick. */
    private final SwerveRequest.FieldCentric autoDrive = new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    /** AprilTag poses from the mini PC (MiniPc_Component/), fused into the drivetrain's pose estimate. */
    public final MiniPcVision vision = new MiniPcVision(drivetrain);
    /** AprilTag poses from the Jetson (its USB tag cameras and its depth camera's color image). */
    public final MiniPcVision jetsonTags = new MiniPcVision(drivetrain, JetsonDepthVision.ROOT_TABLE);
    /** Game pieces + obstacle avoidance from the Jetson's depth camera (Jetson_Component/). */
    public final JetsonDepthVision depthVision = new JetsonDepthVision(drivetrain);

    /** Hand-written autos by name. The simulator's Run tab lists and plays these. */
    private final Map<String, Supplier<Command>> m_handCodedAutos = new LinkedHashMap<>();
    /** Names registered with PathPlanner's NamedCommands (shown in the simulator's Plan tab). */
    private final List<String> m_namedCommandNames = new ArrayList<>();
    /** Pick the auto on the dashboard (Elastic / Shuffleboard): hand-coded autos + "PP: <name>" PathPlanner autos. */
    private final Selectable<Command> autoChooser = new Selectable<>();
    /** Set only by the simulator (sim-ui); always null on the real robot. */
    private Command m_autoOverride = null;

    public RobotContainer() {
        registerNamedCommands(); // must happen before any PathPlanner auto is built
        configureBindings();
        m_handCodedAutos.put("Drive Forward (5 s)", this::driveForwardAuto);
        // Depth camera: go for the densest cluster of game pieces, avoiding obstacles, scan / explore when none are seen.
        m_handCodedAutos.put("Collect Game Pieces (vision)", () -> new CollectGamePiecesCommand(drivetrain, depthVision));
        buildAutoChooser();
    }

    // -- Named commands (used by PathPlanner autos and path event markers) --
    // Register a command here and it can be used by name in PathPlanner (the app,
    // or the simulator's Plan tab). Event markers run WHILE the path drives, so
    // they must not use the drivetrain; drivetrain commands go in autos as steps.
    private void registerNamedCommands() {
        if (!PathPlannerSupport.AVAILABLE) return;
        // Example: registerNamed("IntakeOn", Commands.runOnce(() -> intake.start(), intake));
        // Drives to the nearest game piece the Jetson sees (use as an auto step, not an event marker).
        PathConstraints pieceConstraints = new PathConstraints(2.0, 2.0, Math.toRadians(360), Math.toRadians(540));
        registerNamed("DriveToGamePiece", depthVision.driveToNearestGamePiece(pieceConstraints, 0.45));
        // Pathfinds to the best piece in the densest cluster the Jetson has seen.
        registerNamed("DriveToGamePieceCluster", depthVision.driveToBestCluster(pieceConstraints, 0.45));
        // Collects pieces (steering around obstacles) until the auto / step ends. Give it a timeout in the auto.
        registerNamed("CollectGamePieces", new CollectGamePiecesCommand(drivetrain, depthVision));
    }

    private void registerNamed(String name, Command command) {
        NamedCommands.registerCommand(name, command);
        m_namedCommandNames.add(name);
    }

    private void buildAutoChooser() {
        boolean first = true;
        for (var entry : m_handCodedAutos.entrySet()) {
            if (first) autoChooser.addDefault(entry.getKey(), entry.getValue().get());
            else       autoChooser.add(entry.getKey(), entry.getValue().get());
            first = false;
        }
        // PathPlanner autos: every deploy/pathplanner/autos/*.auto, shown as "PP: <name>"
        if (PathPlannerSupport.AVAILABLE && AutoBuilder.isConfigured()) {
            for (String name : AutoBuilder.getAllAutoNames()) {
                try {
                    autoChooser.add("PP: " + name, new PathPlannerAuto(name));
                } catch (Exception e) {
                    DriverStationErrors.reportError("Could not load PathPlanner auto '" + name + "': " + e.getMessage(), false);
                }
            }
        }
        Tunables.publish("Auto Chooser", autoChooser);
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));

        // Run SysId routines when holding view/menu (formerly back/start) and X/Y.
        // Note that each routine should be run exactly once in a single log.
        joystick.view().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.FORWARD));
        joystick.view().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.REVERSE));
        joystick.menu().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.FORWARD));
        joystick.menu().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.REVERSE));

        // Reset the field-centric heading on left bumper press.
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        // The simulator can queue a different auto; on the robot nothing sets it.
        return m_autoOverride != null ? m_autoOverride : autoChooser.getSelected();
    }

    /** Simulator only: the command the next autonomous enable runs (null = the normal auto). */
    public void setAutonomousOverride(Command command) { m_autoOverride = command; }

    /** Simulator only: true while an override is queued. */
    public boolean hasAutonomousOverride() { return m_autoOverride != null; }

    /** Simulator only: the hand-coded autos, by name. */
    public Map<String, Supplier<Command>> getHandCodedAutos() { return Collections.unmodifiableMap(m_handCodedAutos); }

    /** Simulator only: the registered named commands. */
    public List<String> getNamedCommandNames() { return Collections.unmodifiableList(m_namedCommandNames); }

    private Command driveForwardAuto() {
        // Simple drive forward auton
        final var idle = new SwerveRequest.Idle();
        return Commands.sequence(
            // Reset our field centric heading to match the robot
            // facing away from our alliance station wall (0 deg).
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.ZERO)),
            // Then slowly drive forward (away from us) for 5 seconds.
            drivetrain.applyRequest(() ->
                autoDrive.withVelocityX(0.5)
                    .withVelocityY(0)
                    .withRotationalRate(0)
            )
            .withTimeout(5.0),
            // Finally idle for the rest of auton
            drivetrain.applyRequest(() -> idle)
        );
    }
}
