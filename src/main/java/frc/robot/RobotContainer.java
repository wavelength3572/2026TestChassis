// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import org.wpilib.driverstation.XboxController;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private static final double kDefaultMaxTurnRate = 1.25; // rotations per second; the dashboard's "Max Turn Rate" starts here
    private double MaxAngularRate = RotationsPerSecond.of(kDefaultMaxTurnRate).in(RadiansPerSecond); // used for the rotational deadband

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(makeController(0));

    /**
     * 2027 gamepads apply a 0.1 stick deadband by default. The swerve requests below already
     * apply a 10% deadband, so turn the gamepad's off to keep the 2026 feel instead of stacking two.
     */
    private static XboxController makeController(int port) {
        XboxController controller = new XboxController(port);
        controller.setLeftXDeadband(0.0);
        controller.setLeftYDeadband(0.0);
        controller.setRightXDeadband(0.0);
        controller.setRightYDeadband(0.0);
        return controller;
    }

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    // Tunable for the top turn rate, in rotations per second, so it can be
    // changed from Elastic or AdvantageScope while the robot is running. Kept between 0 and 2.5.
    private final TunableDouble m_maxTurnRate = Tunables.addDouble("Max Turn Rate", kDefaultMaxTurnRate);

    public RobotContainer() {
        configureBindings();
    }

    /** The top turn rate from the dashboard, in radians per second. */
    private double maxTurnRate() {
        double rotationsPerSecond = Math.clamp(m_maxTurnRate.get(), 0.0, 2.5);
        return RotationsPerSecond.of(rotationsPerSecond).in(RadiansPerSecond);
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick.getRightX() * maxTurnRate()) // Drive counterclockwise with negative X (left)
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

        // Run SysId routines when holding view (back) / menu (start) and X/Y.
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
        // Simple drive forward auton
        final var idle = new SwerveRequest.Idle();
        return Commands.sequence(
            // Reset our field centric heading to match the robot
            // facing away from our alliance station wall (0 deg).
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.ZERO)),
            // Then slowly drive forward (away from us) for 5 seconds.
            drivetrain.applyRequest(() ->
                drive.withVelocityX(0.5)
                    .withVelocityY(0)
                    .withRotationalRate(0)
            )
            .withTimeout(5.0),
            // Finally idle for the rest of auton
            drivetrain.applyRequest(() -> idle)
        );
    }
}
