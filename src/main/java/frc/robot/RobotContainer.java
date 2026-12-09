// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.OpenTrapDoor;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;

import java.io.File;
import swervelib.SwerveInputStream;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a "declarative" paradigm, very
 * little robot logic should actually be handled in the {@link Robot} periodic
 * methods (other than the scheduler calls).
 * Instead, the structure of the robot (including subsystems, commands, and
 * trigger mappings) should be declared here.
 */
public class RobotContainer {

  // Replace with CommandPS4Controller or CommandJoystick if needed
  final CommandXboxController driverXbox = new CommandXboxController(0);
  final CommandXboxController opXbox = new CommandXboxController(1);
  // The robot's subsystems and commands are defined here...
  private final SwerveSubsystem drivebase = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(),
      "swerve/neo"));

  private final frc.robot.subsystems.OpenTrapDoor OpenTrapDoor = new OpenTrapDoor();

  /**
   * Converts driver input into a field-relative ChassisSpeeds that is controlled
   * by angular velocity.
   */
  // Whether the operator controller does anything (driving and trapdoor).
  // Toggled by the driver's D-pad up.
  private boolean operatorEnabled = true;

  /**
   * Chooses which controller's sticks drive the robot. The driver always has
   * priority: the operator only drives while the operator is enabled and
   * the driver's sticks are centered.
   */
  private CommandXboxController activeDriveController() {
    return (operatorEnabled && !driverIsDriving()) ? opXbox : driverXbox;
  }

  /** True while the driver's sticks are outside the deadband (drive or turn). */
  private boolean driverIsDriving() {
    return Math.abs(driverXbox.getLeftX()) >= OperatorConstants.DEADBAND
        || Math.abs(driverXbox.getLeftY()) >= OperatorConstants.DEADBAND
        || Math.abs(driverXbox.getRightX()) >= OperatorConstants.DEADBAND;
  }

  /**
   * Dashboard: Operator/Overridden is true while the operator is enabled but the
   * driver is using their sticks, so the operator's sticks are being ignored.
   */
  private void updateOperatorStatus() {
    SmartDashboard.putBoolean("Operator/Overridden", operatorEnabled && driverIsDriving());
  }

  SwerveInputStream driveAngularVelocity = SwerveInputStream.of(drivebase.getSwerveDrive(),
      () -> activeDriveController().getLeftY() * -1,
      () -> activeDriveController().getLeftX() * -1)
      .withControllerRotationAxis(() -> activeDriveController().getRightX() * -1)
      .deadband(OperatorConstants.DEADBAND)
      .scaleTranslation(0.8)
      .allianceRelativeControl(true);

  SwerveInputStream driveAngularVelocitySlow = driveAngularVelocity.copy().scaleTranslation(0.2);

  /**
   * Clone's the angular velocity input stream and converts it to a fieldRelative
   * input stream.
   */
  SwerveInputStream driveDirectAngle = driveAngularVelocity.copy().withControllerHeadingAxis(driverXbox::getRightX,
      driverXbox::getRightY)
      .headingWhile(true);

  /**
   * Clone's the angular velocity input stream and converts it to a robotRelative
   * input stream.
   */
  SwerveInputStream driveRobotOriented = driveAngularVelocity.copy().robotRelative(true)
      .allianceRelativeControl(false);

  SwerveInputStream driveAngularVelocityKeyboard = SwerveInputStream.of(drivebase.getSwerveDrive(),
      () -> -driverXbox.getLeftY(),
      () -> -driverXbox.getLeftX())
      .withControllerRotationAxis(() -> driverXbox.getRawAxis(
          2))
      .deadband(OperatorConstants.DEADBAND)
      .scaleTranslation(0.8)
      .allianceRelativeControl(true);
  // Derive the heading axis with math!
  SwerveInputStream driveDirectAngleKeyboard = driveAngularVelocityKeyboard.copy()
      .withControllerHeadingAxis(() -> Math.sin(
          driverXbox.getRawAxis(
              2) *
              Math.PI)
          *
          (Math.PI *
              2),
          () -> Math.cos(
              driverXbox.getRawAxis(
                  2) *
                  Math.PI)
              *
              (Math.PI *
                  2))
      .headingWhile(true)
      .translationHeadingOffset(true)
      .translationHeadingOffset(Rotation2d.fromDegrees(
          0));
  private int driveState = 0;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();
    SmartDashboard.putBoolean("Drive/Locked", false);
    SmartDashboard.putBoolean("Drive/Slow", false);
    SmartDashboard.putBoolean("Operator/Enabled", operatorEnabled);
    // Update Operator/Overridden every loop, even while disabled. Bound to the
    // scheduler's button loop (not a command), so Robot's cancelAll() can't stop it.
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::updateOperatorStatus);
    DriverStation.silenceJoystickConnectionWarning(true);
    NamedCommands.registerCommand("test", Commands.print("I EXIST"));
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be
   * created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with
   * an arbitrary predicate, or via the
   * named factories in
   * {@link edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses
   * for
   * {@link CommandXboxController
   * Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller PS4}
   * controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick
   * Flight joysticks}.
   */
  @SuppressWarnings("unused")
  private void configureBindings() {
    Command driveFieldOrientedDirectAngle = drivebase.driveFieldOriented(driveDirectAngle);
    Command driveFieldOrientedAnglularVelocity = drivebase.driveFieldOriented(driveAngularVelocity)
        .withName("normal Speed");
    Command driveFieldOrientedAnglularVelocitySlow = drivebase.driveFieldOriented(driveAngularVelocitySlow)
        .withName("slower speed");

    Command driveRobotOrientedAngularVelocity = drivebase.driveFieldOriented(driveRobotOriented);
    Command driveSetpointGen = drivebase.driveWithSetpointGeneratorFieldRelative(
        driveDirectAngle);
    Command driveFieldOrientedDirectAngleKeyboard = drivebase.driveFieldOriented(driveDirectAngleKeyboard);
    Command driveFieldOrientedAnglularVelocityKeyboard = drivebase.driveFieldOriented(driveAngularVelocityKeyboard);
    Command driveSetpointGenKeyboard = drivebase.driveWithSetpointGeneratorFieldRelative(
        driveDirectAngleKeyboard);

    if (RobotBase.isSimulation()) {
      drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity); // TEMP: revert to driveFieldOrientedDirectAngleKeyboard after testing
    } else {
      drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity);
    }

    if (Robot.isSimulation()) {
      Pose2d target = new Pose2d(new Translation2d(1, 4),
          Rotation2d.fromDegrees(90));
      // drivebase.getSwerveDrive().field.getObject("targetPose").setPose(target);
      driveDirectAngleKeyboard.driveToPose(() -> target,
          new ProfiledPIDController(5,
              0,
              0,
              new Constraints(5, 2)),
          new ProfiledPIDController(5,
              0,
              0,
              new Constraints(Units.degreesToRadians(360),
                  Units.degreesToRadians(180))));
      driverXbox.start().onTrue(Commands.runOnce(() -> drivebase.resetOdometry(new Pose2d(3, 3, new Rotation2d()))));
      driverXbox.button(1).whileTrue(drivebase.sysIdDriveMotorCommand());
      // X: pretend a camera saw the robot at (3, 3) facing 65 degrees. Sim only,
      // since on the real robot it would throw off the robot's position.
      driverXbox.x().onTrue(Commands.runOnce(drivebase::addFakeVisionReading));
      // Disabled: B (button 2) is the defense lock toggle.
      // driverXbox.button(2).whileTrue(Commands.runEnd(() -> driveDirectAngleKeyboard.driveToPoseEnabled(true),
      //     () -> driveDirectAngleKeyboard.driveToPoseEnabled(false)));

      // driverXbox.b().whileTrue(
      // drivebase.driveToPose(
      // new Pose2d(new Translation2d(4, 4), Rotation2d.fromDegrees(0)))
      // );

    }
    if (DriverStation.isTest()) {
      drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity); // Overrides drive command above!

      driverXbox.x().whileTrue(Commands.runOnce(drivebase::lock, drivebase).repeatedly());
      driverXbox.y().whileTrue(drivebase.driveToDistanceCommand(1.0, 0.2));
      driverXbox.start().onTrue((Commands.runOnce(drivebase::zeroGyro)));
      driverXbox.back().whileTrue(drivebase.centerModulesCommand());
      driverXbox.leftBumper().onTrue(Commands.none());
      driverXbox.rightBumper().onTrue(Commands.none());
    } else {
      driverXbox.y()
          .onTrue(Commands.runOnce(() -> {
            if (driveState == 0) {
              drivebase.setSlowSpeed();
              driveState = 1;
            } else {
              drivebase.setFastSpeed();
              driveState = 0;
            }
            SmartDashboard.putBoolean("Drive/Slow", driveState == 1);
          }));

      // Trapdoor stays open while the driver, or the operator (when enabled), holds left trigger.
      // Turning the operator off while they hold it closes the trapdoor.
      driverXbox.leftTrigger().or(opXbox.leftTrigger().and(() -> operatorEnabled))
          .onTrue(OpenTrapDoor.TrapDoor(Constants.TrapDoor.kOpenPosition))
          .onFalse(OpenTrapDoor.TrapDoor(Constants.TrapDoor.kClosedPosition));
      // Zero facing away from the driver. On red alliance that is 180 degrees,
      // so plain zeroGyro() would flip field-relative driving.
      driverXbox.a().onTrue((Commands.runOnce(drivebase::zeroGyroWithAlliance)));
      driverXbox.start().whileTrue(Commands.none());
      driverXbox.back().whileTrue(Commands.none());
      // Toggle the whole operator controller on/off (driving and trapdoor).
      driverXbox.povUp().onTrue(Commands.runOnce(() -> {
        operatorEnabled = !operatorEnabled;
        SmartDashboard.putBoolean("Operator/Enabled", operatorEnabled);
      }));
      // Defense lock (toggle): turn the wheels into an X and hold them so other robots
      // can't push this one. Press again to unlock: the wheels straighten and the sticks
      // drive again. While locked, this command owns the drivebase, so the sticks do nothing.
      // Xbox B = right face button (A on a Switch controller).
      driverXbox.b().toggleOnTrue(
          Commands.run(drivebase::lock, drivebase)
              .beforeStarting(() -> SmartDashboard.putBoolean("Drive/Locked", true))
              .finallyDo(() -> {
                drivebase.straightenWheels();
                SmartDashboard.putBoolean("Drive/Locked", false);
              })
              .withName("X lock"));
      driverXbox.rightBumper().onTrue(Commands.none());
    }
    // Operator bindings: joystick drive (through activeDriveController) and
    // trapdoor (left trigger, bound above together with the driver's).
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return drivebase.getAutonomousCommand("New Auto");
  }

  public void setMotorBrake(boolean brake) {
    drivebase.setMotorBrake(brake);
  }
}
