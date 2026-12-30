// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.drive.SwerveSubsystem;
import swervelib.SwerveInputStream;
import frc.robot.util.Dashboard;

/** Reads both gamepads and applies driver priority, operator lockouts and sim centering. */
final class DriverInputs {
  final CommandXboxController driverXbox = new CommandXboxController(0);
  private final CommandXboxController opXbox = new CommandXboxController(1);
  private final SwerveSubsystem drivebase;
  final SwerveInputStream driveAngularVelocity;
  boolean operatorEnabled = true;

  DriverInputs(SwerveSubsystem drivebase) {
    this.drivebase = drivebase;
    driveAngularVelocity = SwerveInputStream.of(drivebase.getSwerveDrive(),
        () -> operatorDriveLocked() ? 0.0 : -activeDriveController().getLeftY(),
        () -> operatorDriveLocked() ? 0.0 : -activeDriveController().getLeftX())
        .withControllerRotationAxis(() -> -driveRotationAxis())
        .deadband(OperatorConstants.DEADBAND)
        .scaleTranslation(1.0)
        .allianceRelativeControl(true);
    SmartDashboard.putBoolean("Operator/Enabled", operatorEnabled);
  }

  boolean ready() {
    if (!drivebase.isPhysicsSimulation() || !DriverStation.isTeleopEnabled()) return true;
    return driverIsDriving() ? simDriverReady : !operatorEnabled || !operatorIsDriving() || simOperatorReady;
  }

  boolean turningByHand() {
    return Math.abs(driveRotationAxis()) >= OperatorConstants.DEADBAND;
  }

  boolean aimHeld() {
    return leftOrRightTrigger(driverXbox, false) > 0.5;
  }

  boolean sticksDeflected() {
    return driverIsDriving() || (operatorEnabled && operatorIsDriving());
  }

  private boolean simDriverReady;
  private boolean simOperatorReady;

  // A held bridge key or a deflected pad at enable must return to neutral first. Check the two
  // independently so a stuck operator input can't take away the driver.
  void updateSimDriveInputs() {
    boolean teleop = DriverStation.isTeleopEnabled();
    simDriverReady = teleop && driverXbox.getHID().isConnected() && (simDriverReady || !driverIsDriving());
    simOperatorReady = teleop && operatorEnabled && opXbox.getHID().isConnected()
        && (simOperatorReady || !operatorIsDriving());

    Command current = drivebase.getCurrentCommand();
    String source;
    if (DriverStation.isDisabled())
      source = "Disabled";
    else if (current != null && current != drivebase.getDefaultCommand())
      source = current.getName();
    else if (driverIsDriving())
      source = teleop && !simDriverReady ? "Center driver stick" : "Driver stick";
    else if (operatorEnabled && operatorIsDriving())
      source = teleop && !simOperatorReady ? "Center operator stick" : "Operator stick";
    else if (drivebase.control().isAiming())
      source = "Hub aim";
    else if (drivebase.control().quickTurnInProgress())
      source = "Quick turn";
    else
      source = "Sticks centered";
    Dashboard.putString("Drive/Input Source", source);
    Dashboard.putString("Drive/Input Detail", inputDetail());
  }

  /**
   * Which controller and axis is deflected right now, for chasing a robot that moves with nobody
   * touching it ("Driver LX -1.00" names port 0's left stick, "Operator" port 1). Shows "none" when
   * everything is at rest.
   */
  private String inputDetail() {
    StringBuilder out = new StringBuilder();
    for (var pad : new CommandXboxController[] { driverXbox, opXbox }) {
      String who = pad == driverXbox ? "Driver" : "Operator";
      double[] axes = { pad.getLeftX(), pad.getLeftY(), pad.getRightX(), pad.getRightY(),
          pad.getLeftTriggerAxis(), pad.getRightTriggerAxis() };
      String[] names = { "LX", "LY", "RX", "RY", "LT", "RT" };
      for (int i = 0; i < axes.length; i++) {
        if (Math.abs(axes[i]) >= 0.05) {
          out.append(out.length() > 0 ? ", " : "").append(who).append(' ').append(names[i])
              .append(String.format(" %.2f", axes[i]));
        }
      }
    }
    return out.length() == 0 ? "none" : out.toString();
  }

  /**
   * Chooses which controller's sticks drive the robot. The driver always has priority: the operator only
   * drives while the operator is enabled and the driver's sticks are centered.
   */
  private CommandXboxController activeDriveController() {
    return (operatorEnabled && !driverIsDriving()) ? opXbox : driverXbox;
  }

  private boolean operatorTurnLocked() {
    return drivebase.control().isAiming() || drivebase.control().quickTurnInProgress();
  }

  private boolean operatorDriveLocked() {
    return activeDriveController() == opXbox && drivebase.control().quickTurnInProgress();
  }

  /**
   * The turn stick (-1..1) of whoever is driving. While the driver's auto aim or quick turn is turning
   * the robot, an operator's turn stick counts as centered.
   */
  private double driveRotationAxis() {
    CommandXboxController c = activeDriveController();
    if (c == opXbox && operatorTurnLocked()) {
      return 0.0;
    }
    return c.getRightX();
  }

  /** True while the driver's sticks are outside the deadband (drive or turn). */
  boolean driverIsDriving() {
    return Math.abs(driverXbox.getLeftX()) >= OperatorConstants.DEADBAND
        || Math.abs(driverXbox.getLeftY()) >= OperatorConstants.DEADBAND
        || Math.abs(driverXbox.getRightX()) >= OperatorConstants.DEADBAND;
  }

  /**
   * True while the operator's sticks are outside the deadband (drive or turn).
   */
  boolean operatorIsDriving() {
    return Math.abs(opXbox.getLeftX()) >= OperatorConstants.DEADBAND
        || Math.abs(opXbox.getLeftY()) >= OperatorConstants.DEADBAND
        || Math.abs(opXbox.getRightX()) >= OperatorConstants.DEADBAND;
  }

  void updateOperatorStatus() {
    boolean turnOverridden = operatorTurnLocked()
        && Math.abs(opXbox.getRightX()) >= OperatorConstants.DEADBAND;
    if (drivebase.control().quickTurnInProgress()) {
      // The quick turn stops the operator from driving too.
      turnOverridden |= Math.abs(opXbox.getLeftX()) >= OperatorConstants.DEADBAND
          || Math.abs(opXbox.getLeftY()) >= OperatorConstants.DEADBAND;
    }
    Dashboard.putBoolean("Operator/Overridden",
        DriverStation.isEnabled() && operatorEnabled && (driverIsDriving() || turnOverridden));
  }

  /**
   * A trigger's value, 0 if the controller on that port can't have triggers. Only a pad that reports the
   * full Xbox layout (6 axes: triggers on 2 and 3) has them. A plain gamepad reports 4 axes with its
   * right stick on axis 3, which an Xbox controller reads as the right trigger, so without this check
   * moving that stick would press the trigger.
   */
  private static double leftOrRightTrigger(CommandXboxController c, boolean left) {
    if (DriverStation.getStickAxisCount(c.getHID().getPort()) < 6) {
      return 0.0;
    }
    return left ? c.getLeftTriggerAxis() : c.getRightTriggerAxis();
  }

  double trapdoorTriggerFraction() {
    double axis = leftOrRightTrigger(driverXbox, true);
    if (operatorEnabled) {
      axis = Math.max(axis, leftOrRightTrigger(opXbox, true));
    }
    double deadband = Constants.TrapDoor.kTriggerDeadband;
    return MathUtil.clamp((axis - deadband) / (1 - deadband), 0, 1);
  }

  boolean trapdoorHeld() {
    return leftOrRightTrigger(driverXbox, true) > Constants.TrapDoor.kTriggerDeadband
        || (operatorEnabled && leftOrRightTrigger(opXbox, true) > Constants.TrapDoor.kTriggerDeadband);
  }

  boolean operatorAgitateHeld() {
    return operatorEnabled && leftOrRightTrigger(opXbox, false) > 0.5;
  }

  void toggleOperator() {
    operatorEnabled = !operatorEnabled;
    SmartDashboard.putBoolean("Operator/Enabled", operatorEnabled);
  }
}
