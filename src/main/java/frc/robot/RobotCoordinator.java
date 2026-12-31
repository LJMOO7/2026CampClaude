// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.pather.DriverPather;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.subsystems.leds.LEDState;
import frc.robot.subsystems.leds.LEDSubsystem;
import frc.robot.subsystems.questnav.CalibrateMount;
import frc.robot.subsystems.questnav.QuestNavSubsystem;
import frc.robot.subsystems.trapdoor.OpenTrapDoor;
import frc.robot.util.LoopTiming;
import java.io.File;

/** Maps driver intent and subsystem status to the requests for this loop. */
final class RobotCoordinator {
  final SwerveSubsystem drivebase = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve/neo"));
  final DriverInputs inputs = new DriverInputs(drivebase);
  final OpenTrapDoor trapdoor = new OpenTrapDoor();
  final LEDSubsystem leds = new LEDSubsystem();
  final QuestNavSubsystem questNav = new QuestNavSubsystem(drivebase::addVisionMeasurement, drivebase::getPose,
      pose -> {
        drivebase.resetOdometry(pose);
        drivebase.control().headingWasReset();
      }, drivebase::getWheelHeadingRadians, () -> !drivebase.isGyroDisconnected(),
      drivebase::movedFastLately);
  final ManualPoseFallback manualPoseFallback = new ManualPoseFallback(drivebase, questNav::isPoseTrusted,
      inputs::sticksDeflected, () -> {
        drivebase.control().headingWasReset();
        drivebase.control().stopPathAutoAim();
      });
  final DriverPather pather = new DriverPather(drivebase, inputs.driverXbox.getHID());
  final Autonomous autos = new Autonomous(drivebase);
  final TestModeOnly tuneAutoAim = new TestModeOnly(drivebase, drivebase.control().tuneTurning(false,
      inputs::driverIsDriving, inputs::operatorIsDriving), "Tuning/Status");
  final TestModeOnly tuneQuickTurn = new TestModeOnly(drivebase, drivebase.control().tuneTurning(true,
      inputs::driverIsDriving, inputs::operatorIsDriving), "Tuning/Status");
  final TestModeOnly calibrateQuestMount = new TestModeOnly(drivebase,
      new CalibrateMount(questNav, drivebase), CalibrateMount.STATUS_KEY);

  private final Debouncer lowBatteryForLeds = new Debouncer(3.0);
  private final Debouncer gyroLostForLeds = new Debouncer(0.5);
  private boolean gyroSeenForLeds;

  void installPeriodicCallbacks() {
    drivebase.onPoseReset(questNav::setRobotPose);
    drivebase.setXLocked(false);
    SmartDashboard.putBoolean("Drive/Speed", true);
    // Run after the bindings, even when disabled or a command has taken the drive.
    var buttons = CommandScheduler.getInstance().getDefaultButtonLoop();
    buttons.bind(() -> LoopTiming.mark("Buttons"));
    buttons.bind(() -> drivebase.control().updateDriver(inputs.aimHeld(), inputs.turningByHand()));
    buttons.bind(inputs::updateOperatorStatus);
    buttons.bind(this::updateLeds);
    buttons.bind(() -> LoopTiming.mark("Driver status"));
    SmartDashboard.putData("Tuning/Tune Auto Aim", tuneAutoAim.button());
    SmartDashboard.putData("Tuning/Tune Quick Turn", tuneQuickTurn.button());
    SmartDashboard.putData("QuestNav/Calibrate Mount", calibrateQuestMount.button());
    SmartDashboard.putString("Tuning/Status",
        "In Test mode (enabled, 1 m clear), press Tune Auto Aim or Tune Quick Turn.");
    DriverStation.silenceJoystickConnectionWarning(true);
  }

  Command driverDriveCommand() {
    return drivebase.control().driverCommand(inputs.driveAngularVelocity, questNav::getHeadsetHeadingRadians,
        inputs::ready);
  }

  void pollManualPoseFallback() {
    manualPoseFallback.poll(inputs.driverXbox.getHID().getPOV());
  }

  boolean normalDpadAvailable() {
    return manualPoseFallback.normalDpadAvailable();
  }

  private void updateLeds() {
    var drive = drivebase.control();
    leds.set(LEDState.AIMING, drive.isAiming());
    leds.set(LEDState.ON_TARGET, drive.isAiming() && drive.onTarget());
    leds.set(LEDState.TURN_BLOCKED, drive.blockedWithin(Constants.LEDs.TURN_BLOCKED_SECONDS));
    leds.set(LEDState.DISABLED, DriverStation.isDisabled());
    leds.set(LEDState.AUTONOMOUS, DriverStation.isAutonomousEnabled());
    leds.set(LEDState.TELEOP, DriverStation.isTeleopEnabled());
    leds.set(LEDState.TEST_MODE, DriverStation.isTestEnabled());
    if (RobotController.isBrownedOut()) {
      leds.request(LEDState.FAULT, 5.0); // like the Brownout alert, stays up 5 s
    } else if (RobotBase.isReal()) {
      boolean disconnected = drivebase.isGyroDisconnected();
      gyroSeenForLeds |= !disconnected;
      if (gyroLostForLeds.calculate(gyroSeenForLeds && disconnected)) {
        leds.request(LEDState.FAULT, 0.1); // renewed every loop while disconnected
      }
    }
    leds.set(LEDState.LOW_BATTERY, lowBatteryForLeds.calculate(RobotController.getBatteryVoltage() < 11.5));
    leds.set(LEDState.TRAP_DOOR_OPEN, trapdoor.isOpen());
    leds.set(LEDState.AGITATING, trapdoor.isAgitating());
    leds.set(LEDState.SWERVE_LOCK, drivebase.isXLocked());
    leds.set(LEDState.TUNING, tuneAutoAim.isRunning() || tuneQuickTurn.isRunning());
  }

  void toggleSlowSpeed() {
    if (drivebase.isSlowMode()) {
      drivebase.setFastSpeed();
    } else {
      drivebase.setSlowSpeed();
    }
    SmartDashboard.putBoolean("Drive/Speed", !drivebase.isSlowMode());
  }

  private final Command agitate = Commands.startEnd(trapdoor::startAgitate,
      () -> trapdoor.stopAgitate(inputs.trapdoorHeld()), trapdoor);

  void startAgitate() {
    CommandScheduler.getInstance().schedule(agitate);
  }

  void stopAgitate() {
    agitate.cancel();
  }

  void toggleAgitate() {
    if (agitate.isScheduled()) {
      stopAgitate();
    } else {
      startAgitate();
    }
  }

  void followTrapdoorTrigger() {
    if (inputs.trapdoorHeld() && !agitate.isScheduled() && DriverStation.isEnabled()) {
      trapdoor.openFraction(inputs.trapdoorTriggerFraction());
    }
  }

  void releaseTrapdoor() {
    if (!agitate.isScheduled()) {
      trapdoor.reachSetpoint(Constants.TrapDoor.kClosedPosition);
    }
  }
}
