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
import frc.robot.pather.DriverPather;
import frc.robot.subsystems.drive.DriveAction;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.subsystems.leds.LEDState;
import frc.robot.subsystems.leds.LEDSubsystem;
import frc.robot.subsystems.questnav.CalibrateMount;
import frc.robot.subsystems.questnav.QuestNavSubsystem;
import frc.robot.subsystems.trapdoor.OpenTrapDoor;
import frc.robot.util.DashboardButton;
import frc.robot.util.LoopTiming;
import java.io.File;

/**
 * Owns the subsystems and asks each for a state. The drive does one thing at a time (see DriveControl): the
 * driver's sticks, or one action such as an auto or X lock. The trapdoor and the LEDs run next to it.
 */
final class Superstructure {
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
  final DriverPather pather = new DriverPather(drivebase, inputs.driverXbox);
  final Autonomous autos = new Autonomous(drivebase);
  final DashboardButton tuneAutoAim = testModeButton(drivebase.control().tuneTurning(false,
      inputs::driverIsDriving, inputs::operatorIsDriving), "Tuning/Status");
  final DashboardButton tuneQuickTurn = testModeButton(drivebase.control().tuneTurning(true,
      inputs::driverIsDriving, inputs::operatorIsDriving), "Tuning/Status");
  final DashboardButton calibrateQuestMount = testModeButton(new CalibrateMount(questNav, drivebase),
      CalibrateMount.STATUS_KEY);

  private final Debouncer lowBatteryForLeds = new Debouncer(3.0);
  private final Debouncer gyroLostForLeds = new Debouncer(0.5);
  private boolean gyroSeenForLeds;

  /**
   * The last auto that enabling autonomous started, even once it has ended. Null if it started none, or if
   * everything has been cancelled since.
   */
  private DriveAction lastAuto;

  Superstructure() {
    drivebase.onPoseReset(questNav::setRobotPose);
    drivebase.setXLocked(false);
    drivebase.control().setDriver(inputs.driveAngularVelocity, questNav::getHeadsetHeadingRadians, inputs::ready);
    SmartDashboard.putBoolean("Drive/Speed", true);
    SmartDashboard.putData("Tuning/Tune Auto Aim", tuneAutoAim);
    SmartDashboard.putData("Tuning/Tune Quick Turn", tuneQuickTurn);
    SmartDashboard.putData("QuestNav/Calibrate Mount", calibrateQuestMount);
    SmartDashboard.putString("Tuning/Status",
        "In Test mode (enabled, 1 m clear), press Tune Auto Aim or Tune Quick Turn.");
  }

  /**
   * Dashboard button for a tuning action: starts it only in Test mode (sim and real robot), since tuning
   * turns the robot on its own with the blocked-turn safety off. In any other mode, or while disabled, a
   * press only shows a message in {@code statusKey}, so it doesn't interrupt the driver.
   */
  private DashboardButton testModeButton(DriveAction action, String statusKey) {
    var control = drivebase.control();
    String name = action.name();
    return new DashboardButton(name, true, () -> control.isRunning(action), () -> {
      if (DriverStation.isTestEnabled()) {
        control.request(action);
        return;
      }
      String text = DriverStation.isTest()
          ? "Tuning needs the robot enabled: enable it in Test mode, then press " + name + " again."
          : "Tuning only works in Test mode: select Test in the Driver Station, enable, then press "
              + name + " again.";
      SmartDashboard.putString(statusKey, text);
      System.out.println("[Tuning] " + text);
    }, () -> control.cancel(action));
  }

  /** First in the loop: every subsystem reads its sensors and publishes. */
  void readSensors() {
    drivebase.periodic();
    trapdoor.periodic();
    leds.periodic();
    questNav.periodic();
  }

  /** After the buttons: works out what the driver wants and shows it, even while something else drives. */
  void updateStatus() {
    LoopTiming.mark("Buttons");
    drivebase.control().updateDriver(inputs.aimHeld(), inputs.turningByHand());
    inputs.updateOperatorStatus();
    updateLeds();
    LoopTiming.mark("Driver status");
  }

  /** Last in the loop: whatever has the drive moves the robot. */
  void drive() {
    drivebase.control().update();
    if (DriverStation.isDisabled()) stopAgitate();
  }

  void startAutonomous() {
    lastAuto = autos.autonomousAction();
    if (lastAuto != null) drivebase.control().request(lastAuto);
  }

  /** Ends the auto if enabling autonomous started one. {@return false if it didn't, so everything should stop} */
  boolean cancelAuto() {
    if (lastAuto == null) return false;
    drivebase.control().cancel(lastAuto);
    return true;
  }

  void cancelAll() {
    lastAuto = null; // or teleop after Test mode would cancel only that old auto, and what Test mode started would carry on
    drivebase.control().cancelAll();
    stopAgitate();
  }

  void pollManualPoseFallback() {
    manualPoseFallback.poll(inputs.driverXbox.getPOV());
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

  void startAgitate() {
    trapdoor.startAgitate();
  }

  void stopAgitate() {
    trapdoor.stopAgitate(inputs.trapdoorHeld());
  }

  void toggleAgitate() {
    if (trapdoor.isAgitating()) {
      stopAgitate();
    } else {
      startAgitate();
    }
  }

  void followTrapdoorTrigger() {
    if (inputs.trapdoorHeld() && !trapdoor.isAgitating() && DriverStation.isEnabled()) {
      trapdoor.openFraction(inputs.trapdoorTriggerFraction());
    }
  }

  void releaseTrapdoor() {
    if (!trapdoor.isAgitating()) {
      trapdoor.reachSetpoint(Constants.TrapDoor.kClosedPosition);
    }
  }
}
