// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.event.EventLoop;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.drive.ActionCommand;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.util.LoopTiming;

/** Wires controller events to robot actions and exposes the robot lifecycle hooks. */
public class RobotContainer {
  final RobotCoordinator coordinator = new RobotCoordinator();

  public RobotContainer() {
    configureBindings();
    coordinator.installPeriodicCallbacks();
  }

  public SwerveSubsystem drivebase() {
    return coordinator.drivebase;
  }

  public Command getAutonomousCommand() {
    var auto = coordinator.autos.autonomousAction();
    return auto == null ? null : new ActionCommand(drivebase(), auto);
  }

  Command startAutoCommand() {
    return new ActionCommand(drivebase(), coordinator.autos.start());
  }

  public void stopPathAutoAim() {
    drivebase().control().stopPathAutoAim();
  }

  public void setMotorBrake(boolean brake) {
    drivebase().setMotorBrake(brake);
  }

  /**
   * Runs {@code action} once right away, then, if the button is still held after
   * Constants.TOP_SPEED_REPEAT_DELAY, again every Constants.TOP_SPEED_REPEAT_SECONDS (like holding a
   * key). Use with whileTrue.
   */
  private static Command repeatWhileHeld(Runnable action) {
    return Commands.sequence(
        Commands.runOnce(action),
        Commands.waitSeconds(Constants.TOP_SPEED_REPEAT_DELAY),
        Commands.sequence(
            Commands.runOnce(action),
            Commands.waitSeconds(Constants.TOP_SPEED_REPEAT_SECONDS)).repeatedly());
  }

  private void configureBindings() {
    var drivebase = coordinator.drivebase;
    var driverXbox = coordinator.inputs.driverXbox;
    var control = drivebase.control();
    var alignment = drivebase.alignment();
    var buttons = CommandScheduler.getInstance().getDefaultButtonLoop();
    drivebase.setDefaultCommand(coordinator.driverDriveCommand());
    if (drivebase.isPhysicsSimulation()) {
      buttons.bind(coordinator.inputs::updateSimDriveInputs);
      // Start (+ on a Switch controller): put the robot in the middle of your alliance zone, on the
      // hub's line, facing the hub.
      driverXbox.start().onTrue(alignment.resettingHeading(() -> drivebase.resetOdometry(alignment.zoneCenterPose())));
      // X: pretend a camera saw the robot at (3, 3) facing 65 degrees. Sim only, since on the real robot
      // it would throw off the robot's position. Hold X for FAKE_VISION_CLEAR_HOLD_SECONDS: remove all
      // fake readings, including the one this press added. (Keyboard: C is X when the keyboard drives.)
      driverXbox.x().onTrue(alignment.resettingHeading(drivebase::addFakeVisionReading));
      driverXbox.x().debounce(Constants.FAKE_VISION_CLEAR_HOLD_SECONDS)
          .onTrue(alignment.resettingHeading(drivebase::removeFakeVisionReadings));
      // Warning on the dashboard while fake readings are moving the robot's position.
      buttons.bind(alignment::updateFakeVisionAlert);
    }
    // When the driver station first says the alliance, and when it changes: in the sim (the bridge app's
    // Alliance Station) move to that origin corner; on the real robot, while disabled, zero the heading
    // for it like tapping A. See followAllianceChange.
    buttons.bind(alignment::followAllianceChange);
    // Two sets of buttons: Test mode's and everything else's. Each is polled only while the Driver
    // Station is in its mode, so switching modes switches the buttons (no robot restart needed).
    EventLoop testLoop = new EventLoop();
    EventLoop teleopLoop = new EventLoop();
    buttons.bind(() -> (DriverStation.isTest() ? testLoop : teleopLoop).poll());
    {
      driverXbox.x(testLoop).whileTrue(Commands.runOnce(drivebase::lock, drivebase).repeatedly());
      driverXbox.y(testLoop).whileTrue(drivebase.driveToDistanceCommand(1.0, 0.2));
      driverXbox.start(testLoop).onTrue(Commands.runOnce(drivebase::zeroGyro));
      driverXbox.back(testLoop).whileTrue(drivebase.centerModulesCommand());
      driverXbox.rightBumper(testLoop).onTrue(Commands.none());
    }
    {
      teleopLoop.bind(coordinator::pollManualPoseFallback);
      driverXbox.y(teleopLoop).onTrue(Commands.runOnce(coordinator::toggleSlowSpeed));

      // D-pad down: turn to the next field heading of 0, 90, 180 or 270 degrees. One press:
      // counterclockwise (starts once the double-press window, QUICK_TURN_DOUBLE_PRESS_SECONDS, passes).
      // Double press: clockwise. It then holds that heading, and the next press turns on from there. The
      // left stick still drives; moving the right stick or starting auto aim stops it. Down-left and
      // down-right count too: a quick press often lands on a diagonal.
      new Trigger(teleopLoop, () -> {
        int pov = driverXbox.getHID().getPOV();
        return coordinator.normalDpadAvailable() && (pov == 135 || pov == 180 || pov == 225);
      }).onTrue(Commands.runOnce(control::quickTurnPressed));

      // D-pad left/right: top speed down/up to the next whole TOP_SPEED_STEP_FEET (1 ft/s). Hold to keep
      // stepping: after TOP_SPEED_REPEAT_DELAY, every TOP_SPEED_REPEAT_SECONDS. Shown as Max Speed on
      // the dashboard.
      driverXbox.pov(0, 270, teleopLoop).and(coordinator::normalDpadAvailable)
          .whileTrue(repeatWhileHeld(
              () -> drivebase.adjustTopSpeed(-Constants.TOP_SPEED_STEP_FEET)));
      driverXbox.pov(0, 90, teleopLoop).and(coordinator::normalDpadAvailable)
          .whileTrue(repeatWhileHeld(
              () -> drivebase.adjustTopSpeed(Constants.TOP_SPEED_STEP_FEET)));

      // The further-pressed left trigger wins. Agitation takes priority until released or toggled off.
      Trigger trapdoorHeld = new Trigger(teleopLoop, coordinator.inputs::trapdoorHeld);
      driverXbox.leftBumper(teleopLoop).onTrue(Commands.runOnce(coordinator::toggleAgitate));
      teleopLoop.bind(coordinator::followTrapdoorTrigger);
      trapdoorHeld.onFalse(Commands.runOnce(coordinator::releaseTrapdoor).ignoringDisable(true));
      new Trigger(teleopLoop, coordinator.inputs::operatorAgitateHeld)
          .onTrue(Commands.runOnce(coordinator::startAgitate))
          .onFalse(Commands.runOnce(coordinator::stopAgitate));
      // Zero facing away from the driver. On red alliance that is 180 degrees, so plain zeroGyro() would
      // flip field-relative driving. Also drops any heading the D-pad quick turn was holding, so the
      // robot stays facing where it is instead of turning back.
      driverXbox.a(teleopLoop).onTrue(alignment.resettingHeading(drivebase::zeroGyroWithAlliance));
      // Hold A for RESET_POSE_HOLD_SECONDS: also move to your alliance's origin corner
      // (originCornerPose). In the sim the robot teleports there; on the real robot only the code's
      // position changes, so put the robot in that corner first.
      driverXbox.a(teleopLoop).debounce(Constants.RESET_POSE_HOLD_SECONDS).onTrue(alignment.resettingHeading(
          () -> drivebase.resetOdometry(alignment.originCornerPose())));
      driverXbox.start(teleopLoop).whileTrue(Commands.none());
      // Back (- on a Switch controller): toggle pose-only driving, to fix the robot's position by hand
      // when it's lost (no AprilTags to correct it). The wheels stay stopped and the sticks slide and
      // turn only the position on the field: line the robot on the Field tile up with where it really
      // is, then press Back again to drive normally from there. In the sim it drives normally (there's
      // no real robot to line up with). No keyboard key.
      driverXbox.back(teleopLoop).onTrue(Commands.runOnce(alignment::togglePoseOnly));
      // Toggle the whole operator controller on/off (driving and trapdoor).
      driverXbox.pov(0, 0, teleopLoop).and(coordinator::normalDpadAvailable)
          .onTrue(Commands.runOnce(coordinator.inputs::toggleOperator));
      // Defense lock (toggle): turn the wheels into an X and hold them so other robots can't push this
      // one. Press again to unlock: the wheels straighten and the sticks drive again. While locked, this
      // command owns the drivebase, so the sticks do nothing. Xbox B = right face button (A on a Switch
      // controller). Disabling while locked ends this command, but the lock is remembered: the wheels
      // stay in the X (the motors are off) and the tile keeps showing Locked until the motors coast 10 s
      // later (setMotorBrake). The next teleop enable locks again.
      driverXbox.b(teleopLoop).toggleOnTrue(control.xLockCommand());
      RobotModeTriggers.teleop().onTrue(Commands.runOnce(control::restoreXLock));
      buttons.bind(() -> {
        LoopTiming.mark("Buttons");
        coordinator.pather.poll();
        LoopTiming.mark("Field pather");
      });
    }

    // When autonomous starts, forget any quick turn so it can't turn the robot back afterward. The gyro
    // is not zeroed here: the auto sets the starting pose (heading included) itself.
    RobotModeTriggers.autonomous().onTrue(Commands.runOnce(control::headingWasReset));
    // On disable, ask the drive for zero speed. The real robot's motors cut out by themselves, but the
    // sim keeps running them at the last request, so a stick held while disabling kept the sim robot
    // driving.
    RobotModeTriggers.disabled().onTrue(Commands.runOnce(() -> drivebase.drive(new ChassisSpeeds()))
        .ignoringDisable(true));
  }
}
