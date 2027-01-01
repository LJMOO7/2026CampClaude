// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.event.BooleanEvent;
import edu.wpi.first.wpilibj.event.EventLoop;
import frc.robot.subsystems.drive.DriveAction;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.util.LoopTiming;
import java.util.function.BooleanSupplier;
import java.util.stream.IntStream;

/** What every button does, the order of one robot loop, and what each mode change stops or starts. */
public class RobotContainer {
  final Superstructure superstructure = new Superstructure();

  private final XboxController driver = superstructure.inputs.driverXbox;

  // Each set of buttons runs in the order it is bound in. A set that isn't polled for a while remembers how its
  // buttons were last seen.
  private final EventLoop simButtons = new EventLoop();
  private final EventLoop testButtons = new EventLoop();
  private final EventLoop teleopButtons = new EventLoop(); // autonomous too
  private final EventLoop beforePather = new EventLoop();
  private final EventLoop afterPather = new EventLoop();

  // D-pad left/right: top speed down/up to the next whole TOP_SPEED_STEP_FEET (1 ft/s). Hold to keep
  // stepping. Shown as Max Speed on the dashboard.
  private double topSpeedStep; // the one being repeated, 0 for none
  private double secondsToNextStep;
  private final Timer sinceStep = new Timer();

  /** Where the robot was when Test mode's Y was pressed. */
  private Translation2d meterStart = Translation2d.kZero;

  public RobotContainer() {
    bindSimButtons();
    bindTestButtons();
    bindTeleopButtons();
    bindModeStarts();
  }

  public SwerveSubsystem drivebase() {
    return superstructure.drivebase;
  }

  /** One robot loop. The order matters: sensors, then buttons, then what they asked for. */
  public void periodic() {
    superstructure.readSensors();
    pollButtons();
    superstructure.updateStatus();
    superstructure.drive();
    if (DriverStation.isDisabled()) {
      topSpeedStep = 0;
    } else {
      repeatTopSpeedStep();
    }
  }

  public void autonomousInit() {
    drivebase().setMotorBrake(true);
    superstructure.startAutonomous();
  }

  public void teleopInit() {
    // Brake again: disabledPeriodic switches to coast after WHEEL_LOCK_TIME.
    drivebase().setMotorBrake(true);
    drivebase().control().stopPathAutoAim();
    // Everything else, such as agitating, carries on from autonomous into teleop.
    if (!superstructure.cancelAuto()) cancelAll();
  }

  public void testInit() {
    drivebase().setMotorBrake(true);
    cancelAll();
  }

  /**
   * Ends whatever Test mode was doing: nobody reads its buttons after this. Runs before the next mode's
   * init, so it can't stop an auto that starts then.
   */
  public void testExit() {
    cancelAll();
  }

  public void disabledInit() {
    drivebase().setMotorBrake(true);
    drivebase().control().stopPathAutoAim();
  }

  /** Once the robot has had time to stop. */
  public void coast() {
    drivebase().setMotorBrake(false);
  }

  private void cancelAll() {
    superstructure.cancelAll();
    topSpeedStep = 0;
  }

  private void stepTopSpeedWhileHeld(BooleanEvent button, double step) {
    onPress(button, () -> {
      drivebase().adjustTopSpeed(step);
      topSpeedStep = step;
      secondsToNextStep = Constants.TOP_SPEED_REPEAT_DELAY;
      sinceStep.restart();
    });
    button.falling().ifHigh(() -> {
      if (topSpeedStep == step) topSpeedStep = 0; // not if the other direction was pressed in this loop
    });
  }

  private void repeatTopSpeedStep() {
    if (topSpeedStep == 0 || !sinceStep.hasElapsed(secondsToNextStep)) return;
    drivebase().adjustTopSpeed(topSpeedStep);
    // A repeat comes one loop after TOP_SPEED_REPEAT_SECONDS, the first one two. Half a loop early, so that
    // rounding can't add another.
    boolean first = secondsToNextStep == Constants.TOP_SPEED_REPEAT_DELAY;
    secondsToNextStep = Constants.TOP_SPEED_REPEAT_SECONDS + (first ? 0.03 : 0.01);
    sinceStep.restart();
  }

  private void pollButtons() {
    var alignment = drivebase().alignment();
    if (drivebase().isPhysicsSimulation()) {
      superstructure.inputs.updateSimDriveInputs();
      simButtons.poll();
      // Warning on the dashboard while fake readings are moving the robot's position.
      alignment.updateFakeVisionAlert();
    }
    // When the driver station first says the alliance, and when it changes: in the sim (the bridge app's
    // Alliance Station) move to that origin corner; on the real robot, while disabled, zero the heading
    // for it like tapping A. See followAllianceChange.
    alignment.followAllianceChange();
    // Two sets of buttons: Test mode's and everything else's. Each is polled only while the Driver
    // Station is in its mode, so switching modes switches the buttons (no robot restart needed).
    if (DriverStation.isTest()) {
      testButtons.poll();
    } else {
      superstructure.pollManualPoseFallback();
      teleopButtons.poll();
    }
    beforePather.poll();
    LoopTiming.mark("Buttons");
    superstructure.pather.poll();
    LoopTiming.mark("Field pather");
    afterPather.poll();
  }

  private void bindModeStarts() {
    var control = drivebase().control();
    new BooleanEvent(beforePather, DriverStation::isTeleopEnabled).rising().ifHigh(control::relock);
    // When autonomous starts, forget any quick turn so it can't turn the robot back afterward. The gyro
    // is not zeroed here: the auto sets the starting pose (heading included) itself.
    new BooleanEvent(afterPather, DriverStation::isAutonomousEnabled).rising().ifHigh(control::headingWasReset);
    // On disable, ask the drive for zero speed. The real robot's motors cut out by themselves, but the
    // sim keeps running them at the last request, so a stick held while disabling kept the sim robot
    // driving.
    new BooleanEvent(afterPather, DriverStation::isDisabled).rising()
        .ifHigh(() -> drivebase().drive(new ChassisSpeeds()));
  }

  private void bindTestButtons() {
    var drivebase = drivebase();
    whileHeld(driver.x(testButtons), new TestAction("Lock wheels", () -> {}, drivebase::lock, () -> false));
    whileHeld(driver.y(testButtons), new TestAction("Drive 1 m",
        () -> meterStart = drivebase.getPose().getTranslation(),
        () -> drivebase.drive(new ChassisSpeeds(0.2, 0, 0)),
        // Outside Test mode nobody reads the button, so letting go wouldn't stop it.
        () -> !DriverStation.isTest() || drivebase.getPose().getTranslation().getDistance(meterStart) > 1.0));
    onPress(driver.start(testButtons), drivebase::zeroGyro);
    whileHeld(driver.back(testButtons), new TestAction("Center wheels", () -> {}, () -> {
      for (var module : drivebase.getSwerveDrive().getModules()) module.setAngle(0.0);
    }, () -> false));
  }

  private void bindSimButtons() {
    var drivebase = drivebase();
    var alignment = drivebase.alignment();
    // Start (+ on a Switch controller): put the robot in the middle of your alliance zone, on the hub's
    // line, facing the hub.
    onPress(driver.start(simButtons),
        () -> alignment.resetHeading(() -> drivebase.resetOdometry(alignment.zoneCenterPose())));
    // X: pretend a camera saw the robot at (3, 3) facing 65 degrees. Sim only, since on the real robot it
    // would throw off the robot's position. Hold X for FAKE_VISION_CLEAR_HOLD_SECONDS: remove all fake
    // readings, including the one this press added. (Keyboard: C is X when the keyboard drives.)
    onPress(driver.x(simButtons), () -> alignment.resetHeading(drivebase::addFakeVisionReading));
    onPress(driver.x(simButtons).debounce(Constants.FAKE_VISION_CLEAR_HOLD_SECONDS),
        () -> alignment.resetHeading(drivebase::removeFakeVisionReadings));
  }

  /** Every button of teleop and autonomous. The order matters where two act on the same thing. */
  private void bindTeleopButtons() {
    var drivebase = drivebase();
    var alignment = drivebase.alignment();
    onPress(driver.y(teleopButtons), superstructure::toggleSlowSpeed);
    // D-pad down: turn to the next field heading of 0, 90, 180 or 270 degrees. One press:
    // counterclockwise (starts once the double-press window, QUICK_TURN_DOUBLE_PRESS_SECONDS, passes).
    // Double press: clockwise. It then holds that heading, and the next press turns on from there. The
    // left stick still drives; moving the right stick or starting auto aim stops it. Down-left and
    // down-right count too: a quick press often lands on a diagonal.
    onPress(dpadAt(135, 180, 225), drivebase.control()::quickTurnPressed);
    stepTopSpeedWhileHeld(dpadAt(270), -Constants.TOP_SPEED_STEP_FEET);
    stepTopSpeedWhileHeld(dpadAt(90), Constants.TOP_SPEED_STEP_FEET);
    // The further-pressed left trigger wins. Agitation takes priority until released or toggled off.
    onPress(driver.leftBumper(teleopButtons), superstructure::toggleAgitate);
    teleopButtons.bind(superstructure::followTrapdoorTrigger);
    new BooleanEvent(teleopButtons, superstructure.inputs::trapdoorHeld).falling()
        .ifHigh(superstructure::releaseTrapdoor); // while disabled too
    var operatorAgitate = new BooleanEvent(teleopButtons, superstructure.inputs::operatorAgitateHeld);
    onPress(operatorAgitate, superstructure::startAgitate);
    operatorAgitate.falling().ifHigh(() -> {
      if (DriverStation.isEnabled()) superstructure.stopAgitate();
    });
    // Zero facing away from the driver. On red alliance that is 180 degrees, so plain zeroGyro() would
    // flip field-relative driving. Also drops any heading the D-pad quick turn was holding, so the robot
    // stays facing where it is instead of turning back.
    onPress(driver.a(teleopButtons), () -> alignment.resetHeading(drivebase::zeroGyroWithAlliance));
    // Hold A for RESET_POSE_HOLD_SECONDS: also move to your alliance's origin corner (originCornerPose).
    // In the sim the robot teleports there; on the real robot only the code's position changes, so put the
    // robot in that corner first.
    onPress(driver.a(teleopButtons).debounce(Constants.RESET_POSE_HOLD_SECONDS),
        () -> alignment.resetHeading(() -> drivebase.resetOdometry(alignment.originCornerPose())));
    // Back (- on a Switch controller): toggle pose-only driving, to fix the robot's position by hand when
    // it's lost (no AprilTags to correct it). The wheels stay stopped and the sticks slide and turn only
    // the position on the field: line the robot on the Field tile up with where it really is, then press
    // Back again to drive normally from there. In the sim it drives normally (there's no real robot to line
    // up with). No keyboard key.
    onPress(driver.back(teleopButtons), alignment::togglePoseOnly);
    // Toggle the whole operator controller on/off (driving and trapdoor).
    onPress(dpadAt(0), superstructure.inputs::toggleOperator);
    // Defense lock (toggle): turn the wheels into an X and hold them so other robots can't push this one.
    // Press again to unlock: the wheels straighten and the sticks drive again. While locked, nothing else
    // gets the drive, so the sticks do nothing. Xbox B = right face button (A on a Switch controller).
    // Disabling while locked ends it, but the lock is remembered: the wheels stay in the X (the motors are
    // off) and the tile keeps showing Locked until the motors coast 10 s later (setMotorBrake). The next
    // teleop enable locks again.
    onPress(driver.b(teleopButtons), drivebase.control()::toggleXLock);
  }

  /** Runs the action once per press, with the robot enabled. A press while disabled is used up and does nothing. */
  private static void onPress(BooleanEvent button, Runnable action) {
    button.rising().ifHigh(() -> {
      if (DriverStation.isEnabled()) action.run();
    });
  }

  /** Gives the drive to the action on a press and takes it back on release, enabled or not. */
  private void whileHeld(BooleanEvent button, DriveAction action) {
    onPress(button, () -> drivebase().control().request(action));
    button.falling().ifHigh(() -> drivebase().control().cancel(action));
  }

  /** The D-pad at one of these angles, unless it is moving the robot's position by hand. */
  private BooleanEvent dpadAt(int... angles) {
    return new BooleanEvent(teleopButtons, () -> superstructure.normalDpadAvailable()
        && IntStream.of(angles).anyMatch(angle -> angle == driver.getPOV()));
  }

  /** A Test mode button that takes the drive while held. It leaves the wheels at their last request. */
  private record TestAction(String name, Runnable onPress, Runnable everyLoop, BooleanSupplier finished)
      implements DriveAction {
    @Override
    public void start() {
      onPress.run();
    }

    @Override
    public void update() {
      everyLoop.run();
    }

    @Override
    public boolean done() {
      return finished.getAsBoolean();
    }

    @Override
    public void end(boolean interrupted) {}
  }
}
