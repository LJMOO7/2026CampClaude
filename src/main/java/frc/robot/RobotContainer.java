// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.subsystems.drive.DriveAction;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.util.LoopTiming;
import java.util.function.BooleanSupplier;
import java.util.stream.IntStream;

/** What every button does, the order of one robot loop, and what each mode change stops or starts. */
public class RobotContainer {
  final Superstructure superstructure = new Superstructure();

  private final XboxController driver = superstructure.inputs.driverXbox;

  private final Button simStart = new Button(driver::getStartButton);
  private final Button simX = new Button(driver::getXButton);
  private final Button simXHeld = held(Constants.FAKE_VISION_CLEAR_HOLD_SECONDS, driver::getXButton);
  private final Button testLock = new Button(driver::getXButton);
  private final Button testDrive = new Button(driver::getYButton);
  private final Button testStart = new Button(driver::getStartButton);
  private final Button testCenter = new Button(driver::getBackButton);
  private final Button slowSpeed = new Button(driver::getYButton);
  private final Button quickTurn = new Button(dpadAt(135, 180, 225));
  private final Button agitateToggle = new Button(driver::getLeftBumperButton);
  private final Button trapdoorTrigger = new Button(superstructure.inputs::trapdoorHeld);
  private final Button operatorAgitate = new Button(superstructure.inputs::operatorAgitateHeld);
  private final Button zeroHeading = new Button(driver::getAButton);
  private final Button zeroHeadingHeld = held(Constants.RESET_POSE_HOLD_SECONDS, driver::getAButton);
  private final Button poseOnly = new Button(driver::getBackButton);
  private final Button operatorToggle = new Button(dpadAt(0));
  private final Button xLock = new Button(driver::getBButton);
  private final Button teleopStarted = new Button(DriverStation::isTeleopEnabled);
  private final Button autonomousStarted = new Button(DriverStation::isAutonomousEnabled);
  private final Button disabledStarted = new Button(DriverStation::isDisabled);

  // D-pad left/right: top speed down/up to the next whole TOP_SPEED_STEP_FEET (1 ft/s). Hold to keep
  // stepping. Shown as Max Speed on the dashboard.
  private final RepeatWhileHeld slower = new RepeatWhileHeld(dpadAt(270),
      () -> drivebase().adjustTopSpeed(-Constants.TOP_SPEED_STEP_FEET));
  private final RepeatWhileHeld faster = new RepeatWhileHeld(dpadAt(90),
      () -> drivebase().adjustTopSpeed(Constants.TOP_SPEED_STEP_FEET));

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
      stopRepeating();
    } else {
      slower.update();
      faster.update();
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
    stopRepeating();
  }

  private void stopRepeating() {
    slower.cancel();
    faster.cancel();
  }

  private void pollButtons() {
    var control = drivebase().control();
    var alignment = drivebase().alignment();
    if (drivebase().isPhysicsSimulation()) {
      superstructure.inputs.updateSimDriveInputs();
      pollSimButtons();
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
      pollTestButtons();
    } else {
      pollTeleopButtons();
    }
    if (teleopStarted.poll().started()) control.relock();
    LoopTiming.mark("Buttons");
    superstructure.pather.poll();
    LoopTiming.mark("Field pather");
    // When autonomous starts, forget any quick turn so it can't turn the robot back afterward. The gyro
    // is not zeroed here: the auto sets the starting pose (heading included) itself.
    if (autonomousStarted.poll().started()) control.headingWasReset();
    // On disable, ask the drive for zero speed. The real robot's motors cut out by themselves, but the
    // sim keeps running them at the last request, so a stick held while disabling kept the sim robot
    // driving.
    if (disabledStarted.poll().started()) drivebase().drive(new ChassisSpeeds());
  }

  private void pollTestButtons() {
    var actions = drivebase().testActions();
    whileHeld(testLock, actions.lockWheels);
    whileHeld(testDrive, actions.driveOneMeter);
    if (testStart.poll().pressed()) drivebase().zeroGyro();
    whileHeld(testCenter, actions.centerWheels);
  }

  /** Gives the drive to the action on a press and takes it back on release. */
  private void whileHeld(Button button, DriveAction action) {
    if (button.poll().pressed()) drivebase().control().request(action);
    if (button.released()) drivebase().control().cancel(action);
  }

  private void pollSimButtons() {
    var drivebase = drivebase();
    var alignment = drivebase.alignment();
    // Start (+ on a Switch controller): put the robot in the middle of your alliance zone, on the hub's
    // line, facing the hub.
    if (simStart.poll().pressed()) {
      alignment.resetHeading(() -> drivebase.resetOdometry(alignment.zoneCenterPose()));
    }
    // X: pretend a camera saw the robot at (3, 3) facing 65 degrees. Sim only, since on the real robot it
    // would throw off the robot's position. Hold X for FAKE_VISION_CLEAR_HOLD_SECONDS: remove all fake
    // readings, including the one this press added. (Keyboard: C is X when the keyboard drives.)
    if (simX.poll().pressed()) alignment.resetHeading(drivebase::addFakeVisionReading);
    if (simXHeld.poll().pressed()) alignment.resetHeading(drivebase::removeFakeVisionReadings);
  }

  /** Every button of teleop and autonomous. The order matters where two act on the same thing. */
  private void pollTeleopButtons() {
    var drivebase = drivebase();
    var alignment = drivebase.alignment();
    superstructure.pollManualPoseFallback();
    if (slowSpeed.poll().pressed()) superstructure.toggleSlowSpeed();
    // D-pad down: turn to the next field heading of 0, 90, 180 or 270 degrees. One press:
    // counterclockwise (starts once the double-press window, QUICK_TURN_DOUBLE_PRESS_SECONDS, passes).
    // Double press: clockwise. It then holds that heading, and the next press turns on from there. The
    // left stick still drives; moving the right stick or starting auto aim stops it. Down-left and
    // down-right count too: a quick press often lands on a diagonal.
    if (quickTurn.poll().pressed()) drivebase.control().quickTurnPressed();
    slower.poll();
    faster.poll();
    // The further-pressed left trigger wins. Agitation takes priority until released or toggled off.
    if (agitateToggle.poll().pressed()) superstructure.toggleAgitate();
    superstructure.followTrapdoorTrigger();
    if (trapdoorTrigger.poll().released()) superstructure.releaseTrapdoor(); // while disabled too
    if (operatorAgitate.poll().pressed()) superstructure.startAgitate();
    if (operatorAgitate.released() && DriverStation.isEnabled()) superstructure.stopAgitate();
    // Zero facing away from the driver. On red alliance that is 180 degrees, so plain zeroGyro() would
    // flip field-relative driving. Also drops any heading the D-pad quick turn was holding, so the robot
    // stays facing where it is instead of turning back.
    if (zeroHeading.poll().pressed()) alignment.resetHeading(drivebase::zeroGyroWithAlliance);
    // Hold A for RESET_POSE_HOLD_SECONDS: also move to your alliance's origin corner (originCornerPose).
    // In the sim the robot teleports there; on the real robot only the code's position changes, so put the
    // robot in that corner first.
    if (zeroHeadingHeld.poll().pressed()) {
      alignment.resetHeading(() -> drivebase.resetOdometry(alignment.originCornerPose()));
    }
    // Back (- on a Switch controller): toggle pose-only driving, to fix the robot's position by hand when
    // it's lost (no AprilTags to correct it). The wheels stay stopped and the sticks slide and turn only
    // the position on the field: line the robot on the Field tile up with where it really is, then press
    // Back again to drive normally from there. In the sim it drives normally (there's no real robot to line
    // up with). No keyboard key.
    if (poseOnly.poll().pressed()) alignment.togglePoseOnly();
    // Toggle the whole operator controller on/off (driving and trapdoor).
    if (operatorToggle.poll().pressed()) superstructure.inputs.toggleOperator();
    // Defense lock (toggle): turn the wheels into an X and hold them so other robots can't push this one.
    // Press again to unlock: the wheels straighten and the sticks drive again. While locked, nothing else
    // gets the drive, so the sticks do nothing. Xbox B = right face button (A on a Switch controller).
    // Disabling while locked ends it, but the lock is remembered: the wheels stay in the X (the motors are
    // off) and the tile keeps showing Locked until the motors coast 10 s later (setMotorBrake). The next
    // teleop enable locks again.
    if (xLock.poll().pressed()) drivebase.control().toggleXLock();
  }

  /** On once the button has been held this long. */
  private static Button held(double seconds, BooleanSupplier down) {
    var debounce = new Debouncer(seconds);
    return new Button(() -> debounce.calculate(down.getAsBoolean()));
  }

  /** The D-pad at one of these angles, unless it is moving the robot's position by hand. */
  private BooleanSupplier dpadAt(int... angles) {
    return () -> superstructure.normalDpadAvailable()
        && IntStream.of(angles).anyMatch(angle -> angle == driver.getPOV());
  }
}
