package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.assertFalse;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Drives the real RobotContainer with a simulated driver controller. */
class AgitateDoubleTapTest {
  static XboxControllerSim driver;
  static RobotContainer container;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setTest(false);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    container = new RobotContainer();
    driver = new XboxControllerSim(0);
    driver.setPOV(-1); // D-pad released (sim defaults to 0 = up, which toggles the operator off)
  }

  /** One robot loop: 20 ms of time, new joystick data, scheduler run. */
  static void step(int loops) {
    for (int i = 0; i < loops; i++) {
      SimHooks.stepTiming(0.02);
      DriverStationSim.notifyNewData();
      edu.wpi.first.wpilibj.DriverStation.refreshData();
      CommandScheduler.getInstance().run();
    }
  }

  static boolean agitating() { return SmartDashboard.getBoolean("TrapDoor/Agitating", false); }
  static double setpoint() { return SmartDashboard.getNumber("TrapDoor/Setpoint", 99); }

  // 40 ms down, 40 ms up: presses start 80 ms apart, inside the double-tap window.
  static void tapLeftTrigger() {
    driver.setLeftTriggerAxis(1); step(2);
    driver.setLeftTriggerAxis(0); step(2);
  }

  @Test
  void doubleTapStartsAndNextPressStops() {
    step(5);
    assertFalse(agitating(), "not agitating at start");
    // Single press: open while held, closed after release, no agitating.
    driver.setLeftTriggerAxis(1); step(3);
    assertEquals(Constants.TrapDoor.kOpenPosition, setpoint(), 1e-9, "single press opens");
    driver.setLeftTriggerAxis(0); step(3);
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "release closes");
    assertFalse(agitating(), "single press doesn't agitate");
    step(50); // wait past the double-tap window
    tapLeftTrigger();
    tapLeftTrigger();
    step(2);
    System.out.println("after double tap: agitating=" + agitating() + " setpoint=" + setpoint());
    assertTrue(agitating(), "double tap should start agitating");
    double a = setpoint();
    step(10);
    System.out.println("200ms later: setpoint=" + setpoint());
    assertTrue(agitating(), "keeps agitating after the trigger is released");
    tapLeftTrigger();
    step(2);
    System.out.println("after stop press: agitating=" + agitating() + " setpoint=" + setpoint());
    assertFalse(agitating(), "next press should stop agitating");
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "closes when left trigger not held");
  }

  @Test
  void rightTriggerAimsAtHubOnlyInAllianceZone() {
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Blue1);
    step(2);
    var drive = drivebase();
    // In the blue alliance zone, facing +x; the blue hub is up and to the left -> turn left (+omega).
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(2, 2, edu.wpi.first.math.geometry.Rotation2d.kZero));
    driver.setRightTriggerAxis(1); step(2);
    double omegaIn = container.driveWithHubAim.get().omegaRadiansPerSecond;
    System.out.println("in zone, trigger held: omega=" + omegaIn
        + " aiming=" + SmartDashboard.getBoolean("Aim/Aiming", false));
    assertTrue(omegaIn > 0.01, "should turn toward the hub");
    // Outside the zone (past the hub): no aiming.
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(8, 2, edu.wpi.first.math.geometry.Rotation2d.kZero));
    step(2);
    double omegaOut = container.driveWithHubAim.get().omegaRadiansPerSecond;
    System.out.println("out of zone, trigger held: omega=" + omegaOut);
    assertEquals(0, omegaOut, 1e-9, "no aiming outside the alliance zone");
    // In zone, trigger released: no aiming.
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(2, 2, edu.wpi.first.math.geometry.Rotation2d.kZero));
    driver.setRightTriggerAxis(0); step(2);
    assertEquals(0, container.driveWithHubAim.get().omegaRadiansPerSecond, 1e-9, "no aiming without the trigger");

    // Straddling the zone line: keeps aiming until the whole robot is past it.
    double line = Constants.Field.ALLIANCE_ZONE_DEPTH;
    double half = Constants.ROBOT_LENGTH_WITH_BUMPERS / 2;
    driver.setRightTriggerAxis(1);
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(line + half - 0.05, 2,
        edu.wpi.first.math.geometry.Rotation2d.kZero)); // back bumper 5 cm inside the zone
    step(2);
    assertTrue(SmartDashboard.getBoolean("Aim/Aiming", false), "aims while part of the robot is in the zone");
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(line + half + 0.10, 2,
        edu.wpi.first.math.geometry.Rotation2d.kZero)); // whole robot 10 cm past the line (beyond the few-cm exit margin)
    step(2);
    assertFalse(SmartDashboard.getBoolean("Aim/Aiming", false), "stops once the whole robot is past the line");

    // Red: zone line is measured from the red wall.
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Red1);
    step(2);
    double redLine = Constants.Field.LENGTH - line;
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(redLine - half + 0.05, 2,
        edu.wpi.first.math.geometry.Rotation2d.kZero)); // front bumper 5 cm inside the red zone
    step(2);
    assertTrue(SmartDashboard.getBoolean("Aim/Aiming", false), "red: aims while part of the robot is in the zone");
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(redLine - half - 0.10, 2,
        edu.wpi.first.math.geometry.Rotation2d.kZero)); // whole robot 10 cm out of the red zone
    step(2);
    assertFalse(SmartDashboard.getBoolean("Aim/Aiming", false), "red: stops once the whole robot is out");
    driver.setRightTriggerAxis(0);
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Blue1);
    step(2);
  }

  @Test
  void operatorRightTriggerAgitatesWhileHeld() {
    XboxControllerSim operator = new XboxControllerSim(1);
    step(60); // past any double-tap window from other tests
    assertFalse(agitating(), "not agitating at start");
    operator.setRightTriggerAxis(1); step(2);
    assertTrue(agitating(), "operator right trigger press starts agitating");
    step(10);
    assertTrue(agitating(), "keeps agitating while held");
    operator.setRightTriggerAxis(0); step(2);
    assertFalse(agitating(), "release stops it");
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "closes when no left trigger is held");

    // Operator left trigger: hold opens, but a double-tap doesn't agitate.
    step(60);
    operator.setLeftTriggerAxis(1); step(2);
    assertEquals(Constants.TrapDoor.kOpenPosition, setpoint(), 1e-9, "operator left trigger opens");
    operator.setLeftTriggerAxis(0); step(2);
    operator.setLeftTriggerAxis(1); step(2);
    operator.setLeftTriggerAxis(0); step(2);
    assertFalse(agitating(), "operator left double-tap doesn't agitate");
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "closes on release");
    // Operator left press still stops agitating.
    // Holding left while right agitates: releasing right leaves it open.
    operator.setLeftTriggerAxis(1); step(2);
    operator.setRightTriggerAxis(1); step(2);
    assertTrue(agitating(), "agitates with left held too");
    operator.setRightTriggerAxis(0); step(2);
    assertFalse(agitating(), "release right stops it");
    assertEquals(Constants.TrapDoor.kOpenPosition, setpoint(), 1e-9, "stays open while left is held");
    operator.setLeftTriggerAxis(0); step(2);
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "closes when left is released");

    // Driver's right trigger is auto aim only: no agitate.
    step(60);
    driver.setRightTriggerAxis(1); step(2);
    driver.setRightTriggerAxis(0); step(2);
    assertFalse(agitating(), "driver right trigger doesn't agitate");
  }

  static double maxSpeed() { return SmartDashboard.getNumber("swerve/Max Speed (ft per s)", -1); }

  static void pressPov(int angle) {
    driver.setPOV(angle); step(2);
    driver.setPOV(-1); step(2);
  }

  static void pressY() {
    driver.setYButton(true); step(2); driver.setYButton(false); step(2);
  }

  @Test
  void dpadLeftRightChangesTopSpeed() {
    step(3);
    assertEquals(15, maxSpeed(), 0.001, "starts at MAX_SPEED");
    pressPov(270);
    assertEquals(14, maxSpeed(), 0.001, "left: down 1");
    for (int i = 0; i < 15; i++) pressPov(270);
    assertEquals(3, maxSpeed(), 0.001, "never below 3");
    for (int i = 0; i < 11; i++) pressPov(90);
    assertEquals(14, maxSpeed(), 0.001, "right: up 1 each");

    // Slow mode (Y) starts at 20% of fast: 2.8. D-pad goes to the next whole ft/s.
    pressY();
    assertEquals(2.8, maxSpeed(), 0.001, "slow mode = 20% of 14");
    pressPov(90);
    assertEquals(3, maxSpeed(), 0.001, "slow: 2.8 up -> 3");
    pressPov(90);
    assertEquals(4, maxSpeed(), 0.001, "slow: 3 up -> 4");
    pressY(); pressY(); // back to fast and slow again: 2.8
    assertEquals(2.8, maxSpeed(), 0.001, "slow restarts at 20% of fast");
    pressPov(270);
    assertEquals(2, maxSpeed(), 0.001, "slow: 2.8 down -> 2");
    pressPov(270);
    assertEquals(1, maxSpeed(), 0.001, "slow: 2 down -> 1");
    pressPov(270);
    assertEquals(1, maxSpeed(), 0.001, "slow: never below 1");
    for (int i = 0; i < 20; i++) pressPov(90);
    assertEquals(14, maxSpeed(), 0.001, "slow: can't go past the fast speed");
    // Back to fast: unchanged by slow-mode steps.
    pressY();
    assertEquals(14, maxSpeed(), 0.001, "fast mode back to 14");
    pressPov(90);
    pressPov(90);
    assertEquals(15, maxSpeed(), 0.001, "never above MAX_SPEED");
  }

  @Test
  void holdingDpadKeepsStepping() {
    step(3);
    SmartDashboard.putNumber("swerve/Max Speed (ft per s)", 15); step(2);
    assertEquals(15, maxSpeed(), 0.001, "starts at 15");
    // Hold left 0.3 s: just the first step (still in the delay).
    driver.setPOV(270); step(15);
    assertEquals(14, maxSpeed(), 0.001, "one step during the delay");
    // Keep holding to 1.0 s total: delay ends at 0.4 s, then a step about every 0.1 s.
    step(35);
    System.out.println("after holding left 1 s: " + maxSpeed());
    assertTrue(maxSpeed() <= 10 && maxSpeed() >= 7, "keeps stepping while held (about every 0.1 s): " + maxSpeed());
    driver.setPOV(-1); step(2);
    double released = maxSpeed();
    step(20);
    assertEquals(released, maxSpeed(), 0.001, "stops when released");
    // Holding right climbs back up and stops at 15.
    driver.setPOV(90); step(150);
    assertEquals(15, maxSpeed(), 0.001, "hold right: up to 15 and stops");
    driver.setPOV(-1); step(2);
  }

  @Test
  void turnSpeedScalesWithMaxSpeed() {
    var swerve = drivebase().getSwerveDrive();
    step(3);
    SmartDashboard.putNumber("swerve/Max Speed (ft per s)", 15); step(2);
    double fullTurn = swerve.getMaximumChassisAngularVelocity();
    System.out.println("full turn speed (rad/s): " + fullTurn);
    SmartDashboard.putNumber("swerve/Max Speed (ft per s)", 7.5); step(2);
    assertEquals(fullTurn / 2, swerve.getMaximumChassisAngularVelocity(), 1e-6, "half speed -> half turn speed");
    pressPov(270); // 7.5 -> 7
    assertEquals(fullTurn * 7 / 15, swerve.getMaximumChassisAngularVelocity(), 1e-6, "D-pad changes turn speed too");
    pressY(); // slow: 20% of 7 = 1.4
    assertEquals(fullTurn * 1.4 / 15, swerve.getMaximumChassisAngularVelocity(), 1e-6, "slow mode scales the same way");
    pressY();
    SmartDashboard.putNumber("swerve/Max Speed (ft per s)", 15); step(2);
    assertEquals(fullTurn, swerve.getMaximumChassisAngularVelocity(), 1e-6, "full speed -> full turn speed");
  }

  @Test
  void typingMaxSpeedOnTheDashboardSetsIt() {
    step(3);
    // Like Elastic's submit button: write the value to the same key.
    SmartDashboard.putNumber("swerve/Max Speed (ft per s)", 9); step(2);
    assertEquals(9, maxSpeed(), 0.001, "typed speed is used");
    step(5);
    assertEquals(9, maxSpeed(), 0.001, "and stays");
    SmartDashboard.putNumber("swerve/Max Speed (ft per s)", 40); step(2);
    assertEquals(15, maxSpeed(), 0.001, "too high: MAX_SPEED");
    SmartDashboard.putNumber("swerve/Max Speed (ft per s)", 0.5); step(2);
    assertEquals(3, maxSpeed(), 0.001, "too low: minimum");
    // Fast at 3: slow mode would be 0.6, but never goes below 1.
    pressY();
    assertEquals(1, maxSpeed(), 0.001, "slow mode never below 1");
    pressY();
    assertEquals(3, maxSpeed(), 0.001, "fast back to 3");
    SmartDashboard.putNumber("swerve/Max Speed (ft per s)", 15); step(2);
    assertEquals(15, maxSpeed(), 0.001, "back to 15");
  }

  // Every dashboard value the controls can change.
  static final String[] INPUT_KEYS = {
      "Operator/Overridden", "Operator/Enabled", "Aim/Trigger Held", "Aim/Aiming",
      "Drive/Speed", "Drive/Locked", "Drive/Turn Rate (deg per s)", "Aim/Lead Error (deg)",
      "swerve/Max Speed (ft per s)", "TrapDoor/Open", "TrapDoor/Agitating", "TrapDoor/Setpoint",
      "Robot/Pose"};

  static java.util.Map<String, String> snapshot() {
    var table = NetworkTableInstance.getDefault().getTable("SmartDashboard");
    var values = new java.util.TreeMap<String, String>();
    for (String key : INPUT_KEYS) {
      var v = table.getEntry(key).getValue();
      values.put(key, v.isValid() ? String.valueOf(v.getValue()) : "unset");
    }
    var pose = drivebase().getPose();
    // To the nearest cm and degree: the sim gyro wanders a few hundredths of a degree
    // on its own, with no input at all.
    values.put("Robot/Pose", Math.round(pose.getX() * 100) + " cm, " + Math.round(pose.getY() * 100) + " cm, "
        + Math.round(pose.getRotation().getDegrees()) + " deg");
    return values;
  }

  static void pressEverything(XboxControllerSim pad, boolean held) {
    double axis = held ? 1 : 0;
    pad.setLeftX(axis); pad.setLeftY(axis); pad.setRightX(axis);
    pad.setLeftTriggerAxis(axis); pad.setRightTriggerAxis(axis);
    pad.setAButton(held); pad.setBButton(held); pad.setXButton(held); pad.setYButton(held);
    pad.setLeftBumperButton(held); pad.setRightBumperButton(held);
    pad.setStartButton(held); pad.setBackButton(held);
  }

  @Test
  void disabledInputsDontChangeTheDashboard() {
    XboxControllerSim operator = new XboxControllerSim(1);
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Blue1);
    // In the alliance zone, so a held right trigger would start auto aim if enabled.
    drivebase().resetOdometry(new edu.wpi.first.math.geometry.Pose2d(2, 2, edu.wpi.first.math.geometry.Rotation2d.kZero));
    step(5);
    DriverStationSim.setEnabled(false);
    step(5);
    var before = snapshot();

    // Every button, stick and trigger on both controllers, then every D-pad direction,
    // each held and released, and some double presses.
    for (int round = 0; round < 2; round++) {
      pressEverything(driver, true); pressEverything(operator, true); step(10);
      pressEverything(driver, false); pressEverything(operator, false); step(3);
    }
    for (int angle : new int[] {0, 45, 90, 135, 180, 225, 270, 315}) {
      driver.setPOV(angle); step(30); // longer than the D-pad repeat delay
      driver.setPOV(-1); step(3);
    }
    pressEverything(driver, true); pressEverything(operator, true); step(10);
    assertEquals(before, snapshot(), "nothing changes while held down and disabled");
    pressEverything(driver, false); pressEverything(operator, false); step(30);
    assertEquals(before, snapshot(), "nothing changes after release either");

    DriverStationSim.setEnabled(true);
    step(5);
    assertEquals(before, snapshot(), "enabling with nothing held changes nothing");
  }

  static double headingDeg() { return drivebase().getPose().getRotation().getDegrees(); }

  @Test
  void resettingTheGyroAfterAQuickTurnDoesntTurnBack() {
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Blue1);
    driver.setPOV(-1);
    drivebase().resetOdometry(new edu.wpi.first.math.geometry.Pose2d(8, 4, edu.wpi.first.math.geometry.Rotation2d.kZero));
    step(10);
    // D-pad down: quick turn counterclockwise to 90, which it then holds.
    driver.setPOV(180); step(1); driver.setPOV(-1);
    step(120);
    assertEquals(90, headingDeg(), 3, "quick turned to 90");
    // A: reset the gyro while facing 90. Now that direction counts as 0.
    driver.setAButton(true); step(2); driver.setAButton(false);
    assertEquals(0, headingDeg(), 3, "gyro reset to 0");
    step(100);
    System.out.println("2 s after resetting the gyro: heading " + headingDeg());
    assertEquals(0, headingDeg(), 3, "stays facing the same way: doesn't turn back");
  }

  static boolean opEnabled() {
    try { var f = RobotContainer.class.getDeclaredField("operatorEnabled"); f.setAccessible(true); return f.getBoolean(container); }
    catch (ReflectiveOperationException e) { throw new RuntimeException(e); }
  }

  /** The private drivebase, read by reflection so the robot code needn't change for tests. */
  static frc.robot.subsystems.swervedrive.SwerveSubsystem drivebase() {
    try {
      var f = RobotContainer.class.getDeclaredField("drivebase");
      f.setAccessible(true);
      return (frc.robot.subsystems.swervedrive.SwerveSubsystem) f.get(container);
    } catch (ReflectiveOperationException e) {
      throw new RuntimeException(e);
    }
  }
}
