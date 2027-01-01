package frc.robot;

import static frc.robot.RobotHarness.Mode.AUTO;
import static frc.robot.RobotHarness.Mode.DISABLED;
import static frc.robot.RobotHarness.Mode.TELEOP;
import static frc.robot.RobotHarness.Mode.TEST;
import static frc.robot.RobotHarness.buttonRunning;
import static frc.robot.RobotHarness.dashboardButton;
import static frc.robot.RobotHarness.driver;
import static frc.robot.RobotHarness.flag;
import static frc.robot.RobotHarness.mode;
import static frc.robot.RobotHarness.operator;
import static frc.robot.RobotHarness.step;
import static frc.robot.RobotHarness.text;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.function.Consumer;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** What each button does in each mode, what interrupts what, and what a mode change stops. */
class ModesAndButtonsTest {
  private static final String AIM = "Tuning/Tune Auto Aim", TURN = "Tuning/Tune Quick Turn";
  private static final String MOUNT = "QuestNav/Calibrate Mount", RUN_AUTO = "Auto/Run Auto From Here";
  private static final edu.wpi.first.networktables.DoubleArrayPublisher PICK = NetworkTableInstance.getDefault()
      .getDoubleArrayTopic("/SmartDashboard/Pather/Request").publish(PubSubOption.keepDuplicates(true));

  @BeforeAll
  static void start() {
    SmartDashboard.putString("Auto/Last Selected", "Rebuilt 1 Sweep");
    RobotHarness.start();
  }

  /** Every test starts disabled and unlocked, with nothing running, 2 m from the wall. */
  @BeforeEach
  void reset() {
    RobotHarness.release();
    mode(DISABLED);
    step(3);
    mode(TELEOP); // an X lock is remembered until it is unlocked here
    step(3);
    if (flag("Drive/Locked")) tap(driver::setBButton);
    for (String key : new String[] {AIM, TURN, MOUNT, RUN_AUTO}) dashboardButton(key, false);
    PICK.set(new double[0]);
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", false);
    mode(DISABLED);
    step(25);
    place(2, 2);
  }

  private static void place(double x, double y) {
    var drive = RobotHarness.drive();
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(x, y, edu.wpi.first.math.geometry.Rotation2d.kZero));
    drive.zeroSimVelocity();
    step(5);
  }

  private static void tap(Consumer<Boolean> button) {
    button.accept(true);
    step(2);
    button.accept(false);
    step(2);
  }

  private static double speed() {
    var v = RobotHarness.drive().getFieldVelocity();
    return Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond);
  }

  private static double turnRate() {
    return Math.abs(RobotHarness.drive().getFieldVelocity().omegaRadiansPerSecond);
  }

  private static String source() {
    return text("Drive/Input Source");
  }

  private static double x() {
    return RobotHarness.drive().getPose().getX();
  }

  // Dashboard buttons

  @Test
  void dashboardButtonsLookLikeCommandsToElastic() {
    for (String key : new String[] {AIM, TURN, MOUNT, RUN_AUTO}) {
      var table = NetworkTableInstance.getDefault().getTable("SmartDashboard/" + key);
      assertEquals("Command", table.getEntry(".type").getString(""), key);
      assertEquals(key.substring(key.indexOf('/') + 1), table.getEntry(".name").getString(""), key);
      assertEquals("boolean", table.getTopic("running").getTypeString(), key);
      assertFalse(buttonRunning(key), key);
    }
  }

  @Test
  void tuningOutsideTestModeOnlyExplainsAndLeavesTheDriveAlone() {
    for (var button : new String[][] {{AIM, "Tuning/Status"}, {TURN, "Tuning/Status"}, {MOUNT, "QuestNav/Calibration Status"}}) {
      for (var mode : new RobotHarness.Mode[] {DISABLED, TELEOP}) {
        place(2, 2);
        SmartDashboard.putString(button[1], "");
        mode(mode);
        step(3);
        if (mode == TELEOP) driver.setLeftY(-0.5);
        step(20);
        dashboardButton(button[0], true);
        step(3);
        assertTrue(text(button[1]).startsWith("Tuning only works in Test mode"), button[0] + ": " + text(button[1]));
        assertFalse(buttonRunning(button[0]), button[0] + " doesn't look pressed");
        if (mode == TELEOP) {
          assertEquals("Driver stick", source());
          assertTrue(speed() > 0.5, "still driving at " + speed());
        }
        RobotHarness.release();
        mode(DISABLED);
        step(20);
      }
    }
  }

  @Test
  void tuningInTestModeNeedsTheRobotEnabled() {
    edu.wpi.first.wpilibj.simulation.DriverStationSim.setTest(true); // Test selected, not enabled
    step(2);
    dashboardButton(AIM, true);
    step(3);
    assertTrue(text("Tuning/Status").startsWith("Tuning needs the robot enabled"), text("Tuning/Status"));
    assertFalse(buttonRunning(AIM));
  }

  @Test
  void aTuningButtonRunsUntilPressedAgainOrDisabled() {
    var settings = RobotHarness.drive().control().settings();
    double kp = settings.quickTurnKp;
    for (boolean byDisabling : new boolean[] {false, true}) {
      mode(TEST);
      step(5);
      dashboardButton(TURN, true);
      step(100);
      assertTrue(buttonRunning(TURN));
      assertEquals("Tune Quick Turn", source());
      assertTrue(settings.quickTurnKp != kp, "trying other gains");
      if (byDisabling) mode(DISABLED); else dashboardButton(TURN, false);
      step(3);
      assertFalse(buttonRunning(TURN));
      assertEquals(kp, settings.quickTurnKp);
      assertTrue(text("Tuning/Status").contains("interrupted"), text("Tuning/Status"));
      mode(DISABLED);
      step(5);
    }
  }

  @Test
  void aSecondTuningButtonReplacesTheFirst() {
    mode(TEST);
    step(5);
    dashboardButton(TURN, true);
    step(20);
    dashboardButton(AIM, true);
    step(5);
    assertTrue(buttonRunning(AIM));
    assertFalse(buttonRunning(TURN));
    assertEquals("Tune Auto Aim", source());
  }

  @Test
  void mountCalibrationWithoutAHeadsetFailsAtOnceAndGivesTheDriveBack() {
    mode(TEST);
    step(5);
    dashboardButton(MOUNT, true);
    step(5);
    assertFalse(buttonRunning(MOUNT));
    assertTrue(text("QuestNav/Calibration Status").startsWith("Calibration failed: the headset isn't connected"),
        text("QuestNav/Calibration Status"));
    assertEquals("Sticks centered", source());
  }

  // Test mode's own buttons

  @Test
  void testModeButtonsRunWhileHeldAndGiveTheDriveBack() {
    mode(TEST);
    step(5);
    driver.setBackButton(true); // center the wheels
    step(10);
    assertFalse(source().equals("Sticks centered"), "Back has the drive");
    driver.setBackButton(false);
    step(3);
    assertEquals("Sticks centered", source());
    driver.setXButton(true); // wheels in an X
    step(10);
    var angles = new java.util.ArrayList<Double>();
    for (var module : RobotHarness.drive().getSwerveDrive().getModules()) {
      angles.add(Math.abs(module.getState().angle.getSin()));
    }
    assertTrue(angles.stream().allMatch(sine -> sine > 0.5), "wheels at 45 degrees or so: " + angles);
    driver.setXButton(false);
    step(3);
    assertEquals("Sticks centered", source());
  }

  @Test
  void teleopButtonsDoNothingInTestModeAndTestButtonsNothingInTeleop() {
    mode(TEST);
    step(5);
    tap(driver::setBButton);
    assertFalse(flag("Drive/Locked"), "no X lock in Test mode");
    tap(driver::setLeftBumperButton);
    assertFalse(flag("TrapDoor/Agitating"));
    boolean fast = flag("Drive/Speed");
    mode(TELEOP);
    step(5);
    tap(driver::setYButton); // Test mode's Y drives 1 m
    assertEquals(!fast, flag("Drive/Speed"), "Y switches slow mode");
    tap(driver::setYButton);
    assertEquals("Sticks centered", source());
  }

  // Holding and pressing

  /** Which loop after the press each top speed step came in. */
  private static java.util.List<Integer> topSpeedSteps(int loops) {
    var steps = new java.util.ArrayList<Integer>();
    double before = SmartDashboard.getNumber("swerve/Max Speed (ft per s)", 0);
    for (int loop = 1; loop <= loops; loop++) {
      step(1);
      double now = SmartDashboard.getNumber("swerve/Max Speed (ft per s)", 0);
      if (now != before) steps.add(loop);
      before = now;
    }
    return steps;
  }

  @Test
  void holdingTheDpadStepsTheTopSpeedAndADisableStopsIt() {
    mode(TELEOP);
    step(5);
    driver.setPOV(270);
    // The dashboard shows a step one loop after it was made.
    assertEquals(java.util.List.of(2, 22, 29, 35, 41, 47, 53, 59), topSpeedSteps(60));
    mode(DISABLED);
    step(3);
    assertTrue(topSpeedSteps(40).isEmpty());
    mode(TELEOP);
    assertTrue(topSpeedSteps(40).isEmpty(), "held through a disable: needs a new press");
    driver.setPOV(-1);
    step(2);
    driver.setPOV(90);
    assertEquals(java.util.List.of(2, 22, 29, 35), topSpeedSteps(40));
  }

  /** Right straight to left and back, with no loop in between where neither is pressed. */
  @Test
  void slidingAcrossTheDpadRepeatsTheNewDirection() {
    mode(TELEOP);
    step(5);
    driver.setPOV(90);
    step(10);
    driver.setPOV(270);
    assertEquals(java.util.List.of(2, 22, 29, 35), topSpeedSteps(38));
    driver.setPOV(90);
    assertEquals(java.util.List.of(2, 22, 29, 35), topSpeedSteps(40));
    driver.setPOV(-1);
    step(2);
  }

  // Agitating

  @Test
  void agitatingTogglesAndClosesOrStaysOpen() {
    mode(TELEOP);
    step(5);
    tap(driver::setLeftBumperButton);
    assertTrue(flag("TrapDoor/Agitating"));
    driver.setLeftTriggerAxis(0.5);
    step(5);
    assertTrue(flag("TrapDoor/Agitating"), "the trigger doesn't interrupt it");
    tap(driver::setLeftBumperButton);
    assertFalse(flag("TrapDoor/Agitating"));
    assertTrue(flag("TrapDoor/Open"), "the trigger is still held");
    driver.setLeftTriggerAxis(0);
    step(3);
    assertFalse(flag("TrapDoor/Open"));
    tap(driver::setLeftBumperButton);
    tap(driver::setLeftBumperButton);
    assertFalse(flag("TrapDoor/Open"), "closes when stopped with nothing held");
  }

  @Test
  void agitatingDoesNotTakeTheDriveAndStopsWhenDisabled() {
    mode(TELEOP);
    step(5);
    operator.setRightTriggerAxis(1);
    driver.setLeftY(-0.5);
    step(25);
    assertTrue(flag("TrapDoor/Agitating"));
    assertTrue(speed() > 0.5, "driving at " + speed());
    mode(DISABLED);
    step(3);
    assertFalse(flag("TrapDoor/Agitating"));
    assertFalse(flag("TrapDoor/Open"));
    mode(TELEOP);
    step(3);
    assertFalse(flag("TrapDoor/Agitating"), "a trigger held through a disable doesn't start it again");
  }

  // X lock

  @Test
  void theXLockRefusesEverythingElseAndComesBackAfterADisable() {
    mode(TELEOP);
    step(5);
    tap(driver::setBButton);
    assertTrue(flag("Drive/Locked"));
    driver.setLeftY(-1);
    step(50);
    assertTrue(speed() < 0.05, "moving at " + speed());
    driver.setLeftY(0);
    PICK.set(new double[] {2, 5});
    step(3);
    tap(driver::setRightBumperButton);
    assertEquals("Unlock drive", text("Pather/Status"));
    mode(DISABLED);
    step(20);
    assertTrue(flag("Drive/Locked"), "still in the X while disabled");
    mode(TELEOP);
    step(3);
    assertTrue(flag("Drive/Locked"));
    assertEquals("X lock", source());
    tap(driver::setBButton);
    assertFalse(flag("Drive/Locked"));
    assertEquals("Sticks centered", source());
  }

  /** The tile stops saying Locked when the wheels can turn again, but the lock itself is remembered. */
  @Test
  void theXLockComesBackEvenAfterTheMotorsCoast() {
    mode(TELEOP);
    step(5);
    tap(driver::setBButton);
    mode(DISABLED);
    step(480);
    assertTrue(flag("Drive/Locked"));
    assertEquals("Brake + Locked", text("Drive/Lock Mode"));
    step(40);
    assertFalse(flag("Drive/Locked"));
    assertEquals("Coast", text("Drive/Lock Mode"));
    mode(TELEOP);
    step(3);
    assertTrue(flag("Drive/Locked"));
    assertEquals("Brake + Locked", text("Drive/Lock Mode"));
  }

  @Test
  void aButtonHeldWhileEnablingDoesNothingUntilPressedAgain() {
    driver.setBButton(true);
    driver.setLeftBumperButton(true);
    step(3);
    mode(TELEOP);
    step(5);
    assertFalse(flag("Drive/Locked"));
    assertFalse(flag("TrapDoor/Agitating"));
    driver.setBButton(false);
    step(2);
    driver.setBButton(true);
    step(2);
    assertTrue(flag("Drive/Locked"));
  }

  // Trips

  @Test
  void aTripIsRefusedWhileSomethingElseDrivesAndAnXLockTakesOver() {
    mode(TELEOP);
    step(5);
    PICK.set(new double[] {2, 6});
    step(3);
    tap(driver::setRightBumperButton);
    assertTrue(flag("Pather/Active"), text("Pather/Status"));
    assertEquals("Drive to field point", source());
    tap(driver::setBButton);
    assertFalse(flag("Pather/Active"));
    assertTrue(flag("Drive/Locked"));
    step(50);
    assertTrue(speed() < 0.05, "moving at " + speed());
  }

  @Test
  void leavingTeleopStopsATripAndItDoesNotComeBack() {
    mode(TELEOP);
    step(5);
    PICK.set(new double[] {2, 6});
    step(3);
    tap(driver::setRightBumperButton);
    step(20);
    assertTrue(flag("Pather/Active"), text("Pather/Status"));
    mode(DISABLED);
    step(3);
    assertFalse(flag("Pather/Active"));
    mode(TELEOP);
    step(25);
    assertFalse(flag("Pather/Active"));
    assertTrue(speed() < 0.05, "moving at " + speed());
  }

  // Autos and mode changes

  @Test
  void teleopStopsTheAutoButNotTheTrapdoor() {
    mode(AUTO);
    step(50);
    assertEquals("Auto", source());
    assertTrue(speed() > 0.3, "the auto is driving at " + speed());
    PICK.set(new double[] {2, 6});
    tap(driver::setLeftBumperButton); // the teleop buttons work in autonomous too
    assertTrue(flag("TrapDoor/Agitating"));
    mode(TELEOP);
    step(3);
    assertEquals("Sticks centered", source());
    assertTrue(flag("TrapDoor/Agitating"), "teleop cancels only the auto");
    step(50);
    assertTrue(speed() < 0.05, "moving at " + speed());
  }

  @Test
  void disablingEndsTheAutoAndEnablingStartsItAgain() {
    mode(AUTO);
    step(50);
    double driven = x();
    mode(DISABLED);
    step(50);
    assertEquals("Disabled", source());
    assertTrue(speed() < 0.05, "moving at " + speed());
    mode(AUTO);
    step(1);
    step(2);
    assertEquals("Auto", source());
    assertTrue(Math.abs(x() - driven) > 0.1, "back on its start");
  }

  @Test
  void runAutoFromHereNeedsTheSwitchAndStopsWhenPressedAgain() {
    mode(TELEOP);
    step(5);
    dashboardButton(RUN_AUTO, true);
    step(3);
    assertTrue(text("Auto/Start Status").startsWith("Turn on Test Start Anywhere"), text("Auto/Start Status"));
    assertFalse(buttonRunning(RUN_AUTO));
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", true);
    dashboardButton(RUN_AUTO, true);
    step(50);
    assertTrue(buttonRunning(RUN_AUTO));
    assertEquals("Run Auto From Here", source());
    PICK.set(new double[] {2, 6});
    step(2);
    tap(driver::setRightBumperButton);
    assertEquals("Drive is busy: Run Auto From Here", text("Pather/Status"));
    dashboardButton(RUN_AUTO, false);
    step(3);
    assertFalse(buttonRunning(RUN_AUTO));
    assertEquals("Sticks centered", source());
  }

  @Test
  void testModeStopsWhatWasRunning() {
    mode(AUTO);
    step(50);
    tap(driver::setLeftBumperButton);
    mode(TEST);
    step(3);
    assertEquals("Sticks centered", source());
    assertFalse(flag("TrapDoor/Agitating"));
    step(50);
    assertTrue(speed() < 0.05 && turnRate() < 0.05, speed() + " m/s, " + turnRate() + " rad/s");
  }

  @Test
  void anXLockEndsTheAutoAndUnlockingDoesNotResumeIt() {
    mode(AUTO);
    step(50);
    tap(driver::setBButton);
    assertTrue(flag("Drive/Locked"));
    assertEquals("X lock", source());
    step(50);
    assertTrue(speed() < 0.05, "moving at " + speed());
    tap(driver::setBButton);
    assertFalse(flag("Drive/Locked"));
    step(50);
    assertEquals("Sticks centered", source());
    assertTrue(speed() < 0.05, "moving at " + speed());
  }

  @Test
  void anAutoIsRefusedWhileTheXLockHolds() {
    mode(TELEOP);
    step(5);
    tap(driver::setBButton);
    mode(AUTO);
    step(50);
    assertEquals("X lock", source());
    assertTrue(speed() < 0.05, "moving at " + speed());
  }

  @Test
  void theSticksDoNotInterruptAnAutoAndWorkAsSoonAsTeleopStarts() {
    mode(AUTO);
    step(30);
    driver.setLeftY(1);
    step(20);
    assertEquals("Auto", source());
    driver.setLeftY(0);
    step(1);
    mode(TELEOP);
    step(3);
    driver.setLeftY(-1);
    step(2);
    assertEquals("Driver stick", source());
    step(25);
    assertTrue(speed() > 0.5, "driving at " + speed());
  }

  @Test
  void runAutoFromHereIsIgnoredWhileDisabledAndCarriesOnWhenPressedTwice() {
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", true);
    dashboardButton(RUN_AUTO, true);
    step(3);
    assertFalse(buttonRunning(RUN_AUTO));
    mode(TELEOP);
    step(5);
    dashboardButton(RUN_AUTO, true);
    step(30);
    double before = x();
    dashboardButton(RUN_AUTO, true);
    step(5);
    assertTrue(buttonRunning(RUN_AUTO));
    assertTrue(Math.abs(x() - before) < 0.6, "carried on, not restarted: " + before + " to " + x());
  }

  /**
   * Starting teleop cancels only the last auto that enabling autonomous started, even one long finished.
   * Only when that enable started none does it cancel everything.
   */
  @Test
  void teleopCancelsEverythingOnlyIfAutonomousStartedNoAuto() {
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", true); // enabling autonomous then starts nothing
    mode(AUTO);
    step(5);
    assertEquals("Sticks centered", source());
    tap(driver::setLeftBumperButton);
    assertTrue(flag("TrapDoor/Agitating"));
    mode(TELEOP);
    step(3);
    assertFalse(flag("TrapDoor/Agitating"));
    holdTestButtonIntoTeleop();
    assertEquals("Sticks centered", source());

    SmartDashboard.putBoolean("Auto/Test Start Anywhere", false);
    mode(AUTO);
    step(5);
    assertEquals("Auto", source());
    holdTestButtonIntoTeleop();
    assertEquals("Sticks centered", source(), "an earlier auto doesn't matter once Test mode has started");
  }

  private static void holdTestButtonIntoTeleop() {
    mode(TEST);
    step(5);
    driver.setXButton(true);
    step(5);
    mode(TELEOP);
    step(5);
    driver.setXButton(false);
    step(5);
  }
}
