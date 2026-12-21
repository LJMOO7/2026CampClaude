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
import frc.robot.simulation.AutoScenarios;
import frc.robot.subsystems.drive.TurnSettings;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Drives the real RobotContainer with a simulated driver controller. */
class DriverControlsTest {
  static XboxControllerSim driver;
  static RobotContainer container;
  private static TurnSettings turnSettings;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    // Paused, time would stay at however long HAL took to start (different every run), and
    // the robot's timers would then fire a loop earlier or later from run to run. Start
    // from exactly 0. (Each test class runs in its own JVM: build.gradle forkEvery = 1.)
    SimHooks.restartTiming();
    // Blue, the same as restoreDefaults leaves it after each test.
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Blue1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setTest(false);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    // Select the auto whose start the tests below assert against.
    SmartDashboard.putString("Auto/Last Selected", "Rebuilt 1 Sweep");
    container = new RobotContainer();
    turnSettings = container.drivebase().control().settings();
    driver = new XboxControllerSim(0);
    driver.setPOV(-1); // D-pad released (sim defaults to 0 = up, which toggles the operator off)
    defaultAimMaxTurnRate = turnSettings.aimMaxTurnRate;
  }

  // Auto aim's max turn as the robot code starts with it (the robot's full turn speed).
  static double defaultAimMaxTurnRate;

  /**
   * After each test: controls released, enabled, aim gains back to how the robot code
   * starts, and Blue1, stepped so followAllianceChange sees the alliance now and a later
   * test's resetOdometry isn't undone by a teleport to the corner, and for 0.5 s so the
   * robot is at rest. All tests share one robot, so no test should depend on which ran
   * before it.
   */
  @AfterEach
  void restoreDefaults() {
    for (XboxControllerSim pad : new XboxControllerSim[] {driver, new XboxControllerSim(1)}) {
      pressEverything(pad, false);
      pad.setPOV(-1);
    }
    turnSettings.aimKp = Constants.Aim.KP;
    turnSettings.aimKd = Constants.Aim.KD;
    turnSettings.aimMaxTurnRate = defaultAimMaxTurnRate;
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", false);
    SmartDashboard.putBoolean(ManualPoseFallback.MODE_KEY, false);
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Blue1);
    step(25);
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

  @Test
  void dpadFallbackPlacesTheRobotAndPreservesTheNormalBindingsWhenTurnedOff() {
    step(20);
    var original = drivebase().getPose();
    double speed = maxSpeed();
    boolean operator = opEnabled();

    SmartDashboard.putBoolean(ManualPoseFallback.MODE_KEY, true);
    step(1);
    driver.setPOV(0);
    step(3);
    var expected = ManualPoseFallback.Spot.ZONE_CENTER.position(edu.wpi.first.wpilibj.DriverStation.Alliance.Blue);
    assertTrue(original.getTranslation().getDistance(expected) > 0.25);
    assertTrue(drivebase().getPose().getTranslation().getDistance(expected) < 0.05);
    assertEquals(operator, opEnabled(), "D-pad up selected a pose without toggling operator control");

    driver.setPOV(-1);
    step(1);
    driver.setPOV(270);
    step(3);
    expected = ManualPoseFallback.Spot.LEFT_LANE.position(edu.wpi.first.wpilibj.DriverStation.Alliance.Blue);
    assertTrue(drivebase().getPose().getTranslation().getDistance(expected) < 0.05);
    assertEquals(speed, maxSpeed(), 1e-9);

    SmartDashboard.putBoolean(ManualPoseFallback.MODE_KEY, false);
    step(3);
    assertEquals(speed, maxSpeed(), 1e-9,
        "exiting while holding D-pad left does not change speed");
    driver.setPOV(-1);
    step(1);
    driver.setPOV(270);
    step(3);
    double adjusted = maxSpeed();
    SmartDashboard.putNumber("swerve/Max Speed (ft per s)", speed);
    assertTrue(adjusted < speed);
  }

  @Test
  void fallbackRequiresAStoppedRobotAndRejectsTrustedQuestNav() {
    var start = drivebase().getPose();
    SmartDashboard.putBoolean(ManualPoseFallback.MODE_KEY, true);
    DriverStationSim.setEnabled(false);
    step(2);
    driver.setPOV(180);
    step(2);
    assertTrue(SmartDashboard.getString(ManualPoseFallback.STATUS_KEY, "").contains("enabled teleop"));
    DriverStationSim.setEnabled(true);
    step(3);
    assertTrue(drivebase().getPose().getTranslation().getDistance(start.getTranslation()) < 0.05,
        "holding the preset through enable does not apply it");

    driver.setPOV(-1);
    driver.setLeftY(0.8);
    step(2);
    driver.setPOV(90);
    step(2);
    assertTrue(SmartDashboard.getString(ManualPoseFallback.STATUS_KEY, "").contains("Stop the robot"));

    var trustedFallback = new ManualPoseFallback(drivebase(), () -> true, () -> false,
        () -> org.junit.jupiter.api.Assertions.fail("trusted QuestNav blocks the manual reset"));
    SmartDashboard.putBoolean(ManualPoseFallback.MODE_KEY, true);
    trustedFallback.poll(-1);
    trustedFallback.poll(0);
    assertTrue(SmartDashboard.getString(ManualPoseFallback.STATUS_KEY, "").contains("trusted pose"));
  }

  @Test
  void fallbackPresetsMirrorAcrossTheFieldAndClearTheObstacles() {
    for (var spot : ManualPoseFallback.Spot.values()) {
      var blue = spot.position(edu.wpi.first.wpilibj.DriverStation.Alliance.Blue);
      var red = spot.position(edu.wpi.first.wpilibj.DriverStation.Alliance.Red);
      assertEquals(Constants.Field.LENGTH, blue.getX() + red.getX(), 1e-9);
      assertEquals(Constants.Field.WIDTH, blue.getY() + red.getY(), 1e-9);
      for (int angle = 0; angle < 360; angle += 45) {
        var heading = edu.wpi.first.math.geometry.Rotation2d.fromDegrees(angle);
        assertTrue(frc.robot.pathing.AutoStart.pointIsReachable(blue, heading), spot + " fits on blue at " + angle);
        assertTrue(frc.robot.pathing.AutoStart.pointIsReachable(red, heading), spot + " fits on red at " + angle);
      }
    }
  }

  @Test
  void driveStateFollowsPoseOnlyAndLockRequests() {
    var drive = drivebase();
    var driving = frc.robot.subsystems.drive.SwerveSubsystem.DriveState.DRIVING;
    var poseOnly = frc.robot.subsystems.drive.SwerveSubsystem.DriveState.POSE_ONLY;
    var locked = frc.robot.subsystems.drive.SwerveSubsystem.DriveState.X_LOCK;

    drive.setPoseOnly(true);
    try {
      assertEquals(poseOnly, drive.wantedState());
      assertEquals(poseOnly, drive.currentState());
      drive.setXLocked(true);
      assertEquals(locked, drive.currentState());
      drive.setXLocked(false);
      assertEquals(poseOnly, drive.currentState());
    } finally {
      drive.setXLocked(false);
      drive.setPoseOnly(false);
    }
    assertEquals(driving, drive.currentState());
  }

  @Test
  void trapdoorTransitionsBetweenPositionAgitationAndClosed() {
    var door = container.coordinator.trapdoor;
    step(2);
    driver.setLeftTriggerAxis(0.5);
    step(3);
    assertEquals(frc.robot.subsystems.trapdoor.OpenTrapDoor.CurrentState.POSITIONING, door.currentState());

    tapLeftBumper();
    assertEquals(frc.robot.subsystems.trapdoor.OpenTrapDoor.WantedState.AGITATE, door.wantedState());
    assertEquals(frc.robot.subsystems.trapdoor.OpenTrapDoor.CurrentState.AGITATING_IN, door.currentState());
    step((int) Math.ceil(Constants.TrapDoor.kAgitateSeconds / 0.02) - 1);
    assertEquals(frc.robot.subsystems.trapdoor.OpenTrapDoor.CurrentState.AGITATING_OUT, door.currentState());

    tapLeftBumper();
    assertEquals(frc.robot.subsystems.trapdoor.OpenTrapDoor.CurrentState.POSITIONING, door.currentState());
    driver.setLeftTriggerAxis(0);
    step(2);
    assertEquals(frc.robot.subsystems.trapdoor.OpenTrapDoor.CurrentState.CLOSED, door.currentState());
  }

  @Test
  void swerveLockComesBackAfterADisable() {
    java.util.function.Supplier<String> mode = () -> SmartDashboard.getString("Drive/Lock Mode", "");
    driver.setBButton(true); step(1); driver.setBButton(false); step(2);
    assertEquals("Brake + Locked", mode.get(), "B locks");
    DriverStationSim.setEnabled(false); step(3);
    assertEquals("Brake + Locked", mode.get(), "still locked right after disabling");
    container.setMotorBrake(false); step(1); // what Robot.disabledPeriodic does after 10 s
    assertEquals("Coast", mode.get(), "released while coasting");
    container.setMotorBrake(true); // Robot.teleopInit
    DriverStationSim.setEnabled(true); step(3);
    assertEquals("Brake + Locked", mode.get(), "locks again on enable");
    driver.setBButton(true); step(1); driver.setBButton(false); step(2);
    assertEquals("Brake", mode.get(), "B still unlocks");
    DriverStationSim.setEnabled(false); step(3);
    DriverStationSim.setEnabled(true); step(3);
    assertEquals("Brake", mode.get(), "no relock when it wasn't locked");
  }

  /** Red showing up in the same loop auto starts must not teleport the robot off its path start. */
  @Test
  void allianceChangeDuringAutoKeepsThePathStart() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Blue1);
    step(2);
    var auto = container.getAutonomousCommand();
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Red1);
    CommandScheduler.getInstance().schedule(auto); // Robot.autonomousInit: resets to the path start
    var start = drivebase().getPose();
    step(1); // robotPeriodic sees the new alliance
    var after = drivebase().getPose();
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAutonomous(false);
    CommandScheduler.getInstance().cancel(auto);
    assertTrue(after.getTranslation().getDistance(start.getTranslation()) < 0.5,
        "stayed at the path start " + start + " instead of jumping to the corner: " + after);
  }

  private static final edu.wpi.first.math.geometry.Pose2d BLUE_START =
      new edu.wpi.first.math.geometry.Pose2d(4.43, 7.44,
          edu.wpi.first.math.geometry.Rotation2d.fromDegrees(-90));

  /** Starts the chosen auto (Blue) with the robot at {@code at}; returns where it is at once. */
  private static edu.wpi.first.math.geometry.Pose2d startAutoAt(
      edu.wpi.first.math.geometry.Pose2d at, boolean testMode, boolean fms) {
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", testMode);
    DriverStationSim.setFmsAttached(fms);
    drivebase().resetOdometry(at);
    step(2);
    var auto = container.startAutoCommand();
    CommandScheduler.getInstance().schedule(auto);
    var pose = drivebase().getPose();
    CommandScheduler.getInstance().cancel(auto);
    return pose;
  }

  private static String startStatus() { return SmartDashboard.getString("Auto/Start Status", ""); }

  @Test
  void simAutoStartsOnThePathStartWhenTestModeIsOff() {
    var far = new edu.wpi.first.math.geometry.Pose2d(10, 2, edu.wpi.first.math.geometry.Rotation2d.kZero);
    var pose = startAutoAt(far, false, false);
    assertTrue(pose.getTranslation().getDistance(BLUE_START.getTranslation()) < 0.05,
        "placed on the path start, was " + pose);
  }

  @Test
  void testModeLeavesTheRobotAndDrivesToTheStartWhenFarOff() {
    var far = new edu.wpi.first.math.geometry.Pose2d(10, 2, edu.wpi.first.math.geometry.Rotation2d.kZero);
    var pose = startAutoAt(far, true, false);
    assertTrue(pose.getTranslation().getDistance(far.getTranslation()) < 0.05, "left at " + pose);
    assertTrue(startStatus().contains("driving to the start"), startStatus());
    assertTrue(SmartDashboard.getNumber("Auto/Start Offset (m)", 0) > 5, "offset shown");
  }

  @Test
  void testModeJustRunsWhenWithinTheMargin() {
    var near = new edu.wpi.first.math.geometry.Pose2d(4.43 + 0.3, 7.44,
        edu.wpi.first.math.geometry.Rotation2d.fromDegrees(-80));
    var pose = startAutoAt(near, true, false);
    assertTrue(pose.getTranslation().getDistance(near.getTranslation()) < 0.05, "left at " + pose);
    assertTrue(startStatus().contains("running, rejoins the path"), startStatus());
  }

  @Test
  void testModeStartsNoAutoWhenAutonomousBeginsAndTheButtonStartsIt() {
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", true);
    assertEquals(null, container.getAutonomousCommand(), "switch on: nothing runs at enable, you drive");
    assertTrue(startStatus().contains("Run Auto From Here"), startStatus());
    assertTrue(container.startAutoCommand() != null, "the button still starts it");
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", false);
    assertTrue(container.getAutonomousCommand() != null, "switch off: autonomous runs it as usual");
  }

  private static final String FIRST_PATH = "High Trench Double Swipe 1";
  private static final String SECOND_PATH = "Low Trench Double Swipe 1";

  /** Read from the path itself, so moving its start in PathPlanner doesn't break the tests. */
  private static double pathStartY(String path) throws Exception {
    return com.pathplanner.lib.path.PathPlannerPath.fromPathFile(path).getPoint(0).position.getY();
  }

  /** Writes a throwaway auto (in the deploy folder, where PathPlanner looks) that runs {@code path}. */
  private static java.io.File writeAuto(String name, String path, boolean resetOdom) throws Exception {
    var file = new java.io.File(edu.wpi.first.wpilibj.Filesystem.getDeployDirectory(), "pathplanner/autos/" + name + ".auto");
    java.nio.file.Files.writeString(file.toPath(), "{\"version\":\"2025.0\",\"command\":{\"type\":\"sequential\","
        + "\"data\":{\"commands\":[{\"type\":\"path\",\"data\":{\"pathName\":\"" + path + "\"}}]}},"
        + "\"resetOdom\":" + resetOdom + ",\"folder\":null,\"choreoAuto\":false}");
    return file;
  }

  /** Enables in autonomous the way Robot does, with the robot at {@code at}; returns where it is at once. */
  private static edu.wpi.first.math.geometry.Pose2d enableInAutoAt(edu.wpi.first.math.geometry.Pose2d at) {
    drivebase().resetOdometry(at);
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAutonomous(true);
    step(2);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    edu.wpi.first.wpilibj.DriverStation.refreshData(); // so the scheduler sees "enabled" and initializes it now
    var auto = container.getAutonomousCommand();
    if (auto == null) {
      auto = container.startAutoCommand(); // switch on: nothing runs at enable, so this is the button
    }
    CommandScheduler.getInstance().schedule(auto);
    var pose = drivebase().getPose();
    CommandScheduler.getInstance().cancel(auto);
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAutonomous(false);
    step(2);
    DriverStationSim.setEnabled(true);
    return pose;
  }

  @Test
  void testModeNeverMovesTheRobotEvenWithResetOdometryChecked() throws Exception {
    var checked = writeAuto("Temp Reset Checked", FIRST_PATH, true);
    try {
      AutoScenarios.autoOverride = "Temp Reset Checked";
      // Switch off: the sim puts the robot on the start (this also tells us the start).
      SmartDashboard.putBoolean("Auto/Test Start Anywhere", false);
      var start = enableInAutoAt(new edu.wpi.first.math.geometry.Pose2d(10, 2, edu.wpi.first.math.geometry.Rotation2d.kZero));
      assertEquals(pathStartY(FIRST_PATH), start.getY(), 0.1, "switch off: placed on the start, was " + start);
      // Switch on, a little off the start and so inside the margin: PathPlanner's own reset would
      // snap it onto the start as the auto begins; the switch must stop that.
      SmartDashboard.putBoolean("Auto/Test Start Anywhere", true);
      var near = new edu.wpi.first.math.geometry.Pose2d(start.getX() + 0.3, start.getY(), start.getRotation());
      var pose = enableInAutoAt(near);
      assertTrue(pose.getTranslation().getDistance(near.getTranslation()) < 0.05,
          "switch on, box checked, near the start: stays where it is, was " + pose);
      // Switch on, far away: stays too (and drives to the start).
      var far = new edu.wpi.first.math.geometry.Pose2d(10, 2, edu.wpi.first.math.geometry.Rotation2d.kZero);
      pose = enableInAutoAt(far);
      assertTrue(pose.getTranslation().getDistance(far.getTranslation()) < 0.05,
          "switch on, box checked, far away: stays where it is, was " + pose);
    } finally {
      AutoScenarios.autoOverride = null;
      checked.delete();
    }
  }

  @Test
  void changingTheAutoWhileDisabledAppliesAtTheNextEnable() throws Exception {
    var far = new edu.wpi.first.math.geometry.Pose2d(10, 2, edu.wpi.first.math.geometry.Rotation2d.kZero);
    var low = writeAuto("Temp Change Low", FIRST_PATH, true);
    var high = writeAuto("Temp Change High", SECOND_PATH, true);
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", false);
    try {
      AutoScenarios.autoOverride = "Temp Change Low";
      var pose = enableInAutoAt(far);
      assertEquals(pathStartY(FIRST_PATH), pose.getY(), 0.1, "first auto's start, was " + pose);
      AutoScenarios.autoOverride = "Temp Change High"; // changed while disabled
      pose = enableInAutoAt(pose);
      assertEquals(pathStartY(SECOND_PATH), pose.getY(), 0.1, "the new auto's start, was " + pose);
    } finally {
      AutoScenarios.autoOverride = null;
      low.delete();
      high.delete();
    }
  }

  @Test
  void testSwitchIsSavedAcrossRestarts() {
    assertTrue(edu.wpi.first.networktables.NetworkTableInstance.getDefault()
        .getEntry("/SmartDashboard/Auto/Test Start Anywhere").isPersistent());
  }

  @Test
  void testModeIsIgnoredOnTheField() {
    var far = new edu.wpi.first.math.geometry.Pose2d(10, 2, edu.wpi.first.math.geometry.Rotation2d.kZero);
    // Real robot behavior with FMS attached: far off (>3 m) means the pose is wrong, so it
    // is reset to the start. (The sim also places it on the start; both end up there.)
    var pose = startAutoAt(far, true, true);
    assertTrue(pose.getTranslation().getDistance(BLUE_START.getTranslation()) < 0.05,
        "on the start, was " + pose);
  }

  @Test
  void anAutoCanStartAgainAndFromTheDashboardButton() {
    startAutoAt(BLUE_START, true, false);
    startAutoAt(BLUE_START, true, false); // a fresh auto each time: no "already composed"
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", true);
    var button = (edu.wpi.first.wpilibj2.command.Command) edu.wpi.first.wpilibj.smartdashboard.SmartDashboard
        .getData("Auto/Run Auto From Here");
    CommandScheduler.getInstance().schedule(button);
    step(2);
    assertTrue(CommandScheduler.getInstance().isScheduled(button), "button starts the auto");
    CommandScheduler.getInstance().cancel(button);
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", false);
    CommandScheduler.getInstance().schedule(button);
    step(2);
    assertTrue(startStatus().contains("Turn on Test Start Anywhere"), startStatus());
  }

  static boolean agitating() { return SmartDashboard.getBoolean("TrapDoor/Agitating", false); }
  static double setpoint() { return SmartDashboard.getNumber("TrapDoor/Setpoint", 99); }

  static void tapLeftBumper() {
    driver.setLeftBumperButton(true); step(2);
    driver.setLeftBumperButton(false); step(2);
  }

  @Test
  void leftBumperTogglesAgitating() {
    step(5);
    assertFalse(agitating(), "not agitating at start");
    // Single press: open while held, closed after release, no agitating.
    driver.setLeftTriggerAxis(1); step(3);
    assertEquals(Constants.TrapDoor.kOpenPosition, setpoint(), 1e-9, "single press opens");
    driver.setLeftTriggerAxis(0); step(3);
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "release closes");
    assertFalse(agitating(), "single press doesn't agitate");
    tapLeftBumper();
    step(2);
    assertTrue(agitating(), "left bumper starts agitating");
    double a = setpoint();
    // Agitating moves the door: within one swing (kAgitateSeconds, plus a few loops of
    // margin) the setpoint changes from a. (It changes right about 200 ms after a, so
    // checking exactly then would depend on loop timing.)
    boolean moved = false;
    for (int i = 0; i < Math.ceil(Constants.TrapDoor.kAgitateSeconds / 0.02) + 3; i++) {
      step(1);
      moved |= setpoint() != a;
    }
    System.out.println("a swing later: setpoint=" + setpoint() + " (was " + a + ")");
    assertTrue(moved, "agitating changes the setpoint from " + a);
    assertTrue(agitating(), "keeps agitating until stopped");
    tapLeftBumper();
    step(2);
    assertFalse(agitating(), "left bumper again stops agitating");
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
    double omegaIn = container.drivebase().control().requestedTurnRate();
    System.out.println("in zone, trigger held: omega=" + omegaIn
        + " aiming=" + SmartDashboard.getBoolean("Aim/Aiming", false));
    assertTrue(omegaIn > 0.01, "should turn toward the hub");
    // Outside the zone (past the hub): no aiming.
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(8, 2, edu.wpi.first.math.geometry.Rotation2d.kZero));
    step(2);
    double omegaOut = container.drivebase().control().requestedTurnRate();
    System.out.println("out of zone, trigger held: omega=" + omegaOut);
    assertEquals(0, omegaOut, 1e-9, "no aiming outside the alliance zone");
    // In zone, trigger released: no aiming.
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(2, 2, edu.wpi.first.math.geometry.Rotation2d.kZero));
    driver.setRightTriggerAxis(0); step(2);
    assertEquals(0, container.drivebase().control().requestedTurnRate(), 1e-9, "no aiming without the trigger");

    // Straddling the zone line: keeps aiming until the whole robot is past it.
    double line = Constants.Field.ALLIANCE_ZONE_DEPTH;
    double half = Constants.ROBOT_LENGTH_WITH_BUMPERS / 2;
    driver.setRightTriggerAxis(1);
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(line + half - 0.05, 2,
        edu.wpi.first.math.geometry.Rotation2d.kZero)); // back bumper 5 cm inside the zone
    step(2);
    assertTrue(SmartDashboard.getBoolean("Aim/Aiming", false), "aims while part of the robot is in the zone");
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(line + half + 0.15, 2,
        edu.wpi.first.math.geometry.Rotation2d.kZero)); // whole robot 15 cm past the line (beyond the 10 cm exit margin)
    step(2);
    assertFalse(SmartDashboard.getBoolean("Aim/Aiming", false), "stops once the whole robot is more than 10 cm past the line");

    // Red: zone line is measured from the red wall.
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Red1);
    step(2);
    double redLine = Constants.Field.LENGTH - line;
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(redLine - half + 0.05, 2,
        edu.wpi.first.math.geometry.Rotation2d.kZero)); // front bumper 5 cm inside the red zone
    step(2);
    assertTrue(SmartDashboard.getBoolean("Aim/Aiming", false), "red: aims while part of the robot is in the zone");
    drive.resetOdometry(new edu.wpi.first.math.geometry.Pose2d(redLine - half - 0.15, 2,
        edu.wpi.first.math.geometry.Rotation2d.kZero)); // whole robot 15 cm out of the red zone (beyond the 10 cm exit margin)
    step(2);
    assertFalse(SmartDashboard.getBoolean("Aim/Aiming", false), "red: stops once the whole robot is out");
    driver.setRightTriggerAxis(0);
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Blue1);
    step(2);
  }

  /**
   * Releasing left trigger while disabled still closes the trapdoor, so it doesn't swing back
   * open when the robot is enabled again.
   */
  @Test
  void releasingTheTriggerWhileDisabledClosesTheTrapdoor() {
    try {
      driver.setLeftTriggerAxis(1); step(3);
      assertEquals(Constants.TrapDoor.kOpenPosition, setpoint(), 1e-9, "held: open");
      DriverStationSim.setEnabled(false); step(3);
      driver.setLeftTriggerAxis(0); step(3);
      assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "released while disabled: closed");
      DriverStationSim.setEnabled(true); step(3);
      assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "still closed after enabling");
      assertFalse(SmartDashboard.getBoolean("TrapDoor/Open", true), "dashboard shows it closed");
    } finally {
      driver.setLeftTriggerAxis(0);
      DriverStationSim.setEnabled(true);
      step(2);
    }
  }

  @Test
  void operatorRightTriggerAgitatesWhileHeld() {
    XboxControllerSim operator = new XboxControllerSim(1);
    assertFalse(agitating(), "not agitating at start");
    operator.setRightTriggerAxis(1); step(2);
    assertTrue(agitating(), "operator right trigger press starts agitating");
    step(10);
    assertTrue(agitating(), "keeps agitating while held");
    operator.setRightTriggerAxis(0); step(2);
    assertFalse(agitating(), "release stops it");
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "closes when no left trigger is held");

    // Operator left trigger: hold opens.
    step(60);
    operator.setLeftTriggerAxis(1); step(2);
    assertEquals(Constants.TrapDoor.kOpenPosition, setpoint(), 1e-9, "operator left trigger opens");
    operator.setLeftTriggerAxis(0); step(2);
    assertFalse(agitating(), "operator left trigger doesn't agitate");
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "closes on release");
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
    step(1); // let the alliance change go through before setting the pose (followAllianceChange)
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

  @Test
  void aimGainsCanBeTunedFromTheDashboard() {
    step(2);
    assertEquals(Constants.Aim.KP, SmartDashboard.getNumber("Tuning/Aim KP", -1), 1e-9, "KP published");
    assertEquals(Constants.Aim.KD, SmartDashboard.getNumber("Tuning/Aim KD", -1), 1e-9, "KD published");
    double fullTurn = SmartDashboard.getNumber("Tuning/Aim Max Turn (deg per s)", -1);
    assertTrue(fullTurn > 100, "max aim turn published: " + fullTurn);

    try {
    // Like typing in Elastic and pressing submit.
    SmartDashboard.putNumber("Tuning/Aim KP", 4); SmartDashboard.putNumber("Tuning/Aim KD", 0.3);
    SmartDashboard.putNumber("Tuning/Aim Max Turn (deg per s)", 120);
    step(2);
    assertEquals(4, turnSettings.aimKp, 1e-9, "KP used");
    assertEquals(0.3, turnSettings.aimKd, 1e-9, "KD used");
    assertEquals(120, Math.toDegrees(turnSettings.aimMaxTurnRate), 1e-6, "max aim turn used");

    // Auto aim turns no faster than the max, however far off it is.
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Blue1);
    step(1); // let the alliance change go through before setting the pose (followAllianceChange)
    drivebase().resetOdometry(new edu.wpi.first.math.geometry.Pose2d(2, 0.8, edu.wpi.first.math.geometry.Rotation2d.fromDegrees(-90)));
    driver.setRightTriggerAxis(1); step(2);
    assertEquals(120, Math.abs(Math.toDegrees(container.drivebase().control().requestedTurnRate())), 1e-6, "aim turn capped");
    driver.setRightTriggerAxis(0); step(2);

    // Nonsense values are refused and the box shows the value in use again.
    SmartDashboard.putNumber("Tuning/Aim KP", -3); SmartDashboard.putNumber("Tuning/Aim Max Turn (deg per s)", 0);
    step(2);
    assertEquals(4, turnSettings.aimKp, 1e-9, "negative KP refused");
    assertEquals(4, SmartDashboard.getNumber("Tuning/Aim KP", -1), 1e-9, "box shows KP in use");
    assertEquals(120, Math.toDegrees(turnSettings.aimMaxTurnRate), 1e-6, "zero max turn refused");
    } finally {
      // Back to the defaults for the other tests.
      driver.setRightTriggerAxis(0);
      SmartDashboard.putNumber("Tuning/Aim KP", Constants.Aim.KP); SmartDashboard.putNumber("Tuning/Aim KD", Constants.Aim.KD);
      SmartDashboard.putNumber("Tuning/Aim Max Turn (deg per s)", fullTurn);
      step(2);
    }
  }

  static double headingDeg() { return drivebase().getPose().getRotation().getDegrees(); }

  @Test
  void resettingTheGyroAfterAQuickTurnDoesntTurnBack() {
    DriverStationSim.setAllianceStationId(edu.wpi.first.hal.AllianceStationID.Blue1);
    driver.setPOV(-1);
    step(1); // let the alliance change go through before setting the pose (followAllianceChange)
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

  /** Idle mode of every drive and steering SPARK MAX, as the SPARK MAX reports it. */
  static java.util.List<com.revrobotics.spark.config.SparkBaseConfig.IdleMode> idleModes() {
    var modes = new java.util.ArrayList<com.revrobotics.spark.config.SparkBaseConfig.IdleMode>();
    for (var module : drivebase().getSwerveDrive().getModules()) {
      for (Object motor : new Object[] {module.getDriveMotor().getMotor(), module.getAngleMotor().getMotor()}) {
        modes.add(((com.revrobotics.spark.SparkMax) motor).configAccessor.getIdleMode());
      }
    }
    return modes;
  }

  /** Brake and coast (Robot: coast 10 s after disabling) actually reach the SPARK MAXes. */
  @Test
  void brakeAndCoastReachTheSparkMaxes() throws Exception {
    var brake = com.revrobotics.spark.config.SparkBaseConfig.IdleMode.kBrake;
    var coast = com.revrobotics.spark.config.SparkBaseConfig.IdleMode.kCoast;
    try {
      drivebase().setMotorBrake(false);
      drivebase().waitForIdleModeSends();
      System.out.println("after coast: " + idleModes());
      assertEquals(8, idleModes().size(), "4 drive and 4 steering motors");
      assertTrue(idleModes().stream().allMatch(m -> m == coast), "all coast: " + idleModes());
      assertEquals("Coast", edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getString("Drive/Lock Mode", ""),
          "Locked tile shows coast");
      drivebase().setMotorBrake(true);
      drivebase().waitForIdleModeSends();
      System.out.println("after brake: " + idleModes());
      assertTrue(idleModes().stream().allMatch(m -> m == brake), "all brake: " + idleModes());
      assertEquals("Brake", edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getString("Drive/Lock Mode", ""),
          "Locked tile shows brake");
      drivebase().setXLocked(true);
      assertEquals("Brake + Locked", edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.getString("Drive/Lock Mode", ""),
          "Locked tile shows both");
      drivebase().setXLocked(false);
    } finally {
      drivebase().setMotorBrake(true);
    }
  }

  static boolean opEnabled() {
    return container.coordinator.inputs.operatorEnabled;
  }

  static frc.robot.subsystems.drive.SwerveSubsystem drivebase() {
    return container.drivebase();
  }

  /** Fraction of the way from closed to open the trapdoor is told to be. */
  static double openFraction() {
    return (setpoint() - Constants.TrapDoor.kClosedPosition)
        / (Constants.TrapDoor.kOpenPosition - Constants.TrapDoor.kClosedPosition);
  }

  /** Trigger at axis a: expected fraction open (deadband mapped to 0, full press to 1). */
  static double expected(double a) {
    double d = Constants.TrapDoor.kTriggerDeadband;
    return Math.max(0, (a - d) / (1 - d));
  }

  @Test
  void trapdoorOpensAsFarAsTheTriggerIsPressed() {
    step(20);
    double tol = Constants.TrapDoor.kTriggerSetpointStep / Math.abs(Constants.TrapDoor.kOpenPosition) + 1e-9;
    driver.setLeftTriggerAxis(0.55); step(3);
    assertEquals(expected(0.55), openFraction(), tol, "half pressed: half open");
    assertEquals(0.5, openFraction(), tol);
    driver.setLeftTriggerAxis(0.3); step(3);
    assertEquals(expected(0.3), openFraction(), tol, "follows the trigger back down");
    driver.setLeftTriggerAxis(1); step(3);
    assertEquals(Constants.TrapDoor.kOpenPosition, setpoint(), 1e-9, "fully pressed: fully open");
    driver.setLeftTriggerAxis(0.05); step(3); // under the deadband counts as released
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "released: closed");
  }

  @Test
  void restingTriggerNoiseDoesNotOpen() {
    step(20);
    driver.setLeftTriggerAxis(0.08); step(5);
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9);
  }

  @Test
  void furtherPressedControllerWinsAndAgitateIgnoresTheAmount() {
    var operator = new XboxControllerSim(1);
    step(20);
    driver.setLeftTriggerAxis(0.4); operator.setLeftTriggerAxis(0.8); step(3);
    double tol = Constants.TrapDoor.kTriggerSetpointStep / Math.abs(Constants.TrapDoor.kOpenPosition) + 1e-9;
    assertEquals(expected(0.8), openFraction(), tol, "the trigger pressed further wins");
    driver.setLeftTriggerAxis(0); operator.setLeftTriggerAxis(0); step(20);
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9);
    // Left bumper agitates, and agitating isn't overridden by the trigger amount.
    tapLeftBumper();
    assertTrue(agitating(), "left bumper agitates");
    driver.setLeftTriggerAxis(0.5); step(2); // trigger press doesn't stop agitating
    assertTrue(agitating(), "left trigger doesn't stop agitating");
    tapLeftBumper(); // bumper stops it; trigger still held, so it follows the trigger
    assertFalse(agitating());
    step(2);
    assertEquals(expected(0.5), openFraction(), tol, "after stopping, follows the trigger");
    driver.setLeftTriggerAxis(0); step(3);
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9);
  }

  @Test
  void triggerMovedWhileDisabledDoesNothing() {
    step(20);
    DriverStationSim.setEnabled(false); step(2);
    driver.setLeftTriggerAxis(0.7); step(5);
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9, "no opening while disabled");
    driver.setLeftTriggerAxis(0); step(2);
    DriverStationSim.setEnabled(true); step(3);
    assertEquals(Constants.TrapDoor.kClosedPosition, setpoint(), 1e-9);
  }
}
