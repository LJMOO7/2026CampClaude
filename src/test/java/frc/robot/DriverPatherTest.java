package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Actual controls, scheduler, path follower and maple-sim drivetrain, stepped at 20 ms. */
class DriverPatherTest {
  private static XboxControllerSim pad;
  private static DoubleArrayPublisher requests;
  private static SwerveSubsystem drive;
  private static RobotContainer robot;
  private static final CommandScheduler scheduler = CommandScheduler.getInstance();

  @BeforeAll
  static void setup() throws Exception {
    DriverPather.startupQuietSeconds = 0; // tests pick spots right away
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
    DriverStationSim.notifyNewData();
    robot = new RobotContainer();
    requests = NetworkTableInstance.getDefault().getDoubleArrayTopic("/SmartDashboard/Pather/Request")
        .publish(PubSubOption.keepDuplicates(true));
    pad = new XboxControllerSim(0);
    var field = RobotContainer.class.getDeclaredField("drivebase");
    field.setAccessible(true);
    drive = (SwerveSubsystem) field.get(robot);
    drive.getSwerveDrive().stopOdometryThread();
  }

  static void step(int ticks) {
    for (int i = 0; i < ticks; i++) {
      SimHooks.stepTiming(0.02);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      scheduler.run();
      drive.getSwerveDrive().updateOdometry();
    }
  }

  @BeforeEach
  void reset() {
    scheduler.cancelAll();
    pad.setPOV(-1);
    pad.setRightBumperButton(false);
    pad.setRightStickButton(false);
    pad.setLeftY(0);
    pad.setRightX(0);
    pad.setRightY(0);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
    DriverStationSim.setEnabled(false);
    step(3);
    request(); // the picked point outlives a disable, so every test starts with none
    DriverStationSim.setEnabled(true);
    step(3);
    place(8, 4, 180);
  }

  static void place(double x, double y, double degrees) {
    drive.resetOdometry(new Pose2d(x, y, Rotation2d.fromDegrees(degrees)));
    drive.zeroSimVelocity();
    step(15);
  }

  static String status() {
    return SmartDashboard.getString("Pather/Status", "");
  }

  static boolean active() {
    return SmartDashboard.getBoolean("Pather/Active", false);
  }

  static void request(double... point) {
    requests.set(point);
    step(2);
  }

  static void hold(boolean down) {
    pad.setRightBumperButton(down);
    step(2);
  }

  @Test
  void operatorHeldAcrossEnableCannotDriveIntoWallOrBlockDriver() {
    var operator = new XboxControllerSim(1);
    operator.setPOV(-1);
    DriverStationSim.setEnabled(false);
    operator.setLeftX(-1);
    step(3);
    DriverStationSim.setEnabled(true);
    step(30);
    assertEquals("Center operator stick", SmartDashboard.getString("Drive/Input Source", ""));
    assertEquals(4, drive.getPose().getY(), 0.04);
    pad.setLeftY(0.8);
    step(15);
    assertEquals("Driver stick", SmartDashboard.getString("Drive/Input Source", ""));
    assertTrue(drive.getPose().getX() > 8.1);
    pad.setLeftY(0);
    operator.setLeftX(0);
    step(10);
    operator.setLeftX(-0.8);
    step(10);
    assertEquals("Operator stick", SmartDashboard.getString("Drive/Input Source", ""));
    operator.setLeftX(0);
    step(2);
  }

  @Test
  void stickClickDoesNotCaptureManualTurningOrPlaceAPoint() {
    Pose2d before = drive.getPose();
    pad.setRightStickButton(true);
    pad.setRightX(0.8);
    step(18);
    assertTrue(Math.abs(before.getRotation().minus(drive.getPose().getRotation()).getDegrees()) > 5);
    assertEquals(0, SmartDashboard.getNumberArray("Pather/Target", new double[0]).length);
    assertFalse(active());
  }

  @Test
  void noTargetInvalidTargetsAndHeldAcrossEnableCannotStart() {
    hold(true);
    assertFalse(active());
    for (double[] bad : new double[][] {{-1, 1}, {Double.NaN, 2}, {2}, {}}) {
      hold(false);
      request(bad);
      hold(true);
      assertFalse(active(), status());
    }
    request(9, 4);
    assertFalse(active());
    DriverStationSim.setEnabled(false);
    step(2);
    DriverStationSim.setEnabled(true);
    step(2);
    request(9, 4);
    assertFalse(active());
    hold(false);
    hold(true);
    assertTrue(active(), status());
    DriverStationSim.setAutonomous(true);
    step(2);
    assertFalse(active());
    hold(false);
    request(10, 3);
    hold(true);
    assertFalse(active());
  }

  @Test
  void sticksAreIgnoredWhileRbIsHeldAndReleaseDisableAndNewTargetStopTheTrip() {
    request(14, 4);
    assertFalse(active());
    hold(true);
    assertTrue(active(), status());
    pad.setLeftY(0.8); // a stuck or bumped stick must not cancel or steer a trip RB is holding
    step(5);
    assertTrue(active(), status());
    pad.setLeftY(0);
    step(5);
    assertTrue(active(), status());
    hold(false);
    assertFalse(active());
    assertSame(drive.getDefaultCommand(), drive.getCurrentCommand());
    hold(true);
    assertTrue(active());
    request(); // clearing the point stops the trip; RB must be pressed again
    assertFalse(active());
    request(14, 4);
    hold(false);
    hold(true);
    assertTrue(active());
    DriverStationSim.setEnabled(false);
    step(2);
    assertFalse(active());
  }

  @Test
  void aPointOnAnObstacleMovesToTheNearestFreeSpot() {
    step(3);
    request(4.625, 4.03); // inside the blue hub
    var target = SmartDashboard.getNumberArray("Pather/Target", new double[0]);
    assertEquals(2, target.length);
    assertTrue(AutoStart.pointIsReachable(new edu.wpi.first.math.geometry.Translation2d(target[0], target[1]),
        edu.wpi.first.math.geometry.Rotation2d.fromDegrees(0)) || status().startsWith("Point moved"), status());
    assertTrue(status().startsWith("Point moved"), status());
  }

  @Test
  void pointsCanBePlottedInAnyModeAndStayUntilReplacedOrCleared() {
    DriverStationSim.setEnabled(false);
    step(3);
    request(9, 5);
    assertArrayEquals(new double[] {9, 5}, SmartDashboard.getNumberArray("Pather/Target", new double[0]), 1e-9);
    assertTrue(status().startsWith("Point set"), status());
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    step(3);
    request(10, 3);
    assertArrayEquals(new double[] {10, 3}, SmartDashboard.getNumberArray("Pather/Target", new double[0]), 1e-9);
    hold(true);
    assertFalse(active(), "RB does nothing in autonomous");
    hold(false);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(false);
    step(3);
    DriverStationSim.setEnabled(true);
    step(3);
    assertArrayEquals(new double[] {10, 3}, SmartDashboard.getNumberArray("Pather/Target", new double[0]), 1e-9,
        "the point survives a disable");
    hold(true);
    assertTrue(active(), status());
    hold(false);
    request();
    assertEquals(0, SmartDashboard.getNumberArray("Pather/Target", new double[] {1}).length);
    hold(true);
    assertFalse(active());
    assertTrue(status().contains("Pick a point"), status());
  }

  @Test
  void aPickedPointNeverMovesTheRobotByItself() {
    request(14, 4);
    Pose2d before = drive.getPose();
    step(250);
    assertEquals(0, drive.getPose().getTranslation().getDistance(before.getTranslation()), 0.02);
    assertFalse(active());
    assertEquals("none", SmartDashboard.getString("Drive/Input Detail", ""));
  }

  @Test
  void inputDetailNamesTheDeflectedStick() {
    var operator = new XboxControllerSim(1);
    operator.setPOV(-1);
    operator.setLeftX(-1);
    step(3);
    assertEquals("Operator LX -1.00", SmartDashboard.getString("Drive/Input Detail", ""));
    operator.setLeftX(0);
    pad.setRightY(0.5);
    step(3);
    assertEquals("Driver RY 0.50", SmartDashboard.getString("Drive/Input Detail", ""));
    pad.setRightY(0);
    step(3);
    assertEquals("none", SmartDashboard.getString("Drive/Input Detail", ""));
  }

  @Test
  void drivesAroundHubsAndStopsOnBothAlliances() throws Exception {
    for (boolean red : new boolean[] {true, false}) {
      DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
      step(4);
      place(red ? 14 : 2.54, 4, red ? 180 : 0);
      Translation2d goal = new Translation2d(red ? 8 : 8.54, 4);
      request(goal.getX(), goal.getY());
      hold(true);
      assertTrue(active(), status());
      double minGap = 10;
      for (int i = 0; i < 620 && active(); i++) {
        if (status().equals("Planning")) Thread.sleep(1); // let the background planner run
        step(1);
        minGap = Math.min(minGap, AvoidObstacles.gap(drive.getPose().getTranslation()));
      }
      step(20);
      Pose2d end = drive.getSwerveDrive().getSimulationDriveTrainPose().orElseThrow();
      System.out.println("end " + end + " gap " + minGap + " status " + status());
      assertEquals("Arrived", status());
      assertTrue(end.getTranslation().getDistance(goal) < 0.18, end.toString());
      assertTrue(minGap > -0.03);
      assertEquals(0, end.getRotation().minus(red ? Rotation2d.k180deg : Rotation2d.kZero).getDegrees(), 4);
      assertFalse(active());
      hold(false);
    }
  }

  @Test
  void correctionActuallyReachesRedStartsBeforeRunning() throws Exception {
    for (String name : new String[] {"New Auto", "Rebuilt 1 Sweep"}) {
      var auto = new com.pathplanner.lib.commands.PathPlannerAuto(name);
      var goal = AutoStart.startPose(auto);
      var path = com.pathplanner.lib.commands.PathPlannerAuto.getPathGroupFromAutoFile(name).get(0);
      Rotation2d travel = com.pathplanner.lib.util.FlippingUtil.flipFieldRotation(path.getInitialHeading());
      for (double[] p : new double[][] {{8.2, 2.5}, {12.12, 2.05}, {14, 5.5}}) {
        place(p[0], p[1], 90);
        Pose2d[] atJoin = {null};
        String[] message = {""};
        var command = new RouteDrive(drive, goal, travel, s -> message[0] = s)
            .thenRun(Commands.runOnce(() -> atJoin[0] = drive.getPose()));
        scheduler.schedule(command);
        for (int i = 0; i < 620 && command.isScheduled(); i++) {
          if (i % 5 == 0) Thread.sleep(1);
          step(1);
        }
        System.out.println("correction " + name + " from " + p[0] + " reached " + drive.getPose()
            + " goal " + goal + " " + message[0]);
        assertNotNull(atJoin[0], message[0]);
        assertTrue(AutoStart.offsetMeters(atJoin[0], goal) < AutoStart.JOIN_RADIUS_METERS);
      }
    }
  }

  @Test
  void releaseDuringMotionReturnsToManualAndCannotRestart() throws Exception {
    request(14, 2.6);
    hold(true);
    for (int i = 0; i < 150 && drive.getPose().getX() < 8.6; i++) {
      if (status().equals("Planning")) Thread.sleep(1);
      step(1);
    }
    assertTrue(drive.getPose().getX() >= 8.6, status());
    hold(false);
    step(35);
    assertFalse(active());
    assertSame(drive.getDefaultCommand(), drive.getCurrentCommand());
    assertTrue(drive.getPose().getX() < 11);
    assertTrue(Math.abs(drive.getFieldVelocity().vxMetersPerSecond) < 0.1);
  }

  @Test
  void redBumpToTrenchStopsAtTheRequestedPoint() throws Exception {
    place(12.12, 2.05, 90);
    request(12.11, 0.63);
    hold(true);
    for (int i = 0; i < 620 && active(); i++) {
      if (status().equals("Planning")) Thread.sleep(1);
      step(1);
    }
    step(20);
    assertEquals("Arrived", status(), drive.getPose().toString());
    assertTrue(drive.getPose().getTranslation().getDistance(new Translation2d(12.11, 0.63)) < 0.18);
  }

  @Test
  void timedOutCorrectionCannotStartAuto() throws Exception {
    boolean[] ran = {false};
    String[] result = {""};
    var route = new RouteDrive(drive, new Pose2d(14, 4, Rotation2d.kZero),
        Rotation2d.kZero, text -> result[0] = text);
    var auto = route.thenRun(Commands.runOnce(() -> ran[0] = true));
    scheduler.schedule(auto);
    step(2);
    SimHooks.stepTiming(Constants.AutoStart.MAX_DRIVE_SECONDS);
    step(5);
    assertFalse(auto.isScheduled());
    assertFalse(ran[0]);
    assertTrue(result[0].contains("Timed out"), result[0]);
  }

  @Test
  void impossibleCorrectionDoesNotLaunchTheAuto() throws Exception {
    var ran = new boolean[1];
    var route = new RouteDrive(drive, new Pose2d(Constants.Field.RED_HUB, Rotation2d.kZero),
        Rotation2d.kZero, text -> {});
    var auto = route.thenRun(Commands.runOnce(() -> ran[0] = true));
    scheduler.schedule(auto);
    for (int i = 0; i < 620 && auto.isScheduled(); i++) {
      Thread.sleep(1);
      step(1);
    }
    assertFalse(auto.isScheduled());
    assertFalse(ran[0]);
  }

  @Test
  void elasticSpotListAndXYBoxesPickPointsWithoutTheWebsite() throws Exception {
    for (var spot : DriverPather.SPOTS.entrySet()) {
      for (double heading : new double[] {0, 90, 180}) {
        assertTrue(AutoStart.pointIsReachable(spot.getValue(), Rotation2d.fromDegrees(heading)),
            spot.getKey() + " at " + heading);
      }
    }
    SmartDashboard.putNumber("Pather/X", 9.5);
    SmartDashboard.putNumber("Pather/Y", 3.0);
    SmartDashboard.putBoolean("Pather/Set X Y", true);
    step(3);
    assertArrayEquals(new double[] {9.5, 3.0}, SmartDashboard.getNumberArray("Pather/Target", new double[0]), 1e-9);
    assertFalse(SmartDashboard.getBoolean("Pather/Set X Y", true));
    hold(true);
    assertTrue(active(), status());
    hold(false);
    SmartDashboard.putBoolean("Pather/Clear", true);
    step(3);
    assertEquals(0, SmartDashboard.getNumberArray("Pather/Target", new double[] {1}).length);
    SmartDashboard.putNumber("Pather/X", Double.NaN);
    SmartDashboard.putBoolean("Pather/Set X Y", true);
    step(3);
    assertEquals("Invalid point", status());
    edu.wpi.first.networktables.NetworkTableInstance.getDefault()
        .getStringTopic("/SmartDashboard/Pather/Spot/selected").publish().set("Field center");
    edu.wpi.first.networktables.NetworkTableInstance.getDefault().flushLocal();
    Thread.sleep(100);
    SmartDashboard.updateValues(); // TimedRobot does this every loop
    step(3);
    assertArrayEquals(new double[] {8.27, 4.03}, SmartDashboard.getNumberArray("Pather/Target", new double[0]), 1e-9);
  }

  @Test
  void driverTripsStopOnThePointWithoutOvershooting() throws Exception {
    double[][] cases = {{14, 4, 180, 8, 4}, {8, 4, 180, 8, 6.5}, {12, 2, 90, 9.5, 3}, {16.05, 7.6, 180, 10, 7}};
    for (double[] c : cases) {
      place(c[0], c[1], c[2]);
      Translation2d goal = new Translation2d(c[3], c[4]);
      request(goal.getX(), goal.getY());
      hold(true);
      double maxPast = -9;
      Translation2d dir = goal.minus(drive.getPose().getTranslation());
      dir = dir.div(dir.getNorm());
      for (int i = 0; i < 800 && (i < 5 || active()); i++) {
        if (status().equals("Planning")) Thread.sleep(1);
        step(1);
        // The pose estimate carries the sim's own odometry offset, so judge by where it thinks it is.
        Translation2d now = drive.getPose().getTranslation();
        maxPast = Math.max(maxPast, now.minus(goal).getX() * dir.getX() + now.minus(goal).getY() * dir.getY());
      }
      assertEquals("Arrived", status());
      assertTrue(maxPast < 0.12, "overshot by " + maxPast + " going to " + goal);
      step(30);
      assertTrue(drive.getPose().getTranslation().getDistance(goal) < 0.1);
      hold(false);
    }
  }

  @Test
  void pointsPlottedWhileRbIsHeldAreVisitedInOrder() throws Exception {
    place(14, 4, 180);
    request(10, 4);
    hold(true);
    assertTrue(active(), status());
    request(10, 6.5); // picked while driving: added, the trip keeps going
    assertTrue(active(), status());
    assertArrayEquals(new double[] {10, 6.5},
        NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Pather/Queue").getDoubleArray(new double[0]), 0.3);
    Translation2d first = new Translation2d(10, 4), second = new Translation2d(10, 6.5);
    double closestToFirst = 99, speedAtFirst = 0, slowest = 99;
    String where = "";
    boolean cruising = false;
    for (int i = 0; i < 1500 && (i < 5 || active() || drive.getPose().getTranslation().getDistance(second) > 0.3); i++) {
      if (status().equals("Planning")) Thread.sleep(1);
      step(1);
      var v = drive.getFieldVelocity();
      double speed = Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond);
      double d = drive.getPose().getTranslation().getDistance(first);
      if (d < closestToFirst) {
        closestToFirst = d;
        speedAtFirst = speed;
      }
      if (speed > 1.0) cruising = true;
      if (cruising && drive.getPose().getTranslation().getDistance(second) > 0.8 && speed < slowest) { slowest = speed; where = i + " " + status() + " " + drive.getPose().getTranslation(); }
    }
    assertTrue(closestToFirst < 0.4, "never got to the first point: " + closestToFirst + " " + status() + " " + drive.getPose());
    assertTrue(speedAtFirst > 0.6, "stopped at the first point: " + speedAtFirst);
    assertTrue(slowest > 0.4, "stuttered on the way: " + slowest + " at " + where);
    assertTrue(drive.getPose().getTranslation().getDistance(second) < 0.3, "ended at " + drive.getPose());
  }

  @Test
  void pointsHuggingTheHubStillGetVisitedInOrder() throws Exception {
    place(14, 4, 180);
    request(11, 4);
    hold(true);
    assertTrue(active(), status());
    request(11, 6.5); // picked while driving: added, the trip keeps going
    assertTrue(active(), status());
    assertArrayEquals(new double[] {11, 6.5},
        NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Pather/Queue").getDoubleArray(new double[0]), 0.3);
    Translation2d first = new Translation2d(11, 4), second = new Translation2d(11, 6.5);
    double closestToFirst = 99, speedAtFirst = 0, slowest = 99;
    for (int i = 0; i < 1500 && (i < 5 || active() || drive.getPose().getTranslation().getDistance(second) > 0.3); i++) {
      Thread.sleep(2);
      step(1);
      var v = drive.getFieldVelocity();
      double speed = Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond);
      double d = drive.getPose().getTranslation().getDistance(first);
      if (d < closestToFirst) {
        closestToFirst = d;
        speedAtFirst = speed;
      }
      if (i > 25 && drive.getPose().getTranslation().getDistance(second) > 0.8) slowest = Math.min(slowest, speed);
    }
    assertTrue(closestToFirst < 0.4, "never got to the first point: " + closestToFirst + " " + status() + " " + drive.getPose());
    assertTrue(drive.getPose().getTranslation().getDistance(second) < 0.3, "ended at " + drive.getPose());
    assertTrue(speedAtFirst > 0.8, "stopped at the first point instead of carrying on: " + speedAtFirst);
  }

  @Test
  void releasingRbAndPressingAgainGoesStraightToTheSecondPoint() throws Exception {
    place(14, 4, 180);
    request(11, 4);
    hold(true);
    request(9, 6);
    step(10);
    hold(false); // gives up on the first point
    assertFalse(active());
    hold(true);
    assertTrue(active(), status());
    Translation2d second = new Translation2d(9, 6);
    for (int i = 0; i < 1500 && (i < 5 || active()); i++) {
      if (status().equals("Planning")) Thread.sleep(1);
      step(1);
    }
    assertTrue(drive.getPose().getTranslation().getDistance(second) < 0.3, "ended at " + drive.getPose());
    assertEquals("Arrived", status());
  }

  @Test
  void pointsPickedAfterRbIsAlreadyDownQueueUpAndDriveOnTheNextPress() throws Exception {
    place(14, 4, 180);
    hold(true);
    request(10, 4);
    request(10, 6.5);
    for (int i = 0; i < 100 && NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Field/Pather Next")
        .getDoubleArray(new double[0]).length == 0; i++) {
      Thread.sleep(5);
      step(1);
    }
    assertTrue(NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Field/Pather Next")
        .getDoubleArray(new double[0]).length > 0, "the later leg is shown dotted before driving");
    assertTrue(NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Field/Pather Route")
        .getDoubleArray(new double[0]).length > 0, "the first leg is shown before driving");
    assertFalse(active(), "nothing drives until RB is pressed again");
    assertArrayEquals(new double[] {10, 6.5},
        NetworkTableInstance.getDefault().getEntry("/SmartDashboard/Pather/Queue").getDoubleArray(new double[0]), 0.3);
    hold(false);
    hold(true);
    assertTrue(active(), status());
    Translation2d first = new Translation2d(10, 4), second = new Translation2d(10, 6.5);
    double closest = 99, atFirst = 0;
    for (int i = 0; i < 1500 && (i < 5 || active()); i++) {
      if (status().equals("Planning") || i < 40) Thread.sleep(2);
      step(1);
      double d1 = drive.getPose().getTranslation().getDistance(first);
      if (d1 < closest) {
        closest = d1;
        atFirst = Math.hypot(drive.getFieldVelocity().vxMetersPerSecond, drive.getFieldVelocity().vyMetersPerSecond);
      }
    }
    System.out.println("PRE speedAtFirst=" + atFirst + " status=" + status());
    assertTrue(closest < 0.4, "skipped the first point: " + closest);
    assertTrue(atFirst > 0.5, "stopped at the first point: " + atFirst);
    assertTrue(drive.getPose().getTranslation().getDistance(second) < 0.3, "ended at " + drive.getPose());
  }

  @Test
  void aCorrectionFromThePageIsAppendedToTheTrainingFile() throws Exception {
    var file = java.nio.file.Path.of("training", "pather-corrections.jsonl");
    long before = java.nio.file.Files.exists(file) ? java.nio.file.Files.readAllLines(file).size() : 0;
    var publisher = NetworkTableInstance.getDefault().getStringTopic("/SmartDashboard/Pather/Report").publish();
    String marker = "{\"version\":1,\"note\":\"unit-test-" + System.nanoTime() + "\",\"corrected\":[[1,2],[3,4]]}";
    publisher.set(marker);
    NetworkTableInstance.getDefault().flush();
    for (int i = 0; i < 20 && SmartDashboard.getNumber("Pather/Reports Saved", 0) < 1; i++) {
      Thread.sleep(10);
      step(1);
    }
    var lines = java.nio.file.Files.readAllLines(file);
    assertEquals(before + 1, lines.size());
    assertEquals(marker, lines.get(lines.size() - 1));
    // remove the test's own line so the real data stays clean
    java.nio.file.Files.write(file, lines.subList(0, lines.size() - 1));
  }
}
