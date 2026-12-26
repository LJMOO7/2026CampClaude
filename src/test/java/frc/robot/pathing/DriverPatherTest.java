package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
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
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.SwerveSubsystem;
import java.util.LongSummaryStatistics;
import org.junit.jupiter.api.AfterAll;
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
  private static final LongSummaryStatistics schedulerTime = new LongSummaryStatistics();
  private static long schedulerOverruns;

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
    drive = robot.drivebase();
  }

  static void step(int ticks) {
    for (int i = 0; i < ticks; i++) {
      // Freeze simulated time until the route submitted by the previous tick is ready.
      // A fixed sleep lets fast computers advance the robot past the hand-off while a
      // slow planner is still working. A watchdog fails if the worker gets stuck.
      RoutePlannerWait.awaitCompletion();
      SimHooks.stepTiming(0.02);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      long start = System.nanoTime();
      scheduler.run();
      long nanos = System.nanoTime() - start;
      schedulerTime.accept(nanos);
      if (nanos >= 20_000_000) schedulerOverruns++;
    }
  }

  @AfterAll
  static void reportSchedulerTiming() {
    System.out.printf("Simulator scheduler: %,d ticks, %.3f ms average, %.3f ms peak, %d at or above 20 ms%n",
        schedulerTime.getCount(), schedulerTime.getAverage() / 1e6, schedulerTime.getMax() / 1e6,
        schedulerOverruns);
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

  static SwerveSubsystem robotDrive() {
    return drive;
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
    step(down ? 2 : 4); // a release counts after 0.05 s
  }

  @Test
  void theWheelsMeasureHowFarTheRobotTurned() {
    step(10);
    double wheelsBefore = drive.getWheelHeadingRadians();
    double turned = 0;
    var last = drive.getPose().getRotation();
    pad.setRightX(-0.6);
    for (int i = 0; i < 100; i++) {
      step(1);
      var now = drive.getPose().getRotation();
      turned += now.minus(last).getRadians();
      last = now;
    }
    pad.setRightX(0);
    assertTrue(Math.abs(turned) > Math.toRadians(45), "it turned " + Math.toDegrees(turned));
    double byWheels = drive.getWheelHeadingRadians() - wheelsBefore;
    assertEquals(1, byWheels / turned, 0.15, "wheels " + Math.toDegrees(byWheels) + ", gyro " + Math.toDegrees(turned));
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
  void stickOverrideClearAndDisableStopTheTrip() {
    request(14, 4);
    assertFalse(active());
    hold(true);
    assertTrue(active(), status());
    pad.setLeftY(0.8); // manual takeover works even while RB is still down
    step(5);
    assertFalse(active(), status());
    pad.setLeftY(0);
    step(5);
    assertFalse(active(), "centering the stick must not restart the trip");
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
  void bezierCannotCutBackIntoWallPaddingOrCrossTheHub() {
    var corner = new Translation2d(0.425, 0.425);
    var open = new Translation2d(2, 3);
    var backToWall = java.util.List.of(corner, open, corner);
    assertEquals(1, BezierRoute.badLeg(backToWall, BezierRoute.handles(backToWall)));
    var acrossHub = java.util.List.of(new Translation2d(2, 4), new Translation2d(8, 4));
    assertEquals(0, BezierRoute.badLeg(acrossHub, BezierRoute.handles(acrossHub)));
  }

  @Test
  void previewAndDriveUseTheSameBezierFromTheOriginCorner() throws Exception {
    place(0.425, 0.425, 0);
    var from = drive.getPose();
    var point = new Translation2d(2, 3);
    var limits = drive.startConstraints();
    var constraints = new com.pathplanner.lib.path.PathConstraints(
        Math.min(limits.maxVelocityMPS(), Constants.AutoStart.POINT_MAX_SPEED),
        Constants.AutoStart.POINT_MAX_ACCEL, limits.maxAngularVelocityRadPerSec(),
        limits.maxAngularAccelerationRadPerSecSq());
    var guide = AutoStart.routeToPoint(AutoRoute.fromDeploy(), from, point, constraints);
    assertNotNull(guide);
    var curve = BezierRoute.fit(from, java.util.List.of(point), guide, constraints);
    assertNotNull(curve, "a curve can leave the wall padding at the starting corner");
    var line = drive.getSwerveDrive().field.getObject("Pather Route");
    try (var curves = new DrivenCurveHistory()) {
      request(point.getX(), point.getY());
      for (int i = 0; i < 200 && line.getPoses().isEmpty(); i++) {
        Thread.sleep(5);
        step(1);
      }
      assertEquals(curve.numPoints(), line.getPoses().size());
      for (int i = 0; i < curve.numPoints(); i++) {
        assertEquals(0, curve.getPoint(i).position.getDistance(line.getPoses().get(i).getTranslation()), 0.001);
      }
      assertTrue(curves.snapshot().isEmpty(), "a preview is not a driven curve");
      hold(true);
      hold(false);
      for (int i = 0; i < 620 && active(); i++) {
        if (status().equals("Planning")) Thread.sleep(1);
        step(1);
      }
      assertEquals("Arrived", status());
      assertEquals(1, curves.total());
      var actual = curves.snapshot().get(0);
      assertEquals(curve.getWaypoints().size(), actual.size());
      for (int i = 0; i < actual.size(); i++) {
        var w = curve.getWaypoints().get(i);
        var a = w.anchor();
        var in = i == 0 ? a : w.prevControl();
        var out = i == actual.size() - 1 ? a : w.nextControl();
        assertArrayEquals(new double[] {a.getX(), a.getY(), in.getX(), in.getY(), out.getX(), out.getY()},
            actual.get(i), 0.001);
      }
    }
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
  void tapStartsAndSecondTapStopsASinglePointTrip() throws Exception {
    request(14, 2.6);
    hold(true);
    for (int i = 0; i < 150 && drive.getPose().getX() < 8.6; i++) {
      if (status().equals("Planning")) Thread.sleep(1);
      step(1);
    }
    assertTrue(drive.getPose().getX() >= 8.6, status());
    hold(false);
    assertTrue(active(), "the trip continues after release");
    hold(true);
    hold(false);
    step(35);
    assertFalse(active());
    assertSame(drive.getDefaultCommand(), drive.getCurrentCommand());
    assertTrue(drive.getPose().getX() < 11);
    assertTrue(Math.abs(drive.getFieldVelocity().vxMetersPerSecond) < 0.1);
  }

  @Test
  void wallEdgePicksFromEitherDepotRouteThroughTheTrench() throws Exception {
    for (boolean mirrored : new boolean[] {false, true}) {
      var depot = mirrored ? new Translation2d(16.056365, 1.786663) : new Translation2d(0.484635, 6.265337);
      var pick = mirrored ? new Translation2d(10.49041, 0.45952) : new Translation2d(6.05059, 7.59248);
      place(depot.getX(), depot.getY(), mirrored ? 180 : 0);
      request(pick.getX(), pick.getY());
      var coordinates = SmartDashboard.getNumberArray("Pather/Target", new double[0]);
      assertEquals(2, coordinates.length);
      var target = new Translation2d(coordinates[0], coordinates[1]);
      assertTrue(target.getDistance(pick) < 0.1, "pick moved to " + target);
      assertTrue(AvoidObstacles.gap(target) >= 0.02, "wall clearance at " + target);

      hold(true);
      hold(false);
      double minGap = Double.POSITIVE_INFINITY;
      boolean usedTrench = false;
      double trenchX = mirrored ? Constants.Field.RED_HUB.getX() : Constants.Field.BLUE_HUB.getX();
      for (int ticks = 0; ticks < 700 && active(); ticks++) {
        for (int wait = 0; wait < 1000 && RouteDrive.PLANNING.get() > 0; wait++) Thread.sleep(1);
        step(1);
        var position = drive.getPose().getTranslation();
        var bumperReach = AvoidObstacles.bumperReach(drive.getPose().getRotation());
        minGap = Math.min(minGap, AvoidObstacles.gap(position, bumperReach));
        usedTrench |= Math.abs(position.getX() - trenchX) < 0.1 && AutoRoute.inTrenchLane(position.getY());
      }
      assertEquals("Arrived", status(), drive.getPose().toString());
      assertTrue(usedTrench, "the route should go through the trench beside the depot");
      assertTrue(drive.getPose().getTranslation().getDistance(target) < 0.1);
      assertTrue(minGap >= 0.01, "minimum bumper gap " + minGap);
    }
  }

  @Test
  void anglesIntoAllFourTrenchesWithBumperClearance() throws Exception {
    for (double x : new double[] {4.625, 11.915}) {
      for (double y : new double[] {0.72, 7.34}) {
        place(x - 1.8, y, 30);
        var target = new Translation2d(x + 1.8, y);
        request(target.getX(), target.getY());
        hold(true);
        hold(false);
        double minGap = Double.POSITIVE_INFINITY;
        boolean usedTrench = false;
        for (int ticks = 0; ticks < 700 && active(); ticks++) {
          for (int wait = 0; wait < 1000 && RouteDrive.PLANNING.get() > 0; wait++) Thread.sleep(1);
          step(1);
          var pose = drive.getSwerveDrive().getSimulationDriveTrainPose().orElseThrow();
          var p = pose.getTranslation();
          usedTrench |= Math.abs(p.getX() - x) < 0.1 && AutoRoute.inTrenchLane(p.getY());
          minGap = Math.min(minGap, AvoidObstacles.gap(p, AvoidObstacles.bumperReach(pose.getRotation())));
        }
        assertEquals("Arrived", status(), "trench at " + x + ", " + y + " from " + drive.getPose());
        assertTrue(usedTrench);
        assertTrue(minGap >= 0.01, "bumper clearance " + minGap + " at trench " + x + ", " + y);
      }
    }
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
      assertEquals("Arrived", status(), java.util.Arrays.toString(c));
      assertTrue(maxPast < 0.12, "overshot by " + maxPast + " going to " + goal);
      step(30);
      assertTrue(drive.getPose().getTranslation().getDistance(goal) < 0.1);
      hold(false);
    }
  }

  @Test
  void blockedCurveSplitsAroundHubWithoutAStopAtTheJoin() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var start = new Pose2d(2.54, 4, Rotation2d.kZero);
    var target = new Translation2d(8, 4);
    var limits = new PathConstraints(Constants.AutoStart.POINT_MAX_SPEED,
        Constants.AutoStart.POINT_MAX_ACCEL, 6, 12);
    var targets = java.util.List.of(target);
    var straight = new PathPlannerPath(PathPlannerPath.waypointsFromPoses(
        java.util.List.of(start, new Pose2d(target, Rotation2d.kZero))),
        limits, null, new GoalEndState(0, Rotation2d.kZero));
    assertNull(BezierRoute.fit(start, targets, straight, limits));
    assertNotNull(RouteDrive.fitRoute(grid, start, targets, null, limits));
    var path = RouteDrive.fitRoute(grid, start, targets, straight, limits);
    assertNotNull(path);
    assertTrue(path.getWaypoints().size() >= 3);
    assertTrue(grid.forBumpers(AutoStart.pointReach(start.getRotation())).isTraversable(path.getPathPoses()));
    assertEquals(0, path.getGoalEndState().velocityMPS());
    assertEquals(target, path.getWaypoints().get(path.getWaypoints().size() - 1).anchor());
    assertNull(RouteDrive.fitRoute(grid, start, java.util.List.of(Constants.Field.BLUE_HUB), null, drive.startConstraints()));

    place(start.getX(), start.getY(), 0);
    var follow = drive.followPath(path);
    scheduler.schedule(follow);
    double minGap = 99, slowest = 99;
    for (int i = 0; i < 600 && follow.isScheduled(); i++) {
      step(1);
      var here = drive.getPose().getTranslation();
      minGap = Math.min(minGap, AvoidObstacles.gap(here));
      if (here.getDistance(start.getTranslation()) > 1 && here.getDistance(target) > 1) {
        var v = drive.getFieldVelocity();
        slowest = Math.min(slowest, Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond));
      }
    }
    assertFalse(follow.isScheduled());
    assertTrue(slowest > 0.5 && slowest < 99, "speed through the detour " + slowest);
    assertTrue(minGap >= 0, "minimum gap " + minGap);
    assertTrue(drive.getPose().getTranslation().getDistance(target) < 0.3);
  }

  @Test
  void repeatedPointAdditionsWhileDriving() throws Exception {
    place(1.3, 0.75, 0);
    request(4.5, 0.75);
    hold(true);
    hold(false);
    int added = 0;
    double minSpeed = Double.POSITIVE_INFINITY;
    double minGap = Double.POSITIVE_INFINITY;
    for (int ticks = 0; ticks < 550 && active(); ticks++) {
      double x = drive.getPose().getX();
      if (added < 12 && x > 2.3 + added * 0.82) {
        requests.set(new double[] {5.3 + added * 0.82, 0.75});
        added++;
      }
      step(1);
      var pose = drive.getPose();
      var speed = drive.getFieldVelocity().vxMetersPerSecond;
      minGap = Math.min(minGap, AvoidObstacles.gap(pose.getTranslation()));
      if (x > 4.5 && x < 11.0) minSpeed = Math.min(minSpeed, speed);
    }
    assertEquals(12, added);
    assertEquals("Arrived", status());
    assertTrue(drive.getPose().getTranslation().getDistance(new Translation2d(14.32, 0.75)) < 0.1);
    assertTrue(minGap >= 0, "minimum gap " + minGap);
    assertTrue(minSpeed > 3.2 && Double.isFinite(minSpeed), "minimum speed " + minSpeed);
  }

  @Test
  void keepsAcceleratingWhileStraightTargetsAreAdded() throws Exception {
    place(2, 0.75, 0);
    request(6.5, 0.75);
    hold(true);
    hold(false);
    double peak = 0, minGap = 99, worstDip = 0, atLastAddition = 0;
    int added = 0;
    for (int ticks = 0; ticks < 650 && active(); ticks++) {
      for (int w = 0; w < 1000 && RouteDrive.PLANNING.get() > 0; w++) Thread.sleep(1);
      var here = drive.getPose().getTranslation();
      if (added < 6 && here.getX() > 2.4 + added * 0.6) {
        requests.set(new double[] {8 + added * 1.2, 0.75});
        added++;
        atLastAddition = drive.getFieldVelocity().vxMetersPerSecond;
      }
      step(1);
      var v = drive.getFieldVelocity();
      double speed = Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond);
      if (here.getX() < 9.5) {
        worstDip = Math.max(worstDip, peak - speed);
        peak = Math.max(peak, speed);
      }
      minGap = Math.min(minGap, AvoidObstacles.gap(here));
    }
    assertEquals(6, added);
    assertEquals("Arrived", status());
    assertTrue(minGap >= 0, "minimum gap " + minGap);
    assertTrue(atLastAddition > 3, "speed while adding points " + atLastAddition);
    assertTrue(peak > 3.4, "peak speed " + peak);
    assertTrue(worstDip < 0.25, "slowed down by " + worstDip);
    assertTrue(drive.getPose().getTranslation().getDistance(new Translation2d(14, 0.75)) < 0.1);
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
      // An appended point changes the status while the background planner is still working.
      // Keep simulated time from racing ahead of it, as in TrainingBase.
      for (int wait = 0; wait < 1000 && RouteDrive.PLANNING.get() > 0; wait++) Thread.sleep(1);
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

  /** In the sim the page and the controller bridge both write the controller, so a held button drops out for a loop. */
  @Test
  void aDropoutWhileRbIsHeldNeitherStopsTheTripNorSkipsAPoint() {
    var first = new Translation2d(10, 6);
    var last = new Translation2d(7, 6.5);
    request(first.getX(), first.getY());
    hold(true);
    request(last.getX(), last.getY());
    double closest = 9;
    for (int i = 0; i < 800 && (i < 5 || active()); i++) {
      pad.setRightBumperButton(i % 15 != 14); // one loop off, then down again
      step(1);
      closest = Math.min(closest, drive.getPose().getTranslation().getDistance(first));
    }
    assertEquals("Arrived", status());
    assertTrue(closest < 0.36, "went past the first point " + closest + " m away");
    assertTrue(drive.getPose().getTranslation().getDistance(last) < 0.05, drive.getPose().toString());
  }

  @Test
  void secondTapSkipsToTheNextPoint() throws Exception {
    place(14, 4, 180);
    request(11, 4);
    hold(true);
    request(9, 6);
    step(10);
    hold(false);
    assertTrue(active(), "the trip continues after release");
    hold(true); // skip the first point
    assertTrue(active(), status());
    Translation2d second = new Translation2d(9, 6);
    for (int i = 0; i < 1500 && (i < 5 || active()); i++) {
      // A skip replans on the move without setting the status to "Planning".
      for (int wait = 0; wait < 1000 && RouteDrive.PLANNING.get() > 0; wait++) Thread.sleep(1);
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
}
