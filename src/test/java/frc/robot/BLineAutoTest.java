package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.pathing.AvoidObstacles;
import frc.robot.subsystems.drive.BLinePaths;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.zip.CRC32;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Every auto, driven from start to end by the real robot code in the simulator. */
class BLineAutoTest {
  private static final String SWEEP = "Rebuilt 1 Sweep";
  private static final List<String> AUTOS = List.of("Depot High Trench Single Swipe", "High Trench Double Swipe",
      "Low Trench Double Swipe", "New Auto", "New New Auto", SWEEP);
  private static RobotContainer container;

  private record Result(double seconds, double worstMeters, double averageMeters, double endMeters,
      double endDegrees, double minGap, int aimedLoops, double worstAimDegrees) {}

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SmartDashboard.putString("Auto/Last Selected", SWEEP);
    container = new RobotContainer();
  }

  @AfterEach
  void stop() {
    CommandScheduler.getInstance().cancelAll();
    Autonomous.autoOverride = null;
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", false);
    container.drivebase().setSimFriction(0);
    container.drivebase().simRampSeconds = 0;
    DriverStationSim.setEnabled(false);
    step(25);
  }

  private static void step(int loops) {
    for (int i = 0; i < loops; i++) {
      SimHooks.stepTiming(0.02);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      CommandScheduler.getInstance().run();
    }
  }

  private static Command start(String auto, AllianceStationID station) {
    DriverStationSim.setEnabled(false);
    DriverStationSim.setAllianceStationId(station);
    step(5);
    Autonomous.autoOverride = auto;
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
    Command command = container.startAutoCommand();
    CommandScheduler.getInstance().schedule(command);
    return command;
  }

  /** Runs the auto to its end, measuring how far the robot gets from the paths as they are drawn. */
  private static Result drive(String auto, AllianceStationID station) throws Exception {
    Command command = start(auto, station);
    var paths = AutoSequence.load(auto).paths();
    var lines = new ArrayList<List<Translation2d>>();
    for (var path : paths) lines.add(BLinePaths.points(path.path()));
    double worst = 0, total = 0, worstAim = 0, gap = 99;
    int loops = 0, aimed = 0;
    var trace = new CRC32(); // changes if the robot is anywhere else in any loop
    while (command.isScheduled() && loops < 3000) {
      step(1);
      loops++;
      Pose2d pose = container.drivebase().getPose();
      trace.update(String.format(Locale.ROOT, "%.6f,%.6f,%.6f;", pose.getX(), pose.getY(),
          pose.getRotation().getRadians()).getBytes(StandardCharsets.UTF_8));
      Translation2d robot = pose.getTranslation();
      double error = lines.stream().mapToDouble(line -> distance(line, robot)).min().orElseThrow();
      worst = Math.max(worst, error);
      total += error;
      gap = Math.min(gap, AvoidObstacles.gap(robot));
      if (SmartDashboard.getBoolean("Aim/Aiming", false)) {
        aimed++;
        if (aimed > 50) worstAim = Math.max(worstAim, Math.abs(SmartDashboard.getNumber("Aim/Error (deg)", 0)));
      }
    }
    assertFalse(command.isScheduled(), auto + " finished");
    Pose2d end = container.drivebase().getPose();
    var last = lines.get(lines.size() - 1);
    var elements = paths.get(paths.size() - 1).path().getPathElements();
    var endHeading = ((frc.robot.lib.BLine.Path.Waypoint) elements.get(elements.size() - 1)).rotationTarget().rotation();
    if (station == AllianceStationID.Red1) endHeading = endHeading.plus(Rotation2d.kPi);
    var result = new Result(loops * 0.02, worst, total / loops, end.getTranslation().getDistance(last.get(last.size() - 1)),
        Math.abs(end.getRotation().minus(endHeading).getDegrees()), gap, aimed, worstAim);
    System.out.println("[BLine] " + auto + " " + station + " " + result + " trace " + Long.toHexString(trace.getValue()));
    return result;
  }

  private static double distance(List<Translation2d> line, Translation2d p) {
    double best = Double.MAX_VALUE;
    for (int i = 1; i < line.size(); i++) {
      var a = line.get(i - 1);
      var d = line.get(i).minus(a);
      double t = Math.max(0, Math.min(1, p.minus(a).dot(d) / Math.max(1e-9, d.getSquaredNorm())));
      best = Math.min(best, a.plus(d.times(t)).getDistance(p));
    }
    return best;
  }

  @Test
  void everyAutoFollowsItsPathsToTheEndOnBothAlliances() throws Exception {
    assertTrue(AutoSequence.names().containsAll(AUTOS));
    for (var station : List.of(AllianceStationID.Blue1, AllianceStationID.Red1)) {
      for (String auto : AUTOS) {
        var result = drive(auto, station);
        assertTrue(result.worstMeters < 0.25, auto + " stays near its paths: " + result);
        assertTrue(result.endMeters < 0.15, auto + " ends on the end point: " + result);
        stop();
      }
    }
  }

  @Test
  void theSweepFinishesInTimeAndAimsAtTheHub() throws Exception {
    for (var station : List.of(AllianceStationID.Blue1, AllianceStationID.Red1)) {
      var result = drive(SWEEP, station);
      assertTrue(result.seconds < 23, result.toString());
      assertTrue(result.endDegrees < 5, result.toString());
      assertTrue(result.aimedLoops > 100 && result.worstAimDegrees < 10, "Auto Aim held the hub: " + result);
      stop();
    }
  }

  /** Nothing plans a way to the start any more: BLine drives straight to the first point and then follows the path. */
  @Test
  void bLineGetsBackToThePathFromBesideTheStart() throws Exception {
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", true);
    var path = BLinePaths.load("New Path").orElseThrow();
    var first = BLinePaths.startPose(path);
    step(5);
    container.drivebase().resetOdometry(new Pose2d(first.getX() + 0.1, first.getY() + 1, first.getRotation()));
    var command = start("New Auto", AllianceStationID.Blue1);
    int loops = 0;
    while (command.isScheduled() && loops++ < 1000) step(1);
    assertFalse(command.isScheduled());
    var points = BLinePaths.points(path);
    assertTrue(container.drivebase().getPose().getTranslation().getDistance(points.get(points.size() - 1)) < 0.1);
  }

  @Test
  void finishesWithWheelFrictionAndSlowMotors() throws Exception {
    container.drivebase().setSimFriction(0.3);
    container.drivebase().simRampSeconds = 0.25;
    var result = drive(SWEEP, AllianceStationID.Blue1);
    assertTrue(result.worstMeters < 0.35 && result.endMeters < 0.15, result.toString());
  }

  /** Cancelled while aiming, nothing may keep turning the robot or steer the next auto. */
  @Test
  void cancellingWhileAimingStopsTheRobot() {
    Command command = start(SWEEP, AllianceStationID.Blue1);
    int waited = 0;
    while (!SmartDashboard.getBoolean("Aim/Aiming", false) && waited++ < 1000) step(1);
    assertTrue(command.isScheduled() && SmartDashboard.getBoolean("Aim/Aiming", false), "aiming on the path");
    command.cancel();
    step(50);
    assertStopped();
    assertFalse(SmartDashboard.getBoolean("Aim/Aiming", true));
  }

  @Test
  void disablingStopsTheAutoAndTheRobot() {
    Command command = start(SWEEP, AllianceStationID.Blue1);
    step(100);
    DriverStationSim.setEnabled(false);
    step(75);
    assertFalse(command.isScheduled());
    assertStopped();
    DriverStationSim.setEnabled(true);
    step(25);
    assertStopped();
  }

  private static void assertStopped() {
    ChassisSpeeds speed = container.drivebase().getFieldVelocity();
    assertEquals(0, Math.hypot(speed.vxMetersPerSecond, speed.vyMetersPerSecond), 0.1);
    assertEquals(0, speed.omegaRadiansPerSecond, 0.15);
  }

  @Test
  void testStartAnywhereNeverMovesThePose() {
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", true);
    // A new alliance puts the simulated robot in its corner, so choose it first.
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    step(5);
    var far = new Pose2d(7, 5, Rotation2d.kZero);
    container.drivebase().resetOdometry(far);
    start(SWEEP, AllianceStationID.Blue1);
    assertTrue(container.drivebase().getPose().getTranslation().getDistance(far.getTranslation()) < 0.05);
    assertTrue(SmartDashboard.getString("Auto/Start Status", "").contains("off the start: running"));
  }

  @Test
  void theChoiceIsRememberedAndAMissingPathIsSkipped() {
    assertEquals(SWEEP, SmartDashboard.getString("Auto/Last Selected", ""));
    assertTrue(BLinePaths.load("No Such Path").isEmpty());
  }
}
