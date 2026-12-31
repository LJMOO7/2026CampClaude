package frc.robot;

import static frc.robot.RobotHarness.Mode.AUTO;
import static frc.robot.RobotHarness.Mode.DISABLED;
import static frc.robot.RobotHarness.Mode.TELEOP;
import static frc.robot.RobotHarness.dashboardButton;
import static frc.robot.RobotHarness.drive;
import static frc.robot.RobotHarness.flag;
import static frc.robot.RobotHarness.mode;
import static frc.robot.RobotHarness.step;
import static frc.robot.RobotHarness.text;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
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
  private record Result(double seconds, double worstMeters, double averageMeters, double endMeters,
      double endDegrees, double minGap, int aimedLoops, double worstAimDegrees) {}

  @BeforeAll
  static void setUp() {
    SmartDashboard.putString("Auto/Last Selected", SWEEP);
    RobotHarness.start();
  }

  @AfterEach
  void stop() {
    Autonomous.autoOverride = null;
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", false);
    drive().setSimFriction(0);
    drive().simRampSeconds = 0;
    mode(DISABLED);
    step(25);
  }

  /** Chooses the auto and enables autonomous, which starts it unless Test Start Anywhere is on. Runs its first loop. */
  private static void start(String auto, AllianceStationID station) {
    mode(DISABLED);
    DriverStationSim.setAllianceStationId(station);
    step(5);
    Autonomous.autoOverride = auto;
    mode(AUTO);
    step(1);
  }

  /** The same with Test Start Anywhere on, where the dashboard button starts the auto. */
  private static void startFromHere(String auto) {
    start(auto, AllianceStationID.Blue1);
    assertFalse(running(), "nothing runs until the button is pressed");
    dashboardButton("Auto/Run Auto From Here", true);
    step(2);
    assertTrue(running());
  }

  /** The dashboard says what drove in the loop before, so this turns false one loop after the auto ends. */
  private static boolean running() {
    return text("Drive/Input Source").equals("Auto") || text("Drive/Input Source").equals("Run Auto From Here");
  }

  /** Runs the auto to its end, measuring how far the robot gets from the paths as they are drawn. */
  private static Result run(String auto, AllianceStationID station) throws Exception {
    start(auto, station);
    var paths = AutoSequence.load(auto).paths();
    var lines = new ArrayList<List<Translation2d>>();
    for (var path : paths) lines.add(BLinePaths.points(path.path()));
    double worst = 0, total = 0, worstAim = 0, gap = 99;
    int loops = 1, aimed = 0;
    var trace = new CRC32(); // changes if the robot is anywhere else in any loop
    while (running() && loops < 3000) {
      step(1);
      loops++;
      Pose2d pose = drive().getPose();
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
    assertFalse(running(), auto + " finished");
    Pose2d end = drive().getPose();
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
        var result = run(auto, station);
        assertTrue(result.worstMeters < 0.25, auto + " stays near its paths: " + result);
        assertTrue(result.endMeters < 0.15, auto + " ends on the end point: " + result);
        stop();
      }
    }
  }

  @Test
  void theSweepFinishesInTimeAndAimsAtTheHub() throws Exception {
    for (var station : List.of(AllianceStationID.Blue1, AllianceStationID.Red1)) {
      var result = run(SWEEP, station);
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
    drive().resetOdometry(new Pose2d(first.getX() + 0.1, first.getY() + 1, first.getRotation()));
    startFromHere("New Auto");
    int loops = 0;
    while (running() && loops++ < 1000) step(1);
    assertFalse(running());
    var points = BLinePaths.points(path);
    assertTrue(drive().getPose().getTranslation().getDistance(points.get(points.size() - 1)) < 0.1);
  }

  @Test
  void finishesWithWheelFrictionAndSlowMotors() throws Exception {
    drive().setSimFriction(0.3);
    drive().simRampSeconds = 0.25;
    var result = run(SWEEP, AllianceStationID.Blue1);
    assertTrue(result.worstMeters < 0.35 && result.endMeters < 0.15, result.toString());
  }

  /** Cancelled while aiming, nothing may keep turning the robot or steer the next auto. */
  @Test
  void teleopWhileAimingStopsTheRobotAndClearsTheAuto() {
    start(SWEEP, AllianceStationID.Blue1);
    int waited = 0;
    while (!flag("Aim/Aiming") && waited++ < 1000) step(1);
    assertTrue(running() && flag("Aim/Aiming"), "aiming on the path");
    var line = drive().getSwerveDrive().field.getObject("Auto Path 1 Trajectory");
    assertFalse(line.getPoses().isEmpty(), "the path is drawn");
    mode(TELEOP);
    step(50);
    assertFalse(running());
    assertStopped();
    assertFalse(SmartDashboard.getBoolean("Aim/Aiming", true));
    assertTrue(line.getPoses().isEmpty(), "the path is cleared");
  }

  @Test
  void disablingStopsTheAutoAndTheRobot() {
    start(SWEEP, AllianceStationID.Blue1);
    step(100);
    mode(DISABLED);
    step(75);
    assertFalse(running());
    assertStopped();
    mode(TELEOP);
    step(25);
    assertStopped();
  }

  private static void assertStopped() {
    ChassisSpeeds speed = drive().getFieldVelocity();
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
    drive().resetOdometry(far);
    startFromHere(SWEEP);
    assertTrue(drive().getPose().getTranslation().getDistance(far.getTranslation()) < 0.05);
    assertTrue(SmartDashboard.getString("Auto/Start Status", "").contains("off the start: running"));
  }

  @Test
  void theChoiceIsRememberedAndAMissingPathIsSkipped() {
    assertEquals(SWEEP, SmartDashboard.getString("Auto/Last Selected", ""));
    assertTrue(BLinePaths.load("No Such Path").isEmpty());
  }
}
