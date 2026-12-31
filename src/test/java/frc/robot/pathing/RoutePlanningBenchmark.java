package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.*;

import com.sun.management.ThreadMXBean;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.RobotContainer;
import java.lang.management.ManagementFactory;
import java.security.MessageDigest;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HexFormat;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfEnvironmentVariable;

/**
 * Times the field pather's planner on the same random trips every run, and prints a digest of every route it
 * planned. A speed-up may not change the digest. Compare digests only on one computer: the last digits of the
 * maths can differ between machines.
 *
 * <p>Run with {@code BENCHMARK=1 ./gradlew test --tests '*RoutePlanningBenchmark'}; skipped otherwise.
 */
@EnabledIfEnvironmentVariable(named = "BENCHMARK", matches = "1")
class RoutePlanningBenchmark {
  private static final int TRIPS = 40;
  private static final int WARM_UP = 2;
  private static final int PASSES = 5;
  private static final PathLimits LIMITS = new PathLimits(3.0, 2.5, 6.0, 12.0);

  private record Trip(Pose2d from, List<Translation2d> points) {}

  private static List<Trip> trips() {
    var random = new Random(1208);
    var out = new ArrayList<Trip>();
    while (out.size() < TRIPS) {
      var heading = Rotation2d.fromDegrees(random.nextInt(8) * 45);
      var from = AutoStart.nearestReachable(anywhere(random), heading);
      if (from == null) continue;
      var points = new ArrayList<Translation2d>();
      int count = 1 + out.size() % 3;
      while (points.size() < count) {
        var point = AutoStart.nearestReachable(anywhere(random), heading);
        if (point != null) points.add(point);
      }
      out.add(new Trip(new Pose2d(from, heading), points));
    }
    return out;
  }

  private static Translation2d anywhere(Random random) {
    return new Translation2d(0.6 + 15.3 * random.nextDouble(), 0.6 + 6.8 * random.nextDouble());
  }

  /** What RouteDrive's planner does for a robot standing still. */
  private static RoutePath plan(Trip trip) throws Exception {
    var grid = AutoRoute.fromDeploy();
    var guide = AutoStart.routeThrough(grid, trip.from(), trip.points(), LIMITS);
    return TripPlanner.fitRoute(grid, trip.from(), trip.points(), guide, LIMITS);
  }

  /**
   * The same planner as a real trip uses it: the robot is driving, so its live velocity shapes the route, and
   * trips that don't fit one curve are planned leg by leg. Time is frozen, so the velocity can't change halfway.
   */
  @Test
  void planTripsOnTheMove() throws Exception {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
    var drive = new RobotContainer().drivebase();
    drive.setSimGyroModel(0, 0);
    var trips = trips();
    var sha = MessageDigest.getInstance("SHA-256");
    int moving = 0;
    int unplanned = 0;
    for (int i = 0; i < TRIPS; i++) {
      drive.resetOdometry(new Pose2d(8.27, 4.03, Rotation2d.kZero)); // open ground in the middle
      drive.zeroSimVelocity();
      var way = Rotation2d.fromDegrees(i * 45);
      for (int tick = 0; tick < 25; tick++) {
        SimHooks.stepTiming(0.02);
        drive.driveFieldOriented(new ChassisSpeeds(2 * way.getCos(), 2 * way.getSin(), 0));
        drive.periodic();
      }
      var v = drive.getFieldVelocity();
      if (Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond) > RouteSpline.KEEP_GOING_MPS) moving++;
      var poses = TripPlanner.planWhole(drive::getFieldVelocity, drive.getPose(), trips.get(i).points(), LIMITS);
      if (poses == null) unplanned++;
      var text = new StringBuilder();
      if (poses != null) poses.forEach(p -> text.append(p.getX()).append(',').append(p.getY()).append(';'));
      sha.update(text.append('|').toString().getBytes(java.nio.charset.StandardCharsets.UTF_8));
    }
    assertEquals(TRIPS, moving, "every trip has to start on the move");
    System.out.printf("BENCH moving: %d trips, %d unplanned, routes %s%n", TRIPS, unplanned,
        HexFormat.of().formatHex(sha.digest(), 0, 8));
  }

  private static String describe(RoutePath path) {
    if (path == null) return "none";
    var text = new StringBuilder();
    for (int i = 0; i < path.numPoints(); i++) {
      var point = path.getPoint(i);
      text.append(point.position().getX()).append(',').append(point.position().getY()).append(',')
          .append(point.waypointPosition()).append(';');
    }
    path.getTurns().forEach(t -> text.append(t.position()).append('@').append(t.rotation().getRadians()).append(';'));
    path.getZones().forEach(z -> text.append(z).append(';'));
    return text.append(path.getEnd().velocityMPS()).append('@').append(path.getEnd().rotation().getRadians())
        .toString();
  }

  @Test
  void planTrips() throws Exception {
    assertTrue(HAL.initialize(500, 0));
    var threads = (ThreadMXBean) ManagementFactory.getThreadMXBean();
    long thread = Thread.currentThread().getId();
    var trips = trips();
    for (int i = 0; i < WARM_UP; i++) {
      for (var trip : trips) plan(trip);
    }
    double[] passMs = new double[PASSES];
    var planMs = new double[PASSES * TRIPS];
    long allocated = 0;
    String digest = null;
    int unplanned = 0;
    for (int pass = 0; pass < PASSES; pass++) {
      var sha = MessageDigest.getInstance("SHA-256");
      unplanned = 0;
      for (int i = 0; i < TRIPS; i++) {
        long bytes = threads.getThreadAllocatedBytes(thread);
        long start = System.nanoTime();
        var path = plan(trips.get(i));
        double ms = (System.nanoTime() - start) / 1e6;
        allocated += threads.getThreadAllocatedBytes(thread) - bytes;
        passMs[pass] += ms;
        planMs[pass * TRIPS + i] = ms;
        if (path == null) unplanned++;
        sha.update(describe(path).getBytes(java.nio.charset.StandardCharsets.UTF_8));
      }
      String now = HexFormat.of().formatHex(sha.digest(), 0, 8);
      if (digest != null) assertEquals(digest, now, "the same trips planned differently");
      digest = now;
    }
    Arrays.sort(passMs);
    Arrays.sort(planMs);
    System.out.printf("BENCH plan: per plan mean %.2f ms (passes %.2f to %.2f), median %.2f, p95 %.2f, max %.2f; "
            + "%.2f MB allocated; %d of %d unplanned; routes %s%n",
        Arrays.stream(passMs).sum() / PASSES / TRIPS, passMs[0] / TRIPS, passMs[PASSES - 1] / TRIPS,
        planMs[planMs.length / 2], planMs[(int) (planMs.length * 0.95)], planMs[planMs.length - 1],
        allocated / 1e6 / PASSES / TRIPS, unplanned, TRIPS, digest);
  }
}
