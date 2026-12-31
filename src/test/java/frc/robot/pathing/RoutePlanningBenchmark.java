package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.*;

import com.sun.management.ThreadMXBean;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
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
    return RouteDrive.fitRoute(grid, trip.from(), trip.points(), guide, LIMITS);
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
