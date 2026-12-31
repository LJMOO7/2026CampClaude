package frc.robot.pathing;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletionException;
import java.util.function.Supplier;

/**
 * Plans the routes of one driver's trip. It never moves the robot. {@link #plan} runs on a background thread
 * while the robot loop calls the other methods, so what they share is volatile.
 */
public final class TripPlanner {
  /** Read each time a route is planned, on the planning thread, since the robot moves on while a plan waits. */
  private final Supplier<ChassisSpeeds> fieldVelocity;
  private volatile Translation2d lastPassed;
  private volatile List<Pose2d> previewPoses = List.of();

  public TripPlanner(Supplier<ChassisSpeeds> fieldVelocity) {
    this.fieldVelocity = fieldVelocity;
  }

  /** The robot went through this point of the trip. */
  public void passed(Translation2d point) {
    lastPassed = point;
  }

  /** The legs after the one last planned, for the dashboard. Empty when that plan had no points after it. */
  public List<Pose2d> laterLegs() {
    return previewPoses;
  }

  /**
   * The whole route a driver's trip would take through these points, planned by the same {@link #plan} the
   * robot drives with: one curve through every point if there is one, otherwise individual legs with
   * every leg planned the way the trip plans it (including the speed it passes the next point at). Used by the
   * path picker to preview selected points. Returns null when the trip can't be planned.
   */
  public static List<Pose2d> planWhole(Supplier<ChassisSpeeds> fieldVelocity, Pose2d from,
      List<Translation2d> pts, PathLimits limits) {
    var trip = new TripPlanner(fieldVelocity);
    var path = trip.plan(from, limits, List.copyOf(pts), List.of());
    if (path != null) return path.getPathPoses();
    if (pts.size() == 1) return null;
    var all = new ArrayList<Pose2d>();
    Pose2d at = from;
    for (int i = 0; i < pts.size(); i++) {
      var rest = i + 1 < pts.size() ? List.copyOf(pts.subList(i + 1, pts.size())) : List.<Translation2d>of();
      var leg = trip.plan(at, limits, List.of(pts.get(i)), rest);
      if (leg == null) return null;
      var poses = leg.getPathPoses();
      all.addAll(poses);
      at = new Pose2d(pts.get(i), poses.get(poses.size() - 1).getRotation());
    }
    return all;
  }

  /**
   * Plans one curve through {@code route}. With {@code rest}, the points after it, the curve ends at the speed
   * the robot can pass its last point at, and {@link #laterLegs()} shows the way on. Null when there is no route.
   */
  public RoutePath plan(Pose2d from, PathLimits constraints, List<Translation2d> route,
      List<Translation2d> rest) {
    try {
      var grid = AutoRoute.fromDeploy();
      // The trip must stop on the point, so it is planned gentler than the drivetrain's limits.
      constraints = new PathLimits(Math.min(constraints.maxVelocityMPS(), Constants.AutoStart.POINT_MAX_SPEED),
          Constants.AutoStart.POINT_MAX_ACCEL, constraints.maxAngularVelocityRadPerSec(),
          constraints.maxAngularAccelerationRadPerSecSq());
      // With no curve through all the points each is driven to in turn, but not stopped at: the
      // route ends at the point still moving and the next leg is planned on the move. The robot
      // can only change its velocity by constraints.maxAcceleration, so how fast it may pass a point
      // depends on how sharply it must turn there.
      RoutePath path = routeOnce(grid, from, route, constraints, 0.0);
      previewPoses = List.of();
      if (path != null && !rest.isEmpty()) {
        var preview = new ArrayList<Pose2d>();
        List<Pose2d> departure = List.of();
        Translation2d at = route.get(0);
        for (Translation2d next : rest) {
          var start = new Pose2d(at, from.getRotation());
          var guide = AutoStart.routeToPoint(grid, start, next, constraints);
          var leg = fitRoute(grid, start, List.of(next), guide, constraints);
          if (leg == null) break;
          var poses = leg.getPathPoses();
          if (preview.isEmpty()) departure = poses;
          preview.addAll(poses);
          at = next;
        }
        previewPoses = preview;
        double speed = passSpeed(path.getPathPoses(), departure, constraints);
        if (speed > 0.1) {
          var rolling = routeOnce(grid, from, route, constraints, speed);
          if (rolling != null) path = rolling;
        }
      }
      return path;
    } catch (IOException e) {
      throw new CompletionException(e);
    }
  }

  /** The obstacle planner supplies a guide only. Every driver path must pass the Bézier fit. */
  private RoutePath routeOnce(AutoRoute grid, Pose2d from, List<Translation2d> route,
      PathLimits constraints, double endSpeed) {
    RouteSpline.END_SPEED.set(endSpeed);
    var moving = fieldVelocity.get();
    var motion = new Translation2d(moving.vxMetersPerSecond, moving.vyMetersPerSecond);
    // Only a robot really under way is kept going forwards; one slowing into a point can simply turn
    // (forcing its old heading made a half circle inside the target).
    if (motion.getNorm() > RouteSpline.KEEP_GOING_MPS) {
      RouteSpline.MOTION.set(motion);
    }
    try {
      var path = AutoStart.routeThrough(grid, from, route, constraints);
      var back = lastPassed;
      if (path == null && back != null && from.getTranslation().getDistance(back) < 0.4) {
        // Stopped a hair off a point that sits at the edge of the free space: plan from the point itself.
        path = AutoStart.routeThrough(grid, new Pose2d(back, from.getRotation()), route, constraints);
      }
      return fitRoute(grid, from, route, path, constraints);
    } finally {
      RouteSpline.END_SPEED.set(0.0);
      RouteSpline.MOTION.remove();
    }
  }

  public static RoutePath fitRoute(AutoRoute grid, Pose2d from, List<Translation2d> route,
      RoutePath guide, PathLimits constraints) {
    var curve = guide == null ? null : BezierRoute.fit(from, route, guide, constraints);
    if (curve == null) curve = BezierRoute.split(grid, from, route, constraints);
    if (curve == null) BezierRoute.fallbacks.incrementAndGet();
    return curve;
  }

  /**
   * The speed to pass a point at: turning there means changing the velocity by 2 v sin(turn / 2),
   * and the drivetrain can change it by at most its acceleration times about half a second.
   */
  static double passSpeed(List<Pose2d> arriving, List<Pose2d> leaving, PathLimits limits) {
    if (arriving.size() < 2 || leaving.size() < 2) return 0;
    var inDir = arriving.get(arriving.size() - 1).getTranslation().minus(arriving.get(arriving.size() - 2).getTranslation());
    var outDir = leaving.get(1).getTranslation().minus(leaving.get(0).getTranslation());
    if (inDir.getNorm() < 1e-6 || outDir.getNorm() < 1e-6) return 0;
    double turn = Math.abs(inDir.getAngle().minus(outDir.getAngle()).getRadians());
    double room = leaving.get(0).getTranslation().getDistance(leaving.get(leaving.size() - 1).getTranslation());
    double brakingLimit = Math.sqrt(2 * limits.maxAccelerationMPSSq() * room);
    double speed = Math.min(Math.min(limits.maxVelocityMPS(), brakingLimit),
        0.5 * limits.maxAccelerationMPSSq() / Math.max(Math.sin(turn / 2), 0.05));
    return speed < 0.4 ? 0 : speed;
  }
}
