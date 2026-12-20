package frc.robot;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import java.io.IOException;
import java.util.Set;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.CompletionException;
import java.util.concurrent.Executors;
import java.util.function.Consumer;

/** One correction or driver trip. Only a successful correction may hand off to a moving auto. */
final class RouteDrive {
  private static final double STOP_TOLERANCE = 0.12; // metres
  private static final double STOP_SPEED = 0.28; // m/s
  private static final double POINT_TOLERANCE = 0.07; // metres
  private static final double POINT_STOP_SPEED = 0.12; // m/s
  private static final double STALL_SECONDS = 0.9;
  private static final int MAX_PLANS = 4;
  private static final java.util.concurrent.Executor PLANNER = Executors.newSingleThreadExecutor(r -> {
    Thread thread = new Thread(r, "Field route planner");
    thread.setDaemon(true);
    return thread;
  });

  /** A point on the way counts as reached this close, since the route curves through it. */
  private static final double VIA_RADIUS = 0.35; // the centre of a point has to be hit, not just neared
  /** Fastest through a point when the points can't be joined in one curve (m/s). */
  private static final double ROLL_SPEED = 3.0;
  private final SwerveSubsystem drive;
  private Pose2d goal;
  /** Points to pass through, the last being the goal. Only used for a driver's trip. */
  private final java.util.ArrayList<Translation2d> points = new java.util.ArrayList<>();
  private Runnable passed = () -> {};
  private boolean replan;
  private volatile Translation2d lastPassed;
  private volatile java.util.List<Pose2d> previewPoses = java.util.List.of();
  /** The corner between two points couldn't be driven through, so each point is a stop. */
  private boolean stopEach;
  private boolean retriedCombined;
  private java.util.List<Pose2d> routePoses = java.util.List.of();
  private final Rotation2d travel; // null for a driver's point, which always ends at rest
  private final Consumer<String> status;
  private final Timer elapsed = new Timer();
  /** Plans being made right now. The training harness holds its simulated clock while any are, as a real clock would not run ahead. */
  static final java.util.concurrent.atomic.AtomicInteger PLANNING = new java.util.concurrent.atomic.AtomicInteger();
  private final Timer stationary = new Timer();
  private Translation2d lastPosition;
  private int attempts;
  private boolean failed;
  private boolean reached;
  private boolean stopping = true;

  RouteDrive(SwerveSubsystem drive, Pose2d goal, Rotation2d travel, Consumer<String> status) {
    this.drive = drive;
    this.goal = goal;
    this.travel = travel;
    this.status = status;
    points.add(goal.getTranslation());
  }

  /** Drive through these points in turn, calling {@code passed} as each one but the last is reached. */
  RouteDrive through(java.util.List<Translation2d> route, Runnable passed) {
    points.clear();
    points.addAll(route);
    goal = new Pose2d(points.get(points.size() - 1), goal.getRotation());
    this.passed = passed;
    return this;
  }

  /** Is there another point after the one being driven to? */
  boolean canSkip() {
    return points.size() > 1;
  }

  /** Gives up the point being driven to and goes on to the next, without stopping. */
  void skip() {
    if (points.size() > 1) {
      points.remove(0);
      replan = true;
      attempts = 0;
      retriedCombined = false;
    }
  }

  /** One more stop at the end. The route is replanned on the move, without stopping. */
  void append(Translation2d point) {
    points.add(point);
    goal = new Pose2d(point, goal.getRotation());
    replan = true;
    attempts = 0;
  }

  /** Solid up to the next point, the rest (the later legs) as a separate line so it can be dotted. */
  private void showRoute() {
    var field = drive.getSwerveDrive().field;
    if (routePoses.isEmpty()) {
      field.getObject("Pather Route").setPoses();
      field.getObject("Pather Next").setPoses();
      return;
    }
    Translation2d here = drive.getPose().getTranslation();
    int from = nearest(0, here);
    int mid = points.size() > 1 ? nearest(from, points.get(0)) : routePoses.size() - 1;
    field.getObject("Pather Route").setPoses(routePoses.subList(from, mid + 1));
    var next = new java.util.ArrayList<>(routePoses.subList(mid, routePoses.size()));
    if (stopEach && points.size() > 1) next.addAll(previewPoses);
    field.getObject("Pather Next").setPoses(next);
  }

  private Translation2d watched;
  private double closestApproach = Double.MAX_VALUE;

  /**
   * True once the robot has come close to this point and is now moving away from it: it has been
   * passed (a curve that cuts the corner), so the next leg goes on from here instead of going back for it.
   */
  private boolean wentPast(Translation2d point) {
    if (watched == null || watched.getDistance(point) > 1e-6) {
      watched = point;
      closestApproach = Double.MAX_VALUE;
    }
    double d = drive.getPose().getTranslation().getDistance(point);
    closestApproach = Math.min(closestApproach, d);
    return closestApproach < 0.9 && d > closestApproach + 0.15;
  }

  private int nearest(int start, Translation2d point) {
    int best = start;
    for (int i = start; i < routePoses.size(); i++) {
      if (routePoses.get(i).getTranslation().getDistance(point) < routePoses.get(best).getTranslation().getDistance(point)) {
        best = i;
      }
    }
    return best;
  }

  /**
   * The whole route a driver's trip would take through these points, planned by the same {@link #plan} the
   * robot drives with: one curve through every point if there is one, otherwise a stop at each point with
   * every leg planned the way the trip plans it (including the speed it passes the next point at). Used by the
   * simulator page to make up trips; returns null when the trip can't be planned.
   */
  static java.util.List<Pose2d> planWhole(SwerveSubsystem drive, Pose2d from, java.util.List<Translation2d> pts,
      PathConstraints limits) {
    var trip = new RouteDrive(drive, new Pose2d(pts.get(pts.size() - 1), from.getRotation()), null, text -> {});
    trip.through(pts, () -> {});
    var path = trip.plan(from, limits, java.util.List.copyOf(pts), java.util.List.of());
    if (path != null) return path.getPathPoses();
    trip.stopEach = true; // no curve through the points: each is a stop, as in the real trip
    var all = new java.util.ArrayList<Pose2d>();
    Pose2d at = from;
    for (int i = 0; i < pts.size(); i++) {
      var rest = i + 1 < pts.size() ? java.util.List.copyOf(pts.subList(i + 1, pts.size())) : java.util.List.<Translation2d>of();
      var leg = trip.plan(at, limits, java.util.List.of(pts.get(i)), rest);
      if (leg == null) return null;
      var poses = leg.getPathPoses();
      all.addAll(poses);
      at = new Pose2d(pts.get(i), poses.get(poses.size() - 1).getRotation());
    }
    return all;
  }

  private PathPlannerPath plan(Pose2d from, PathConstraints constraints, java.util.List<Translation2d> route,
      java.util.List<Translation2d> rest) {
    try {
      var grid = AutoRoute.fromDeploy();
      if (travel == null) {
        // A driver's trip must stop on the point. The wheels can't follow the hard accelerations
        // the correction uses, fall behind the timed path and then overshoot while catching up.
        constraints = new PathConstraints(Math.min(constraints.maxVelocityMPS(), Constants.AutoStart.POINT_MAX_SPEED),
            Constants.AutoStart.POINT_MAX_ACCEL, constraints.maxAngularVelocityRadPerSec(),
            constraints.maxAngularAccelerationRadPerSecSq());
      }
      if (travel != null) {
        return AutoStart.routeToStart(grid, from, goal, travel, constraints);
      }
      // With no curve through all the points each is driven to in turn, but not stopped at: the
      // route ends at the point still moving and the next leg is planned on the move. The robot
      // can only change its velocity by constraints.maxAcceleration, so how fast it may pass a point
      // depends on how sharply it must turn there.
      PathPlannerPath path = routeOnce(grid, from, route, constraints, 0.0);
      previewPoses = java.util.List.of();
      if (path != null && stopEach && rest.size() > 0) {
        var preview = new java.util.ArrayList<Pose2d>();
        Translation2d at = route.get(0);
        for (Translation2d next : rest) {
          var leg = AutoStart.routeToPoint(grid, new Pose2d(at, from.getRotation()), next, constraints);
          if (leg == null) break;
          preview.addAll(leg.getPathPoses());
          at = next;
        }
        previewPoses = preview;
        double speed = passSpeed(path.getPathPoses(), preview.isEmpty() ? java.util.List.of()
            : AutoStart.routeToPoint(grid, new Pose2d(route.get(0), from.getRotation()), rest.get(0), constraints)
                .getPathPoses(), constraints);
        if (speed > 0.1) {
          var rolling = routeOnce(grid, from, route, constraints, speed);
          if (rolling != null) path = rolling;
        }
      }
      return curved(from, route, path, constraints);
    } catch (IOException e) {
      throw new CompletionException(e);
    }
  }

  /**
   * The same trip as bezier curves through the points (see BezierRoute), with the planner's clear route as the
   * guide for where to add waypoints. Keeps the planner's own path when no clear curves are found.
   */
  private PathPlannerPath curved(Pose2d from, java.util.List<Translation2d> route, PathPlannerPath guide,
      PathConstraints constraints) {
    if (guide == null) return null;
    var curve = BezierRoute.fit(from, route, guide, constraints);
    if (curve == null) BezierRoute.fallbacks.incrementAndGet();
    return curve != null ? curve : guide;
  }

  private PathPlannerPath routeOnce(AutoRoute grid, Pose2d from, java.util.List<Translation2d> route,
      PathConstraints constraints, double endSpeed) {
    AutoStart.END_SPEED.set(endSpeed);
    var moving = drive.getFieldVelocity();
    var motion = new edu.wpi.first.math.geometry.Translation2d(moving.vxMetersPerSecond, moving.vyMetersPerSecond);
    // Only a robot really under way is kept going forwards; one slowing into a point can simply turn
    // (forcing its old heading made a half circle inside the target).
    if (motion.getNorm() > AutoStart.KEEP_GOING_MPS) {
      AutoStart.MOTION.set(motion);
    }
    try {
      var path = AutoStart.routeThrough(grid, from, route, constraints);
      var back = lastPassed;
      if (path == null && back != null && from.getTranslation().getDistance(back) < 0.4) {
        // Stopped a hair off a point that sits at the edge of the free space: plan from the point itself.
        path = AutoStart.routeThrough(grid, new Pose2d(back, from.getRotation()), route, constraints);
      }
      return path;
    } finally {
      AutoStart.END_SPEED.set(0.0);
      AutoStart.MOTION.remove();
    }
  }

  /**
   * The speed to pass a point at: turning there means changing the velocity by 2 v sin(turn / 2),
   * and the drivetrain can change it by at most its acceleration times about half a second.
   */
  static double passSpeed(java.util.List<Pose2d> arriving, java.util.List<Pose2d> leaving, PathConstraints limits) {
    if (arriving.size() < 2 || leaving.size() < 2) return 0;
    var inDir = arriving.get(arriving.size() - 1).getTranslation().minus(arriving.get(arriving.size() - 2).getTranslation());
    var outDir = leaving.get(1).getTranslation().minus(leaving.get(0).getTranslation());
    if (inDir.getNorm() < 1e-6 || outDir.getNorm() < 1e-6) return 0;
    double turn = Math.abs(inDir.getAngle().minus(outDir.getAngle()).getRadians());
    double speed = Math.min(Math.min(limits.maxVelocityMPS(), ROLL_SPEED),
        0.5 * limits.maxAccelerationMPSSq() / Math.max(Math.sin(turn / 2), 0.05));
    return speed < 0.4 ? 0 : speed;
  }

  private void stop() {
    drive.drive(new ChassisSpeeds());
  }

  private void fail(String reason) {
    failed = true;
    status.accept(reason);
    stop();
  }

  /** Where the robot is heading now: the next point when each one is a stop, else the end. */
  private Translation2d aim() {
    return stopEach && points.size() > 1 ? points.get(0) : goal.getTranslation();
  }

  private boolean arrived() {
    double distance = drive.getPose().getTranslation().getDistance(aim());
    var v = drive.getFieldVelocity();
    if (travel == null) { // a driver's point: close, and nearly still, so it doesn't coast past
      return distance <= POINT_TOLERANCE && Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond) < POINT_STOP_SPEED;
    }
    if (stopping) {
      return distance <= STOP_TOLERANCE && Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond) < STOP_SPEED;
    }
    return distance < AutoStart.JOIN_RADIUS_METERS
        && v.vxMetersPerSecond * travel.getCos() + v.vyMetersPerSecond * travel.getSin() > -0.3;
  }

  /**
   * The timed path leaves the robot a few centimetres past or short of a driver's point. Nudge it
   * onto the point with a slow proportional move, holding heading, instead of stopping where it is.
   */
  private Command settle() {
    return Commands.run(() -> {
      Pose2d pose = drive.getPose();
      Translation2d error = aim().minus(pose.getTranslation());
      double speed = Math.min(0.5, 2.5 * error.getNorm());
      Translation2d v = error.getNorm() < 1e-6 ? new Translation2d() : error.times(speed / error.getNorm());
      double turn = 3.0 * goal.getRotation().minus(pose.getRotation()).getRadians();
      drive.getSwerveDrive().driveFieldOriented(Traffic.giveWayField(new ChassisSpeeds(v.getX(), v.getY(), turn), pose));
    }, drive).until(() -> arrived() || replan).withTimeout(1.5); // a point added meanwhile: go on at once
  }

  private boolean stalled() {
    Translation2d here = drive.getPose().getTranslation();
    if (here.getDistance(lastPosition) > 0.08) {
      lastPosition = here;
      stationary.restart();
    }
    return stationary.hasElapsed(STALL_SECONDS);
  }

  /** True once the robot got to the point (not cancelled, blocked or timed out). */
  boolean succeeded() {
    return reached && !failed;
  }

  private Command attempt() {
    if (arrived() && !(stopEach && points.size() > 1)) {
      reached = true;
      return Commands.none();
    }
    if (++attempts > MAX_PLANS) {
      fail("Blocked · stopped");
      return Commands.none();
    }
    boolean moving = replan; // a point was added on the way: plan on the move, don't brake
    replan = false;
    if (!moving) stop();
    if (travel == null && !moving) status.accept("Planning");
    Pose2d from = drive.getPose();
    if (moving) { // where the robot will be by the time the route is ready
      var v = drive.getFieldVelocity();
      from = new Pose2d(from.getTranslation().plus(new Translation2d(v.vxMetersPerSecond, v.vyMetersPerSecond).times(0.08)),
          from.getRotation());
    }
    final Pose2d start = from;
    final var rest = stopEach && points.size() > 1 ? java.util.List.copyOf(points.subList(1, points.size()))
        : java.util.List.<Translation2d>of();
    final var route = stopEach ? java.util.List.of(points.get(0)) : java.util.List.copyOf(points);
    PathConstraints limits = drive.startConstraints();
    // The search can take multiple scheduler ticks on the roboRIO. Only immutable inputs
    // leave the robot thread. A cancelled command can never install a late result.
    PLANNING.incrementAndGet();
    var future = CompletableFuture.supplyAsync(() -> plan(start, limits, route, rest), PLANNER);
    future.whenComplete((result, error) -> PLANNING.decrementAndGet());
    return Commands.sequence(
        Commands.waitUntil(future::isDone),
        Commands.defer(() -> {
          try {
            if (replan) return Commands.none(); // another point arrived while planning
            PathPlannerPath path = future.join();
            if (path == null && travel == null && !stopEach && points.size() > 1) {
              stopEach = true; // no curve through the points: stop at each in turn
              attempts--; // finding that out isn't a failed attempt
              if (moving) replan = true; // still on the move: the next plan must not brake either
              return Commands.none();
            }
            if (path == null) {
              fail("No clear route · stopped");
              return Commands.none();
            }
            if (drive.getPose().getTranslation().getDistance(start.getTranslation()) > (moving ? 0.6 : 0.25)) {
              return Commands.none(); // drifted while braking or the pose was corrected
            }
            stopping = path.getGoalEndState().velocityMPS() < 0.1;
            if (travel == null) {
              routePoses = path.getPathPoses();
              showRoute();
              status.accept("Driving · tap RB to skip a point, move a stick to stop");
            } else if (RobotBase.isSimulation()) {
              AutoScenarios.PLANS.add(path.getPathPoses().stream()
                  .map(p -> new double[] {Math.round(p.getX() * 100) / 100.0, Math.round(p.getY() * 100) / 100.0})
                  .toList());
              AutoScenarios.planStops = stopping;
            }
            lastPosition = drive.getPose().getTranslation();
            stationary.restart();
            Command follow = drive.followPath(path).until(() -> stalled() || replan);
            return travel == null ? follow.andThen(settle().onlyIf(() -> !replan)) : follow;
          } catch (RuntimeException ex) {
            DriverStation.reportWarning("Route planning failed: " + ex, false);
            fail("Planning failed · stopped");
            return Commands.none();
          }
        }, Set.of(drive)))
        .finallyDo(() -> future.cancel(false));
  }

  /** The follower finishes on a timer. Retry from the actual pose if it falls behind. */
  Command command() {
    return Commands.repeatingSequence(Commands.defer(this::attempt, Set.of(drive)))
        .beforeStarting(elapsed::restart)
        .until(() -> {
          if (failed) return true;
          if (travel == null && points.size() > 1 && stopEach && !retriedCombined && elapsed.get() > 1.0) {
            // Planned from a standstill there was no curve through the points. From out on the
            // route there may be one, so try once more on the move.
            retriedCombined = true;
            attempts = 0;
            stopEach = false;
            replan = true;
          }
          boolean wentPast = travel == null && points.size() > 1 && wentPast(points.get(0));
          if (travel == null && points.size() > 1 && stopEach
              && (wentPast || drive.getPose().getTranslation().getDistance(points.get(0)) < VIA_RADIUS)) {
            lastPassed = points.remove(0); // through this point: on to the next without stopping
            retriedCombined = false;
            attempts = 0;
            elapsed.restart();
            replan = true; // ends the follower now so the next leg is planned on the move
            passed.run();
            showRoute();
            return false;
          }
          if (travel == null && points.size() > 1 && !stopEach
              && (wentPast || drive.getPose().getTranslation().getDistance(points.get(0)) < VIA_RADIUS)) {
            lastPassed = points.remove(0);
            elapsed.restart(); // the time limit is per leg
            passed.run();
            showRoute();
          }
          reached = arrived();
          if (!reached && elapsed.hasElapsed(Constants.AutoStart.MAX_DRIVE_SECONDS)) {
            fail("Timed out · stopped");
          }
          return reached || failed;
        })
        .finallyDo(interrupted -> {
          if (interrupted || !reached || travel == null || stopping) stop();
          if (travel == null) {
            routePoses = java.util.List.of();
            showRoute();
            if (!failed) status.accept(interrupted ? "Cancelled" : "Arrived");
          }
        });
  }

  Command thenRun(Command auto) {
    return command().andThen(Commands.sequence(
        Commands.runOnce(() -> status.accept("At start · running auto")), auto)
        .onlyIf(() -> reached && !failed));
  }
}
