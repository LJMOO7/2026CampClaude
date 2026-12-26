package frc.robot.pathing;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.simulation.AutoScenarios;
import frc.robot.subsystems.drive.FinalApproach;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.util.BackgroundThread;
import java.io.IOException;
import java.util.Set;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.CompletionException;
import java.util.concurrent.Executors;
import java.util.function.Consumer;

/** One correction or driver trip. Only a successful correction may hand off to a moving auto. */
public final class RouteDrive {
  private static final double STOP_TOLERANCE = 0.12; // metres
  private static final double STOP_SPEED = 0.28; // m/s
  private static final double POINT_TOLERANCE = 0.07; // metres
  private static final double POINT_STOP_SPEED = 0.12; // m/s
  private static final double STALL_SECONDS = 0.9;
  private static final int MAX_PLANS = 4;
  private static final java.util.concurrent.Executor PLANNER = Executors.newSingleThreadExecutor(
      r -> BackgroundThread.create(r, "Field route planner"));

  /** A point on the way counts as reached this close, since the route curves through it. */
  private static final double VIA_RADIUS = 0.35; // the centre of a point has to be hit, not just neared
  // Allow for planning latency and the follower's tracking error before the old finish.
  private static final double PLAN_LEAD_SECONDS = 0.45;
  private static final double PLAN_MARGIN_METERS = 1.1;
  private static final double HANDOFF_SECONDS = 0.14;
  private static final double MAX_HANDOFF_METERS = 0.5;
  private final SwerveSubsystem drive;
  private Pose2d goal;
  /** Points to pass through, the last being the goal. Only used for a driver's trip. */
  private final java.util.ArrayList<Translation2d> points = new java.util.ArrayList<>();
  private Runnable passed = () -> {};
  private boolean replan;
  // True from the start of a plan until its follower finishes. Appending must not
  // starve an in-flight plan by throwing it away on every field click.
  private boolean canExtend;
  private boolean extend;
  private record Extension(Pose2d start, Translation2d first, CompletableFuture<PathPlannerPath> path) {}
  private Extension extension;
  private volatile Translation2d lastPassed;
  private volatile java.util.List<Pose2d> previewPoses = java.util.List.of();
  /** If the full trip cannot be fitted, use individual legs with a rolling handoff. */
  private boolean legByLeg;
  private boolean retriedCombined;
  private java.util.List<Pose2d> routePoses = java.util.List.of();
  private final Rotation2d travel; // null for a driver's point, which always ends at rest
  private final boolean alignHeading;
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
  /** The heading the route ends at: it can square the robot up for a trench or tower on the way. */
  private Rotation2d finalHeading;
  private final Debouncer onTarget = new Debouncer(Constants.FinalApproach.HOLD_SECONDS);
  /** The final approach ran out of time, so being close is good enough. */
  private boolean acceptClose;

  public RouteDrive(SwerveSubsystem drive, Pose2d goal, Rotation2d travel, Consumer<String> status) {
    this(drive, goal, travel, status, false);
  }

  public RouteDrive(SwerveSubsystem drive, Pose2d goal, Rotation2d travel, Consumer<String> status,
      boolean alignHeading) {
    this.drive = drive;
    this.goal = goal;
    finalHeading = goal.getRotation();
    this.travel = travel;
    this.status = status;
    this.alignHeading = alignHeading;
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
      discardExtension();
      replan = true;
      attempts = 0;
      retriedCombined = false;
    }
  }

  /** Append a destination without interrupting the current follower. */
  void append(Translation2d point) {
    points.add(point);
    goal = new Pose2d(point, goal.getRotation());
    if (!canExtend) replan = true;
    else if (!legByLeg || points.size() == 2) extend = true;
    attempts = 0;
  }

  private void discardExtension() {
    if (extension != null) extension.path().cancel(false);
    extension = null;
    extend = false;
  }

  // Keep following the checked curve while adding destinations. Group clicks that are still
  // far from the old finish, and start the new plan before the old one would begin braking.
  private boolean extensionReady() {
    if (extension == null && extend) {
      var here = drive.getPose();
      var v = drive.getFieldVelocity();
      double speed = Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond);
      double brake = speed * speed / (2 * Constants.AutoStart.POINT_MAX_ACCEL);
      var oldEnd = routePoses.get(routePoses.size() - 1).getTranslation();
      if (here.getTranslation().getDistance(oldEnd) > brake + PLAN_LEAD_SECONDS * speed + PLAN_MARGIN_METERS) {
        return false;
      }
      // Let the current follower pass a nearby via point before planning from beyond it.
      double remaining = Math.min(MAX_HANDOFF_METERS, speed * HANDOFF_SECONDS);
      if (points.size() > 1 && here.getTranslation().getDistance(points.get(0)) < remaining) return false;
      var route = java.util.List.copyOf(points);
      var limits = drive.startConstraints();
      // Predict the handoff along the checked curve, rather than projecting through a bend.
      int index = nearest(0, here.getTranslation());
      var ahead = here.getTranslation();
      for (int i = index + 1; i < routePoses.size() && remaining > 0; i++) {
        var next = routePoses.get(i).getTranslation();
        double length = ahead.getDistance(next);
        ahead = length <= remaining ? next : ahead.interpolate(next, remaining / length);
        remaining -= length;
      }
      var start = new Pose2d(ahead, here.getRotation());
      extension = new Extension(start, route.get(0), planAsync(start, limits, route, java.util.List.of(), true));
      extend = false;
    }
    if (extension == null || !extension.path().isDone()) return false;
    // A waypoint may have been passed, or the planner may have fallen behind the robot.
    if (!extension.first().equals(points.get(0))
        || drive.getPose().getTranslation().getDistance(extension.start().getTranslation()) > 0.6) {
      extension = null;
      extend = true;
      return false;
    }
    // Never abandon a valid curve for a failed extension. Finish the current
    // leg and retry from there if the joined detour could not be fitted.
    if (extension.path().isCompletedExceptionally() || extension.path().getNow(null) == null) {
      extension = null;
      return false;
    }
    return true;
  }

  private Command followDriverPath(PathPlannerPath initialPath) {
    // Keep one drive command scheduled. Swap followers in the same tick so the new
    // trajectory starts from the pose it was planned for, before the robot coasts past it.
    return new Command() {
      private Command follower;

      {
        addRequirements(drive);
      }

      private void start(PathPlannerPath path) {
        BezierRoute.record(path);
        finalHeading = path.getGoalEndState().rotation();
        acceptClose = false;
        routePoses = path.getPathPoses();
        showRoute();
        status.accept("Driving · tap RB to skip a point, move a stick to stop");
        lastPosition = drive.getPose().getTranslation();
        stationary.restart();
        follower = drive.followPath(path);
        follower.initialize();
      }

      @Override
      public void initialize() {
        start(initialPath);
      }

      @Override
      public void execute() {
        if (!replan && extensionReady()) {
          var path = extension.path().join();
          extension = null;
          legByLeg = false;
          retriedCombined = false;
          follower.end(true);
          start(path);
        }
        follower.execute();
      }

      @Override
      public boolean isFinished() {
        return replan || stalled() || follower.isFinished() || onLastStraight();
      }

      @Override
      public void end(boolean interrupted) {
        follower.end(interrupted || replan || !follower.isFinished());
        canExtend = false;
        // If the old path ended before the extension was ready, never settle across
        // the field toward the new destination. Plan from the actual pose instead.
        if (!replan && (extend || extension != null)) {
          discardExtension();
          replan = true;
        }
      }
    };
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
    if (legByLeg && points.size() > 1) next.addAll(previewPoses);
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
   * robot drives with: one curve through every point if there is one, otherwise individual legs with
   * every leg planned the way the trip plans it (including the speed it passes the next point at). Used by the
   * path picker to preview selected points. Returns null when the trip can't be planned.
   */
  static java.util.List<Pose2d> planWhole(SwerveSubsystem drive, Pose2d from, java.util.List<Translation2d> pts,
      PathConstraints limits) {
    var trip = new RouteDrive(drive, new Pose2d(pts.get(pts.size() - 1), from.getRotation()), null, text -> {});
    trip.through(pts, () -> {});
    var path = trip.plan(from, limits, java.util.List.copyOf(pts), java.util.List.of());
    if (path != null) return path.getPathPoses();
    if (pts.size() == 1) return null;
    trip.legByLeg = true;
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
        if (alignHeading && RouteSpline.tightEnd(goal) < Double.MAX_VALUE) {
          // Brake early for a handoff beside an upright. A zone on the last part of the
          // spline alone can still let the robot cut into the post before it squares up.
          constraints = new PathConstraints(Math.min(1.5, constraints.maxVelocityMPS()),
              Math.min(Constants.AutoStart.POINT_MAX_ACCEL, constraints.maxAccelerationMPSSq()),
              constraints.maxAngularVelocityRadPerSec(), constraints.maxAngularAccelerationRadPerSecSq());
        }
        return AutoStart.routeToStart(grid, from, goal, travel, constraints);
      }
      // With no curve through all the points each is driven to in turn, but not stopped at: the
      // route ends at the point still moving and the next leg is planned on the move. The robot
      // can only change its velocity by constraints.maxAcceleration, so how fast it may pass a point
      // depends on how sharply it must turn there.
      PathPlannerPath path = routeOnce(grid, from, route, constraints, 0.0);
      previewPoses = java.util.List.of();
      if (path != null && !rest.isEmpty()) {
        var preview = new java.util.ArrayList<Pose2d>();
        java.util.List<Pose2d> departure = java.util.List.of();
        Translation2d at = route.get(0);
        for (Translation2d next : rest) {
          var start = new Pose2d(at, from.getRotation());
          var guide = AutoStart.routeToPoint(grid, start, next, constraints);
          var leg = fitRoute(grid, start, java.util.List.of(next), guide, constraints);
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
  private PathPlannerPath routeOnce(AutoRoute grid, Pose2d from, java.util.List<Translation2d> route,
      PathConstraints constraints, double endSpeed) {
    RouteSpline.END_SPEED.set(endSpeed);
    var moving = drive.getFieldVelocity();
    var motion = new edu.wpi.first.math.geometry.Translation2d(moving.vxMetersPerSecond, moving.vyMetersPerSecond);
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

  static PathPlannerPath fitRoute(AutoRoute grid, Pose2d from, java.util.List<Translation2d> route,
      PathPlannerPath guide, PathConstraints constraints) {
    var curve = guide == null ? null : BezierRoute.fit(from, route, guide, constraints);
    if (curve == null) curve = BezierRoute.split(grid, from, route, constraints);
    if (curve == null) BezierRoute.fallbacks.incrementAndGet();
    return curve;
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
    double room = leaving.get(0).getTranslation().getDistance(leaving.get(leaving.size() - 1).getTranslation());
    double brakingLimit = Math.sqrt(2 * limits.maxAccelerationMPSSq() * room);
    double speed = Math.min(Math.min(limits.maxVelocityMPS(), brakingLimit),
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

  /** The next point for an individual leg, or the final destination for a combined path. */
  private Translation2d aim() {
    return legByLeg && points.size() > 1 ? points.get(0) : goal.getTranslation();
  }

  /**
   * Close to the last point with nothing but a straight line left: the final approach takes over while the robot is
   * still slowing down. The follower runs on a timer, so left to finish it drives past the point first.
   */
  private boolean onLastStraight() {
    if (points.size() > 1 || extend || extension != null || routePoses.isEmpty()) return false;
    Translation2d here = drive.getPose().getTranslation();
    double distance = here.getDistance(aim());
    if (distance > Constants.FinalApproach.TAKEOVER_METERS) return false;
    double left = 0;
    for (int i = nearest(0, here) + 1; i < routePoses.size(); i++) {
      left += routePoses.get(i).getTranslation().getDistance(routePoses.get(i - 1).getTranslation());
    }
    return left < 1.05 * distance + 0.05;
  }

  private Pose2d finalPose() {
    return new Pose2d(aim(), travel == null ? finalHeading : goal.getRotation());
  }

  /** A driver's point, or an auto path's start that is stopped at, gets the final approach. */
  private boolean endsPrecisely() {
    return travel == null || (alignHeading && stopping);
  }

  private boolean arrived() {
    if (!endsPrecisely()) return isClose();
    boolean there = onTarget.calculate(FinalApproach.onTarget(drive.getPose(), finalPose(), drive.getFieldVelocity()));
    return there || (acceptClose && isClose());
  }

  private boolean isClose() {
    Pose2d pose = drive.getPose();
    double distance = pose.getTranslation().getDistance(aim());
    if (alignHeading && AutoStart.offsetDegrees(pose, goal) > Constants.AutoStart.MARGIN_DEGREES) {
      return false;
    }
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

  private Command settle() {
    var time = new Timer();
    return drive.control().settleAt(this::finalPose, () -> replan)
        .beforeStarting(() -> {
          time.restart();
          acceptClose = false;
        })
        .until(() -> {
          acceptClose = time.hasElapsed(Constants.FinalApproach.TIMEOUT_SECONDS);
          return acceptClose || arrived() || replan;
        });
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

  private CompletableFuture<PathPlannerPath> planAsync(Pose2d start, PathConstraints limits,
      java.util.List<Translation2d> route, java.util.List<Translation2d> rest, boolean moving) {
    // For a stopped start, plan for the state after braking while the worker runs.
    var speeds = moving ? drive.getRobotVelocity() : new ChassisSpeeds();
    var startingSpeeds = new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond,
        speeds.omegaRadiansPerSecond);
    var config = drive.pathConfig();
    PLANNING.incrementAndGet();
    var future = CompletableFuture.supplyAsync(() -> {
      var path = plan(start, limits, route, rest);
      if (path instanceof GeneratedPath generated) {
        generated.prepare(startingSpeeds, start.getRotation(), config);
      }
      return path;
    }, PLANNER);
    future.whenComplete((result, error) -> PLANNING.decrementAndGet());
    return future;
  }

  private Command attempt() {
    if (points.size() == 1 && arrived()) {
      reached = true;
      return Commands.none();
    }
    if (travel != null && drive.getPose().getTranslation().getDistance(aim()) <= STOP_TOLERANCE) {
      if (alignHeading) {
        stopping = true;
        return settle().until(() -> drive.getPose().getTranslation().getDistance(aim()) > STOP_TOLERANCE);
      }
      // A follower can finish inside the join tolerance while the drivetrain is
      // still braking. Wait for the velocity check instead of replanning a few cm.
      stop();
      return Commands.waitUntil(() -> arrived()
          || drive.getPose().getTranslation().getDistance(aim()) > STOP_TOLERANCE);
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
    canExtend = travel == null;
    discardExtension(); // the new snapshot already includes all current points
    final Pose2d start = from;
    final var rest = legByLeg && points.size() > 1 ? java.util.List.copyOf(points.subList(1, points.size()))
        : java.util.List.<Translation2d>of();
    final var route = legByLeg ? java.util.List.of(points.get(0)) : java.util.List.copyOf(points);
    PathConstraints limits = drive.startConstraints();
    var future = planAsync(start, limits, route, rest, moving);
    return Commands.sequence(
        Commands.waitUntil(future::isDone),
        Commands.defer(() -> {
          try {
            if (replan) return Commands.none(); // skipped or passed a point while planning
            PathPlannerPath path = future.join();
            if (path == null && travel == null && !legByLeg && points.size() > 1) {
              legByLeg = true; // try rolling through individual legs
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
              return followDriverPath(path).andThen(settle().onlyIf(() -> !replan && (legByLeg || points.size() == 1)
                  && drive.getPose().getTranslation().getDistance(aim()) < 0.6));
            }
            if (RobotBase.isSimulation()) {
              AutoScenarios.PLANS.add(path.getPathPoses().stream()
                  .map(p -> new double[] {Math.round(p.getX() * 100) / 100.0, Math.round(p.getY() * 100) / 100.0})
                  .toList());
              AutoScenarios.planStops = stopping;
            }
            lastPosition = drive.getPose().getTranslation();
            stationary.restart();
            Command follow = drive.followPath(path).until(() -> stalled() || replan);
            if (alignHeading) {
              // A timed follower can end with some position or heading error. Close the gap with
              // pose feedback before trying to generate another full approach to the same point.
              follow = follow.andThen(settle().beforeStarting(() -> {
                stopping = true;
                status.accept("Aligning at the next path start");
              })
                  .onlyIf(() -> !replan && !arrived()
                      && drive.getPose().getTranslation().getDistance(goal.getTranslation())
                          < AutoStart.JOIN_RADIUS_METERS));
            }
            return follow;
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
    Command route = Commands.repeatingSequence(Commands.defer(this::attempt, Set.of(drive)))
        .beforeStarting(elapsed::restart)
        .until(() -> {
          if (failed) return true;
          if (travel == null && points.size() > 1 && legByLeg && !retriedCombined && elapsed.get() > 1.0) {
            // Planned from a standstill there was no curve through the points. From out on the
            // route there may be one, so try once more on the move.
            retriedCombined = true;
            attempts = 0;
            legByLeg = false;
            discardExtension();
            replan = true;
          }
          boolean wentPast = travel == null && points.size() > 1 && wentPast(points.get(0));
          if (travel == null && points.size() > 1 && legByLeg
              && (wentPast || drive.getPose().getTranslation().getDistance(points.get(0)) < VIA_RADIUS)) {
            lastPassed = points.remove(0); // through this point: on to the next without stopping
            retriedCombined = false;
            attempts = 0;
            elapsed.restart();
            discardExtension();
            replan = true; // ends the follower now so the next leg is planned on the move
            passed.run();
            showRoute();
            return false;
          }
          if (travel == null && points.size() > 1 && !legByLeg
              && (wentPast || drive.getPose().getTranslation().getDistance(points.get(0)) < VIA_RADIUS)) {
            lastPassed = points.remove(0);
            elapsed.restart(); // the time limit is per leg
            passed.run();
            showRoute();
          }
          reached = points.size() == 1 && arrived();
          if (!reached && elapsed.hasElapsed(Constants.AutoStart.MAX_DRIVE_SECONDS)) {
            fail("Timed out · stopped");
          }
          return reached || failed;
        })
        .finallyDo(interrupted -> {
          discardExtension();
          if (interrupted || !reached || travel == null || stopping) stop();
          if (travel == null) {
            routePoses = java.util.List.of();
            showRoute();
            if (!failed) status.accept(interrupted ? "Cancelled" : "Arrived");
          }
        });
    return travel == null ? drive.control().patherTrip(route) : drive.control().driveToPoint(route);
  }

  public Command thenRun(Command auto) {
    return command().andThen(Commands.sequence(
        Commands.runOnce(() -> status.accept("At start · running auto")), auto)
        .onlyIf(() -> reached && !failed));
  }

  public Command thenRun(Command next, Runnable onFailure) {
    return command().andThen(Commands.either(
        Commands.runOnce(() -> status.accept("At start · running next path")).andThen(next),
        Commands.runOnce(onFailure).andThen(Commands.idle(drive)), this::succeeded));
  }
}
