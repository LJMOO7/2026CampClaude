package frc.robot.pather;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import frc.robot.pathing.BezierRoute;
import frc.robot.pathing.PathLimits;
import frc.robot.pathing.RoutePath;
import frc.robot.pathing.TripPlanner;
import frc.robot.subsystems.drive.DriveAction;
import frc.robot.subsystems.drive.FinalApproach;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.util.BackgroundThread;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.Executors;
import java.util.function.Consumer;

/** One correction or driver trip. Only a successful correction may hand off to a moving auto. */
final class RouteDrive implements DriveAction {
  /** START and the two waits keep each hand-over a loop apart, which the drive timing was tuned with. */
  private enum Step { START, FIRST_PLAN, PLANNING, FOLLOWING, START_SETTLING, SETTLING, PLAN_NEXT_LOOP, PLAN }

  private Step step = Step.START;
  private DriveAction follower;
  private CompletableFuture<RoutePath> planning;
  private Pose2d planStart;
  /** The plan being made is for a robot that is still driving. */
  private boolean moving;
  private final Timer settling = new Timer();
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
  private record Extension(Pose2d start, Translation2d first, CompletableFuture<RoutePath> path) {}
  private Extension extension;
  private final TripPlanner planner;
  /** If the full trip cannot be fitted, use individual legs with a rolling handoff. */
  private boolean legByLeg;
  private boolean retriedCombined;
  private java.util.List<Pose2d> routePoses = java.util.List.of();
  private final Consumer<String> status;
  private final Timer elapsed = new Timer();
  /** Plans being made right now. The training harness holds its simulated clock while any are, as a real clock would not run ahead. */
  static final java.util.concurrent.atomic.AtomicInteger PLANNING = new java.util.concurrent.atomic.AtomicInteger();
  private final Timer stationary = new Timer();
  private Translation2d lastPosition;
  private int attempts;
  private boolean failed;
  private boolean reached;
  /** The heading the route ends at: it can square the robot up for a trench or tower on the way. */
  private Rotation2d finalHeading;
  private final Debouncer onTarget = new Debouncer(Constants.FinalApproach.HOLD_SECONDS);
  /** The final approach ran out of time, so being close is good enough. */
  private boolean acceptClose;

  RouteDrive(SwerveSubsystem drive, Pose2d goal, Consumer<String> status) {
    this.drive = drive;
    planner = new TripPlanner(drive::getFieldVelocity);
    this.goal = goal;
    finalHeading = goal.getRotation();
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
      extension = new Extension(start, route.get(0), planAsync(start, limits, route, java.util.List.of()));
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

  private void startFollowing(RoutePath path) {
    BezierRoute.record(path);
    finalHeading = path.getEnd().rotation();
    acceptClose = false;
    routePoses = path.getPathPoses();
    showRoute();
    status.accept("Driving · tap RB to skip a point, move a stick to stop");
    lastPosition = drive.getPose().getTranslation();
    stationary.restart();
    follower = drive.followPath(path);
    follower.start();
    step = Step.FOLLOWING;
  }

  private void follow() {
    if (!replan && extensionReady()) {
      // Swap followers in the same tick so the new trajectory starts from the pose it was
      // planned for, before the robot coasts past it.
      var path = extension.path().join();
      extension = null;
      legByLeg = false;
      retriedCombined = false;
      follower.end(true);
      startFollowing(path);
    }
    follower.update();
    if (!(replan || stalled() || follower.done() || onLastStraight())) return;
    stopFollowing(false);
    if (!replan && (legByLeg || points.size() == 1)
        && drive.getPose().getTranslation().getDistance(aim()) < 0.6) {
      settling.restart();
      acceptClose = false;
      step = Step.START_SETTLING;
    } else {
      step = Step.PLAN_NEXT_LOOP;
    }
  }

  private void stopFollowing(boolean interrupted) {
    follower.end(interrupted || replan || !follower.done());
    canExtend = false;
    // If the old path ended before the extension was ready, never settle across
    // the field toward the new destination. Plan from the actual pose instead.
    if (!replan && (extend || extension != null)) {
      discardExtension();
      replan = true;
    }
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
    if (legByLeg && points.size() > 1) next.addAll(planner.laterLegs());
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
   * still slowing down. It stops more precisely than the path follower does.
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
    return new Pose2d(aim(), finalHeading);
  }

  private boolean arrived() {
    boolean there = onTarget.calculate(FinalApproach.onTarget(drive.getPose(), finalPose(), drive.getFieldVelocity()));
    return there || (acceptClose && isClose());
  }

  /** Close, and nearly still, so it doesn't coast past. */
  private boolean isClose() {
    var v = drive.getFieldVelocity();
    return drive.getPose().getTranslation().getDistance(aim()) <= POINT_TOLERANCE
        && Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond) < POINT_STOP_SPEED;
  }

  /** After every loop of settling: goes on to a new plan once it is there, out of time or a point was added. */
  private void checkSettled() {
    acceptClose = settling.hasElapsed(Constants.FinalApproach.TIMEOUT_SECONDS);
    if (acceptClose || arrived() || replan) {
      drive.control().endSettling();
      step = Step.PLAN;
    } else {
      step = Step.SETTLING;
    }
  }

  private boolean stalled() {
    Translation2d here = drive.getPose().getTranslation();
    if (here.getDistance(lastPosition) > 0.08) {
      lastPosition = here;
      stationary.restart();
    }
    return stationary.hasElapsed(STALL_SECONDS);
  }

  private CompletableFuture<RoutePath> planAsync(Pose2d start, PathLimits limits,
      java.util.List<Translation2d> route, java.util.List<Translation2d> rest) {
    PLANNING.incrementAndGet();
    var future = CompletableFuture.supplyAsync(() -> planner.plan(start, limits, route, rest), PLANNER);
    future.whenComplete((result, error) -> PLANNING.decrementAndGet());
    return future;
  }

  private void plan() {
    step = Step.PLAN_NEXT_LOOP; // unless a plan gets going below
    if (points.size() == 1 && arrived()) {
      reached = true;
      return;
    }
    if (++attempts > MAX_PLANS) {
      fail("Blocked · stopped");
      return;
    }
    moving = replan; // a point was added on the way: plan on the move, don't brake
    replan = false;
    if (!moving) stop();
    if (!moving) status.accept("Planning");
    Pose2d from = drive.getPose();
    if (moving) { // where the robot will be by the time the route is ready
      var v = drive.getFieldVelocity();
      from = new Pose2d(from.getTranslation().plus(new Translation2d(v.vxMetersPerSecond, v.vyMetersPerSecond).times(0.08)),
          from.getRotation());
    }
    canExtend = true;
    discardExtension(); // the new snapshot already includes all current points
    planStart = from;
    final var rest = legByLeg && points.size() > 1 ? java.util.List.copyOf(points.subList(1, points.size()))
        : java.util.List.<Translation2d>of();
    final var route = legByLeg ? java.util.List.of(points.get(0)) : java.util.List.copyOf(points);
    PathLimits limits = drive.startConstraints();
    planning = planAsync(planStart, limits, route, rest);
    step = Step.PLANNING;
  }

  /** Drives the finished plan, or leaves it at PLAN_NEXT_LOOP to try again. */
  private void usePlan() {
    step = Step.PLAN_NEXT_LOOP;
    if (replan) return; // skipped or passed a point while planning
    RoutePath path;
    try {
      path = planning.join();
    } catch (RuntimeException ex) {
      DriverStation.reportWarning("Route planning failed: " + ex, false);
      fail("Planning failed · stopped");
      return;
    }
    if (path == null && !legByLeg && points.size() > 1) {
      legByLeg = true; // try rolling through individual legs
      attempts--; // finding that out isn't a failed attempt
      if (moving) replan = true; // still on the move: the next plan must not brake either
      return;
    }
    if (path == null) {
      fail("No clear route · stopped");
      return;
    }
    if (drive.getPose().getTranslation().getDistance(planStart.getTranslation()) > (moving ? 0.6 : 0.25)) {
      return; // drifted while braking or the pose was corrected
    }
    startFollowing(path);
  }

  @Override
  public String name() {
    return "Drive to field point";
  }

  @Override
  public void start() {
    SmartDashboard.putBoolean(DriverPather.PREFIX + "Active", true);
    status.accept("Planning");
    step = Step.START;
  }

  @Override
  public void update() {
    if (step == Step.START) {
      elapsed.restart();
      step = Step.FIRST_PLAN;
      return;
    }
    if (step == Step.PLAN) {
      // Retry from the actual pose if the follower ended somewhere else.
      plan();
      runStep(); // a step after a plan already counts in the same loop, the first plan's in the next
    } else if (step == Step.FIRST_PLAN) {
      plan();
    } else {
      runStep();
    }
    checkProgress();
  }

  private void runStep() {
    switch (step) {
      case PLANNING -> {
        if (planning.isDone()) usePlan();
      }
      case FOLLOWING -> follow();
      case START_SETTLING -> {
        if (!replan) drive.control().beginSettling();
        checkSettled();
      }
      case SETTLING -> {
        // A newly added point must skip this loop's slow settling request and keep the follower's last output.
        if (!replan) drive.control().settle(finalPose());
        checkSettled();
      }
      case PLAN_NEXT_LOOP -> step = Step.PLAN;
      case START, FIRST_PLAN, PLAN -> {}
    }
  }

  /** Passed a point, there, or out of time? */
  private void checkProgress() {
    if (failed) return;
    if (points.size() > 1 && legByLeg && !retriedCombined && elapsed.get() > 1.0) {
      // Planned from a standstill there was no curve through the points. From out on the
      // route there may be one, so try once more on the move.
      retriedCombined = true;
      attempts = 0;
      legByLeg = false;
      discardExtension();
      replan = true;
    }
    boolean wentPast = points.size() > 1 && wentPast(points.get(0));
    if (points.size() > 1 && legByLeg
        && (wentPast || drive.getPose().getTranslation().getDistance(points.get(0)) < VIA_RADIUS)) {
      planner.passed(points.remove(0)); // through this point: on to the next without stopping
      retriedCombined = false;
      attempts = 0;
      elapsed.restart();
      discardExtension();
      replan = true; // ends the follower now so the next leg is planned on the move
      passed.run();
      showRoute();
      return;
    }
    if (points.size() > 1 && !legByLeg
        && (wentPast || drive.getPose().getTranslation().getDistance(points.get(0)) < VIA_RADIUS)) {
      planner.passed(points.remove(0));
      elapsed.restart(); // the time limit is per leg
      passed.run();
      showRoute();
    }
    reached = points.size() == 1 && arrived();
    if (!reached && elapsed.hasElapsed(Constants.AutoStart.MAX_DRIVE_SECONDS)) {
      fail("Timed out · stopped");
    }
  }

  @Override
  public boolean done() {
    return reached || failed;
  }

  @Override
  public void end(boolean interrupted) {
    if (step == Step.FOLLOWING) stopFollowing(true);
    if (step == Step.SETTLING) drive.control().endSettling();
    if (planning != null) planning.cancel(false);
    if (interrupted) checkProgress(); // the robot has moved since: a point it reached by now still counts
    discardExtension();
    stop();
    routePoses = java.util.List.of();
    showRoute();
    if (!failed) status.accept(interrupted ? "Cancelled" : "Arrived");
    SmartDashboard.putBoolean(DriverPather.PREFIX + "Active", false);
  }
}
