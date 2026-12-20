package frc.robot.pathing;

import com.pathplanner.lib.path.ConstraintsZone;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import java.util.ArrayList;
import java.util.List;

/** Build checked PathPlanner splines and constrain speed and heading through tight gaps. */
final class RouteSpline {
  private RouteSpline() {}

  /** Spline interpolation can cut back into a padded corner. Check the path the robot follows. */
  static boolean fewAnchors = true; // off only to compare against the dense version

  static PathPlannerPath makePath(AutoRoute grid, List<Translation2d> line, Pose2d goal,
      Rotation2d travel, PathConstraints constraints) {
    return makePath(grid, line, goal, travel, constraints, fewAnchors);
  }

  /** {@code few}: build it from a few anchors (clean sweeps); a joined multi-point route needs its bends timed point by point. */
  static PathPlannerPath makePath(AutoRoute grid, List<Translation2d> line, Pose2d goal,
      Rotation2d travel, PathConstraints constraints, boolean fewAnchors) {
    line = RouteGeometry.cutLoops(line); // where the line crosses itself, drop the loop between the two crossings
    // Through a trench or by the tower, sit half way between the hitbox and the wall (whatever curve was drawn).
    var middle = RouteSmoothing.centerInTightSpots(line);
    if (middle != line && RouteGeometry.blockedCount(grid, middle) <= RouteGeometry.blockedCount(grid, line)) {
      line = middle;
    }
    PathPlannerPath dense = null;
    for (double spacing : new double[] {Constants.AutoStart.WAYPOINT_SPACING_METERS, 0.2}) {
      var path = spline(RouteSmoothing.resample(line, spacing), goal, travel, constraints);
      if (grid.isTraversable(path.getPathPoses())) {
        dense = path;
        break;
      }
    }
    var few = RouteSmoothing.sparse(line);
    if (fewAnchors && few.size() >= 3 && (dense == null
        || few.size() < RouteSmoothing.resample(line, Constants.AutoStart.WAYPOINT_SPACING_METERS).size())) {
      var path = spline(few, goal, travel, constraints);
      // The few-anchor curve only wins if it is as smooth as the dense one (or the dense one failed).
      if (grid.isTraversable(path.getPathPoses())
          && (dense == null || RouteGeometry.smoothness(path) <= RouteGeometry.smoothness(dense) * 1.03)) {
        return path;
      }
    }
    return dense;
  }

  /** How far before the end of a route the robot should already face its final heading. */
  private static final double TURN_EARLY_METERS = 3.0;

  /** Slower than this the robot turns on the spot, so its old direction doesn't constrain the new route. */
  static final double KEEP_GOING_MPS = 1.0;

  /** The robot's field velocity while a trip is re-planned on the move (null: standing): a route may not send it backwards. */
  static final ThreadLocal<Translation2d> MOTION = new ThreadLocal<>();

  /** Extra cost for a route whose first stretch runs against the way the robot is already moving. */
  static double reversePenalty(List<Pose2d> poses) {
    var v = MOTION.get();
    if (v == null || v.getNorm() < 0.4 || poses.size() < 2) {
      return 0;
    }
    var start = poses.get(0).getTranslation();
    Translation2d ahead = null;
    for (var p : poses) {
      if (p.getTranslation().getDistance(start) >= 0.6) {
        ahead = p.getTranslation().minus(start);
        break;
      }
    }
    if (ahead == null) {
      return 0;
    }
    double along = (ahead.getX() * v.getX() + ahead.getY() * v.getY()) / (ahead.getNorm() * v.getNorm());
    return along < 0 ? -along * 30 * Math.min(1, v.getNorm() / 1.5) : 0;
  }

  /** Speed (m/s) a planned stop-less route should still have at its end; 0 stops there. Per planning thread. */
  static final ThreadLocal<Double> END_SPEED = ThreadLocal.withInitial(() -> 0.0);

  /** A goal squeezed beside an obstacle is joined slowly: the follower cuts corners at speed. */
  private static double tightEnd(Pose2d goal) {
    for (double[] seg : Constants.AutoStart.towerUprights()) {
      double d = Math.hypot(goal.getX() - seg[0], Math.max(0, Math.abs(goal.getY() - (seg[1] + seg[3]) / 2) - Math.abs(seg[3] - seg[1]) / 2));
      if (d < 0.8) return 1.0; // beside a tower upright, in the narrow gap to the wall
    }
    return Double.MAX_VALUE;
  }

  static PathPlannerPath spline(List<Translation2d> pts, Pose2d goal,
      Rotation2d travel, PathConstraints constraints) {
    var motion = MOTION.get();
    if (motion != null && motion.getNorm() > 0.4 && pts.size() > 2) {
      var first = pts.get(1).minus(pts.get(0));
      if (first.getX() * motion.getX() + first.getY() * motion.getY() < 0) {
        // the route goes back the way the robot came: carry on forward a little first, and curve round
        pts = new ArrayList<>(pts);
        pts.add(1, pts.get(0).plus(new Translation2d(Math.min(0.8, 0.4 * pts.get(0).getDistance(pts.get(pts.size() - 1))), motion.getAngle())));
      }
    }
    List<Pose2d> poses = new ArrayList<>();
    List<ConstraintsZone> zones = new ArrayList<>();
    double top = constraints.maxVelocityMPS();
    for (int i = 0; i < pts.size(); i++) {
      // A stopped arrival uses the incoming tangent. Forcing the departure direction would
      // make the spline double back on itself for a robot approaching from ahead.
      Rotation2d heading = i == pts.size() - 1 && travel != null ? travel
          : pts.get(Math.min(i + 1, pts.size() - 1)).minus(pts.get(Math.max(i - 1, 0))).getAngle();
      var moving = MOTION.get();
      if (i == 0 && moving != null && moving.getNorm() > 0.4 && pts.size() > 1) {
        heading = moving.getAngle(); // leave the way the robot is already going: curve round, don't reverse
      }
      poses.add(new Pose2d(pts.get(i), heading));
    }
    // Slow for each bend (the speed its radius allows), but as one smooth slow-down over a few points:
    // a zone per point with a speed of its own makes the robot surge and brake along every curve.
    double[] allowed = new double[pts.size()];
    java.util.Arrays.fill(allowed, top);
    for (int i = 1; i < pts.size() - 1; i++) {
      double radius = RouteGeometry.radius(pts.get(i - 1), pts.get(i), pts.get(i + 1));
      allowed[i] = Math.min(top, Math.max(Constants.AutoStart.MIN_TURN_SPEED_MPS,
          Math.min(Math.sqrt(Constants.AutoStart.TURN_ACCEL * radius),
              Constants.AutoStart.MAX_TURN_RATE_RAD_PER_S * radius)));
    }
    double[] eased = new double[pts.size()];
    for (int i = 1; i < pts.size() - 1; i++) {
      double lowest = top;
      for (int k = Math.max(1, i - 1); k <= Math.min(pts.size() - 2, i + 1); k++) {
        lowest = Math.min(lowest, allowed[k]);
      }
      eased[i] = lowest;
    }
    int i = 1;
    while (i < pts.size() - 1) {
      if (eased[i] >= top - 1e-6) {
        i++;
        continue;
      }
      int first = i;
      double speed = eased[i];
      while (i + 1 < pts.size() - 1 && eased[i + 1] < top - 1e-6 && Math.abs(eased[i + 1] - speed) <= 0.3) {
        i++;
        speed = Math.min(speed, eased[i]);
      }
      zones.add(new ConstraintsZone(first - 0.5, i + 0.5, new PathConstraints(speed,
          constraints.maxAccelerationMPSSq(), constraints.maxAngularVelocityRadPerSec(),
          constraints.maxAngularAccelerationRadPerSecSq())));
      i++;
    }
    if (tightEnd(goal) < Double.MAX_VALUE && pts.size() > 2) { // slow all the way in, not just at the end
      double walked = 0;
      int from = pts.size() - 1;
      while (from > 0 && walked < 3.0) {
        walked += pts.get(from).getDistance(pts.get(from - 1));
        from--;
      }
      zones.add(new ConstraintsZone(from, pts.size() - 1, new PathConstraints(1.5,
          constraints.maxAccelerationMPSSq(), constraints.maxAngularVelocityRadPerSec(),
          constraints.maxAngularAccelerationRadPerSecSq())));
    }
    // Be facing the way the route ends well before it does: a square robot turning beside a post
    // at the last moment clips it.
    List<com.pathplanner.lib.path.RotationTarget> turns = new ArrayList<>();
    double back = 0;
    int at = pts.size() - 1;
    while (at > 0 && back < TURN_EARLY_METERS) {
      back += pts.get(at).getDistance(pts.get(at - 1));
      at--;
    }
    if (tightEnd(goal) < Double.MAX_VALUE && pts.size() > 2 && at < pts.size() - 1) {
      turns.add(new com.pathplanner.lib.path.RotationTarget(at, goal.getRotation()));
    }
    squareUpInTightSpots(pts, goal, turns, constraints);
    return new GeneratedPath(PathPlannerPath.waypointsFromPoses(poses), turns, zones, constraints,
        new GoalEndState(travel == null ? Math.min(END_SPEED.get(), top) : Math.min(Math.min(Constants.AutoStart.JOIN_SPEED_MPS, top), tightEnd(goal)), goal.getRotation()));
  }

  /** Metres before a tight spot to be squared up, and after it before turning back. */
  private static final double SQUARE_LEAD_METERS = 1.8, SQUARE_TAIL_METERS = 1.0;

  /**
   * A robot turned at 30-45 degrees is at its widest, so through a trench or past a tower it
   * squares up to the nearest field axis before the tight spot and turns back after it.
   */
  private static void squareUpInTightSpots(List<Translation2d> pts, Pose2d goal,
      List<com.pathplanner.lib.path.RotationTarget> turns, PathConstraints constraints) {
    Rotation2d square = Rotation2d.fromDegrees(Math.round(goal.getRotation().getDegrees() / 90.0) * 90.0);
    // The robot may start turned even when the goal is square, so always leave room for at least a
    // half-right-angle turn; a square robot just holds its heading and nothing turns.
    double off = Math.max(Math.abs(square.minus(goal.getRotation()).getRadians()), Math.PI / 4);
    double turnSeconds = off / (0.6 * Math.max(constraints.maxAngularVelocityRadPerSec(), 0.5));
    double lead = Math.max(SQUARE_LEAD_METERS, 1.3 * turnSeconds * constraints.maxVelocityMPS());
    boolean goalTurned = Math.abs(square.minus(goal.getRotation()).getRadians()) >= Math.toRadians(10);
    // Walk the whole line every 5 cm (with its waypoint position), so a zone crossed between two
    // sparse anchors is still seen.
    List<Double> at = new ArrayList<>();
    List<Translation2d> xy = new ArrayList<>();
    for (int i = 0; i + 1 < pts.size(); i++) {
      double len = pts.get(i).getDistance(pts.get(i + 1));
      int steps = Math.max(1, (int) Math.ceil(len / 0.05));
      for (int k = 0; k < steps; k++) {
        at.add(i + (double) k / steps);
        xy.add(pts.get(i).interpolate(pts.get(i + 1), (double) k / steps));
      }
    }
    at.add((double) pts.size() - 1);
    xy.add(pts.get(pts.size() - 1));
    int n = xy.size();
    List<com.pathplanner.lib.path.RotationTarget> mine = new ArrayList<>();
    int i = 0;
    while (i < n) {
      if (!AutoStart.tightSpot(xy.get(i))) {
        i++;
        continue;
      }
      int first = i, last = i;
      for (int j = i; j < n; j++) { // one span: zones less than 2 m apart join up
        if (AutoStart.tightSpot(xy.get(j))) {
          last = j;
        } else if (xy.get(j).getDistance(xy.get(last)) > 2.0) {
          break;
        }
      }
      int enter = first;
      double back = 0;
      while (enter > 0 && back < lead) {
        back += xy.get(enter).getDistance(xy.get(enter - 1));
        enter--;
      }
      int hold = last;
      double clear = 0; // stay square until the robot's whole length is out of the zone
      while (hold < n - 1 && clear < 0.5) {
        clear += xy.get(hold).getDistance(xy.get(hold + 1));
        hold++;
      }
      int leave = hold;
      double ahead = 0;
      while (leave < n - 1 && ahead < SQUARE_TAIL_METERS) {
        ahead += xy.get(leave).getDistance(xy.get(leave + 1));
        leave++;
      }
      double enterAt = Math.max(0.01, at.get(enter));
      double holdAt = Math.max(at.get(hold), enterAt + 0.01);
      double leaveAt = at.get(leave);
      boolean joined = !mine.isEmpty() && enterAt <= mine.get(mine.size() - 1).position();
      if (joined) {
        var prev = mine.get(mine.size() - 1);
        if (!prev.rotation().equals(square)) {
          mine.remove(mine.size() - 1); // drop the turn-back that lies inside this zone
        }
      } else {
        mine.add(new com.pathplanner.lib.path.RotationTarget(enterAt, square));
      }
      if (holdAt < pts.size() - 1.05 && (mine.isEmpty() || holdAt > mine.get(mine.size() - 1).position())) {
        mine.add(new com.pathplanner.lib.path.RotationTarget(holdAt, square)); // pinned square up to here
      }
      if (goalTurned && leaveAt < pts.size() - 1.05 && leaveAt > holdAt) {
        mine.add(new com.pathplanner.lib.path.RotationTarget(leaveAt, goal.getRotation()));
      }
      i = last + 1;
    }
    turns.addAll(mine);
    turns.sort(java.util.Comparator.comparingDouble(com.pathplanner.lib.path.RotationTarget::position));
  }
}
