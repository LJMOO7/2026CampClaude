package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.ConstraintsZone;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;

/** Decides what to do when an auto starts somewhere other than its first path point. */
public final class AutoStart {
  private AutoStart() {}

  public enum Plan {
    /** Close enough: run the auto and let it pull back onto the path. */
    RUN,
    /** Too far for that: drive to the start first, then run the auto. */
    DRIVE_TO_START,
    /** So far off that the pose itself is probably wrong: set the pose to the start. */
    RESET_TO_START
  }

  /** Meters between the two poses. */
  public static double offsetMeters(Pose2d current, Pose2d start) {
    return current.getTranslation().getDistance(start.getTranslation());
  }

  /** Degrees (0 to 180) between the two headings. */
  public static double offsetDegrees(Pose2d current, Pose2d start) {
    return Math.abs(MathUtil.inputModulus(
        current.getRotation().minus(start.getRotation()).getDegrees(), -180, 180));
  }

  /**
   * @param anywhere test mode: any distance is a wrongly placed robot, never a wrong pose
   */
  public static Plan plan(Pose2d current, Pose2d start, boolean anywhere) {
    double meters = offsetMeters(current, start);
    if (meters <= Constants.AutoStart.MARGIN_METERS
        && offsetDegrees(current, start) <= Constants.AutoStart.MARGIN_DEGREES) {
      return Plan.RUN;
    }
    if (!anywhere && meters > Constants.AutoStart.MAX_CORRECTION_METERS) {
      return Plan.RESET_TO_START;
    }
    return Plan.DRIVE_TO_START;
  }

  /**
   * The auto to start with: the one remembered from the last pick if it still exists (or is the
   * "none" choice), otherwise the fallback.
   */
  public static String rememberedAuto(String remembered, java.util.Collection<String> existing,
      String none, String fallback) {
    if (remembered != null && (remembered.equals(none) || existing.contains(remembered))) {
      return remembered;
    }
    return fallback;
  }

  /** True if the auto has Reset Odometry checked in PathPlanner (its file's "resetOdom"). */
  public static boolean resetsOdometry(String autoName) {
    return resetsOdometry(new java.io.File(
        edu.wpi.first.wpilibj.Filesystem.getDeployDirectory(), "pathplanner/autos/" + autoName + ".auto"));
  }

  static boolean resetsOdometry(java.io.File autoFile) {
    try {
      return new com.fasterxml.jackson.databind.ObjectMapper().readTree(autoFile).path("resetOdom").asBoolean(false);
    } catch (java.io.IOException e) {
      return false;
    }
  }

  /** Where the auto's first path starts on the field for this alliance, or null if it has none. */
  public static Pose2d startPose(PathPlannerAuto auto) {
    Pose2d pose = auto.getStartingPose();
    if (pose == null) {
      return null;
    }
    return AutoBuilder.shouldFlip() ? FlippingUtil.flipFieldPose(pose) : pose;
  }

  /**
   * One path from the robot to the auto's first point: around the obstacles on the grid, in
   * through the start the way the auto leaves it when practical, otherwise stopping on it.
   * All in field coordinates (already flipped for the alliance), so it must
   * not be flipped again. Null if there is no way.
   *
   * @param travel the way the auto's first path heads as it leaves the start
   */
  public static PathPlannerPath routeToStart(AutoRoute grid, Pose2d robot, Pose2d start,
      Rotation2d travel, PathConstraints constraints) {
    Translation2d lead = start.getTranslation()
        .minus(new Translation2d(Constants.AutoStart.LEAD_IN_METERS, travel));
    return bestRoute(grid, robot.getTranslation(), start.getTranslation(), lead,
        candidate -> routeVia(candidate, robot, start, lead, travel, constraints));
  }

  /**
   * Whether a driver's point has room for the bumpers at this heading, with a small margin for
   * odometry error. The robot keeps its heading on a trip, so the rotated bumper decides.
   */
  public static boolean pointIsReachable(Translation2d target, Rotation2d heading) {
    heading = arrivalHeading(target, heading);
    return AvoidObstacles.gap(target, pointReach(heading)) >= Constants.AutoStart.POINT_MIN_GAP_METERS;
  }

  /**
   * The point itself if the bumpers fit there, otherwise the closest point that is clear of
   * every obstacle and wall (searched outward in 2 cm rings). Null if nothing is near enough.
   */
  public static Translation2d nearestReachable(Translation2d target, Rotation2d heading) {
    heading = arrivalHeading(target, heading);
    if (pointIsReachable(target, heading)) {
      return target;
    }
    double reach = pointReach(heading);
    double need = Constants.AutoStart.POINT_MIN_GAP_METERS + 0.03;
    for (double r = 0.02; r <= 3.0; r += 0.02) {
      Translation2d best = null;
      double bestGap = -Double.MAX_VALUE;
      int steps = Math.max(16, (int) (2 * Math.PI * r / 0.02));
      for (int i = 0; i < steps; i++) {
        var p = target.plus(new Translation2d(r, Rotation2d.fromRotations((double) i / steps)));
        double gap = AvoidObstacles.gap(p, reach);
        if (gap >= need && gap > bestGap) {
          bestGap = gap;
          best = p;
        }
      }
      if (best != null) {
        return best;
      }
    }
    return null;
  }

  static double pointReach(Rotation2d heading) {
    return AvoidObstacles.bumperReach(heading) + Constants.AutoStart.POINT_MARGIN_METERS;
  }

  /**
   * Drive to a field point with the robot's current heading and stop there. As for a correction
   * path, the coordinates are already in the field frame. Null if there is no safe path.
   */
  public static PathPlannerPath routeToPoint(AutoRoute grid, Pose2d robot, Translation2d target,
      PathConstraints constraints) {
    var learned = learnedRoute(grid, robot, target, constraints);
    if (learned != null) {
      return learned;
    }
    var path = routeToPoint(grid, robot, target, constraints, robot.getRotation());
    if (Math.abs(robot.getRotation().getSin() * robot.getRotation().getCos()) > 0.05) {
      // Turned 30-45 degrees the robot's square reaches furthest, which makes a trench lane or a
      // corner look too tight. It turns as it drives, so also plan with it squared up: use that
      // when the turned footprint finds nothing, or only a way over more bumps.
      var squared = routeToPoint(grid, robot, target, constraints, Rotation2d.kZero);
      // The robot squares itself up in a trench or by a tower, so a route through one is planned
      // with the squared footprint: the turned one is what made the trench look too tight.
      // Rotating beats detouring: if squared up it can go straight through a tower or trench gap,
      // take that over a turned route that swings away from it (unless that clips outside the gap).
      if (path == null || squared != null && (bumpEntries(squared) < bumpEntries(path)
          || usesTightSpot(squared) && clearWhenTurned(grid, squared, robot.getRotation())
              && (!usesTightSpot(path) || length(squared.getPathPoses()) < length(path.getPathPoses()) - 0.3))) {
        path = squared;
      }
    }
    return path;
  }

  /** Outside the tight spots (where it squares up) the robot keeps its own heading: is the route clear for that? */
  private static boolean clearWhenTurned(AutoRoute grid, PathPlannerPath path, Rotation2d heading) {
    var turned = grid.forBumpers(pointReach(heading));
    for (var pose : path.getPathPoses()) {
      var p = pose.getTranslation();
      if (!tightSpot(p) && !turned.isFree(p.getX(), p.getY())) {
        return false;
      }
    }
    return true;
  }

  private static boolean usesTightSpot(PathPlannerPath path) {
    return path.getPathPoses().stream().anyMatch(p -> tightSpot(p.getTranslation()));
  }

  /** How many times the path drives onto a bump. */
  static int bumpEntries(PathPlannerPath path) {
    int count = 0;
    boolean on = false;
    for (var pose : path.getPathPoses()) {
      boolean now = false;
      for (double[] b : Constants.AutoStart.bumps()) {
        if (pose.getX() > b[0] && pose.getX() < b[2] && pose.getY() > b[1] && pose.getY() < b[3]) now = true;
      }
      if (now && !on) count++;
      on = now;
    }
    return count;
  }

  private static PathPlannerPath routeToPoint(AutoRoute grid, Pose2d robot, Translation2d target,
      PathConstraints constraints, Rotation2d footprint) {
    Pose2d goal = new Pose2d(target, arrivalHeading(target, robot.getRotation()));
    if (!pointIsReachable(target, robot.getRotation())) return null;
    return bestRoute(grid.forBumpers(pointReach(footprint)), robot.getTranslation(), target, target,
        candidate -> stoppingPath(candidate, robot.getTranslation(), goal, constraints));
  }

  /**
   * One continuous route from the robot through each point in turn, stopping only at the last.
   * Each leg is routed round the obstacles on its own; the corners where they meet are rounded
   * (the curve still touches the point) so the robot carries its speed through instead of
   * stopping. Null if any leg has no safe route.
   */
  public static PathPlannerPath routeThrough(AutoRoute grid, Pose2d robot, List<Translation2d> points,
      PathConstraints constraints) {
    if (points.size() == 1) {
      return routeToPoint(grid, robot, points.get(0), constraints);
    }
    Rotation2d facing = robot.getRotation();
    var roomy = grid.forBumpers(pointReach(facing));
    var squaredGrid = grid.forBumpers(pointReach(Rotation2d.kZero));
    // Only the centre of each point is a place the bot must be: each leg is just the shortest clear
    // way from one centre to the next, with no arrival tail, lead-in or swing at either end.
    List<List<Translation2d>> legs = new ArrayList<>();
    boolean anySquared = false;
    Translation2d from = robot.getTranslation();
    for (Translation2d point : points) {
      if (from.getDistance(point) < 0.05) {
        continue; // already there
      }
      // Both ways: as the robot is turned, and squared up (which opens the trenches and the tower).
      // The shorter wins, so a trench is used when it saves real distance, as a single target does.
      List<Translation2d> leg = null;
      boolean squaredLeg = false;
      for (var g : new AutoRoute[] {roomy, squaredGrid}) {
        List<Translation2d> way = null;
        if ((g.isClear(from, point) || clearBetweenEnds(g, from, point, 0.8)) && !overOtherBump(from, point)) {
          way = List.of(from, point);
        } else {
          var cells = g.cellRoute(from, point);
          if (cells != null) {
            var plain = g.smooth(cells);
            var centered = centerInTightSpots(plain);
            way = pullTight(g, centered != plain && allFree(g, centered) ? centered : plain, true);
          }
        }
        if (way != null && (leg == null || length2(way) < length2(leg) - 0.3)) {
          leg = way;
          squaredLeg = g == squaredGrid;
        }
      }
      anySquared |= squaredLeg;
      if (leg == null) {
        leg = List.of(from, from.interpolate(point, 0.5), point); // no clear way: straight through
      }
      // Any angle in: the shortest way may arrive at a bad angle (a hook at the end). Try arriving along
      // every 15 degrees, leaving the route where it first has a clear run to the lead point, and keep the smoothest.
      if (leg.size() >= 2) {
        var g = squaredLeg ? squaredGrid : roomy;
        int atPoint = points.indexOf(point);
        Translation2d out = atPoint >= 0 && atPoint < points.size() - 1 ? points.get(atPoint + 1).minus(point) : null;
        var base = resample(leg, 0.3);
        double bestCost = approachCost(leg, out);
        List<Translation2d> bestLeg = leg;
        for (double dist : new double[] {1.2, 2.4}) {
          for (int deg = 0; deg < 360; deg += 15) {
            var lead = point.plus(new Translation2d(dist, Rotation2d.fromDegrees(deg)));
            if (lead.getX() < 0 || lead.getY() < 0 || lead.getX() > Constants.Field.LENGTH || lead.getY() > Constants.Field.WIDTH
                || !g.isFree(lead.getX(), lead.getY()) || !(g.isClear(lead, point) || clearBetweenEnds(g, lead, point, 0))
                || overOtherBump(lead, point)) {
              continue;
            }
            int k = -1;
            for (int i = 0; i < base.size() - 1; i++) {
              if (g.isClear(base.get(i), lead) || (i == 0 && clearBetweenEnds(g, base.get(i), lead, 0))) {
                k = i;
                break;
              }
            }
            if (k < 0) {
              continue;
            }
            List<Translation2d> way = new ArrayList<>(base.subList(0, k + 1));
            way.add(lead);
            way.add(point);
            double cost = approachCost(way, out);
            if (cost < bestCost - 0.05) {
              bestCost = cost;
              bestLeg = way;
            }
          }
        }
        leg = bestLeg;
      }
      // Don't arrive facing back the way the next leg goes: if the shortest way in would need a
      // reversal at this point, come in from the far side of it instead (round the obstacle the other way).
      int at = points.indexOf(point);
      if (at >= 0 && at < points.size() - 1 && leg.size() >= 2) {
        var out = points.get(at + 1).minus(point);
        if (out.getNorm() > 0.5) {
          double turn = turnAt(leg, out);
          if (turn > Math.toRadians(70)) {
            var lead = point.minus(out.div(out.getNorm()).times(1.6));
            for (var g : new AutoRoute[] {roomy, squaredGrid}) {
              if (!g.isFree(lead.getX(), lead.getY()) || !g.isClear(lead, point)) {
                continue;
              }
              var cells = g.cellRoute(from, lead);
              if (cells == null) {
                continue;
              }
              List<Translation2d> other = new ArrayList<>(pullTight(g, g.smooth(cells)));
              other.add(point);
              if (turnAt(other, out) < turn - Math.toRadians(30) && length2(other) < length2(leg) + 2.0 /* a bigger swing round makes a loop */) {
                leg = other;
              }
              break;
            }
          }
        }
      }
      legs.add(leg);
      from = point;
    }
    if (legs.isEmpty()) {
      return null;
    }
    KEEP.set(points);
    try {
      return throughLegs(roomy, squaredGrid, legs, points, facing, constraints, anySquared);
    } finally {
      KEEP.remove();
    }
  }

  private static PathPlannerPath throughLegs(AutoRoute roomy, AutoRoute squaredGrid, List<List<Translation2d>> legs,
      List<Translation2d> points, Rotation2d facing, PathConstraints constraints, boolean anySquared) {
    Pose2d goal = new Pose2d(points.get(points.size() - 1), arrivalHeading(points.get(points.size() - 1), facing)); // stays square if it ends in a zone
    // A point in a trench or by the tower can only be reached squared up: judge clearance as that then.
    boolean pointsFit = !anySquared && points.stream().allMatch(t -> roomy.isFree(t.getX(), t.getY()));
    var judge = pointsFit ? roomy : squaredGrid;
    PathPlannerPath best = null;
    double bestKey = Double.MAX_VALUE;
    for (double setback : new double[] {0, 0.8, 2.6, 6.0}) { // wider turns too: they still touch each point
      List<Translation2d> line = new ArrayList<>(legs.get(0));
      for (int k = 1; k < legs.size(); k++) {
        line = joinLegs(line, legs.get(k), setback);
      }
      // the joined line as it is, and eased into long arcs: no jagged corners where legs meet
      List<List<Translation2d>> drawings = new ArrayList<>();
      drawings.add(line);
      for (double radius : new double[] {1.0}) {
        drawings.add(blur(blur(line, radius), radius));
      }
      for (var drawing : drawings) {
        var candidate = makePath(roomy, drawing, goal, null, constraints, false);
        if (candidate == null) {
          candidate = spline(resample(drawing, Constants.AutoStart.WAYPOINT_SPACING_METERS), goal, null, constraints);
        }
        var poses = candidate.getPathPoses();
        // In order of importance: clear of every hitbox (the curve itself, not the line it was drawn
        // from), touching every point in turn, then how long it takes to drive plus smoothness.
        int bad = 0;
        for (var pose : poses) {
          var at = pose.getTranslation();
          if (!judge.isFree(pose.getX(), pose.getY()) && points.stream().noneMatch(t -> t.getDistance(at) < 0.6)) {
            bad++;
          }
        }
        boolean hits = hitsInOrder(poses, points, 0.2);
        double key = (bad > 2 ? bad : 0) * 1000 + (hits ? 0 : 100)
            + travelSeconds(poses, constraints.maxVelocityMPS()) + 0.5 * sharpness(poses) + reversePenalty(poses)
            + 6 * loopLength(poses, points) + 8 * Math.min(4, selfCrossings(poses));
        if (key < bestKey) {
          bestKey = key;
          best = candidate;
        }
      }
    }
    return best;
  }

  /**
   * Metres of path wasted near the targets: a clean pass through a point (even round a corner) spends
   * about 2 m of path within 1 m of it; overshooting and swinging back round spends more. That's a loop.
   */
  static double loopLength(List<Pose2d> poses, List<Translation2d> points) {
    double excess = 0;
    for (var point : points) {
      double within = 0;
      for (int i = 1; i < poses.size(); i++) {
        var a = poses.get(i - 1).getTranslation();
        var b = poses.get(i).getTranslation();
        if (a.getDistance(point) < 1.0 && b.getDistance(point) < 1.0) {
          within += a.getDistance(b);
        }
      }
      excess += Math.max(0, within - 2.3);
    }
    return excess;
  }

  /** Where a line crosses itself, cuts out the loop between the two crossings (repeats until it never crosses). */
  static List<Translation2d> cutLoops(List<Translation2d> line) {
    List<Translation2d> pts = new ArrayList<>(line);
    for (int guard = 0; guard < 50; guard++) {
      boolean cut = false;
      search:
      for (int i = 0; i + 1 < pts.size(); i++) {
        for (int j = i + 2; j + 1 < pts.size(); j++) {
          var x = crossing(pts.get(i), pts.get(i + 1), pts.get(j), pts.get(j + 1));
          if (x != null && !holdsTarget(pts.subList(i + 1, j + 1))) {
            List<Translation2d> out = new ArrayList<>(pts.subList(0, i + 1));
            out.add(x);
            out.addAll(pts.subList(j + 1, pts.size()));
            pts = out;
            cut = true;
            break search;
          }
        }
      }
      if (!cut) {
        break;
      }
    }
    return pts;
  }

  /** Targets the route has to pass through: a loop that holds one of them is not cut off. */
  static final ThreadLocal<List<Translation2d>> KEEP = new ThreadLocal<>();

  private static boolean holdsTarget(List<Translation2d> loop) {
    var keep = KEEP.get();
    return keep != null && loop.stream().anyMatch(p -> keep.stream().anyMatch(t -> t.getDistance(p) < 0.35));
  }

  /** How many times the path crosses itself (a loop). */
  static int selfCrossings(List<Pose2d> poses) {
    List<Translation2d> pts = new ArrayList<>();
    for (var p : poses) {
      pts.add(p.getTranslation());
    }
    int n = 0;
    for (int i = 0; i + 1 < pts.size(); i++) {
      for (int j = i + 2; j + 1 < pts.size(); j++) {
        if (crossing(pts.get(i), pts.get(i + 1), pts.get(j), pts.get(j + 1)) != null) {
          n++;
        }
      }
    }
    return n;
  }

  private static Translation2d crossing(Translation2d a, Translation2d b, Translation2d c, Translation2d d) {
    double r = (b.getX() - a.getX()) * (d.getY() - c.getY()) - (b.getY() - a.getY()) * (d.getX() - c.getX());
    if (Math.abs(r) < 1e-9) {
      return null;
    }
    double t = ((c.getX() - a.getX()) * (d.getY() - c.getY()) - (c.getY() - a.getY()) * (d.getX() - c.getX())) / r;
    double u = ((c.getX() - a.getX()) * (b.getY() - a.getY()) - (c.getY() - a.getY()) * (b.getX() - a.getX())) / r;
    return t > 1e-6 && t < 1 - 1e-6 && u > 1e-6 && u < 1 - 1e-6 ? a.interpolate(b, t) : null;
  }

  private static int blockedCount(AutoRoute grid, List<Translation2d> line) {
    int n = 0;
    for (var p : resample(line, 0.1)) {
      if (!grid.isFree(p.getX(), p.getY())) {
        n++;
      }
    }
    return n;
  }

  /** Length plus how much a leg turns (squared, so one hook costs more than a gentle arc), and the turn onward at its end. */
  private static double approachCost(List<Translation2d> leg, Translation2d out) {
    var r = resample(leg, 0.3);
    double cost = 0;
    for (int i = 1; i < r.size(); i++) {
      cost += r.get(i).getDistance(r.get(i - 1));
    }
    for (int i = 1; i + 1 < r.size(); i++) {
      double t = r.get(i + 1).minus(r.get(i)).getAngle().minus(r.get(i).minus(r.get(i - 1)).getAngle()).getRadians();
      cost += 3 * t * t;
    }
    if (out != null && out.getNorm() > 0.5 && r.size() >= 2) {
      double t = out.getAngle().minus(r.get(r.size() - 1).minus(r.get(r.size() - 2)).getAngle()).getRadians();
      cost += 1.0 * t * t;
    }
    return cost;
  }

  /** A straight line whose ends may sit in tight spots (a target on a bump or by a wall): only its middle has to be free. */
  private static boolean clearBetweenEnds(AutoRoute g, Translation2d a, Translation2d b, double margin) {
    double len = a.getDistance(b);
    if (len < 1e-6) {
      return true;
    }
    double reach = 1.6; // how far in from an end the blocked stretch around a tight target may run
    double first = -1, last = -1;
    for (double d = 0; d <= len; d += 0.1) {
      var p = a.interpolate(b, d / len);
      if (g.isFree(p.getX(), p.getY())) {
        if (first < 0) {
          first = d;
        }
        last = d;
      }
    }
    if (first < 0 || first > reach || len - last > reach) {
      return false;
    }
    // The blocked ends are only the grid's margin round a tight target: the robot itself, squared up,
    // must still clear every hitbox there (never drive a straight line into a post).
    double squaredReach = pointReach(Rotation2d.kZero);
    for (double d = 0; d <= len; d += 0.05) {
      var p = a.interpolate(b, d / len);
      if (AvoidObstacles.gap(p, squaredReach) < 0.08) {
        return false;
      }
    }
    for (double d = first; d <= last; d += 0.1) {
      var p = a.interpolate(b, d / len);
      if (!g.isFree(p.getX(), p.getY())) {
        return false;
      }
    }
    return true;
  }

  /** True if the straight line drives over a bump that neither end is on (a point on a bump may leave straight off it). */
  private static boolean overOtherBump(Translation2d a, Translation2d b) {
    int steps = (int) Math.ceil(a.getDistance(b) / 0.1);
    for (double[] k : Constants.AutoStart.bumps()) {
      boolean aOn = a.getX() >= k[0] && a.getX() <= k[2] && a.getY() >= k[1] && a.getY() <= k[3];
      boolean bOn = b.getX() >= k[0] && b.getX() <= k[2] && b.getY() >= k[1] && b.getY() <= k[3];
      if (aOn || bOn) {
        continue;
      }
      for (int i = 0; i <= steps; i++) {
        var p = a.interpolate(b, steps == 0 ? 0 : (double) i / steps);
        if (p.getX() >= k[0] && p.getX() <= k[2] && p.getY() >= k[1] && p.getY() <= k[3]) {
          return true;
        }
      }
    }
    return false;
  }

  /** The turn (radians) at the end of a leg, going on in the direction {@code out}. */
  private static double turnAt(List<Translation2d> leg, Translation2d out) {
    var in = leg.get(leg.size() - 1).minus(leg.get(leg.size() - 2));
    return Math.abs(in.getAngle().minus(out.getAngle()).getRadians());
  }

  private static double length2(List<Translation2d> line) {
    double sum = 0;
    for (int i = 1; i < line.size(); i++) {
      sum += line.get(i).getDistance(line.get(i - 1));
    }
    return sum;
  }

  /** Does the path come within {@code reach} of each point, one after the other (never needing to go back for one)? */
  static boolean hitsInOrder(List<Pose2d> poses, List<Translation2d> points, double reach) {
    int at = 0;
    for (var point : points) {
      int hit = -1;
      for (int i = at; i < poses.size(); i++) {
        if (poses.get(i).getTranslation().getDistance(point) <= reach) {
          hit = i;
          break;
        }
      }
      if (hit < 0) {
        return false;
      }
      at = hit;
    }
    return true;
  }

  /** Rough drive time: each stretch at the speed its bend allows (as the path's speed zones do). */
  private static double travelSeconds(List<Pose2d> poses, double top) {
    double seconds = 0;
    for (int i = 1; i < poses.size(); i++) {
      Translation2d b = poses.get(i).getTranslation();
      double ds = b.getDistance(poses.get(i - 1).getTranslation());
      double speed = top;
      if (i + 1 < poses.size()) {
        double r = radius(poses.get(i - 1).getTranslation(), b, poses.get(i + 1).getTranslation());
        speed = Math.min(top, Math.max(Constants.AutoStart.MIN_TURN_SPEED_MPS,
            Math.min(Math.sqrt(Constants.AutoStart.TURN_ACCEL * r), Constants.AutoStart.MAX_TURN_RATE_RAD_PER_S * r)));
      }
      seconds += ds / speed;
    }
    return seconds;
  }

  /** Joins two legs at their shared point, replacing the sharp corner with a curve through it. */
  private static List<Translation2d> joinLegs(List<Translation2d> a, List<Translation2d> b, double setback) {
    if (setback <= 0 || a.size() < 2 || b.size() < 2) {
      List<Translation2d> out = new ArrayList<>(a);
      out.addAll(b.subList(1, b.size()));
      return out;
    }
    Translation2d corner = a.get(a.size() - 1);
    int ia = a.size() - 1;
    double walked = 0;
    while (ia > 0 && walked < setback) {
      walked += a.get(ia).getDistance(a.get(ia - 1));
      ia--;
    }
    int ib = 0;
    walked = 0;
    while (ib < b.size() - 1 && walked < setback) {
      walked += b.get(ib).getDistance(b.get(ib + 1));
      ib++;
    }
    Translation2d start = a.get(ia), end = b.get(ib);
    Translation2d control = corner.times(2).minus(start.plus(end).times(0.5)); // the apex is the corner
    List<Translation2d> out = new ArrayList<>(a.subList(0, ia));
    for (int k = 0; k <= 8; k++) {
      double t = k / 8.0;
      out.add(start.times((1 - t) * (1 - t)).plus(control.times(2 * t * (1 - t))).plus(end.times(t * t)));
    }
    out.addAll(b.subList(ib + 1, b.size()));
    return out;
  }

  /**
   * The route search leans toward open ground, so it can take a bump that is a good deal farther
   * round than another one. After the first route, each bump it crosses is tried blocked and a
   * route that is clearly shorter wins.
   */
  private static PathPlannerPath bestRoute(AutoRoute grid, Translation2d robot, Translation2d target,
      Translation2d lead, Function<AutoRoute, PathPlannerPath> planner) {
    double distance = robot.getDistance(target);
    if (!Double.isFinite(distance) || distance < 1e-6 || AvoidObstacles.gap(target) < 0) {
      return null;
    }
    PathPlannerPath best = planner.apply(grid);
    if (best == null) {
      return null;
    }
    double bestScore = score(best, robot);
    List<Pair<Translation2d, Translation2d>> blocked = new ArrayList<>();
    for (int round = 0; round < Constants.AutoStart.bumps().length; round++) {
      PathPlannerPath roundBest = null;
      double roundScore = bestScore - Constants.AutoStart.BUMP_SWITCH_MARGIN_METERS;
      List<Pair<Translation2d, Translation2d>> roundBlocked = null;
      for (double[] bump : Constants.AutoStart.bumps()) {
        if (!crosses(best, bump) || onBump(bump, robot)
            || onBump(bump, target) || onBump(bump, lead)) {
          continue; // the robot or the start is on it: it can't be routed round
        }
        var box = new Pair<>(new Translation2d(bump[0] + 0.1, bump[1] + 0.1),
            new Translation2d(bump[2] - 0.1, bump[3] - 0.1));
        if (blocked.contains(box)) {
          continue;
        }
        List<Pair<Translation2d, Translation2d>> with = new ArrayList<>(blocked);
        with.add(box);
        PathPlannerPath alt = planner.apply(grid.withKeepOut(with));
        double altScore = alt == null ? Double.POSITIVE_INFINITY : score(alt, robot);
        if (altScore < roundScore) {
          roundBest = alt;
          roundScore = altScore;
          roundBlocked = with;
        }
      }
      if (roundBest == null) {
        break;
      }
      best = roundBest;
      bestScore = roundScore;
      blocked = roundBlocked;
    }
    return best;
  }

  /**
   * How good a route is, for choosing between bumps: its length, plus a turn that is taken at
   * speed (a route that stops on the start slows for its last turn) or the stop itself, plus
   * a penalty for each bump on the far side of the field from the robot (a robot below the
   * middle uses the lower bump unless the upper one is a good deal shorter).
   */
  private static double score(PathPlannerPath path, Translation2d robot) {
    List<Translation2d> pts = new ArrayList<>();
    for (Pose2d pose : path.getPathPoses()) {
      pts.add(pose.getTranslation());
    }
    boolean stops = path.getGoalEndState().velocityMPS() < 0.5;
    double total = cost(pts) + (stops ? Constants.AutoStart.STOP_PENALTY_METERS : sharpPenalty(pts))
        + reversePenalty(path.getPathPoses());
    for (double[] bump : Constants.AutoStart.bumps()) {
      double bumpY = (bump[1] + bump[3]) / 2;
      boolean farSide = (bumpY - Constants.AutoStart.FIELD_MIDDLE_Y) * (robot.getY() - Constants.AutoStart.FIELD_MIDDLE_Y) < 0;
      if (farSide && crosses(path, bump)) {
        total += Constants.AutoStart.FAR_SIDE_BUMP_PENALTY_METERS;
      }
    }
    return total;
  }

  private static boolean onBump(double[] bump, Translation2d p) {
    return p.getX() >= bump[0] && p.getX() <= bump[2] && p.getY() >= bump[1] && p.getY() <= bump[3];
  }

  private static boolean crosses(PathPlannerPath path, double[] bump) {
    var poses = path.getPathPoses();
    for (int i = 0; i + 1 < poses.size(); i++) {
      for (double t = 0; t <= 1; t += 0.1) {
        if (onBump(bump, poses.get(i).getTranslation().interpolate(poses.get(i + 1).getTranslation(), t))) {
          return true;
        }
      }
    }
    return false;
  }

  /** The drive to the start is done once the robot is this close to it. */
  public static final double JOIN_RADIUS_METERS = 0.6;

  private static PathPlannerPath routeVia(AutoRoute grid, Pose2d robot, Pose2d start,
      Translation2d lead, Rotation2d travel, PathConstraints constraints) {
    Translation2d rel = robot.getTranslation().minus(start.getTranslation());
    double along = rel.getX() * travel.getCos() + rel.getY() * travel.getSin();
    double lateral = -rel.getX() * travel.getSin() + rel.getY() * travel.getCos();
    Translation2d from = robot.getTranslation();
    if (along < -0.3 && along > -4.0 && Math.abs(lateral) < 0.25 * -along + 0.2
        && grid.isClear(from, start.getTranslation())) {
      // already behind the start, in line with it: just drive straight in
      var moving = makePath(grid, List.of(from, start.getTranslation()), start, travel, constraints);
      return moving != null ? moving : stoppingPath(grid, from, start, constraints);
    }
    if (along >= -0.3 && rel.getNorm() < Constants.AutoStart.SHORT_DRIVE_METERS
        && grid.isClear(from, start.getTranslation())) {
      // a short, clear drive to a start the robot is ahead of or beside: go straight to it and
      // stop there, rather than swinging round to come back at it at speed
      return stoppingPath(grid, from, start, constraints);
    }
    var direct = stoppingPath(grid, from, start, constraints);
    if (!grid.isFree(lead.getX(), lead.getY())
        || !grid.isTraversable(List.of(new Pose2d(lead, travel), start))) {
      return direct;
    }
    // In open space a robot ahead of the start can swing wide. In a narrow lane,
    // approach from the far end without crossing the first section of the auto.
    boolean openStart = grid.roomAround(start.getTranslation()) >= Constants.AutoStart.OPEN_START_CELLS;
    boolean aheadOfStart = along >= -0.3
        && ((along < 3.0 && Math.abs(lateral) < 1.0) || openStart);
    var route = aheadOfStart ? loopBack(grid, from, lead, travel) : null;
    boolean loop = route != null;
    var open = loop ? grid : grid.withKeepOut(List.of(keepOutAhead(start, travel)));
    if (!loop) {
      route = open.smoothRoute(from, lead, List.of());
    }
    if (route == null) {
      return direct;
    }
    List<Translation2d> line = resample(route, 0.3);
    double lastLeg = lead.getDistance(start.getTranslation());
    for (double d = 0.3; d < lastLeg - 0.15; d += 0.3) {
      line.add(lead.plus(new Translation2d(d, travel)));
    }
    line.add(start.getTranslation());
    double straight = loop ? Constants.AutoStart.LEAD_IN_METERS : Constants.AutoStart.STRAIGHT_IN_METERS;
    int tail = (int) Math.ceil(straight / 0.3) + 1;
    line = open.relax(line, tail, Constants.AutoStart.ARC_ROOM_CELLS, Constants.AutoStart.RELAX_ROUNDS);
    var moving = makePath(grid, line, start, travel, constraints);
    // Prefer carrying speed through the start unless the detour or bend outweighs a stop.
    return moving != null && (direct == null || score(moving, from) <= score(direct, from))
        ? moving : direct;
  }

  private static PathPlannerPath stoppingPath(AutoRoute grid, Translation2d from, Pose2d goal,
      PathConstraints constraints) {
    if (grid.isClear(from, goal.getTranslation()) && !grid.overBump(from, goal.getTranslation())) {
      var direct = makePath(grid, List.of(from, goal.getTranslation()), goal, null, constraints);
      if (direct != null) {
        return direct;
      }
    }
    var cells = grid.cellRoute(from, goal.getTranslation());
    if (cells == null) {
      return null;
    }
    var plain = grid.smooth(cells);
    var centered = centerInTightSpots(plain); // half way between hitbox and wall in a tower or trench
    var route = centered != plain && allFree(grid, centered) ? centered : plain;
    // Several ways to draw the same detour: the relaxed route and corner-rounded legs of a few
    // sizes. Keep the one with the least turning, wobble and tight bends.
    PathPlannerPath best = null;
    double bestScore = Double.MAX_VALUE;
    List<List<Translation2d>> lines = new ArrayList<>();
    lines.add(grid.relax(resample(route, 0.3), 2, Constants.AutoStart.ARC_ROOM_CELLS,
        Constants.AutoStart.RELAX_ROUNDS));
    lines.add(route);
    var tight = pullTight(grid, route);
    for (double setback : new double[] {3.0, 2.2, 1.6, 1.2, 0.9, 0.7, 0.45, 0.25}) {
      lines.add(roundCorners(tight, setback, true));
      lines.add(roundCorners(tight, setback, false));
    }
    // Corner cutting leaves no straight legs at all: one flowing curve.
    var flowing = tight;
    for (int pass = 0; pass < 4; pass++) {
      flowing = chaikin(flowing);
      lines.add(flowing);
    }
    // Arrive from any side: also try leaving the route early for a straight run at the point,
    // so the last leg isn't forced to swing out to open ground and come back in from one side.
    for (int k = route.size() - 2; k >= 1; k--) {
      var from2 = route.get(k);
      if (from2.getDistance(goal.getTranslation()) > 0.2 && grid.isClear(from2, goal.getTranslation())) {
        List<Translation2d> cut = new ArrayList<>(route.subList(0, k + 1));
        cut.add(goal.getTranslation());
        var turn = route.get(k).minus(route.get(k - 1)).getAngle()
            .minus(goal.getTranslation().minus(route.get(k)).getAngle());
        if (Math.abs(turn.getRadians()) < Math.toRadians(40)) { // only gentle bends: no stall at the corner
          lines.add(cut);
        }
      }
    }
    // Arrive from any angle, not just the few the grid's own route happens to end on: for lead
    // points all round the target (every 30 degrees), route to the lead and run
    // straight in. The scoring picks whichever way in makes the smoothest whole route.
    var target = goal.getTranslation();
    List<List<Translation2d>> ways = new ArrayList<>(); // every way in, judged cheaply below
    for (double dist : new double[] {1.2, 2.4}) {
      for (int deg = 0; deg < 360; deg += 15) {
        var lead = target.plus(new Translation2d(dist, Rotation2d.fromDegrees(deg)));
        if (!grid.isFree(lead.getX(), lead.getY()) || !grid.isClear(lead, target) || grid.overBump(lead, target)) {
          continue;
        }
        // leave the route at the first point with a clear run to the lead (a cheap look, no new search)
        for (int k = 0; k < route.size() - 1; k++) {
          if (route.get(k).getDistance(lead) < 0.3 || !grid.isClear(route.get(k), lead) || grid.overBump(route.get(k), lead)) {
            continue;
          }
          List<Translation2d> in = new ArrayList<>(route.subList(0, k + 1));
          in.add(lead);
          in.add(target);
          double turn = Math.abs(lead.minus(route.get(k)).getAngle().minus(target.minus(lead).getAngle()).getRadians());
          if (turn < Math.toRadians(70)) { // a hairpin into the lead is not a way in
            var eased = in;
            for (int pass = 0; pass < 2; pass++) {
              eased = chaikin(eased);
            }
            if (allFree(grid, eased)) {
              ways.add(eased);
            }
            ways.add(in);
          }
          break;
        }
      }
    }
    lines.addAll(cheapest(ways, 3));
    // Leave at any angle too: head off from the start in each direction (every 15 degrees, two
    // distances) and rejoin the route at the last point with a clear run back to it.
    List<List<Translation2d>> ways2 = new ArrayList<>();
    for (double dist : new double[] {1.2, 2.4}) {
      for (int deg = 0; deg < 360; deg += 15) {
        var out = from.plus(new Translation2d(dist, Rotation2d.fromDegrees(deg)));
        if (!grid.isFree(out.getX(), out.getY()) || !grid.isClear(from, out) || grid.overBump(from, out)) {
          continue;
        }
        for (int k = route.size() - 1; k >= 1; k--) {
          if (route.get(k).getDistance(out) < 0.3 || !grid.isClear(out, route.get(k)) || grid.overBump(out, route.get(k))) {
            continue;
          }
          double turn = Math.abs(out.minus(from).getAngle().minus(route.get(k).minus(out).getAngle()).getRadians());
          if (turn < Math.toRadians(70)) { // a hairpin back is not a way out
            List<Translation2d> leave = new ArrayList<>();
            leave.add(from);
            leave.add(out);
            leave.addAll(route.subList(k, route.size()));
            var eased = leave;
            for (int pass = 0; pass < 2; pass++) {
              eased = chaikin(eased);
            }
            if (allFree(grid, eased)) {
              ways2.add(eased);
            }
            ways2.add(leave);
          }
          break;
        }
      }
    }
    lines.addAll(cheapest(ways2, 3));
    // The whole line eased into long arcs, from a little to a lot: sharp turns made slow and gradual.
    for (double radius : new double[] {0.6, 1.0, 1.6, 2.4, 3.4}) {
      var curved = blur(route, radius);
      curved = blur(curved, radius);
      if (allFree(grid, curved)) {
        lines.add(curved);
      }
    }
    // Long straight runs with a few smooth bends, not a string of small corrections.
    for (double tol : new double[] {0.2, 0.35, 0.55, 0.8}) {
      var straight = simplify(route, tol);
      if (straight.size() < route.size()) {
        var rounded = straight;
        for (int pass = 0; pass < 4; pass++) {
          if (pass > 0) {
            rounded = chaikin(rounded);
          }
          if (allFree(grid, rounded)) { // a straightened line must still keep to open ground
            lines.add(rounded);
          }
        }
      }
    }
    boolean cellsOverBump = false; // a drawing of the route may not climb a bump the cell route went round
    for (int i = 1; i < cells.size(); i++) {
      cellsOverBump |= grid.overBump(cells.get(i - 1), cells.get(i));
    }
    List<Translation2d> bestLine = null;
    for (var line : lines) {
      var candidate = makePath(grid, line, goal, null, constraints, false); // judged dense: quick
      if (candidate != null) {
        var poses = candidate.getPathPoses();
        boolean onBump = false;
        for (int i = 1; i < poses.size() && !onBump; i++) {
          onBump = grid.overBump(poses.get(i - 1).getTranslation(), poses.get(i).getTranslation());
        }
        if (onBump && !cellsOverBump) {
          continue;
        }
        double score = roughness(poses) + 0.35 * length(poses) + CURVE_WEIGHT * sharpness(poses) + reversePenalty(poses);
        if (score < bestScore) {
          bestScore = score;
          best = candidate;
          bestLine = line;
        }
      }
    }
    if (best != null) {
      var few = makePath(grid, bestLine, goal, null, constraints, true); // the winner, with few anchors if as smooth
      if (few != null) {
        best = few;
      }
    }
    var path = best;
    if (path == null) {
      // Keep the cell centres exactly if rounding/resampling would cut into a tight corner.
      path = spline(cells, goal, null, constraints);
      if (!grid.isTraversable(path.getPathPoses())) {
        return null;
      }
    }
    return path;
  }

  private static List<double[][]> corrections; // {target, line points...} drawn by hand on the pather page

  private static synchronized List<double[][]> corrections() {
    if (corrections == null) {
      corrections = new ArrayList<>();
      try {
        var json = new com.fasterxml.jackson.databind.ObjectMapper().readTree(
            new java.io.File(edu.wpi.first.wpilibj.Filesystem.getDeployDirectory(), "pather-corrections.json"));
        for (var row : json) {
          if (!row.get("game").asText().equals(FieldGame.rebuilt() ? "Rebuilt" : "")) {
            continue;
          }
          var line = row.get("line");
          double[][] pts = new double[line.size() + 1][];
          pts[0] = new double[] {row.get("target").get(0).asDouble(), row.get("target").get(1).asDouble()};
          for (int i = 0; i < line.size(); i++) {
            pts[i + 1] = new double[] {line.get(i).get(0).asDouble(), line.get(i).get(1).asDouble()};
          }
          corrections.add(pts);
        }
      } catch (java.io.IOException | RuntimeException e) {
        // no corrections saved: the planner works as usual
      }
    }
    return corrections;
  }

  private static List<double[][]> variants;

  /**
   * Each hand-drawn line also serves the same trip the other way round, and the same trip on the
   * other side of the field (the field is the same turned half a circle), so one correction fixes up to four paths.
   */
  private static synchronized List<double[][]> correctionVariants() {
    if (variants == null) {
      variants = new ArrayList<>();
      for (var c : corrections()) {
        for (int turned = 0; turned < 2; turned++) {
          for (int reversed = 0; reversed < 2; reversed++) {
            int n = c.length - 1; // line points c[1..n], ending at the target c[0]
            double[][] out = new double[c.length][];
            for (int i = 0; i < n; i++) {
              var src = c[1 + (reversed == 1 ? n - 1 - i : i)];
              out[1 + i] = turned == 1
                  ? new double[] {Constants.AutoStart.FIELD_MAX_X - src[0], FIELD_HEIGHT - src[1]}
                  : src.clone();
            }
            out[0] = out[n].clone(); // the target is where the line ends
            variants.add(out);
          }
        }
      }
    }
    return variants;
  }

  private static final double FIELD_HEIGHT = 8.052;

  /**
   * A route drawn by hand on the pather page for a trip like this one (same target, a start close
   * to where that one began): drive that line instead of the planner's. Null if none fits.
   */
  private static boolean clearOfHitboxes(PathPlannerPath path, Translation2d start, Translation2d end) {
    double reach = AvoidObstacles.bumperReach(Rotation2d.kZero);
    for (var pose : path.getPathPoses()) {
      var p = pose.getTranslation();
      // the robot may stand in the padding at either end, and the last stretch is a point's own business
      if (p.getDistance(start) > 0.8 && p.getDistance(end) > 0.8 && AvoidObstacles.gap(p, reach) < -0.03) {
        return false;
      }
    }
    return true;
  }

  static PathPlannerPath learnedRoute(AutoRoute grid, Pose2d robot, Translation2d target,
      PathConstraints constraints) {
    for (var c : correctionVariants()) {
      var end = new Translation2d(c[0][0], c[0][1]);
      var begin = new Translation2d(c[1][0], c[1][1]);
      if (end.getDistance(target) > 0.6 || begin.getDistance(robot.getTranslation()) > 1.0) {
        continue;
      }
      List<Translation2d> line = new ArrayList<>();
      line.add(robot.getTranslation());
      for (int i = 2; i < c.length - 1; i++) {
        var p = new Translation2d(c[i][0], c[i][1]);
        if (p.getDistance(robot.getTranslation()) > 0.5 && p.getDistance(target) > 0.5) {
          // a dot dragged into a wall or post is nudged to the nearest spot the robot fits
          var fit = nearestReachable(p, Rotation2d.kZero);
          line.add(fit == null ? p : fit);
        }
      }
      line.add(target);
      // Your line, lightly rounded, if it keeps clear of every hitbox; otherwise the planner's route.
      var drawn = line;
      line = simplify(line, 0.12); // the straight runs you drew, without the dots in between
      var smooth = line;
      for (int pass = 0; pass < 3; pass++) {
        smooth = chaikin(smooth);
      }
      PathPlannerPath path = null;
      // Your line, rounded, if the squared-up robot clears every hitbox along it (checked on the
      // exact obstacle shapes, not the planner's grid cells); else the line as drawn; else the planner.
      // Smoothest first: your straight runs with the hand wobble taken out, then rounded into long curves.
      List<List<Translation2d>> drawings = new ArrayList<>();
      for (double tol : new double[] {0.6, 0.4, 0.25}) {
        var calm = simplify(drawn, tol);
        for (int pass = 0; pass < 5; pass++) {
          calm = chaikin(calm);
        }
        drawings.add(calm);
      }
      drawings.addAll(List.of(smooth, line, drawn));
      for (var drawing : drawings) {
        var candidate = spline(sparse(drawing),
            new Pose2d(target, arrivalHeading(target, robot.getRotation())), null, constraints);
        if (clearOfHitboxes(candidate, robot.getTranslation(), target)
            || grid.forBumpers(pointReach(Rotation2d.kZero)).isTraversable(candidate.getPathPoses())) {
          path = candidate;
          break;
        }
      }
      if (path != null) {
        return path;
      }
    }
    return null;
  }

  private static final double CURVE_WEIGHT = 2.0;

  /** The few best of many drawings by a quick look (length plus turning), so only those get the full, slower build. */
  private static List<List<Translation2d>> cheapest(List<List<Translation2d>> lines, int keep) {
    List<List<Translation2d>> sorted = new ArrayList<>(lines);
    java.util.Map<List<Translation2d>, Double> cost = new java.util.IdentityHashMap<>();
    for (var line : sorted) {
      var r = resample(line, 0.3);
      double c = 0;
      for (int i = 1; i < r.size(); i++) {
        c += r.get(i).getDistance(r.get(i - 1));
      }
      for (int i = 1; i + 1 < r.size(); i++) {
        double t = r.get(i + 1).minus(r.get(i)).getAngle().minus(r.get(i).minus(r.get(i - 1)).getAngle()).getRadians();
        c += 3 * t * t;
      }
      cost.put(line, c);
    }
    sorted.sort(java.util.Comparator.comparingDouble(cost::get));
    return sorted.subList(0, Math.min(keep, sorted.size()));
  }

  /** Sum of squared turns per 0.35 m step: a sharp corner costs far more than the same turn spread out. */
  static double sharpness(List<Pose2d> raw) {
    List<Translation2d> p = new ArrayList<>();
    p.add(raw.get(0).getTranslation());
    for (var q : raw) {
      if (q.getTranslation().getDistance(p.get(p.size() - 1)) >= 0.35) {
        p.add(q.getTranslation());
      }
    }
    p.add(raw.get(raw.size() - 1).getTranslation());
    double sum = 0;
    for (int i = 1; i < p.size() - 1; i++) {
      double dt = edu.wpi.first.math.MathUtil.angleModulus(p.get(i + 1).minus(p.get(i)).getAngle().getRadians()
          - p.get(i).minus(p.get(i - 1)).getAngle().getRadians());
      sum += dt * dt;
    }
    return sum;
  }

  private static double smoothness(PathPlannerPath path) {
    var poses = path.getPathPoses();
    return roughness(poses) + CURVE_WEIGHT * sharpness(poses);
  }

  /**
   * Curves the whole line: every point moves toward the average of the stretch of line {@code radius}
   * metres either side of it, so a corner becomes a long, slow arc instead of a sharp turn. The
   * ends stay put and the average narrows toward them.
   */
  static List<Translation2d> blur(List<Translation2d> line, double radius) {
    var dense = resample(line, 0.15);
    int n = dense.size();
    int reach = (int) Math.round(radius / 0.15);
    List<Translation2d> out = new ArrayList<>();
    for (int i = 0; i < n; i++) {
      int w = Math.min(reach, Math.min(i, n - 1 - i)); // narrower near the ends
      double x = 0, y = 0;
      for (int k = i - w; k <= i + w; k++) {
        x += dense.get(k).getX();
        y += dense.get(k).getY();
      }
      out.add(new Translation2d(x / (2 * w + 1), y / (2 * w + 1)));
    }
    return out;
  }

  private static boolean allFree(AutoRoute grid, List<Translation2d> line) {
    for (int i = 1; i < line.size(); i++) {
      var a = line.get(i - 1);
      var b = line.get(i);
      double len = a.getDistance(b);
      for (double d = 0; d <= len + 1e-9; d += 0.1) {
        var p = a.interpolate(b, len == 0 ? 0 : Math.min(d, len) / len);
        if (!grid.isFree(p.getX(), p.getY())) {
          return false;
        }
      }
    }
    return true;
  }

  /** Room around a point in a tight spot: to the nearest hitbox or wall and, in a trench lane, to the bump beside it. */
  private static double roomAt(Translation2d p, double reach) {
    double room = AvoidObstacles.gap(p, reach);
    for (double[] b : Constants.AutoStart.bumps()) {
      if (p.getX() > b[0] - Constants.AutoStart.TRENCH_ZONE_MARGIN_METERS && p.getX() < b[2] + Constants.AutoStart.TRENCH_ZONE_MARGIN_METERS
          && (p.getY() < Constants.AutoStart.TRENCH_LANE_MAX_Y + 0.5 || p.getY() > Constants.AutoStart.TRENCH_LANE_MIN_Y_HIGH - 0.5)) {
        double dx = Math.max(Math.max(b[0] - p.getX(), p.getX() - b[2]), 0);
        double dy = Math.max(Math.max(b[1] - p.getY(), p.getY() - b[3]), 0);
        room = Math.min(room, Math.hypot(dx, dy) - reach);
      }
    }
    return room;
  }

  /**
   * Moves a route through a tower or trench to the middle of the gap, half way between the
   * hitbox and the wall on either side, so the real robot has the most room for error. The move
   * eases out over a metre either side so the line doesn't kink.
   */
  static List<Translation2d> centerInTightSpots(List<Translation2d> route) {
    var dense = resample(route, 0.25);
    int n = dense.size();
    double reach = AvoidObstacles.bumperReach(Rotation2d.kZero);
    double[] shift = new double[n];
    boolean[] tight = new boolean[n];
    boolean any = false;
    Translation2d[] normal = new Translation2d[n];
    for (int i = 0; i < n; i++) {
      var ahead = dense.get(Math.min(i + 1, n - 1)).minus(dense.get(Math.max(i - 1, 0)));
      normal[i] = ahead.getNorm() < 1e-6 ? new Translation2d() : new Translation2d(-ahead.getY(), ahead.getX()).div(ahead.getNorm());
      var here = dense.get(i);
      // a little before and after the yellow zone too: line up with the gap on the way in, not at the posts
      if (i == 0 || i == n - 1 || !(tightSpot(here) || tightSpot(here.plus(new Translation2d(0.9, 0)))
          || tightSpot(here.minus(new Translation2d(0.9, 0))))) {
        continue;
      }
      tight[i] = true;
      any = true;
      double bestRoom = roomAt(dense.get(i), reach);
      double bestMove = 0;
      for (double t = -0.7; t <= 0.7; t += 0.02) {
        double room = roomAt(dense.get(i).plus(normal[i].times(t)), reach);
        // more room wins; a tie goes to the smaller move
        if (room > bestRoom + 1e-3 || room > bestRoom - 1e-3 && Math.abs(t) < Math.abs(bestMove)) {
          bestRoom = room;
          bestMove = t;
        }
      }
      shift[i] = bestMove;
    }
    if (!any) {
      return route;
    }
    // the middle of a gap can jump between neighbours: average the shifts along the tight stretch
    double[] smooth = shift.clone();
    for (int pass = 0; pass < 6; pass++) {
      double[] next = smooth.clone();
      for (int i = 1; i < n - 1; i++) {
        if (tight[i]) {
          next[i] = (smooth[i - 1] + smooth[i] + smooth[i + 1]) / 3;
        }
      }
      smooth = next;
    }
    List<Translation2d> out = new ArrayList<>();
    for (int i = 0; i < n; i++) {
      double m = smooth[i];
      if (!tight[i]) { // ease out over a metre from the nearest tight point
        double near = 99;
        for (int j = 0; j < n; j++) {
          if (tight[j]) {
            near = Math.min(near, dense.get(i).getDistance(dense.get(j)));
            if (near < 1.0) {
              m = smooth[j] * (1 - near / 1.0);
            }
          }
        }
        if (near >= 1.0) {
          m = 0;
        }
      }
      out.add(i == 0 || i == n - 1 ? dense.get(i) : dense.get(i).plus(normal[i].times(m))); // the ends stay put
    }
    return out;
  }

  /** Douglas-Peucker: drops points that sit within {@code tol} of the straight line between their neighbours. */
  static List<Translation2d> simplify(List<Translation2d> pts, double tol) {
    if (pts.size() < 3) {
      return pts;
    }
    var a = pts.get(0);
    var b = pts.get(pts.size() - 1);
    double far = -1;
    int at = 0;
    for (int i = 1; i < pts.size() - 1; i++) {
      double d = distanceToSegment(pts.get(i), a, b);
      if (d > far) {
        far = d;
        at = i;
      }
    }
    if (far <= tol) {
      return List.of(a, b);
    }
    var left = simplify(pts.subList(0, at + 1), tol);
    var right = simplify(pts.subList(at, pts.size()), tol);
    List<Translation2d> out = new ArrayList<>(left);
    out.addAll(right.subList(1, right.size()));
    return out;
  }

  private static double distanceToSegment(Translation2d p, Translation2d a, Translation2d b) {
    double l2 = a.getDistance(b) * a.getDistance(b);
    if (l2 == 0) {
      return p.getDistance(a);
    }
    double t = Math.max(0, Math.min(1, ((p.getX() - a.getX()) * (b.getX() - a.getX())
        + (p.getY() - a.getY()) * (b.getY() - a.getY())) / l2));
    return p.getDistance(a.interpolate(b, t));
  }

  /** One pass of corner cutting; the ends stay put. */
  static List<Translation2d> chaikin(List<Translation2d> poly) {
    if (poly.size() < 3) {
      return poly;
    }
    List<Translation2d> out = new ArrayList<>();
    out.add(poly.get(0));
    for (int i = 0; i < poly.size() - 1; i++) {
      var a = poly.get(i);
      var b = poly.get(i + 1);
      if (i > 0) out.add(a.interpolate(b, 0.25));
      if (i < poly.size() - 2) out.add(a.interpolate(b, 0.75));
    }
    out.add(poly.get(poly.size() - 1));
    return out;
  }

  private static double length(List<Pose2d> poses) {
    double sum = 0;
    for (int i = 1; i < poses.size(); i++) {
      sum += poses.get(i).getTranslation().getDistance(poses.get(i - 1).getTranslation());
    }
    return sum;
  }

  /**
   * How much a path turns, wobbles (swings one way then the other) and bends tighter than the
   * robot should corner, judged every 0.35 m so spline noise doesn't count. Lower is smoother.
   */
  static double roughness(List<Pose2d> raw) {
    List<Translation2d> p = new ArrayList<>();
    p.add(raw.get(0).getTranslation());
    for (var q : raw) {
      if (q.getTranslation().getDistance(p.get(p.size() - 1)) >= 0.35) {
        p.add(q.getTranslation());
      }
    }
    p.add(raw.get(raw.size() - 1).getTranslation());
    double turn = 0, wobble = 0, tight = 0, lastSign = 0;
    for (int i = 1; i < p.size() - 1; i++) {
      double h1 = p.get(i).minus(p.get(i - 1)).getAngle().getRadians();
      double h2 = p.get(i + 1).minus(p.get(i)).getAngle().getRadians();
      double dt = edu.wpi.first.math.MathUtil.angleModulus(h2 - h1);
      turn += Math.abs(dt);
      double span = (p.get(i - 1).getDistance(p.get(i)) + p.get(i).getDistance(p.get(i + 1))) / 2;
      tight += Math.max(0, Math.abs(dt) / Math.max(span, 1e-6) - 2.0);
      if (Math.abs(dt) > 0.05) {
        double sign = Math.signum(dt);
        if (lastSign != 0 && sign != lastSign) {
          wobble++;
        }
        lastSign = sign;
      }
    }
    return turn + 0.6 * wobble + 0.5 * tight;
  }

  /** Drops every point a straight, clear line can skip, leaving the fewest legs. */
  static List<Translation2d> pullTight(AutoRoute grid, List<Translation2d> route) {
    return pullTight(grid, route, false);
  }

  /** {@code tightEnds}: the first and last point may sit in a tight spot, so a line only has to be clear between them. */
  static List<Translation2d> pullTight(AutoRoute grid, List<Translation2d> route, boolean tightEnds) {
    List<Translation2d> out = new ArrayList<>();
    int i = 0;
    out.add(route.get(0));
    while (i < route.size() - 1) {
      int j = route.size() - 1;
      while (j > i + 1 && !grid.isClear(route.get(i), route.get(j))
          && !(tightEnds && clearBetweenEnds(grid, route.get(i), route.get(j), 0))) {
        j--;
      }
      out.add(route.get(j));
      i = j;
    }
    return out;
  }

  /**
   * Replaces each corner of a polyline with a smooth curve that starts and ends {@code setback}
   * metres along the neighbouring legs (less on a short leg, so the curves never overlap). The
   * ends stay exactly where they were.
   */
  static List<Translation2d> roundCorners(List<Translation2d> poly, double setback, boolean throughCorner) {
    if (poly.size() < 3) {
      return poly;
    }
    List<Translation2d> out = new ArrayList<>();
    out.add(poly.get(0));
    for (int i = 1; i < poly.size() - 1; i++) {
      Translation2d prev = poly.get(i - 1), corner = poly.get(i), next = poly.get(i + 1);
      double inLen = prev.getDistance(corner), outLen = corner.getDistance(next);
      double bend = Math.abs(corner.minus(prev).getAngle().minus(next.minus(corner).getAngle()).getRadians());
      if (bend < Math.toRadians(3)) {
        out.add(corner);
        continue;
      }
      // a shared leg is split between its two corners
      double d = Math.min(setback, Math.min(inLen, outLen) * 0.5);
      Translation2d start = corner.interpolate(prev, d / inLen);
      Translation2d end = corner.interpolate(next, d / outLen);
      // The pulled-tight route touches the padding at its corners, so cutting inside it can't
      // be clear. Aim the curve's middle at the corner instead: it swings wide of the corner
      // and touches it only at the apex.
      Translation2d control = throughCorner ? corner.times(2).minus(start.plus(end).times(0.5)) : corner;
      for (int k = 0; k <= 8; k++) {
        double t = k / 8.0;
        out.add(start.times((1 - t) * (1 - t)).plus(control.times(2 * t * (1 - t))).plus(end.times(t * t)));
      }
    }
    out.add(poly.get(poly.size() - 1));
    return out;
  }

  /** Spline interpolation can cut back into a padded corner. Check the path the robot follows. */
  static boolean fewAnchors = true; // off only to compare against the dense version

  static PathPlannerPath makePath(AutoRoute grid, List<Translation2d> line, Pose2d goal,
      Rotation2d travel, PathConstraints constraints) {
    return makePath(grid, line, goal, travel, constraints, fewAnchors);
  }

  /** {@code few}: build it from a few anchors (clean sweeps); a joined multi-point route needs its bends timed point by point. */
  static PathPlannerPath makePath(AutoRoute grid, List<Translation2d> line, Pose2d goal,
      Rotation2d travel, PathConstraints constraints, boolean fewAnchors) {
    line = cutLoops(line); // where the line crosses itself, drop the loop between the two crossings
    // Through a trench or by the tower, sit half way between the hitbox and the wall (whatever curve was drawn).
    var middle = centerInTightSpots(line);
    if (middle != line && blockedCount(grid, middle) <= blockedCount(grid, line)) {
      line = middle;
    }
    PathPlannerPath dense = null;
    for (double spacing : new double[] {Constants.AutoStart.WAYPOINT_SPACING_METERS, 0.2}) {
      var path = spline(resample(line, spacing), goal, travel, constraints);
      if (grid.isTraversable(path.getPathPoses())) {
        dense = path;
        break;
      }
    }
    var few = sparse(line);
    if (fewAnchors && few.size() >= 3 && (dense == null
        || few.size() < resample(line, Constants.AutoStart.WAYPOINT_SPACING_METERS).size())) {
      var path = spline(few, goal, travel, constraints);
      // The few-anchor curve only wins if it is as smooth as the dense one (or the dense one failed).
      if (grid.isTraversable(path.getPathPoses())
          && (dense == null || smoothness(path) <= smoothness(dense) * 1.03)) {
        return path;
      }
    }
    return dense;
  }

  /** Speed (m/s) a planned stop-less route should still have at its end; 0 stops there. Per planning thread. */
  /** How far before the end of a route the robot should already face its final heading. */
  private static final double TURN_EARLY_METERS = 3.0;

  /** The robot's field velocity while a trip is re-planned on the move (null: standing): a route may not send it backwards. */
  /** Slower than this the robot turns on the spot, so its old direction doesn't constrain the new route. */
  static final double KEEP_GOING_MPS = 1.0;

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

  static final ThreadLocal<Double> END_SPEED = ThreadLocal.withInitial(() -> 0.0);

  /** A goal squeezed beside an obstacle is joined slowly: the follower cuts corners at speed. */
  private static double tightEnd(Pose2d goal) {
    for (double[] seg : Constants.AutoStart.towerUprights()) {
      double d = Math.hypot(goal.getX() - seg[0], Math.max(0, Math.abs(goal.getY() - (seg[1] + seg[3]) / 2) - Math.abs(seg[3] - seg[1]) / 2));
      if (d < 0.8) return 1.0; // beside a tower upright, in the narrow gap to the wall
    }
    return Double.MAX_VALUE;
  }

  private static PathPlannerPath spline(List<Translation2d> pts, Pose2d goal,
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
      double radius = radius(pts.get(i - 1), pts.get(i), pts.get(i + 1));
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
    var path = new PathPlannerPath(PathPlannerPath.waypointsFromPoses(poses), turns, List.of(), zones,
        List.of(), constraints, null,
        new GoalEndState(travel == null ? Math.min(END_SPEED.get(), top) : Math.min(Math.min(Constants.AutoStart.JOIN_SPEED_MPS, top), tightEnd(goal)), goal.getRotation()), false);
    path.preventFlipping = true;
    return path;
  }

  /** Metres before a tight spot to be squared up, and after it before turning back. */
  private static final double SQUARE_LEAD_METERS = 1.8, SQUARE_TAIL_METERS = 1.0;

  /**
   * The heading to arrive at a point with: the robot's own, except in a trench or by a tower,
   * where it squares up (to the nearest field axis) so it fits and doesn't dodge the post.
   */
  static Rotation2d arrivalHeading(Translation2d target, Rotation2d heading) {
    if (!tightSpot(target)) {
      return heading;
    }
    return Rotation2d.fromDegrees(Math.round(heading.getDegrees() / 90.0) * 90.0);
  }

  /** The squaring zone at a tower upright {x1, y1, x2, y2}: wall to the upright (not past it), wider than the upright at each end. */
  static double[] towerZone(double[] upright) {
    double wide = Constants.AutoStart.TOWER_ZONE_METERS;
    double past = Constants.AutoStart.TOWER_ZONE_PAST_METERS;
    boolean left = upright[0] < Constants.AutoStart.FIELD_MAX_X / 2;
    return new double[] {left ? 0 : upright[0] - past, Math.min(upright[1], upright[3]) - wide,
        left ? upright[0] + past : Constants.AutoStart.FIELD_MAX_X, Math.max(upright[1], upright[3]) + wide};
  }

  /** True in a trench lane (between the bumps' x ranges, beside the wall) or in a tower's zone. */
  static boolean tightSpot(Translation2d p) {
    for (double[] b : Constants.AutoStart.bumps()) {
      if (p.getX() > b[0] - Constants.AutoStart.TRENCH_ZONE_MARGIN_METERS && p.getX() < b[2] + Constants.AutoStart.TRENCH_ZONE_MARGIN_METERS
          && (p.getY() < Constants.AutoStart.TRENCH_LANE_MAX_Y || p.getY() > Constants.AutoStart.TRENCH_LANE_MIN_Y_HIGH)) {
        return true;
      }
    }
    for (double[] seg : Constants.AutoStart.towerUprights()) {
      double[] z = towerZone(seg);
      if (p.getX() >= z[0] && p.getX() <= z[2] && p.getY() >= z[1] && p.getY() <= z[3]) {
        return true;
      }
    }
    return false;
  }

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
      if (!tightSpot(xy.get(i))) {
        i++;
        continue;
      }
      int first = i, last = i;
      for (int j = i; j < n; j++) { // one span: zones less than 2 m apart join up
        if (tightSpot(xy.get(j))) {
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

  /** A route that goes past the lead point, swings out to one side in the open, and comes back to it. */
  private static List<Translation2d> loopBack(AutoRoute grid, Translation2d from, Translation2d lead,
      Rotation2d travel) {
    // swing out round the lead-in in open ground, a good way past it so the turn back is a wide
    // arc and not a hook: try both sides and a few sizes, and take the gentlest turn at the swing
    Translation2d swing = null;
    double gentlest = Double.MAX_VALUE;
    for (double scale : new double[] {1.0, 0.7, 0.45}) {
      for (int sign = -1; sign <= 1; sign += 2) {
        Translation2d back = new Translation2d(Constants.AutoStart.SWING_BACK_METERS * scale, travel.plus(Rotation2d.kPi));
        Translation2d side = new Translation2d(Constants.AutoStart.SWING_SIDE_METERS * scale,
            travel.plus(sign > 0 ? Rotation2d.kCCW_Pi_2 : Rotation2d.kCW_Pi_2));
        Translation2d candidate = lead.plus(back).plus(side);
        if (!grid.isFree(candidate.getX(), candidate.getY()) || grid.roomAround(candidate) < 4) {
          continue;
        }
        double turn = Math.abs(lead.minus(candidate).getAngle().minus(candidate.minus(from).getAngle()).getDegrees());
        if (turn < gentlest) {
          gentlest = turn;
          swing = candidate;
        }
      }
      if (swing != null) {
        break;
      }
    }
    if (swing == null) {
      return null;
    }
    var out = grid.smoothRoute(from, swing, List.of());
    var home = grid.smoothRoute(swing, lead, List.of());
    if (out == null || home == null) {
      return null;
    }
    List<Translation2d> all = new ArrayList<>(out);
    all.addAll(home.subList(1, home.size()));
    return all;
  }

  /**
   * Extra cost for a route that turns hard: the most the heading changes over one metre of it,
   * beyond SHARP_FREE_DEGREES, charged SHARP_METERS_PER_DEGREE a degree.
   */
  static double sharpPenalty(List<Translation2d> route) {
    var dense = resample(route, 0.25);
    double worst = 0;
    for (int i = 0; i + 4 < dense.size(); i++) {
      double a = dense.get(i + 1).minus(dense.get(i)).getAngle().getDegrees();
      double b = dense.get(i + 4).minus(dense.get(i + 3)).getAngle().getDegrees();
      double turn = Math.abs(MathUtil.inputModulus(b - a, -180, 180));
      worst = Math.max(worst, turn);
    }
    return Math.max(0, worst - Constants.AutoStart.SHARP_FREE_DEGREES) * Constants.AutoStart.SHARP_METERS_PER_DEGREE;
  }

  /** How long a route is, with each metre over a bump counting extra. */
  static double cost(List<Translation2d> route) {
    double total = 0;
    var dense = resample(route, 0.1);
    for (int i = 1; i < dense.size(); i++) {
      Translation2d mid = dense.get(i).plus(dense.get(i - 1)).div(2);
      double seg = dense.get(i).getDistance(dense.get(i - 1));
      boolean bump = false;
      for (double[] b : Constants.AutoStart.bumps()) {
        bump |= mid.getX() >= b[0] && mid.getX() <= b[2] && mid.getY() >= b[1] && mid.getY() <= b[3];
      }
      total += seg * (bump ? 1 + Constants.AutoStart.BUMP_COST : 1);
    }
    return total;
  }

  /** Points along the line, this far apart (the last one is kept). */
  /**
   * The few anchor points a line really needs, the way a PathPlanner path has: a point only where
   * the line bends (more than 4 cm off a straight run), and at least one every 2 m so the curve
   * between two anchors can't wander. PathPlanner curves a smooth Bezier between anchors, so a run
   * of dozens of nearby points (each a small correction) becomes one clean sweep.
   */
  static List<Translation2d> sparse(List<Translation2d> line) {
    var rounded = line;
    for (int pass = 0; pass < 3; pass++) {
      rounded = chaikin(rounded); // a smooth line first, so the few anchors sit on a curve, not at corners
    }
    var dense = resample(rounded, 0.1);
    var anchors = simplify(dense, 0.04);
    List<Translation2d> out = new ArrayList<>();
    out.add(anchors.get(0));
    for (int i = 1; i < anchors.size(); i++) {
      var a = out.get(out.size() - 1);
      var b = anchors.get(i);
      double gap = a.getDistance(b);
      int pieces = (int) Math.ceil(gap / 1.5);
      for (int k = 1; k < pieces; k++) {
        // stay on the line: the dense point nearest each interpolated spot
        var spot = a.interpolate(b, (double) k / pieces);
        out.add(dense.stream().min(java.util.Comparator.comparingDouble(q -> q.getDistance(spot))).get());
      }
      out.add(b);
    }
    return out;
  }

  static List<Translation2d> resample(List<Translation2d> line, double spacing) {
    List<Translation2d> out = new ArrayList<>();
    out.add(line.get(0));
    double carried = 0;
    for (int i = 0; i < line.size() - 1; i++) {
      Translation2d a = line.get(i);
      Translation2d b = line.get(i + 1);
      double len = a.getDistance(b);
      double d = spacing - carried;
      while (d <= len) {
        out.add(a.interpolate(b, d / len));
        d += spacing;
      }
      carried = len - (d - spacing);
    }
    Translation2d last = line.get(line.size() - 1);
    if (out.get(out.size() - 1).getDistance(last) < spacing * 0.5 && out.size() > 1) {
      out.remove(out.size() - 1);
    }
    out.add(last);
    return out;
  }

  /** Radius of the circle through three points (huge for a straight line). */
  static double radius(Translation2d a, Translation2d b, Translation2d c) {
    double ab = a.getDistance(b);
    double bc = b.getDistance(c);
    double ca = c.getDistance(a);
    double cross = Math.abs((b.getX() - a.getX()) * (c.getY() - a.getY())
        - (b.getY() - a.getY()) * (c.getX() - a.getX()));
    return cross < 1e-9 ? 1e9 : ab * bc * ca / (2 * cross);
  }

  /**
   * A box over the first stretch of the auto's path, just past its start (field coordinates,
   * already flipped for the alliance). While driving to the start, routes must not run through
   * it: the robot would come at the start from the wrong way and have to turn round (the
   * start can sit in a narrow lane like a trench).
   */
  public static Pair<Translation2d, Translation2d> keepOutAhead(Pose2d start, Rotation2d travelHeading) {
    Translation2d dir = new Translation2d(1, travelHeading);
    Translation2d side = new Translation2d(Constants.AutoStart.KEEP_OUT_HALF_WIDTH_METERS,
        travelHeading.plus(Rotation2d.kCCW_Pi_2));
    Translation2d near = start.getTranslation().plus(dir.times(Constants.AutoStart.KEEP_OUT_NEAR_METERS));
    Translation2d far = start.getTranslation().plus(dir.times(Constants.AutoStart.KEEP_OUT_FAR_METERS));
    Translation2d a = near.plus(side);
    Translation2d b = far.minus(side);
    return new Pair<>(a, b);
  }
}
