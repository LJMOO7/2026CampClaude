package frc.robot.pathing;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import java.util.ArrayList;
import java.util.List;

/** Plans routes to picked points, and tells which points the robot fits on. Autos no longer use it. */
public final class AutoStart {
  private AutoStart() {}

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

  public static double pointReach(Rotation2d heading) {
    return AvoidObstacles.bumperReach(heading) + Constants.AutoStart.POINT_MARGIN_METERS;
  }

  /**
   * Drive to a field point with the robot's current heading and stop there. As for a correction
   * path, the coordinates are already in the field frame. Null if there is no safe path.
   */
  public static RoutePath routeToPoint(AutoRoute grid, Pose2d robot, Translation2d target,
      PathLimits constraints) {
    var learned = LearnedRoutes.learnedRoute(grid, robot, target, constraints);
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
              && (!usesTightSpot(path) || length(squared) < length(path) - 0.3))) {
        path = squared;
      }
    }
    return path;
  }

  private static double length(RoutePath path) {
    return RouteGeometry.length(RouteGeometry.points(path.getPathPoses()));
  }

  /** Outside the tight spots (where it squares up) the robot keeps its own heading: is the route clear for that? */
  private static boolean clearWhenTurned(AutoRoute grid, RoutePath path, Rotation2d heading) {
    var turned = grid.forBumpers(pointReach(heading));
    for (var pose : path.getPathPoses()) {
      var p = pose.getTranslation();
      if (!tightSpot(p) && !turned.isFree(p.getX(), p.getY())) {
        return false;
      }
    }
    return true;
  }

  private static boolean usesTightSpot(RoutePath path) {
    return path.getPathPoses().stream().anyMatch(p -> tightSpot(p.getTranslation()));
  }

  /** How many times the path drives onto a bump. */
  static int bumpEntries(RoutePath path) {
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

  private static RoutePath routeToPoint(AutoRoute grid, Pose2d robot, Translation2d target,
      PathLimits constraints, Rotation2d footprint) {
    Pose2d goal = new Pose2d(target, arrivalHeading(target, robot.getRotation()));
    if (!pointIsReachable(target, robot.getRotation())) return null;
    return RouteCandidates.bestRoute(grid.forBumpers(pointReach(footprint)), robot.getTranslation(), target,
        candidate -> RouteCandidates.stoppingPath(candidate, robot.getTranslation(), goal, constraints));
  }

  /**
   * One continuous route from the robot through each point in turn, stopping only at the last.
   * Each leg is routed round the obstacles on its own; the corners where they meet are rounded
   * (the curve still touches the point) so the robot carries its speed through instead of
   * stopping. Null if any leg has no safe route.
   */
  public static RoutePath routeThrough(AutoRoute grid, Pose2d robot, List<Translation2d> points,
      PathLimits constraints) {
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
      var leg = shortestLeg(roomy, from, point);
      var squaredLeg = shortestLeg(squaredGrid, from, point);
      boolean squared = squaredLeg != null
          && (leg == null || RouteGeometry.length(squaredLeg) < RouteGeometry.length(leg) - 0.3);
      if (squared) leg = squaredLeg;
      anySquared |= squared;
      if (leg == null) {
        leg = List.of(from, from.interpolate(point, 0.5), point); // no clear way: straight through
      }
      int at = points.indexOf(point);
      Translation2d out = at < points.size() - 1 ? points.get(at + 1).minus(point) : null;
      leg = smoothestArrival(squared ? squaredGrid : roomy, leg, out);
      legs.add(withoutReversal(new AutoRoute[] {roomy, squaredGrid}, leg, out));
      from = point;
    }
    if (legs.isEmpty()) {
      return null;
    }
    RouteGeometry.KEEP.set(points);
    try {
      return throughLegs(roomy, squaredGrid, legs, points, facing, constraints, anySquared);
    } finally {
      RouteGeometry.KEEP.remove();
    }
  }

  /** The shortest clear way between two points, or null. Either end may sit in a tight spot. */
  private static List<Translation2d> shortestLeg(AutoRoute grid, Translation2d from, Translation2d point) {
    if ((grid.isClear(from, point) || RouteGeometry.clearBetweenEnds(grid, from, point, 0.8))
        && !RouteGeometry.overOtherBump(from, point)) {
      return List.of(from, point);
    }
    var cells = grid.cellRoute(from, point);
    if (cells == null) return null;
    var plain = grid.smooth(cells);
    var centered = RouteSmoothing.centerInTightSpots(plain);
    return RouteSmoothing.pullTight(grid, RouteSmoothing.allFree(grid, centered) ? centered : plain, true);
  }

  /**
   * Any angle in: the shortest way may arrive at a bad angle (a hook at the end). Tries arriving along every
   * 15 degrees, leaving the leg where it first has a clear run to the lead point, and keeps the smoothest.
   *
   * @param out the way on from the end of the leg, or null at the last point
   */
  private static List<Translation2d> smoothestArrival(AutoRoute grid, List<Translation2d> leg, Translation2d out) {
    var point = leg.get(leg.size() - 1);
    var base = RouteSmoothing.resample(leg, 0.3);
    double bestCost = RouteGeometry.approachCost(leg, out);
    List<Translation2d> best = leg;
    for (double dist : new double[] {1.2, 2.4}) {
      for (int deg = 0; deg < 360; deg += 15) {
        var lead = point.plus(new Translation2d(dist, Rotation2d.fromDegrees(deg)));
        if (lead.getX() < 0 || lead.getY() < 0 || lead.getX() > Constants.Field.LENGTH || lead.getY() > Constants.Field.WIDTH
            || !grid.isFree(lead.getX(), lead.getY())
            || !(grid.isClear(lead, point) || RouteGeometry.clearBetweenEnds(grid, lead, point, 0))
            || RouteGeometry.overOtherBump(lead, point)) {
          continue;
        }
        for (int i = 0; i < base.size() - 1; i++) {
          if (grid.isClear(base.get(i), lead) || (i == 0 && RouteGeometry.clearBetweenEnds(grid, base.get(i), lead, 0))) {
            List<Translation2d> way = new ArrayList<>(base.subList(0, i + 1));
            way.add(lead);
            way.add(point);
            double cost = RouteGeometry.approachCost(way, out);
            if (cost < bestCost - 0.05) {
              bestCost = cost;
              best = way;
            }
            break;
          }
        }
      }
    }
    return best;
  }

  /**
   * Don't arrive facing back the way the next leg goes: if the leg would need a reversal at its end, come in
   * from the far side of it instead (round the obstacle the other way).
   */
  private static List<Translation2d> withoutReversal(AutoRoute[] grids, List<Translation2d> leg, Translation2d out) {
    if (out == null || out.getNorm() <= 0.5) return leg;
    double turn = RouteGeometry.turnAt(leg, out);
    if (turn <= Math.toRadians(70)) return leg;
    var point = leg.get(leg.size() - 1);
    var lead = point.minus(out.div(out.getNorm()).times(1.6));
    for (var grid : grids) {
      if (!grid.isFree(lead.getX(), lead.getY()) || !grid.isClear(lead, point)) continue;
      var cells = grid.cellRoute(leg.get(0), lead);
      if (cells == null) continue;
      List<Translation2d> other = new ArrayList<>(RouteSmoothing.pullTight(grid, grid.smooth(cells)));
      other.add(point);
      return RouteGeometry.turnAt(other, out) < turn - Math.toRadians(30)
          && RouteGeometry.length(other) < RouteGeometry.length(leg) + 2.0 /* a bigger swing round makes a loop */ ? other : leg;
    }
    return leg;
  }

  private static RoutePath throughLegs(AutoRoute roomy, AutoRoute squaredGrid, List<List<Translation2d>> legs,
      List<Translation2d> points, Rotation2d facing, PathLimits constraints, boolean anySquared) {
    Pose2d goal = new Pose2d(points.get(points.size() - 1), arrivalHeading(points.get(points.size() - 1), facing)); // stays square if it ends in a zone
    // A point in a trench or by the tower can only be reached squared up: judge clearance as that then.
    boolean pointsFit = !anySquared && points.stream().allMatch(t -> roomy.isFree(t.getX(), t.getY()));
    var judge = pointsFit ? roomy : squaredGrid;
    RoutePath best = null;
    double bestKey = Double.MAX_VALUE;
    for (double setback : new double[] {0, 0.8, 2.6, 6.0}) { // wider turns too: they still touch each point
      List<Translation2d> line = new ArrayList<>(legs.get(0));
      for (int k = 1; k < legs.size(); k++) {
        line = RouteGeometry.joinLegs(line, legs.get(k), setback);
      }
      // the joined line as it is, and eased into long arcs: no jagged corners where legs meet
      for (var drawing : List.of(line, RouteSmoothing.blur(RouteSmoothing.blur(line, 1.0), 1.0))) {
        var candidate = RouteSpline.makePath(roomy, drawing, goal, constraints, false);
        if (candidate == null) {
          candidate = RouteSpline.spline(RouteSmoothing.resample(drawing, Constants.AutoStart.WAYPOINT_SPACING_METERS), goal, constraints);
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
        boolean hits = RouteGeometry.hitsInOrder(poses, points, 0.2);
        double key = (bad > 2 ? bad : 0) * 1000 + (hits ? 0 : 100)
            + RouteGeometry.travelSeconds(poses, constraints.maxVelocityMPS()) + 0.5 * RouteGeometry.sharpness(poses) + RouteSpline.reversePenalty(poses)
            + 6 * RouteGeometry.loopLength(poses, points) + 8 * Math.min(4, RouteGeometry.selfCrossings(poses));
        if (key < bestKey) {
          bestKey = key;
          best = candidate;
        }
      }
    }
    return best;
  }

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
  public static double[] towerZone(double[] upright) {
    double wide = Constants.AutoStart.TOWER_ZONE_METERS;
    double past = Constants.AutoStart.TOWER_ZONE_PAST_METERS;
    boolean left = upright[0] < Constants.Field.LENGTH / 2;
    return new double[] {left ? 0 : upright[0] - past, Math.min(upright[1], upright[3]) - wide,
        left ? upright[0] + past : Constants.Field.LENGTH, Math.max(upright[1], upright[3]) + wide};
  }

  /** True in a trench lane (between the bumps' x ranges, beside the wall) or in a tower's zone. */
  static boolean tightSpot(Translation2d p) {
    for (double[] b : Constants.AutoStart.bumps()) {
      if (p.getX() > b[0] - Constants.AutoStart.TRENCH_ZONE_MARGIN_METERS && p.getX() < b[2] + Constants.AutoStart.TRENCH_ZONE_MARGIN_METERS
          && AutoRoute.inTrenchLane(p.getY())) {
        return true;
      }
    }
    for (double[] seg : Constants.AutoStart.towerUprights()) {
      if (RouteGeometry.inside(towerZone(seg), p.getX(), p.getY())) {
        return true;
      }
    }
    return false;
  }
}
