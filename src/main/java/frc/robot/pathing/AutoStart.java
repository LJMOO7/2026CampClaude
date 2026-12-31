package frc.robot.pathing;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import java.util.ArrayList;
import java.util.List;

/** Decides what to do when an auto starts somewhere other than its first path point. */
public final class AutoStart {
  private AutoStart() {}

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
              && (!usesTightSpot(path) || RouteGeometry.length(squared.getPathPoses()) < RouteGeometry.length(path.getPathPoses()) - 0.3))) {
        path = squared;
      }
    }
    return path;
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
    return RouteCandidates.bestRoute(grid.forBumpers(pointReach(footprint)), robot.getTranslation(), target, target,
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
      List<Translation2d> leg = null;
      boolean squaredLeg = false;
      for (var g : new AutoRoute[] {roomy, squaredGrid}) {
        List<Translation2d> way = null;
        if ((g.isClear(from, point) || RouteGeometry.clearBetweenEnds(g, from, point, 0.8)) && !RouteGeometry.overOtherBump(from, point)) {
          way = List.of(from, point);
        } else {
          var cells = g.cellRoute(from, point);
          if (cells != null) {
            var plain = g.smooth(cells);
            var centered = RouteSmoothing.centerInTightSpots(plain);
            way = RouteSmoothing.pullTight(g, centered != plain && RouteSmoothing.allFree(g, centered) ? centered : plain, true);
          }
        }
        if (way != null && (leg == null || RouteGeometry.length2(way) < RouteGeometry.length2(leg) - 0.3)) {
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
        var base = RouteSmoothing.resample(leg, 0.3);
        double bestCost = RouteGeometry.approachCost(leg, out);
        List<Translation2d> bestLeg = leg;
        for (double dist : new double[] {1.2, 2.4}) {
          for (int deg = 0; deg < 360; deg += 15) {
            var lead = point.plus(new Translation2d(dist, Rotation2d.fromDegrees(deg)));
            if (lead.getX() < 0 || lead.getY() < 0 || lead.getX() > Constants.Field.LENGTH || lead.getY() > Constants.Field.WIDTH
                || !g.isFree(lead.getX(), lead.getY()) || !(g.isClear(lead, point) || RouteGeometry.clearBetweenEnds(g, lead, point, 0))
                || RouteGeometry.overOtherBump(lead, point)) {
              continue;
            }
            int k = -1;
            for (int i = 0; i < base.size() - 1; i++) {
              if (g.isClear(base.get(i), lead) || (i == 0 && RouteGeometry.clearBetweenEnds(g, base.get(i), lead, 0))) {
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
            double cost = RouteGeometry.approachCost(way, out);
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
          double turn = RouteGeometry.turnAt(leg, out);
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
              List<Translation2d> other = new ArrayList<>(RouteSmoothing.pullTight(g, g.smooth(cells)));
              other.add(point);
              if (RouteGeometry.turnAt(other, out) < turn - Math.toRadians(30) && RouteGeometry.length2(other) < RouteGeometry.length2(leg) + 2.0 /* a bigger swing round makes a loop */) {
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
    RouteGeometry.KEEP.set(points);
    try {
      return throughLegs(roomy, squaredGrid, legs, points, facing, constraints, anySquared);
    } finally {
      RouteGeometry.KEEP.remove();
    }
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
      List<List<Translation2d>> drawings = new ArrayList<>();
      drawings.add(line);
      for (double radius : new double[] {1.0}) {
        drawings.add(RouteSmoothing.blur(RouteSmoothing.blur(line, radius), radius));
      }
      for (var drawing : drawings) {
        var candidate = RouteSpline.makePath(roomy, drawing, goal, null, constraints, false);
        if (candidate == null) {
          candidate = RouteSpline.spline(RouteSmoothing.resample(drawing, Constants.AutoStart.WAYPOINT_SPACING_METERS), goal, null, constraints);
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
}
