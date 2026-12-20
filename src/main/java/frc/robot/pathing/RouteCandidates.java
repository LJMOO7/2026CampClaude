package frc.robot.pathing;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;

/** Compare detours and choose a safe moving join or a stopping approach. */
final class RouteCandidates {
  private RouteCandidates() {}

  /**
   * The route search leans toward open ground, so it can take a bump that is a good deal farther
   * round than another one. After the first route, each bump it crosses is tried blocked and a
   * route that is clearly shorter wins.
   */
  static PathPlannerPath bestRoute(AutoRoute grid, Translation2d robot, Translation2d target,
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
    double total = RouteGeometry.cost(pts) + (stops ? Constants.AutoStart.STOP_PENALTY_METERS : RouteGeometry.sharpPenalty(pts))
        + RouteSpline.reversePenalty(path.getPathPoses());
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

  static PathPlannerPath routeVia(AutoRoute grid, Pose2d robot, Pose2d start,
      Translation2d lead, Rotation2d travel, PathConstraints constraints) {
    Translation2d rel = robot.getTranslation().minus(start.getTranslation());
    double along = rel.getX() * travel.getCos() + rel.getY() * travel.getSin();
    double lateral = -rel.getX() * travel.getSin() + rel.getY() * travel.getCos();
    Translation2d from = robot.getTranslation();
    if (along < -0.3 && along > -4.0 && Math.abs(lateral) < 0.25 * -along + 0.2
        && grid.isClear(from, start.getTranslation())) {
      // already behind the start, in line with it: just drive straight in
      var moving = RouteSpline.makePath(grid, List.of(from, start.getTranslation()), start, travel, constraints);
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
    var open = loop ? grid : grid.withKeepOut(List.of(AutoStart.keepOutAhead(start, travel)));
    if (!loop) {
      route = open.smoothRoute(from, lead, List.of());
    }
    if (route == null) {
      return direct;
    }
    List<Translation2d> line = RouteSmoothing.resample(route, 0.3);
    double lastLeg = lead.getDistance(start.getTranslation());
    for (double d = 0.3; d < lastLeg - 0.15; d += 0.3) {
      line.add(lead.plus(new Translation2d(d, travel)));
    }
    line.add(start.getTranslation());
    double straight = loop ? Constants.AutoStart.LEAD_IN_METERS : Constants.AutoStart.STRAIGHT_IN_METERS;
    int tail = (int) Math.ceil(straight / 0.3) + 1;
    line = open.relax(line, tail, Constants.AutoStart.ARC_ROOM_CELLS, Constants.AutoStart.RELAX_ROUNDS);
    var moving = RouteSpline.makePath(grid, line, start, travel, constraints);
    // Prefer carrying speed through the start unless the detour or bend outweighs a stop.
    return moving != null && (direct == null || score(moving, from) <= score(direct, from))
        ? moving : direct;
  }

  static PathPlannerPath stoppingPath(AutoRoute grid, Translation2d from, Pose2d goal,
      PathConstraints constraints) {
    if (grid.isClear(from, goal.getTranslation()) && !grid.overBump(from, goal.getTranslation())) {
      var direct = RouteSpline.makePath(grid, List.of(from, goal.getTranslation()), goal, null, constraints);
      if (direct != null) {
        return direct;
      }
    }
    var cells = grid.cellRoute(from, goal.getTranslation());
    if (cells == null) {
      return null;
    }
    var plain = grid.smooth(cells);
    var centered = RouteSmoothing.centerInTightSpots(plain); // half way between hitbox and wall in a tower or trench
    var route = centered != plain && RouteSmoothing.allFree(grid, centered) ? centered : plain;
    // Several ways to draw the same detour: the relaxed route and corner-rounded legs of a few
    // sizes. Keep the one with the least turning, wobble and tight bends.
    PathPlannerPath best = null;
    double bestScore = Double.MAX_VALUE;
    List<List<Translation2d>> lines = new ArrayList<>();
    lines.add(grid.relax(RouteSmoothing.resample(route, 0.3), 2, Constants.AutoStart.ARC_ROOM_CELLS,
        Constants.AutoStart.RELAX_ROUNDS));
    lines.add(route);
    var tight = RouteSmoothing.pullTight(grid, route);
    for (double setback : new double[] {3.0, 2.2, 1.6, 1.2, 0.9, 0.7, 0.45, 0.25}) {
      lines.add(RouteSmoothing.roundCorners(tight, setback, true));
      lines.add(RouteSmoothing.roundCorners(tight, setback, false));
    }
    // Corner cutting leaves no straight legs at all: one flowing curve.
    var flowing = tight;
    for (int pass = 0; pass < 4; pass++) {
      flowing = RouteSmoothing.chaikin(flowing);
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
              eased = RouteSmoothing.chaikin(eased);
            }
            if (RouteSmoothing.allFree(grid, eased)) {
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
              eased = RouteSmoothing.chaikin(eased);
            }
            if (RouteSmoothing.allFree(grid, eased)) {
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
      var curved = RouteSmoothing.blur(route, radius);
      curved = RouteSmoothing.blur(curved, radius);
      if (RouteSmoothing.allFree(grid, curved)) {
        lines.add(curved);
      }
    }
    // Long straight runs with a few smooth bends, not a string of small corrections.
    for (double tol : new double[] {0.2, 0.35, 0.55, 0.8}) {
      var straight = RouteSmoothing.simplify(route, tol);
      if (straight.size() < route.size()) {
        var rounded = straight;
        for (int pass = 0; pass < 4; pass++) {
          if (pass > 0) {
            rounded = RouteSmoothing.chaikin(rounded);
          }
          if (RouteSmoothing.allFree(grid, rounded)) { // a straightened line must still keep to open ground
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
      var candidate = RouteSpline.makePath(grid, line, goal, null, constraints, false); // judged dense: quick
      if (candidate != null) {
        var poses = candidate.getPathPoses();
        boolean onBump = false;
        for (int i = 1; i < poses.size() && !onBump; i++) {
          onBump = grid.overBump(poses.get(i - 1).getTranslation(), poses.get(i).getTranslation());
        }
        if (onBump && !cellsOverBump) {
          continue;
        }
        double score = RouteGeometry.roughness(poses) + 0.35 * RouteGeometry.length(poses) + RouteGeometry.CURVE_WEIGHT * RouteGeometry.sharpness(poses) + RouteSpline.reversePenalty(poses);
        if (score < bestScore) {
          bestScore = score;
          best = candidate;
          bestLine = line;
        }
      }
    }
    if (best != null) {
      var few = RouteSpline.makePath(grid, bestLine, goal, null, constraints, true); // the winner, with few anchors if as smooth
      if (few != null) {
        best = few;
      }
    }
    var path = best;
    if (path == null) {
      // Keep the cell centres exactly if rounding/resampling would cut into a tight corner.
      path = RouteSpline.spline(cells, goal, null, constraints);
      if (!grid.isTraversable(path.getPathPoses())) {
        return null;
      }
    }
    return path;
  }

  /** The few best of many drawings by a quick look (length plus turning), so only those get the full, slower build. */
  private static List<List<Translation2d>> cheapest(List<List<Translation2d>> lines, int keep) {
    List<List<Translation2d>> sorted = new ArrayList<>(lines);
    java.util.Map<List<Translation2d>, Double> cost = new java.util.IdentityHashMap<>();
    for (var line : sorted) {
      var r = RouteSmoothing.resample(line, 0.3);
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
}
