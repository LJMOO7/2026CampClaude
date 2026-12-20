package frc.robot;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;

/**
 * A trip as bezier curves, the way PathPlanner draws them: the start and each target are waypoints with an
 * "in" and an "out" handle, and every leg between two waypoints is one cubic bezier. The handles start out
 * along the way through the waypoint, a third of the way to its neighbour. Wherever a leg would run into
 * something, a waypoint taken from the planner's clear route is added until every leg is clear.
 */
final class BezierRoute {
  private static final int STEPS = 24;
  private static final int MAX_ADDED = 120;
  /** Legs longer than this get a waypoint on the planner's route, so a long curve can't wander off it. */
  static final double MAX_LEG = Double.parseDouble(System.getProperty("bezier.maxLeg", "2.0"));
  /** How far each handle reaches toward its neighbour (a third is PathPlanner's own default). Tuned by the training waves. */
  static final double HANDLE = Double.parseDouble(System.getProperty("bezier.handle", "0.3333333"));

  private BezierRoute() {}

  /** The curves through {@code pts} from {@code from}, or null when no clear set of curves was found. */
  static PathPlannerPath fit(Pose2d from, List<Translation2d> pts, PathPlannerPath planned, PathConstraints limits) {
    var guide = planned.getPathPoses();
    if (pts.isEmpty() || guide.size() < 2) return null;
    var anchors = new ArrayList<Translation2d>();
    var at = new ArrayList<Integer>(); // where each anchor sits along the guide
    anchors.add(from.getTranslation());
    at.add(0);
    int search = 0;
    for (Translation2d p : pts) {
      int best = search;
      double bestD = Double.MAX_VALUE;
      for (int k = search; k < guide.size(); k++) {
        double d = guide.get(k).getTranslation().getDistance(p);
        if (d < bestD) { bestD = d; best = k; }
      }
      anchors.add(p);
      at.add(best);
      search = best;
    }
    for (int round = 0; round <= MAX_ADDED; round++) {
      var handles = handles(anchors);
      int bad = badLeg(anchors, handles);
      if (bad < 0) {
        int longest = -1;
        double len = MAX_LEG;
        for (int i = 0; i + 1 < anchors.size(); i++) {
          if (at.get(i + 1) - at.get(i) >= 2 && anchors.get(i).getDistance(anchors.get(i + 1)) > len) {
            len = anchors.get(i).getDistance(anchors.get(i + 1));
            longest = i;
          }
        }
        if (longest < 0) return build(anchors, handles, at, planned, limits);
        int mid = (at.get(longest) + at.get(longest + 1)) / 2;
        anchors.add(longest + 1, guide.get(mid).getTranslation());
        at.add(longest + 1, mid);
        continue;
      }
      int ia = at.get(bad), ib = at.get(bad + 1);
      if (ib - ia < 2) return null;
      int mid = (ia + ib) / 2;
      anchors.add(bad + 1, guide.get(mid).getTranslation());
      at.add(bad + 1, mid);
    }
    return null;
  }

  /**
   * Split each leg around a free cell on the obstacle planner's route. Both sides share
   * an anchor and one trajectory, with no stop at the join. Try the middle first, then
   * a join nearer either end for asymmetrical detours. Preserve the original targets.
   */
  static PathPlannerPath split(AutoRoute grid, Pose2d from, List<Translation2d> targets, PathConstraints limits) {
    var clear = grid.forBumpers(AutoStart.pointReach(from.getRotation()));
    var legs = new ArrayList<List<Translation2d>>();
    var previous = from.getTranslation();
    for (var target : targets) {
      if (!AutoStart.pointIsReachable(target, from.getRotation())) return null;
      var cells = clear.cellRoute(previous, target);
      if (cells == null) return null;
      legs.add(cells);
      previous = target;
    }
    for (double fraction : new double[] {0.5, 0.33, 0.67}) {
      var anchors = new ArrayList<Translation2d>();
      for (var cells : legs) {
        var end = cells.get(cells.size() - 1);
        var join = cells.get((int) Math.round((cells.size() - 1) * fraction));
        if (join.getDistance(cells.get(0)) >= 0.1 && join.getDistance(end) >= 0.1) anchors.add(join);
        anchors.add(end);
      }
      if (anchors.size() == targets.size()) continue;
      var guide = AutoStart.routeThrough(grid, from, anchors, limits);
      if (guide == null) continue;
      var curve = fit(from, anchors, guide, limits);
      if (curve != null && clear.isTraversable(curve.getPathPoses())) return curve;
    }
    return null;
  }

  /** Curves accepted for driving, excluding previews and discarded plans. */
  static final java.util.List<java.util.List<double[]>> history = java.util.Collections.synchronizedList(new ArrayList<>());
  static final java.util.concurrent.atomic.AtomicInteger fallbacks = new java.util.concurrent.atomic.AtomicInteger();
  static final double HAIRPIN_SPEED = Double.parseDouble(System.getProperty("bezier.hairpinSpeed", "1.2"));
  static final double HAIRPIN_DEGREES = Double.parseDouble(System.getProperty("bezier.hairpin", "100"));

  /** {in, out} for every anchor. */
  static List<Translation2d[]> handles(List<Translation2d> a) {
    var out = new ArrayList<Translation2d[]>();
    for (int i = 0; i < a.size(); i++) {
      Translation2d t = a.get(i);
      Translation2d prev = i > 0 ? a.get(i - 1) : t, next = i + 1 < a.size() ? a.get(i + 1) : t;
      double back = i > 0 ? t.getDistance(prev) * HANDLE : 0, fwd = i + 1 < a.size() ? t.getDistance(next) * HANDLE : 0;
      Translation2d inDir = unit(t.minus(prev)), outDir = unit(next.minus(t));
      double turn = i > 0 && i + 1 < a.size() ? Math.toDegrees(Math.abs(inDir.getAngle().minus(outDir.getAngle()).getRadians())) : 0;
      if (turn > HAIRPIN_DEGREES) {
        // A sharp reversal: smooth tangent through it would swing a loop around the point. Come in along the way
        // in and leave along the way out, with short handles, so the path turns on the spot instead.
        out.add(new Translation2d[] {t.minus(inDir.times(back * 0.5)), t.plus(outDir.times(fwd * 0.5))});
        continue;
      }
      Translation2d dir = unit(next.minus(prev));
      out.add(new Translation2d[] {t.minus(dir.times(back)), t.plus(dir.times(fwd))});
    }
    return out;
  }

  /** True when the trip reverses at one of its points (a hairpin): no single smooth curve can drive that. */
  static boolean hasHairpin(Translation2d from, List<Translation2d> route) {
    var all = new ArrayList<Translation2d>();
    all.add(from);
    all.addAll(route);
    for (int i = 1; i + 1 < all.size(); i++) {
      Translation2d in = unit(all.get(i).minus(all.get(i - 1))), out = unit(all.get(i + 1).minus(all.get(i)));
      if (Math.toDegrees(Math.abs(in.getAngle().minus(out.getAngle()).getRadians())) > HAIRPIN_DEGREES) return true;
    }
    return false;
  }

  private static Translation2d unit(Translation2d v) {
    return v.getNorm() < 1e-9 ? new Translation2d() : v.div(v.getNorm());
  }

  static Translation2d at(Translation2d p0, Translation2d p1, Translation2d p2, Translation2d p3, double t) {
    double u = 1 - t;
    return p0.times(u * u * u).plus(p1.times(3 * u * u * t)).plus(p2.times(3 * u * t * t)).plus(p3.times(t * t * t));
  }

  /** The first leg that runs into an obstacle or off the field, or -1. */
  static int badLeg(List<Translation2d> a, List<Translation2d[]> h) {
    // As in AutoRoute.isTraversable, a robot starting inside the clearance margin
    // (e.g. at the origin or beside a trench) must be able to move out of it.
    // Never let a curve go deeper into the margin, re-enter it, or finish inside it.
    double floor = Math.min(0, AvoidObstacles.gap(a.get(0)));
    for (int i = 0; i + 1 < a.size(); i++) {
      for (int k = 0; k <= STEPS; k++) {
        Translation2d p = at(a.get(i), h.get(i)[1], h.get(i + 1)[0], a.get(i + 1), (double) k / STEPS);
        double gap = AvoidObstacles.gap(p);
        if (gap < floor - 1e-9) return i;
        floor = Math.max(floor, Math.min(0, gap));
      }
    }
    return floor < -1e-9 ? a.size() - 2 : -1;
  }

  /** Where the planner's path position {@code g} (a waypoint index) falls along the curves. */
  private static double along(List<Double> at, double g) {
    for (int i = 0; i + 1 < at.size(); i++) {
      if (g <= at.get(i + 1) || i + 2 == at.size()) {
        double span = Math.max(1e-9, at.get(i + 1) - at.get(i));
        return i + Math.max(0, Math.min(1, (g - at.get(i)) / span));
      }
    }
    return 0;
  }

  /** Builds the curves, keeping the planner's slow zones, turns and end state (moved onto the new waypoints). */
  private static PathPlannerPath build(List<Translation2d> a, List<Translation2d[]> h, List<Integer> at,
      PathPlannerPath planned, PathConstraints limits) {
    var waypoints = new ArrayList<Waypoint>();
    for (int i = 0; i < a.size(); i++) {
      waypoints.add(new Waypoint(i == 0 ? null : h.get(i)[0], a.get(i), i == a.size() - 1 ? null : h.get(i)[1]));
    }
    // Zones and rotations use waypoint positions, not indices into the denser pose samples.
    var positions = at.stream().map(i -> planned.getPoint(i).waypointRelativePos).toList();
    var zones = new ArrayList<com.pathplanner.lib.path.ConstraintsZone>();
    for (var z : planned.getConstraintZones()) {
      zones.add(new com.pathplanner.lib.path.ConstraintsZone(along(positions, z.minPosition()),
          along(positions, z.maxPosition()), z.constraints()));
    }
    // Slow down into and out of a hairpin so the robot can make the turn tight instead of swinging wide past the point.
    for (int i = 1; i + 1 < a.size(); i++) {
      Translation2d in = unit(a.get(i).minus(a.get(i - 1))), out = unit(a.get(i + 1).minus(a.get(i)));
      if (Math.toDegrees(Math.abs(in.getAngle().minus(out.getAngle()).getRadians())) > HAIRPIN_DEGREES) {
        zones.add(new com.pathplanner.lib.path.ConstraintsZone(i - 0.6, i + 0.6, new PathConstraints(HAIRPIN_SPEED,
            limits.maxAccelerationMPSSq(), limits.maxAngularVelocityRadPerSec(), limits.maxAngularAccelerationRadPerSecSq())));
      }
    }
    var turns = new ArrayList<com.pathplanner.lib.path.RotationTarget>();
    for (var r : planned.getRotationTargets()) {
      turns.add(new com.pathplanner.lib.path.RotationTarget(along(positions, r.position()), r.rotation()));
    }
    var path = new PathPlannerPath(waypoints, turns, List.of(), zones, List.of(), limits,
        planned.getIdealStartingState(), planned.getGoalEndState(), false);
    path.preventFlipping = true;
    return path;
  }

  static void record(PathPlannerPath path) {
    var shape = new ArrayList<double[]>();
    for (var waypoint : path.getWaypoints()) {
      var p = waypoint.anchor();
      var in = waypoint.prevControl() == null ? p : waypoint.prevControl();
      var out = waypoint.nextControl() == null ? p : waypoint.nextControl();
      shape.add(new double[] {p.getX(), p.getY(), in.getX(), in.getY(), out.getX(), out.getY()});
    }
    history.add(shape);
  }
}
