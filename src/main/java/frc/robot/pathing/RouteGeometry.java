package frc.robot.pathing;

import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import java.util.ArrayList;
import java.util.List;

/** Measure and validate candidate paths, including turns and loops near via points. */
final class RouteGeometry {
  private RouteGeometry() {}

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

  static int blockedCount(AutoRoute grid, List<Translation2d> line) {
    int n = 0;
    for (var p : RouteSmoothing.resample(line, 0.1)) {
      if (!grid.isFree(p.getX(), p.getY())) {
        n++;
      }
    }
    return n;
  }

  /** Length plus how much a leg turns (squared, so one hook costs more than a gentle arc), and the turn onward at its end. */
  static double approachCost(List<Translation2d> leg, Translation2d out) {
    var r = RouteSmoothing.resample(leg, 0.3);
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
  static boolean clearBetweenEnds(AutoRoute g, Translation2d a, Translation2d b, double margin) {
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
    double squaredReach = AutoStart.pointReach(Rotation2d.kZero);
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
  static boolean overOtherBump(Translation2d a, Translation2d b) {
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
  static double turnAt(List<Translation2d> leg, Translation2d out) {
    var in = leg.get(leg.size() - 1).minus(leg.get(leg.size() - 2));
    return Math.abs(in.getAngle().minus(out.getAngle()).getRadians());
  }

  static double length2(List<Translation2d> line) {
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
  static double travelSeconds(List<Pose2d> poses, double top) {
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
  static List<Translation2d> joinLegs(List<Translation2d> a, List<Translation2d> b, double setback) {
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

  static final double CURVE_WEIGHT = 2.0;

  /**
   * The direction from one point to the next (radians). The last two points can be the same one;
   * that counts as 0, which the route weights are tuned with. Asking WPILib for it logs an error.
   */
  private static double direction(Translation2d from, Translation2d to) {
    return from.getDistance(to) > 1e-6 ? to.minus(from).getAngle().getRadians() : 0;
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
      double dt = edu.wpi.first.math.MathUtil.angleModulus(direction(p.get(i), p.get(i + 1))
          - direction(p.get(i - 1), p.get(i)));
      sum += dt * dt;
    }
    return sum;
  }

  static double smoothness(PathPlannerPath path) {
    var poses = path.getPathPoses();
    return roughness(poses) + CURVE_WEIGHT * sharpness(poses);
  }

  static double length(List<Pose2d> poses) {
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
      double h1 = direction(p.get(i - 1), p.get(i));
      double h2 = direction(p.get(i), p.get(i + 1));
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

  /**
   * Extra cost for a route that turns hard: the most the heading changes over one metre of it,
   * beyond SHARP_FREE_DEGREES, charged SHARP_METERS_PER_DEGREE a degree.
   */
  static double sharpPenalty(List<Translation2d> route) {
    var dense = RouteSmoothing.resample(route, 0.25);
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
    var dense = RouteSmoothing.resample(route, 0.1);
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

  /** Radius of the circle through three points (huge for a straight line). */
  static double radius(Translation2d a, Translation2d b, Translation2d c) {
    double ab = a.getDistance(b);
    double bc = b.getDistance(c);
    double ca = c.getDistance(a);
    double cross = Math.abs((b.getX() - a.getX()) * (c.getY() - a.getY())
        - (b.getY() - a.getY()) * (c.getX() - a.getX()));
    return cross < 1e-9 ? 1e9 : ab * bc * ca / (2 * cross);
  }
}
