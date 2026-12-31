package frc.robot.pathing;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import frc.robot.lib.BLine.Path;
import java.util.ArrayList;
import java.util.List;

/**
 * A planned route in field coordinates: smooth curves through waypoints, with slow zones, turns on the way
 * and how it ends. {@link #toBLine} gives the same route as the straight segments BLine follows.
 *
 * <p>The curves and the points along them are worked out the way PathPlannerLib does it (MIT licence,
 * github.com/mjansen4857/pathplanner), because the route planner's weights were tuned on those points.
 */
public final class RoutePath {
  /** The controls are null where the route starts or ends. */
  public record Waypoint(Translation2d prevControl, Translation2d anchor, Translation2d nextControl) {}

  /** Face {@code rotation} by {@code position}, counted in waypoints (1.5 = half way from the second to the third). */
  public record Turn(double position, Rotation2d rotation) {}

  /** Other limits between two positions, counted in waypoints. */
  public record Zone(double minPosition, double maxPosition, PathLimits limits) {}

  public record End(double velocityMPS, Rotation2d rotation) {}

  public record Point(Translation2d position, double waypointPosition) {}

  private static final double CONTROL_FACTOR = 0.4;
  private static final double INCREMENT = 0.05;
  private static final double SPACING = 0.2; // metres

  private final List<Waypoint> waypoints;
  private final List<Turn> turns;
  private final List<Zone> zones;
  private final PathLimits limits;
  private final End end;
  private final List<Point> points;

  public RoutePath(List<Waypoint> waypoints, List<Turn> turns, List<Zone> zones, PathLimits limits, End end) {
    if (waypoints.size() < 2) throw new IllegalArgumentException("A route needs at least 2 waypoints");
    this.waypoints = List.copyOf(waypoints);
    this.turns = List.copyOf(turns);
    this.zones = List.copyOf(zones);
    this.limits = limits;
    this.end = end;
    points = samplePoints();
  }

  /** Smooth waypoints from places and the directions to pass them in. */
  public static List<Waypoint> waypointsFromPoses(List<Pose2d> poses) {
    var out = new ArrayList<Waypoint>();
    for (int i = 0; i < poses.size(); i++) {
      var at = poses.get(i).getTranslation();
      var direction = poses.get(i).getRotation();
      out.add(new Waypoint(
          i == 0 ? null : at.minus(new Translation2d(
              at.getDistance(poses.get(i - 1).getTranslation()) * CONTROL_FACTOR, direction)),
          at,
          i == poses.size() - 1 ? null : at.plus(new Translation2d(
              at.getDistance(poses.get(i + 1).getTranslation()) * CONTROL_FACTOR, direction))));
    }
    return out;
  }

  public List<Waypoint> getWaypoints() {
    return waypoints;
  }

  public List<Turn> getTurns() {
    return turns;
  }

  public List<Zone> getZones() {
    return zones;
  }

  public End getEnd() {
    return end;
  }

  public int numPoints() {
    return points.size();
  }

  public Point getPoint(int index) {
    return points.get(index);
  }

  /** The points along the route. The rotations are not set (0). */
  public List<Pose2d> getPathPoses() {
    var poses = new ArrayList<Pose2d>(points.size());
    for (var point : points) poses.add(new Pose2d(point.position, Rotation2d.kZero));
    return poses;
  }

  private Translation2d at(double position) {
    position = MathUtil.clamp(position, 0, waypoints.size() - 1.0);
    int i = Math.min((int) position, waypoints.size() - 2);
    var from = waypoints.get(i);
    var to = waypoints.get(i + 1);
    return BezierRoute.at(from.anchor, from.nextControl, to.prevControl, to.anchor, position - i);
  }

  private Point point(double position) {
    return new Point(at(position), position);
  }

  private List<Point> samplePoints() {
    var out = new ArrayList<Point>();
    var turnsLeft = new ArrayList<>(turns);
    int last = waypoints.size() - 1;
    out.add(point(0));
    double pos = INCREMENT;
    while (pos < last) {
      var previous = out.get(out.size() - 1).position;
      double distance = previous.getDistance(at(pos));
      if (distance <= 0.01) {
        pos = Math.min(pos + INCREMENT, last);
        continue;
      }
      double before = pos - INCREMENT;
      double off = distance - SPACING;
      if (Math.abs(off) > SPACING * 0.25) {
        double step = SPACING * INCREMENT / distance;
        pos = before + step;
        double stillOff = previous.getDistance(at(pos)) - SPACING;
        if (off > 0 && stillOff > SPACING * 0.25) {
          pos -= step * 0.5;
        } else if (off < 0 && stillOff < -SPACING * 0.25) {
          pos += step * 0.5;
        }
      }
      // A turn gets a point of its own, unless there is one there already.
      while (!turnsLeft.isEmpty() && turnsLeft.get(0).position >= before && turnsLeft.get(0).position <= pos) {
        double turn = turnsLeft.remove(0).position;
        if (Math.abs(turn - before) >= 0.001 && Math.abs(turn - pos) >= 0.001) out.add(point(turn));
      }
      out.add(point(pos));
      pos = Math.min(pos + INCREMENT, last);
    }
    double step = last - (pos - INCREMENT);
    pos = last;
    while (true) {
      var previous = out.get(out.size() - 1).position;
      double distance = previous.getDistance(at(pos));
      if (distance <= 0.01) {
        if (out.size() < 2) out.add(point(pos));
        break;
      }
      boolean done = distance - SPACING <= SPACING * 0.25;
      if (!done) {
        double shorter = SPACING * step / distance;
        pos = pos - step + shorter;
        step = shorter;
        if (previous.getDistance(at(pos)) - SPACING > SPACING * 0.25) {
          pos -= shorter * 0.5;
          step = shorter * 0.5;
        }
      }
      out.add(point(pos));
      if (done) break;
      pos = last;
    }
    // More points round tight bends.
    for (int i = 1; i < out.size() - 1; i++) {
      double radius = RouteGeometry.radius(out.get(i - 1).position, out.get(i).position, out.get(i + 1).position);
      if (radius >= 0.5) continue;
      double here = out.get(i).waypointPosition;
      double from = out.get(i - 1).waypointPosition;
      double to = out.get(i + 1).waypointPosition;
      double[] between = radius < 0.25 ? new double[] {0.33, 0.67} : new double[] {0.5};
      for (int k = between.length - 1; k >= 0; k--) out.add(i + 1, point(MathUtil.interpolate(here, to, between[k])));
      for (int k = between.length - 1; k >= 0; k--) out.add(i, point(MathUtil.interpolate(from, here, between[k])));
      i += 2 * between.length;
    }
    return List.copyOf(out);
  }

  private PathLimits limitsAt(double position) {
    PathLimits slowest = limits;
    for (var zone : zones) {
      if (position >= zone.minPosition && position <= zone.maxPosition
          && zone.limits.maxVelocityMPS() < slowest.maxVelocityMPS()) {
        slowest = zone.limits;
      }
    }
    return slowest;
  }

  /** How far off the curve a straight segment may cut (metres). */
  private static final double CHORD_METERS = 0.015;
  /** A segment has one top speed, so it ends where the speed wanted has changed this much (m/s). */
  private static final double SPEED_STEP = 0.3;
  /** Segments last at least this long, or BLine would steer at a point right in front of the robot. */
  private static final double SEGMENT_SECONDS = 0.25;
  private static final double MIN_SEGMENT_METERS = 0.12;
  /** BLine's own limit on speed changes also has to turn the robot, so it gets more than the plan uses. */
  private static final double STEERING_ROOM = 2.0;
  /** How long the wheels take to follow a change of speed or direction. */
  private static final double LAG_SECONDS = 0.13;
  /**
   * Slow down at least this hard. The limit a driver's trip is planned with is lower, for gentle bends, but
   * the robot has always stopped harder than that. Lower this if it slides past its targets.
   */
  private static final double BRAKING_MPS2 = 3.7;
  private static final double JOIN_METERS = 0.5;
  /** Head for the next point this long before reaching one. */
  private static final double HANDOFF_SECONDS = 0.15;
  private static final double SLOWEST = 0.4; // m/s, so the robot always gets to the end

  /**
   * The route as a BLine path. BLine keeps to a segment's top speed but doesn't slow down ahead of a slower
   * one, so the slowing down is worked out here and written into the segments.
   *
   * @param robot where the robot is: a route planned on the move starts from the part still ahead
   */
  public Path toBLine(Translation2d robot) {
    int n = points.size();
    double[] along = new double[n];
    for (int i = 1; i < n; i++) along[i] = along[i - 1] + points.get(i).position.getDistance(points.get(i - 1).position);
    int first = 0;
    for (int i = 1; i < n - 2 && along[i] < 1.5; i++) {
      if (points.get(i).position.getDistance(robot) < points.get(first).position.getDistance(robot)) first = i;
    }
    if (first > 0) first++; // the nearest one may be just behind
    double[] top = new double[n];
    for (int i = 0; i < n; i++) {
      var limit = limitsAt(points.get(i).waypointPosition);
      top[i] = limit.maxVelocityMPS();
      if (i > 0 && i < n - 1) {
        top[i] = Math.min(top[i], Math.sqrt(limit.maxAccelerationMPSSq()
            * RouteGeometry.radius(points.get(i - 1).position, points.get(i).position, points.get(i + 1).position)));
      }
    }
    double accel = limits.maxAccelerationMPSSq();
    top[n - 1] = end.velocityMPS;
    for (int i = n - 2; i >= 0; i--) {
      // The final approach takes over near the end and must get the robot at a speed it can stop from.
      boolean landing = along[n - 1] - along[i] <= Constants.FinalApproach.TAKEOVER_METERS;
      double braking = landing ? Constants.FinalApproach.BRAKE_ACCEL : Math.max(accel, BRAKING_MPS2);
      top[i] = Math.min(top[i], Math.sqrt(top[i + 1] * top[i + 1] + 2 * braking * (along[i + 1] - along[i])));
    }
    // The wheels follow late, so ask for the slowest speed wanted within that time from here.
    double[] planned = top.clone();
    for (int i = 0; i < n; i++) {
      for (int k = i + 1; k < n && along[k] - along[i] <= planned[i] * LAG_SECONDS; k++) {
        top[i] = Math.min(top[i], planned[k]);
      }
    }

    var elements = new ArrayList<Path.PathElement>();
    var fastest = new ArrayList<Path.RangedConstraint>();
    var slowest = new ArrayList<Path.RangedConstraint>();
    boolean rolling = end.velocityMPS > 0.1;
    // A route planned on the move starts where the robot was expected to be, usually a few cm off. Steering
    // for that point would swerve, so start from the robot and join the route a little further on.
    boolean joining = points.get(first).position.getDistance(robot) > 0.03;
    elements.add(new Path.TranslationTarget(joining ? robot : points.get(first).position,
        java.util.Optional.of(0.1)));
    addSpeed(fastest, slowest, rolling, 0, Math.max(top[first], SLOWEST));
    int turn = 0;
    while (turn < turns.size() && distanceAt(along, turns.get(turn).position) <= along[first]) turn++;
    int from = first;
    int ordinal = 1;
    while (from < n - 1) {
      int to = segmentEnd(from, along, top);
      while (joining && from == first && to < n - 1 && along[to] - along[from] < JOIN_METERS) to++;
      double length = along[to] - along[from];
      while (turn < turns.size() && distanceAt(along, turns.get(turn).position) <= along[to]) {
        elements.add(new Path.RotationTarget(turns.get(turn).rotation,
            (distanceAt(along, turns.get(turn).position) - along[from]) / length));
        turn++;
      }
      // Below the middle, because BLine moves on to the next segment before the end of this one.
      double segmentSpeed = Math.max(SLOWEST, MathUtil.interpolate(top[from], top[to], 0.35));
      if (to == n - 1) {
        elements.add(new Path.Waypoint(points.get(to).position, end.rotation));
      } else {
        // Less than the segment, or BLine would count the next point as reached before starting on it.
        double handoff = Math.min(length / 2, MathUtil.clamp(segmentSpeed * HANDOFF_SECONDS, 0.06, 0.4));
        elements.add(new Path.TranslationTarget(points.get(to).position, java.util.Optional.of(handoff)));
      }
      addSpeed(fastest, slowest, rolling, ordinal++, segmentSpeed);
      from = to;
    }
    var constraints = new Path.PathConstraints()
        .setMaxVelocityMetersPerSec(fastest.toArray(Path.RangedConstraint[]::new))
        .setMaxAccelerationMetersPerSec2(accel * STEERING_ROOM)
        .setMaxVelocityDegPerSec(Math.toDegrees(limits.maxAngularVelocityRadPerSec()))
        .setMaxAccelerationDegPerSec2(Math.toDegrees(limits.maxAngularAccelerationRadPerSecSq()))
        // A route that ends on the move is over once the robot is nearly there, whichever way it faces.
        .setEndTranslationToleranceMeters(rolling ? 0.2 : 0.05)
        .setEndRotationToleranceDeg(rolling ? 180 : 3);
    if (rolling) constraints.setMinVelocityMetersPerSec(slowest.toArray(Path.RangedConstraint[]::new));
    return new Path(elements, constraints);
  }

  private void addSpeed(List<Path.RangedConstraint> fastest, List<Path.RangedConstraint> slowest, boolean rolling,
      int ordinal, double speed) {
    speed = Math.round(speed * 100) / 100.0;
    fastest.add(new Path.RangedConstraint(speed, ordinal, ordinal));
    if (rolling) slowest.add(new Path.RangedConstraint(Math.min(speed, end.velocityMPS), ordinal, ordinal));
  }

  /** The farthest point one straight segment at one speed can go to. */
  private int segmentEnd(int from, double[] along, double[] top) {
    int best = from + 1;
    double low = top[from], high = top[from];
    for (int to = from + 1; to < along.length; to++) {
      low = Math.min(low, top[to]);
      high = Math.max(high, top[to]);
      boolean tooShort = along[to] - along[from] < Math.max(MIN_SEGMENT_METERS, SEGMENT_SECONDS * high);
      if (!tooShort && to > from + 1 && (high - low > SPEED_STEP || cut(from, to) > CHORD_METERS)) break;
      best = to;
      if (along[along.length - 1] - along[to] < MIN_SEGMENT_METERS) best = along.length - 1; // no stub at the end
    }
    return best;
  }

  /** How far the curve between two points gets from the straight line between them. */
  private double cut(int from, int to) {
    var a = points.get(from).position;
    var line = points.get(to).position.minus(a);
    double length = Math.max(1e-6, line.getNorm());
    double worst = 0;
    for (int i = from + 1; i < to; i++) {
      var p = points.get(i).position.minus(a);
      worst = Math.max(worst, Math.abs(p.getX() * line.getY() - p.getY() * line.getX()) / length);
    }
    return worst;
  }

  private double distanceAt(double[] along, double position) {
    for (int i = 1; i < points.size(); i++) {
      double a = points.get(i - 1).waypointPosition;
      double b = points.get(i).waypointPosition;
      if (position <= b) {
        return MathUtil.interpolate(along[i - 1], along[i], b - a < 1e-9 ? 1 : (position - a) / (b - a));
      }
    }
    return along[along.length - 1];
  }
}
