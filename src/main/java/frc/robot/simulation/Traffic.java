package frc.robot.simulation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.pathing.AvoidObstacles;
import java.util.List;

/**
 * Other robots sharing the field (the training waves put several real robots on one field). Each robot slows and
 * stops for another one in front of it so they never touch; the one with the lower priority gives way first and
 * from further away. Empty on a real field, so it changes nothing there.
 */
public final class Traffic {
  private Traffic() {}

  /** Another robot: where it is and whether it has the right of way over this one. */
  public record Other(Translation2d at, boolean hasPriority) {}

  /** Centres closer than this and the robots' bumpers would touch (0.85 m squares, turned any way). */
  public static final double TOUCH = 0.95;
  /** Stay this far from another robot's centre, driving at it or past it (the one giving way keeps further back). */
  private static final double HOLD_PRIORITY = 1.3, HOLD_YIELDING = 1.55;
  /** Braking the robot is counted on for, m/s^2: well under what it can do, so it always has room. */
  /** Never closer than this to another robot's centre (the one giving way keeps a little further off). */
  private static final double RING_PRIORITY = 1.15, RING_YIELDING = 1.3;
  private static final double BRAKE = 1.5;

  /** Blocked this long by a robot with the right of way and the one giving way steps aside. */
  private static final int GIVE_UP_TICKS = 60, EVADE_TICKS = 90;
  private static final double EVADE_SPEED = 1.3;
  private static int blocked, evading;
  private static double evadeX, evadeY;

  public static volatile List<Other> others = List.of();

  /** Field relative speeds, slowed or stopped when another robot is in the way. */
  public static ChassisSpeeds giveWayField(ChassisSpeeds field, Pose2d me) {
    var back = giveWay(ChassisSpeeds.fromFieldRelativeSpeeds(field, me.getRotation()), me);
    return ChassisSpeeds.fromRobotRelativeSpeeds(back, me.getRotation());
  }

  /** The drive speeds, slowed or stopped when another robot is in the way. Robot relative in, robot relative out. */
  public static ChassisSpeeds giveWay(ChassisSpeeds robotRelative, Pose2d me) {
    var all = others;
    if (all.isEmpty()) { blocked = 0; evading = 0; return robotRelative; }
    double vx = robotRelative.vxMetersPerSecond, vy = robotRelative.vyMetersPerSecond;
    double speed = Math.hypot(vx, vy);
    if (speed < 0.02) return robotRelative;
    Translation2d heading = new Translation2d(vx, vy).rotateBy(me.getRotation()).div(speed); // field direction
    double scale = 1;
    Other blocker = null;
    for (Other o : all) {
      Translation2d to = o.at().minus(me.getTranslation());
      double hold = o.hasPriority() ? HOLD_YIELDING : HOLD_PRIORITY;
      double along = to.getX() * heading.getX() + to.getY() * heading.getY(); // how far ahead it is
      double beside = Math.abs(to.getX() * heading.getY() - to.getY() * heading.getX()); // how far off the line
      double ring = o.hasPriority() ? RING_YIELDING : RING_PRIORITY;
      if (along <= 0 || beside >= ring) continue; // behind, or the line goes clear past it
      double stopAt = hold * Math.sqrt(1 - (beside / ring) * (beside / ring)); // head on: 'hold' away; passing: right alongside
      double fastest = Math.sqrt(2 * BRAKE * Math.max(0, along - stopAt)); // the speed it can still stop from
      if (fastest / speed < scale) {
        scale = fastest / speed;
        if (scale < 0.05 && o.hasPriority()) blocker = o;
      }
    }
    Translation2d here = me.getTranslation();
    if (evading > 0) { // stepping aside so the other robot can get by
      evading--;
      return ChassisSpeeds.fromFieldRelativeSpeeds(evadeX, evadeY, 0, me.getRotation());
    }
    blocked = blocker != null ? blocked + 1 : Math.max(0, blocked - 2);
    if (blocked > GIVE_UP_TICKS && blocker != null) {
      blocked = 0;
      Translation2d n = blocker.at().minus(here);
      n = n.div(Math.max(1e-6, n.getNorm()));
      Translation2d side = new Translation2d(-n.getY(), n.getX());
      double left = AvoidObstacles.gap(here.plus(side.times(1.6))), right = AvoidObstacles.gap(here.minus(side.times(1.6)));
      Translation2d go = (left >= right ? side : side.unaryMinus()).times(0.9).minus(n.times(0.4));
      go = go.div(go.getNorm()).times(EVADE_SPEED);
      evadeX = go.getX();
      evadeY = go.getY();
      evading = EVADE_TICKS;
    }
    // Whatever the path does, never close on another robot inside the keep-clear ring: sliding past it is fine.
    double fx = heading.getX() * speed * scale, fy = heading.getY() * speed * scale;
    boolean limited = scale < 1;
    for (Other o : all) {
      Translation2d to = o.at().minus(me.getTranslation());
      double dist = to.getNorm();
      double ring = o.hasPriority() ? RING_YIELDING : RING_PRIORITY;
      if (dist >= ring + 0.4 || dist < 1e-6) continue;
      double nx = to.getX() / dist, ny = to.getY() / dist;
      double toward = fx * nx + fy * ny;
      double allowed = 2.5 * Math.max(0, dist - ring);
      if (toward > allowed) {
        fx -= nx * (toward - allowed);
        fy -= ny * (toward - allowed);
        limited = true;
      }
    }
    if (!limited) return robotRelative;
    var out = ChassisSpeeds.fromFieldRelativeSpeeds(fx, fy, robotRelative.omegaRadiansPerSecond, me.getRotation());
    return out;
  }
}
