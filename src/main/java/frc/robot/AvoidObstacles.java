package frc.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.List;

/**
 * Active avoidance for auto corrections and driver-selected paths. Every cycle it
 * runs a few small look-aheads of where the robot will be if it keeps its commanded velocity,
 * and wherever one of them ends too close to the hub, a trench block, a tower upright or a
 * wall it takes away the part of the velocity that is heading into it. The robot then slides
 * along the obstacle instead of hitting it, and brakes early enough to stop short of it.
 */
public final class AvoidObstacles {
  /** A box: centre and half sizes, in field metres. */
  public record Box(double cx, double cy, double hx, double hy, double degrees) {
    public Box(double cx, double cy, double hx, double hy) {
      this(cx, cy, hx, hy, 0);
    }

    /** The point in the box's own frame (centre at 0, turned square to the axes). */
    double[] local(double x, double y) {
      double t = Math.toRadians(-degrees);
      double dx = x - cx, dy = y - cy;
      return new double[] {dx * Math.cos(t) - dy * Math.sin(t), dx * Math.sin(t) + dy * Math.cos(t)};
    }

    /** A direction in the box's frame turned back to the field's. */
    double[] toField(double nx, double ny) {
      double t = Math.toRadians(degrees);
      return new double[] {nx * Math.cos(t) - ny * Math.sin(t), nx * Math.sin(t) + ny * Math.cos(t)};
    }
  }

  private static final double FIELD_X = 16.541;
  private static final double FIELD_Y = 8.052;
  private static final double HUB_HALF = 0.597; // 47 in square
  private static final double TRENCH_HALF_X = 0.60; // measured off the field image (the block is 4.02..5.22 m)
  private static final double TRENCH_HALF_Y = 0.152;
  private static final double POST_MARGIN = 0.06;
  private static final double UPRIGHT_HALF_X = 0.0254; // 2 in x 47 in
  private static final double UPRIGHT_HALF_Y = 0.45; // the tower's rails, measured off the field image

  private static final List<Box> FIXED = List.of(
      new Box(4.6255, 4.0345, HUB_HALF, HUB_HALF),
      new Box(11.915, 4.0345, HUB_HALF, HUB_HALF),
      new Box(4.625, 1.432, TRENCH_HALF_X, TRENCH_HALF_Y),
      new Box(4.625, 6.638, TRENCH_HALF_X, TRENCH_HALF_Y),
      new Box(11.915, 1.432, TRENCH_HALF_X, TRENCH_HALF_Y),
      new Box(11.915, 6.638, TRENCH_HALF_X, TRENCH_HALF_Y),
      new Box(1.05, 3.756, UPRIGHT_HALF_X, UPRIGHT_HALF_Y),
      new Box(15.48, 4.332, UPRIGHT_HALF_X, UPRIGHT_HALF_Y));

  public static volatile List<Box> BOXES = boxes(FieldGame.name());

  /** Re-read the obstacles after the field changed (FieldGame.set). */
  public static void refresh() {
    BOXES = boxes(FieldGame.name());
  }

  /** The obstacles of one game's field: Crescendo's stage pads, or Rebuilt's hubs, trenches and uprights. */
  static List<Box> boxes(String game) {
    String g = game.toLowerCase();
    if (g.contains("rebuilt")) {
      return FIXED;
    }
    if (g.contains("reefscape")) {
      var all = new java.util.ArrayList<Box>(reefscape());
      for (double[] reef : REEFS) {
        for (double deg : new double[] {0, 60, 120}) {
          all.add(new Box(reef[0], reef[1], 0.84, 0.485, deg)); // three rectangles make the hexagon
        }
      }
      return List.copyOf(all);
    }
    if (!g.contains("crescendo")) {
      return List.of(); // a field with no obstacle data
    }
    // Crescendo: the grey square pad at the end of each stage beam, turned to match the image.
    var all = new java.util.ArrayList<Box>();
    double half = Constants.Field.STAGE_LEG_SIZE / 2;
    for (double[] leg : Constants.Field.STAGE_LEGS) {
      all.add(new Box(leg[0], leg[1], half, half, leg[2]));
    }
    // Each alliance's speaker (a block and two slanted flanks that together make the trapezoid) and the slanted source in the
    // bottom corner, measured off the field image. Listed for the blue end, mirrored for red.
    double[][] ends = {
      {0.2, 5.545, 0.7, 0.515, 0}, // speaker block (runs behind the wall so nothing can squeeze through)
      {0.225, 5.93, 0.52, 0.45, -30}, // upper slanted flank: its field-side edge is the slant; the rest is behind it
      {0.225, 5.16, 0.52, 0.45, 30}, // lower slanted flank
      {0.739, 0.296, 1.008, 0.30, -30.2}, // source
    };
    for (double[] e : ends) {
      all.add(new Box(e[0], e[1], e[2], e[3], e[4]));
      all.add(new Box(FIELD_X - e[0], e[1], e[2], e[3], -e[4]));
    }
    return List.copyOf(all);
  }

  /**
   * Reefscape's rectangular obstacles, measured off the field render (17.55 x 8.05 m): the
   * connector between the barges and the four slanted coral stations (the reefs are hexagons, {@link #REEFS}).
   */
  /** Reefscape's reef centres; each is a regular hexagon, point up, REEF_RADIUS from centre to corner. */
  static final double[][] REEFS = {{4.48, 4.03}, {13.07, 4.03}};

  static final double REEF_RADIUS = 0.97;

  static List<Box> reefscape() {
    var all = new java.util.ArrayList<Box>();
    all.add(new Box(8.79, 4.03, 0.175, 0.175, 0)); // the square between the two barges (the barges are not obstacles)
    // Coral stations: the slanted walls in the four corners, thickened outward.
    for (double[] st : new double[][] {{0, 6.80, 1.68, 8.05}, {17.55, 6.80, 15.87, 8.05},
        {0, 1.25, 1.68, 0}, {17.55, 1.25, 15.87, 0}}) {
      double dx = st[2] - st[0], dy = st[3] - st[1], len = Math.hypot(dx, dy);
      double nx = -dy / len, ny = dx / len;
      if ((st[0] + st[2]) / 2 - 8.775 > 0 ? nx < 0 : nx > 0) { nx = -nx; ny = -ny; } // point out of the field
      all.add(new Box((st[0] + st[2]) / 2 + nx * 0.4, (st[1] + st[3]) / 2 + ny * 0.4, len / 2, 0.4,
          Math.toDegrees(Math.atan2(dy, dx))));
    }
    return List.copyOf(all);
  }

  /** Reefscape's barges: driving through the other alliance's is a penalty. Blue's is the high-Y one. */
  static final Box BLUE_BARGE = new Box(8.774, 6.11, 0.59, 1.947, 0);
  static final Box RED_BARGE = new Box(8.774, 1.946, 0.59, 1.947, 0);

  /**
   * Places a robot may drive through but a planned route must stay out of: Reefscape's opposing
   * alliance's barge. Not solid in the sim and not part of the driver's obstacle assist.
   */
  static List<Box> softBoxes(boolean redAlliance) {
    if (!FieldGame.reefscape()) return List.of();
    return List.of(redAlliance ? BLUE_BARGE : RED_BARGE);
  }

  /** Centre to corner of the bumpered robot: the furthest any part of it reaches at any heading. */
  private static final double CORNER_REACH =
      Math.hypot(Constants.ROBOT_LENGTH_WITH_BUMPERS, Constants.ROBOT_WIDTH_WITH_BUMPERS) / 2;

  private AvoidObstacles() {}

  /**
   * Distance from the robot's centre to the nearest obstacle or wall, minus the robot's
   * radius: below zero means touching.
   */
  public static double gap(Translation2d pos) {
    return gap(pos, 0);
  }

  /** Half the bounding square at a fixed heading, including the exposed bumper corners. */
  static double bumperReach(Rotation2d heading) {
    return Math.max(Constants.ROBOT_LENGTH_WITH_BUMPERS, Constants.ROBOT_WIDTH_WITH_BUMPERS)
        * (Math.abs(heading.getCos()) + Math.abs(heading.getSin())) / 2;
  }

  /** Cheap enough to check every few cm of a candidate route. No lists of contact normals. */
  static double gap(Translation2d pos, double bumperReach) {
    double x = pos.getX(), y = pos.getY();
    double radius = Constants.Avoid.ROBOT_RADIUS_METERS;
    double best = Math.min(Math.min(x, FIELD_X - x), Math.min(y, FIELD_Y - y))
        - Math.max(radius, bumperReach);
    for (Box b : BOXES) {
      double[] p = b.local(x, y);
      double dx = Math.abs(p[0]) - b.hx, dy = Math.abs(p[1]) - b.hy;
      double face = Math.max(dx, dy);
      double distance = dx > 0 && dy > 0 ? Math.hypot(dx, dy) : face;
      // bumperReach is for the robot's heading in the field's frame. A box turned off the axes meets
      // the robot at another angle, so use the corner-to-centre distance, the worst case for any heading.
      double reach = bumperReach > 0 && b.degrees % 90 != 0 ? Math.max(bumperReach, CORNER_REACH) : bumperReach;
      // A thin post can't be grazed: a few cm of tracking error puts the robot's edge on it.
      double pad = b.hx < 0.1 && b.hy > 0.3 ? POST_MARGIN : 0;
      best = Math.min(best, Math.min(distance - radius, face - reach) - pad);
    }
    return best;
  }

  /** Every obstacle and wall as {distance, normal x, normal y} (normal points away from it). */
  private static List<double[]> all(Translation2d pos) {
    var out = new java.util.ArrayList<double[]>();
    for (Box b : BOXES) {
      double[] p = b.local(pos.getX(), pos.getY());
      double dx = Math.abs(p[0]) - b.hx;
      double dy = Math.abs(p[1]) - b.hy;
      double d, nx, ny;
      if (dx > 0 || dy > 0) {
        double ox = Math.max(dx, 0);
        double oy = Math.max(dy, 0);
        d = Math.hypot(ox, oy);
        nx = Math.signum(p[0]) * ox / d;
        ny = Math.signum(p[1]) * oy / d;
      } else if (dx > dy) { // inside: leave by the nearest face
        d = dx;
        nx = Math.signum(p[0]);
        ny = 0;
      } else {
        d = dy;
        nx = 0;
        ny = Math.signum(p[1]);
      }
      double[] n = b.toField(nx, ny);
      out.add(new double[] {d, n[0], n[1]});
    }
    out.add(new double[] {pos.getX(), 1, 0});
    out.add(new double[] {FIELD_X - pos.getX(), -1, 0});
    out.add(new double[] {pos.getY(), 0, 1});
    out.add(new double[] {FIELD_Y - pos.getY(), 0, -1});
    return out;
  }

  /**
   * The velocity (field relative, m/s) to drive instead of {@code v}, so the robot at
   * {@code pos} doesn't run into anything. It leaves the planned route alone unless the
   * robot could no longer stop short of something: for each obstacle it looks ahead along
   * the velocity (a small simulation of braking at {@code BRAKE_DECEL}) and only takes out
   * the part of the speed heading into that obstacle that the remaining gap can't absorb.
   * Driving past or along an obstacle is untouched.
   */
  public static Translation2d adjust(Translation2d pos, Translation2d v) {
    double vx = v.getX();
    double vy = v.getY();
    double r = Constants.Avoid.ROBOT_RADIUS_METERS;
    double speed = Math.hypot(vx, vy);
    if (speed > 1e-6) {
      // Small simulation: keep going at this velocity until it would have stopped (braking
      // at BRAKE_DECEL). Does that path come within the robot's radius of anything?
      double stopDistance = speed * speed / (2 * Constants.Avoid.BRAKE_DECEL) + 0.1;
      boolean collision = false;
      for (double d = 0; d <= stopDistance; d += 0.05) {
        var at = new Translation2d(pos.getX() + vx / speed * d, pos.getY() + vy / speed * d);
        if (gap(at) < 0) {
          collision = true;
          break;
        }
      }
      if (collision) {
        // It would hit: take out the part of the speed heading into each thing the gap
        // can't absorb. (A planned route that passes by with room is left alone.)
        for (double[] o : all(pos)) {
          double gap = o[0] - r;
          double closing = -(vx * o[1] + vy * o[2]);
          if (gap > Constants.Avoid.LOOK_RANGE_METERS || closing <= 0) {
            continue;
          }
          double allowed = Math.sqrt(2 * Constants.Avoid.BRAKE_DECEL * Math.max(0, gap));
          if (closing > allowed) {
            vx += o[1] * (closing - allowed);
            vy += o[2] * (closing - allowed);
          }
        }
      }
    }
    // Already touching: move out, at least a little.
    for (double[] o : all(pos)) {
      double overlap = r - o[0];
      if (overlap > 0) {
        double out = vx * o[1] + vy * o[2];
        double wanted = Math.min(Constants.Avoid.MAX_PUSH_OUT_MPS, overlap * 4);
        if (out < wanted) {
          vx += o[1] * (wanted - out);
          vy += o[2] * (wanted - out);
        }
      }
    }
    return new Translation2d(vx, vy);
  }
}
