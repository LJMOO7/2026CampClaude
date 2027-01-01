package frc.robot.pathing;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import java.util.ArrayList;
import java.util.List;

/** Shape paths around obstacles, then simplify and resample the resulting polylines. */
final class RouteSmoothing {
  private RouteSmoothing() {}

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

  static boolean allFree(AutoRoute grid, List<Translation2d> line) {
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
      if (i == 0 || i == n - 1 || !(AutoStart.tightSpot(here) || AutoStart.tightSpot(here.plus(new Translation2d(0.9, 0)))
          || AutoStart.tightSpot(here.minus(new Translation2d(0.9, 0))))) {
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

  static List<Translation2d> chaikin(List<Translation2d> line, int passes) {
    for (int pass = 0; pass < passes; pass++) {
      line = chaikin(line);
    }
    return line;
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
          && !(tightEnds && RouteGeometry.clearBetweenEnds(grid, route.get(i), route.get(j), 0))) {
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
      addCurve(out, start, control, end);
    }
    out.add(poly.get(poly.size() - 1));
    return out;
  }

  /** Adds 9 points along the quadratic Bezier curve from {@code start} to {@code end}. */
  static void addCurve(List<Translation2d> out, Translation2d start, Translation2d control, Translation2d end) {
    for (int k = 0; k <= 8; k++) {
      double t = k / 8.0;
      out.add(start.times((1 - t) * (1 - t)).plus(control.times(2 * t * (1 - t))).plus(end.times(t * t)));
    }
  }

  /**
   * The few anchor points a line really needs, the way a drawn path has: a point only where
   * the line bends (more than 4 cm off a straight run), and at least one every 2 m so the curve
   * between two anchors can't wander. The route curves a smooth Bezier between anchors, so a run
   * of dozens of nearby points (each a small correction) becomes one clean sweep.
   */
  static List<Translation2d> sparse(List<Translation2d> line) {
    // a smooth line first, so the few anchors sit on a curve, not at corners
    var dense = resample(chaikin(line, 3), 0.1);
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

  /** Points along the line, this far apart (the last one is kept). */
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
}
