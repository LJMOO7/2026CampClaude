package frc.robot.pathing;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Filesystem;
import frc.robot.Constants;
import frc.robot.field.FieldGame;
import frc.robot.simulation.Traffic;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.PriorityQueue;

/**
 * Finds a route around the field's obstacles on PathPlanner's navigation grid
 * (deploy/pathplanner/navgrid.json), all at once, so the whole drive to the auto's start can
 * be one continuous path (no stop partway).
 */
public final class AutoRoute {
  /** Cells of room a route likes to keep from an obstacle, and what it costs to go without. */
  private static final int CLEAR_CELLS = 7;
  private static final double CROWD_COST = 0.12;

  private final boolean[][] blocked; // [row = y][column = x]
  private final double node;
  private final double bumperReach;

  public AutoRoute(boolean[][] blocked, double nodeSizeMeters) {
    this(blocked, nodeSizeMeters, 0);
  }

  private AutoRoute(boolean[][] blocked, double nodeSizeMeters, double bumperReach) {
    this.blocked = blocked;
    this.node = nodeSizeMeters;
    this.bumperReach = bumperReach;
  }

  /** A driver trip holds heading, so we can exclude cells that clip a rotated bumper. */
  AutoRoute forBumpers(double reach) {
    boolean[][] grid = new boolean[rows()][cols()];
    for (int r = 0; r < rows(); r++) {
      for (int c = 0; c < cols(); c++) {
        grid[r][c] = blocked[r][c] || AvoidObstacles.gap(center(r, c), reach) < 0;
      }
    }
    return new AutoRoute(grid, node, reach);
  }

  public static AutoRoute fromDeploy() throws IOException {
    JsonNode json = new ObjectMapper().readTree(
        new File(Filesystem.getDeployDirectory(), "pathplanner/navgrid.json"));
    JsonNode grid = json.get("grid");
    boolean[][] blocked = new boolean[grid.size()][];
    for (int r = 0; r < grid.size(); r++) {
      blocked[r] = new boolean[grid.get(r).size()];
      for (int c = 0; c < blocked[r].length; c++) {
        // The saved grid draws the Rebuilt field. Another field starts open.
        blocked[r][c] = FieldGame.rebuilt() && grid.get(r).get(c).asBoolean();
      }
    }
    double node = json.get("nodeSizeMeters").asDouble();
    if (FieldGame.rebuilt()) {
      // The depots (against each alliance wall) are drivable: the robot goes straight through them.
      for (double[] depot : new double[][] {{0, 5.9, 1.3, 7.3}, {15.2, 0.75, 16.6, 2.4}}) {
        for (int r = 0; r < blocked.length; r++) {
          for (int c = 0; c < blocked[r].length; c++) {
            double cx = (c + 0.5) * node, cy = (r + 0.5) * node;
            if (cx >= depot[0] && cx <= depot[2] && cy >= depot[1] && cy <= depot[3]) {
              blocked[r][c] = false;
            }
          }
        }
      }
    }
    if (!FieldGame.rebuilt()) {
      blockBoxes(blocked, node);
      return new AutoRoute(blocked, node);
    }
    // The grid leaves a lane behind the red tower at x=16.35, where a robot would overlap
    // the wall. Move that lane to the last usable column, only where the robot actually fits.
    int edge = (int) Math.floor((Constants.Field.LENGTH - Constants.Avoid.ROBOT_RADIUS_METERS) / node);
    for (int r = 0; r < blocked.length; r++) {
      for (int c = edge + 1; c < blocked[r].length; c++) {
        if (!blocked[r][c] && AvoidObstacles.gap(new Translation2d((edge + 0.5) * node, (r + 0.5) * node)) >= 0) {
          blocked[r][edge] = false;
        }
        blocked[r][c] = true;
      }
    }
    openTowers(blocked, node);
    return new AutoRoute(blocked, node);
  }

  /**
   * The grid draws each tower as one solid block, but robots can drive through it: only the
   * upright is in the way. Open the block and leave just the cells the upright runs through.
   */
  private static void openTowers(boolean[][] blocked, double node) {
    for (double[] seg : Constants.AutoStart.towerUprights()) {
      double lo = Math.min(seg[1], seg[3]), hi = Math.max(seg[1], seg[3]);
      double fieldSide = seg[0] < Constants.Field.LENGTH / 2 ? 1 : -1; // which way the open field is
      for (int r = 0; r < blocked.length; r++) {
        double y = (r + 0.5) * node;
        if (y < lo - 0.45 || y > hi + 0.45) continue;
        for (int c = 0; c < blocked[r].length; c++) {
          double along = ((c + 0.5) * node - seg[0]) * fieldSide;
          // Only the front of the tower. The upright's own column and the pocket behind it stay.
          if (along > node / 2 + 0.03 && along <= 1.0) {
            blocked[r][c] = false;
          }
        }
      }
    }
  }

  /** Block every cell an obstacle box touches (a little roomy where the box is turned). */
  private static void blockBoxes(boolean[][] blocked, double node) {
    boolean red = edu.wpi.first.wpilibj.DriverStation.getAlliance()
        .orElse(edu.wpi.first.wpilibj.DriverStation.Alliance.Blue) == edu.wpi.first.wpilibj.DriverStation.Alliance.Red;
    var avoid = new java.util.ArrayList<>(AvoidObstacles.BOXES);
    avoid.addAll(AvoidObstacles.softBoxes(red)); // drivable, but routes keep out
    for (var other : Traffic.others) { // other robots where they are now: plan around them
      avoid.add(new AvoidObstacles.Box(other.at().getX(), other.at().getY(), 0.95, 0.95));
    }
    for (var box : avoid) {
      for (int r = 0; r < blocked.length; r++) {
        for (int c = 0; c < blocked[r].length; c++) {
          double[] p = box.local((c + 0.5) * node, (r + 0.5) * node);
          if (Math.abs(p[0]) <= box.hx() + node * 0.6 && Math.abs(p[1]) <= box.hy() + node * 0.6) {
            blocked[r][c] = true;
          }
        }
      }
    }
  }

  /** True if that field point is on open ground on the grid. */
  public boolean isFree(double x, double y) {
    return free(blocked, x, y);
  }

  /** True if the straight line between the two field points is on open ground. */
  public boolean isClear(Translation2d a, Translation2d b) {
    return lineFree(blocked, a, b);
  }

  /**
   * The final spline may leave grid padding at the robot or enter it at the goal, but cannot
   * cut through it elsewhere. The real obstacles and field walls apply even inside padding.
   */
  boolean isTraversable(List<Pose2d> path) {
    int first = 0, last = path.size() - 1;
    while (first < last && !isFree(path.get(first).getX(), path.get(first).getY())) {
      first++;
    }
    while (last > first && !isFree(path.get(last).getX(), path.get(last).getY())) {
      last--;
    }
    double floor = Math.min(AvoidObstacles.gap(path.get(0).getTranslation(), bumperReach), 0);
    for (int i = 0; i + 1 < path.size(); i++) {
      Translation2d a = path.get(i).getTranslation();
      Translation2d b = path.get(i + 1).getTranslation();
      if (i >= first && i < last && !isClear(a, b)) {
        return false;
      }
      if (!clearOfObstacles(a, b, floor)) {
        return false;
      }
      if (floor < 0 && AvoidObstacles.gap(b, bumperReach) >= 0) {
        floor = 0;
      }
    }
    return true;
  }

  /** Cells from each cell to the nearest blocked one (0 = blocked), capped. */
  private int[][] clearance(boolean[][] grid) {
    int R = rows();
    int C = cols();
    int[][] d = new int[R][C];
    java.util.ArrayDeque<int[]> q = new java.util.ArrayDeque<>();
    for (int r = 0; r < R; r++) {
      for (int c = 0; c < C; c++) {
        // the field's edge counts as blocked
        boolean edge = r == 0 || c == 0 || r == R - 1 || c == C - 1;
        d[r][c] = grid[r][c] ? 0 : (edge ? 1 : Integer.MAX_VALUE);
        if (d[r][c] != Integer.MAX_VALUE) {
          q.add(new int[] {r, c});
        }
      }
    }
    while (!q.isEmpty()) {
      int[] cur = q.poll();
      for (int dr = -1; dr <= 1; dr++) {
        for (int dc = -1; dc <= 1; dc++) {
          int nr = cur[0] + dr;
          int nc = cur[1] + dc;
          if ((dr == 0 && dc == 0) || nr < 0 || nc < 0 || nr >= R || nc >= C) {
            continue;
          }
          if (d[nr][nc] > d[cur[0]][cur[1]] + 1) {
            d[nr][nc] = d[cur[0]][cur[1]] + 1;
            q.add(new int[] {nr, nc});
          }
        }
      }
    }
    return d;
  }

  /** True if the point is on a bump (the ramps either side of a hub). */
  private static boolean onBump(double x, double y) {
    for (double[] b : Constants.AutoStart.bumps()) {
      if (x >= b[0] && x <= b[2] && y >= b[1] && y <= b[3]) {
        return true;
      }
    }
    return false;
  }

  private int rows() { return blocked.length; }
  private int cols() { return blocked[0].length; }
  private int row(double y) { return Math.max(0, Math.min(rows() - 1, (int) Math.floor(y / node))); }
  private int col(double x) { return Math.max(0, Math.min(cols() - 1, (int) Math.floor(x / node))); }

  private boolean free(boolean[][] grid, double x, double y) {
    return x >= 0 && y >= 0 && x < cols() * node && y < rows() * node && !grid[row(y)][col(x)];
  }

  /** Check every cell the segment enters, including short clips across a cell's corner. */
  private boolean lineFree(boolean[][] grid, Translation2d a, Translation2d b) {
    if (!free(grid, a.getX(), a.getY()) || !free(grid, b.getX(), b.getY())) {
      return false;
    }
    int r = row(a.getY()), c = col(a.getX());
    int endR = row(b.getY()), endC = col(b.getX());
    int dr = Integer.compare(endR, r), dc = Integer.compare(endC, c);
    while (r != endR || c != endC) {
      double tx = c == endC ? Double.POSITIVE_INFINITY
          : ((c + (dc > 0 ? 1 : 0)) * node - a.getX()) / (b.getX() - a.getX());
      double ty = r == endR ? Double.POSITIVE_INFINITY
          : ((r + (dr > 0 ? 1 : 0)) * node - a.getY()) / (b.getY() - a.getY());
      if (tx <= ty) {
        c += dc;
      } else {
        r += dr;
      }
      if (grid[r][c]) {
        return false;
      }
    }
    return true;
  }

  /**
   * The route from {@code from} to {@code to}: corner points only, first {@code from}, last
   * {@code to}. {@code keepOut} boxes (opposite corners) are treated as obstacles. Null if
   * there is no way. A padded endpoint connects to a nearby open cell with a clear exit.
   */
  public List<Translation2d> route(Translation2d from, Translation2d to,
      List<Pair<Translation2d, Translation2d>> keepOut) {
    AutoRoute grid = withKeepOut(keepOut);
    var points = grid.cellRoute(from, to);
    return points == null ? null : grid.shortcuts(points);
  }

  /**
   * Like {@link #route(Translation2d, Translation2d, List)}, but a smooth line of closely
   * spaced points, not a few corners: the grid's own path with its staircase rounded off, kept
   * on open ground. Follow it with curvature in mind (slow where it bends).
   */
  public List<Translation2d> smoothRoute(Translation2d from, Translation2d to,
      List<Pair<Translation2d, Translation2d>> keepOut) {
    AutoRoute grid = withKeepOut(keepOut);
    var points = grid.cellRoute(from, to);
    return points == null ? null : grid.smooth(points);
  }

  /** True when y is in a trench lane (outside the bump rows). */
  static boolean inTrenchLane(double y) {
    return y < Constants.AutoStart.TRENCH_LANE_MAX_Y || y > Constants.AutoStart.TRENCH_LANE_MIN_Y_HIGH;
  }

  /** How much longer a route round the bumps may be: far more when both ends are lined up with a trench. */
  static double detourRatio(Translation2d from, Translation2d to) {
    return inTrenchLane(from.getY()) && inTrenchLane(to.getY())
        ? Constants.AutoStart.BUMP_DETOUR_RATIO_LANE
        : Constants.AutoStart.BUMP_DETOUR_RATIO;
  }

  /** The A* route before rounding corners, as a fallback in tight spaces. */
  List<Translation2d> cellRoute(Translation2d from, Translation2d to) {
    boolean startBlocked = !isFree(from.getX(), from.getY());
    boolean endBlocked = !isFree(to.getX(), to.getY());
    int[] g = endBlocked
        ? escapeCell(blocked, to, new int[] {row(from.getY()), col(from.getX())})
        : new int[] {row(to.getY()), col(to.getX())};
    if (g == null) {
      return null;
    }
    int[] s = startBlocked
        ? escapeCell(blocked, from, g)
        : new int[] {row(from.getY()), col(from.getX())};
    if (s == null) {
      return null;
    }
    // Drivers want the trench only when the start and the target both line up with it.
    double trenchCost = inTrenchLane(from.getY()) && inTrenchLane(to.getY()) ? 0 : Constants.AutoStart.TRENCH_COST;
    List<int[]> cells = aStar(blocked, s, g, Constants.AutoStart.BUMP_COST, trenchCost);
    if (cells == null) {
      return null;
    }
    if (bumpsCrossed(cells) > 0) { // prefer round a bump when that is not much longer
      var around = aStar(blocked, s, g, Constants.AutoStart.BOTH_BUMPS_COST, 0); // never cross two bumps: the trench is allowed here
      if (around != null && (bumpsCrossed(around) == 0 && length(around) <= length(cells) * detourRatio(from, to)
          || bumpsCrossed(cells) > 1 && bumpsCrossed(around) < bumpsCrossed(cells))) {
        cells = around;
      }
    }
    List<Translation2d> pts = new ArrayList<>();
    pts.add(from);
    // Retain the exit from padding even if it is also the last open cell.
    for (int i = 0; i < cells.size(); i++) {
      boolean entry = i == 0 && startBlocked;
      boolean exit = i == cells.size() - 1 && endBlocked;
      if (!entry && !exit && (i == 0 || i == cells.size() - 1)) {
        continue;
      }
      pts.add(center(cells.get(i)[0], cells.get(i)[1]));
    }
    pts.add(to);
    return pts;
  }

  private List<Translation2d> shortcuts(List<Translation2d> pts) {
    // Cut out the corners that aren't needed: from each point, jump to the farthest one it
    // can see.
    int[][] room = clearance(blocked);
    List<Translation2d> out = new ArrayList<>();
    int i = 0;
    out.add(pts.get(0));
    while (i < pts.size() - 1) {
      int j = pts.size() - 1;
      while (j > i + 1 && !(isClear(pts.get(i), pts.get(j))
          && roomAlong(room, pts.get(i), pts.get(j)) && !newBump(pts, i, j))) {
        j--;
      }
      out.add(pts.get(j));
      i = j;
    }
    return out;
  }

  /** The first open column by the blue tower is centred 1 cm too close to the field wall. */
  private Translation2d center(int r, int c) {
    double wall = Constants.Avoid.ROBOT_RADIUS_METERS + 0.03;
    return new Translation2d(Math.max(wall, Math.min(Constants.Field.LENGTH - wall, (c + 0.5) * node)),
        (r + 0.5) * node);
  }

  /**
   * True if a shortcut keeps as much room as the route it replaces (up to {@code CLEAR_CELLS}):
   * no cutting a corner close to an obstacle when the route had swung wide of it.
   */
  private boolean roomAlong(int[][] room, Translation2d a, Translation2d b) {
    int want = Math.min(4, Math.min(roomAt(room, a), roomAt(room, b)));
    double length = a.getDistance(b);
    for (double d = 0; d <= length + 1e-9; d += node / 4) {
      var p = a.interpolate(b, length == 0 ? 0 : Math.min(d, length) / length);
      if (roomAt(room, p) < want) {
        return false;
      }
    }
    return true;
  }

  /** How many cells of open ground there are round a point (to the nearest wall or obstacle). */
  public int roomAround(Translation2d p) {
    return roomAt(clearance(blocked), p);
  }

  private int roomAt(int[][] room, Translation2d p) {
    return room[row(p.getY())][col(p.getX())];
  }

  /** The same grid with the {@code keepOut} boxes (opposite corners) blocked too. */
  public AutoRoute withKeepOut(List<Pair<Translation2d, Translation2d>> keepOut) {
    if (keepOut.isEmpty()) {
      return this;
    }
    boolean[][] grid = new boolean[rows()][];
    for (int r = 0; r < rows(); r++) {
      grid[r] = blocked[r].clone();
      for (int c = 0; c < cols(); c++) {
        double x = (c + 0.5) * node;
        double y = (r + 0.5) * node;
        for (var box : keepOut) {
          if (x >= Math.min(box.getFirst().getX(), box.getSecond().getX())
              && x <= Math.max(box.getFirst().getX(), box.getSecond().getX())
              && y >= Math.min(box.getFirst().getY(), box.getSecond().getY())
              && y <= Math.max(box.getFirst().getY(), box.getSecond().getY())) {
            grid[r][c] = true;
          }
        }
      }
    }
    return new AutoRoute(grid, node, bumperReach);
  }

  /**
   * Pulls a line straight, wherever the ground allows (each point toward the middle of its
   * neighbours), but never into the space within {@code keepCells} cells of an obstacle (or the
   * room it had, if it had less). Corners spread into wide arcs; the last {@code fixedTail}
   * points and the first stay put.
   */
  public List<Translation2d> relax(List<Translation2d> line, int fixedTail, int keepCells, int rounds) {
    int[][] room = clearance(blocked);
    List<Translation2d> p = new ArrayList<>(line);
    int last = p.size() - 1 - fixedTail;
    for (int round = 0; round < rounds; round++) {
      boolean moved = false;
      for (int i = 1; i < last; i++) {
        Translation2d mid = p.get(i - 1).interpolate(p.get(i + 1), 0.5);
        Translation2d next = p.get(i).interpolate(mid, 0.5);
        if (next.getDistance(p.get(i)) < 1e-4) {
          continue;
        }
        int want = Math.min(keepCells, roomAt(room, p.get(i)));
        if (free(blocked, next.getX(), next.getY()) && roomAt(room, next) >= want
            && lineFree(blocked, p.get(i - 1), next) && lineFree(blocked, next, p.get(i + 1))) {
          p.set(i, next);
          moved = true;
        }
      }
      if (!moved) {
        break;
      }
    }
    return p;
  }

  /** Rounds the corners of a line, as far as the result stays on open ground. */
  public List<Translation2d> smooth(List<Translation2d> pts) {
    return smoothed(blocked, pts);
  }

  /** Rounds the corners of a polyline (Chaikin), as far as the result stays on open ground. */
  private List<Translation2d> smoothed(boolean[][] grid, List<Translation2d> pts) {
    int[][] room = clearance(grid);
    // the grid's path is a staircase of 0.3 m steps: first drop the points that lie on a line
    List<Translation2d> cur = new ArrayList<>(pts);
    for (int round = 0; round < 3; round++) {
      List<Translation2d> next = new ArrayList<>();
      next.add(cur.get(0));
      for (int i = 0; i < cur.size() - 1; i++) {
        Translation2d a = cur.get(i);
        Translation2d b = cur.get(i + 1);
        next.add(a.interpolate(b, 0.25));
        next.add(a.interpolate(b, 0.75));
      }
      next.add(cur.get(cur.size() - 1));
      boolean ok = true;
      for (int i = 0; i < next.size() - 1 && ok; i++) {
        ok = lineFree(grid, next.get(i), next.get(i + 1)) && roomAt(room, next.get(i)) >= 1;
      }
      if (!ok) {
        break;
      }
      cur = next;
    }
    return cur;
  }

  /** Distance from a point to a segment. */
  private static double distanceToSegment(double px, double py, double[] seg) {
    double dx = seg[2] - seg[0];
    double dy = seg[3] - seg[1];
    double len2 = dx * dx + dy * dy;
    double t = len2 == 0 ? 0 : Math.max(0, Math.min(1, ((px - seg[0]) * dx + (py - seg[1]) * dy) / len2));
    return Math.hypot(px - (seg[0] + t * dx), py - (seg[1] + t * dy));
  }

  /** True if driving straight from a to b stays clear of the tower's uprights. */
  private static boolean clearOfUprights(Translation2d a, Translation2d b) {
    double length = a.getDistance(b);
    for (double d = 0; d <= length + 1e-9; d += 0.05) {
      double t = length == 0 ? 0 : Math.min(d, length) / length;
      var p = a.interpolate(b, t);
      for (double[] seg : Constants.AutoStart.towerUprights()) {
        if (distanceToSegment(p.getX(), p.getY(), seg) < Constants.AutoStart.UPRIGHT_CLEARANCE_METERS) {
          return false;
        }
      }
    }
    return true;
  }

  /** How much deeper than where it starts the way out of an obstacle may go (metres). */
  private static final double ESCAPE_SLACK_METERS = 0.05;

  /**
   * True if driving straight from a to b never comes closer to a real obstacle or wall than
   * {@code floor} (a gap, as {@link AvoidObstacles#gap}: robot's edge to the obstacle).
   */
  private boolean clearOfObstacles(Translation2d a, Translation2d b, double floor) {
    int steps = Math.max(1, (int) Math.ceil(a.getDistance(b) / 0.025));
    for (int i = 0; i <= steps; i++) {
      if (AvoidObstacles.gap(a.interpolate(b, (double) i / steps), bumperReach) < floor - 1e-9) {
        return false;
      }
    }
    return true;
  }

  /**
   * The open cell to leave an obstacle by: not through a tower upright (the way out of the
   * space between an upright and the wall is along it, round one end), and of the ways out
   * that are close, the one that gives the shortest trip on to {@code goal}.
   */
  private int[] escapeCell(boolean[][] grid, Translation2d from, int[] goal) {
    record Candidate(int[] cell, double dist) {}
    List<Candidate> found = new ArrayList<>();
    double nearest = Double.MAX_VALUE;
    // The robot may start touching an obstacle (the grid pads them), but the way out must never
    // go deeper into one: not through a trench wall to the lane on its far side.
    double startGap = AvoidObstacles.gap(from, bumperReach);
    // Padded but not touching: keep a few cm off the obstacle on the way out, not a graze.
    double floor = startGap < 0 ? startGap - ESCAPE_SLACK_METERS : Math.min(startGap, 0.05);
    for (int r = 0; r < rows(); r++) {
      for (int c = 0; c < cols(); c++) {
        if (grid[r][c]) {
          continue;
        }
        var center = center(r, c);
        double dist = center.getDistance(from);
        if (dist < nearest + node / 2 && clearOfUprights(from, center) && clearOfObstacles(from, center, floor)) {
          found.add(new Candidate(new int[] {r, c}, dist));
          nearest = Math.min(nearest, dist);
        }
      }
    }
    // Get out of padding promptly. A far-away exit can otherwise win by a few centimetres
    // of overall length and leave the robot skimming a wall for metres.
    final double limit = nearest + node / 2;
    found.removeIf(f -> f.dist() > limit);
    found.sort(java.util.Comparator.comparingDouble(Candidate::dist));
    int[] best = null;
    double bestTotal = Double.MAX_VALUE;
    for (int i = 0; i < Math.min(found.size(), 60); i++) {
      var cand = found.get(i);
      if (grid[goal[0]][goal[1]]) {
        return cand.cell();
      }
      var cells = aStar(grid, cand.cell(), goal, Constants.AutoStart.BUMP_COST);
      if (cells == null) {
        continue;
      }
      double length = 0;
      for (int k = 1; k < cells.size(); k++) {
        length += Math.hypot(cells.get(k)[0] - cells.get(k - 1)[0], cells.get(k)[1] - cells.get(k - 1)[1]) * node;
      }
      if (cand.dist() + length < bestTotal) {
        bestTotal = cand.dist() + length;
        best = cand.cell();
      }
    }
    return best;
  }

  private static double length(List<int[]> cells) {
    double total = 0;
    for (int i = 1; i < cells.size(); i++) {
      total += Math.hypot(cells.get(i)[0] - cells.get(i - 1)[0], cells.get(i)[1] - cells.get(i - 1)[1]);
    }
    return total;
  }

  /** True if cutting straight from point i to j drives over a bump the longer way round did not. */
  private boolean newBump(List<Translation2d> pts, int i, int j) {
    return overBump(pts.get(i), pts.get(j)) && !overBump(pts, i, j);
  }

  private boolean overBump(List<Translation2d> pts, int i, int j) {
    for (int k = i; k < j; k++) {
      if (overBump(pts.get(k), pts.get(k + 1))) return true;
    }
    return false;
  }

  boolean overBump(Translation2d a, Translation2d b) {
    int steps = (int) Math.ceil(a.getDistance(b) / 0.1);
    for (int i = 0; i <= steps; i++) {
      Translation2d p = a.interpolate(b, steps == 0 ? 0 : (double) i / steps);
      if (onBump(p.getX(), p.getY())) return true;
    }
    return false;
  }

  private boolean onSameBump(int[] a, int[] b) {
    double ax = (a[1] + 0.5) * node, ay = (a[0] + 0.5) * node, bx = (b[1] + 0.5) * node, by = (b[0] + 0.5) * node;
    for (double[] k : Constants.AutoStart.bumps()) {
      if (ax >= k[0] && ax <= k[2] && ay >= k[1] && ay <= k[3] && bx >= k[0] && bx <= k[2] && by >= k[1] && by <= k[3]) return true;
    }
    return false;
  }

  /** How many separate bumps the cell route drives onto (not counting one it ends on). */
  private int bumpsCrossed(List<int[]> cells) {
    int count = 0;
    boolean on = false;
    int[] last = cells.get(cells.size() - 1);
    for (int[] cell : cells) {
      if (onSameBump(cell, last)) continue; // ending on a bump is the destination's business
      boolean now = onBump((cell[1] + 0.5) * node, (cell[0] + 0.5) * node);
      if (now && !on) count++;
      on = now;
    }
    return count;
  }

  /** True in a trench lane under the field's bump structures (Rebuilt only). */
  private static boolean onTrench(double x, double y) {
    var bumps = Constants.AutoStart.bumps();
    if (bumps.length == 0 || !inTrenchLane(y)) return false;
    for (double[] b : bumps) {
      if (x >= b[0] && x <= b[2]) return true;
    }
    return false;
  }

  /**
   * Drivers take the bump on the side of the field the straight line between the ends crosses:
   * the extra cost of a bump on the other side of the field's middle.
   */
  private double wrongSideBump(double x, double y, int[] s, int[] g) {
    double sx = (s[1] + 0.5) * node, sy = (s[0] + 0.5) * node, gx = (g[1] + 0.5) * node, gy = (g[0] + 0.5) * node;
    for (double[] b : Constants.AutoStart.bumps()) {
      if (x >= b[0] && x <= b[2] && y >= b[1] && y <= b[3]) {
        double bx = (b[0] + b[2]) / 2;
        double lineY = Math.abs(gx - sx) < 1e-6 ? (sy + gy) / 2 : sy + (gy - sy) * (bx - sx) / (gx - sx);
        boolean lineLow = lineY < Constants.AutoStart.FIELD_MID_Y;
        boolean bumpLow = (b[1] + b[3]) / 2 < Constants.AutoStart.FIELD_MID_Y;
        return lineLow == bumpLow ? 0 : Constants.AutoStart.WRONG_SIDE_BUMP_COST;
      }
    }
    return 0;
  }

  private List<int[]> aStar(boolean[][] grid, int[] s, int[] g, double bumpCost) {
    return aStar(grid, s, g, bumpCost, 0);
  }

  private List<int[]> aStar(boolean[][] grid, int[] s, int[] g, double bumpCost, double trenchCost) {
    int[][] clear = clearance(grid);
    int R = rows();
    int C = cols();
    double[][] cost = new double[R][C];
    for (double[] row : cost) {
      java.util.Arrays.fill(row, Double.MAX_VALUE);
    }
    int[][][] from = new int[R][C][];
    PriorityQueue<double[]> open = new PriorityQueue<>((a, b) -> Double.compare(a[0], b[0]));
    cost[s[0]][s[1]] = 0;
    open.add(new double[] {Math.hypot(g[0] - s[0], g[1] - s[1]), s[0], s[1]});
    while (!open.isEmpty()) {
      double[] cur = open.poll();
      int r = (int) cur[1];
      int c = (int) cur[2];
      if (r == g[0] && c == g[1]) {
        List<int[]> path = new ArrayList<>();
        for (int[] p = g; p != null; p = from[p[0]][p[1]]) {
          path.add(p);
        }
        Collections.reverse(path);
        return path;
      }
      for (int dr = -1; dr <= 1; dr++) {
        for (int dc = -1; dc <= 1; dc++) {
          int nr = r + dr;
          int nc = c + dc;
          if ((dr == 0 && dc == 0) || nr < 0 || nc < 0 || nr >= R || nc >= C || grid[nr][nc]) {
            continue;
          }
          if (dr != 0 && dc != 0 && (grid[r + dr][c] || grid[r][c + dc])) {
            continue; // no squeezing between two corners
          }
          // keep to open ground: stepping next to an obstacle costs extra, so routes swing wide
          double crowd = Math.max(0, CLEAR_CELLS - clear[nr][nc]) * CROWD_COST;
          // a bump can be driven over, but slowly and roughly: only worth it for a big saving
          double bump = onBump((nc + 0.5) * node, (nr + 0.5) * node) ? bumpCost : 0;
          double trench = trenchCost > 0 && onTrench((nc + 0.5) * node, (nr + 0.5) * node) ? trenchCost : 0;
          if (trenchCost > 0 && onBump((nc + 0.5) * node, (nr + 0.5) * node)) {
            trench += wrongSideBump((nc + 0.5) * node, (nr + 0.5) * node, s, g);
          }
          double next = cost[r][c] + Math.hypot(dr, dc) * (1 + crowd + bump + trench);
          if (next < cost[nr][nc]) {
            cost[nr][nc] = next;
            from[nr][nc] = new int[] {r, c};
            open.add(new double[] {next + Math.hypot(g[0] - nr, g[1] - nc), nr, nc});
          }
        }
      }
    }
    return null;
  }
}
