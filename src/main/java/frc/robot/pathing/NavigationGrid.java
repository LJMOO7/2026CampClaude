package frc.robot.pathing;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Filesystem;
import frc.robot.Constants;
import frc.robot.field.FieldGame;
import frc.robot.simulation.Traffic;
import java.io.File;
import java.io.IOException;

/** Load the selected field and compute obstacle clearance on the planner grid. */
final class NavigationGrid {
  private NavigationGrid() {}

  static AutoRoute fromDeploy() throws IOException {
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

  /** Cells from each cell to the nearest blocked one (0 = blocked), capped. */
  static int[][] clearance(boolean[][] grid) {
    int R = grid.length;
    int C = grid[0].length;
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
}
