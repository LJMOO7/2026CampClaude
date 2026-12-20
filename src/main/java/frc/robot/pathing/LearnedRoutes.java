package frc.robot.pathing;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import frc.robot.field.FieldGame;
import java.util.ArrayList;
import java.util.List;

/** Try driver-drawn corrections and their field symmetries before planning a fresh route. */
final class LearnedRoutes {
  private LearnedRoutes() {}

  private static List<double[][]> corrections; // {target, line points...} drawn by hand on the pather page

  private static synchronized List<double[][]> corrections() {
    if (corrections == null) {
      corrections = new ArrayList<>();
      try {
        var json = new com.fasterxml.jackson.databind.ObjectMapper().readTree(
            new java.io.File(edu.wpi.first.wpilibj.Filesystem.getDeployDirectory(), "pather/corrections.json"));
        for (var row : json) {
          if (!row.get("game").asText().equals(FieldGame.rebuilt() ? "Rebuilt" : "")) {
            continue;
          }
          var line = row.get("line");
          double[][] pts = new double[line.size() + 1][];
          pts[0] = new double[] {row.get("target").get(0).asDouble(), row.get("target").get(1).asDouble()};
          for (int i = 0; i < line.size(); i++) {
            pts[i + 1] = new double[] {line.get(i).get(0).asDouble(), line.get(i).get(1).asDouble()};
          }
          corrections.add(pts);
        }
      } catch (java.io.IOException | RuntimeException e) {
        // no corrections saved: the planner works as usual
      }
    }
    return corrections;
  }

  private static List<double[][]> variants;

  /**
   * Each hand-drawn line also serves the same trip the other way round, and the same trip on the
   * other side of the field (the field is the same turned half a circle), so one correction fixes up to four paths.
   */
  private static synchronized List<double[][]> correctionVariants() {
    if (variants == null) {
      variants = new ArrayList<>();
      for (var c : corrections()) {
        for (int turned = 0; turned < 2; turned++) {
          for (int reversed = 0; reversed < 2; reversed++) {
            int n = c.length - 1; // line points c[1..n], ending at the target c[0]
            double[][] out = new double[c.length][];
            for (int i = 0; i < n; i++) {
              var src = c[1 + (reversed == 1 ? n - 1 - i : i)];
              out[1 + i] = turned == 1
                  ? new double[] {Constants.AutoStart.FIELD_MAX_X - src[0], FIELD_HEIGHT - src[1]}
                  : src.clone();
            }
            out[0] = out[n].clone(); // the target is where the line ends
            variants.add(out);
          }
        }
      }
    }
    return variants;
  }

  private static final double FIELD_HEIGHT = 8.052;

  /**
   * A route drawn by hand on the pather page for a trip like this one (same target, a start close
   * to where that one began): drive that line instead of the planner's. Null if none fits.
   */
  private static boolean clearOfHitboxes(PathPlannerPath path, Translation2d start, Translation2d end) {
    double reach = AvoidObstacles.bumperReach(Rotation2d.kZero);
    for (var pose : path.getPathPoses()) {
      var p = pose.getTranslation();
      // the robot may stand in the padding at either end, and the last stretch is a point's own business
      if (p.getDistance(start) > 0.8 && p.getDistance(end) > 0.8 && AvoidObstacles.gap(p, reach) < -0.03) {
        return false;
      }
    }
    return true;
  }

  static PathPlannerPath learnedRoute(AutoRoute grid, Pose2d robot, Translation2d target,
      PathConstraints constraints) {
    for (var c : correctionVariants()) {
      var end = new Translation2d(c[0][0], c[0][1]);
      var begin = new Translation2d(c[1][0], c[1][1]);
      if (end.getDistance(target) > 0.6 || begin.getDistance(robot.getTranslation()) > 1.0) {
        continue;
      }
      List<Translation2d> line = new ArrayList<>();
      line.add(robot.getTranslation());
      for (int i = 2; i < c.length - 1; i++) {
        var p = new Translation2d(c[i][0], c[i][1]);
        if (p.getDistance(robot.getTranslation()) > 0.5 && p.getDistance(target) > 0.5) {
          // a dot dragged into a wall or post is nudged to the nearest spot the robot fits
          var fit = AutoStart.nearestReachable(p, Rotation2d.kZero);
          line.add(fit == null ? p : fit);
        }
      }
      line.add(target);
      // Your line, lightly rounded, if it keeps clear of every hitbox; otherwise the planner's route.
      var drawn = line;
      line = RouteSmoothing.simplify(line, 0.12); // the straight runs you drew, without the dots in between
      var smooth = line;
      for (int pass = 0; pass < 3; pass++) {
        smooth = RouteSmoothing.chaikin(smooth);
      }
      PathPlannerPath path = null;
      // Your line, rounded, if the squared-up robot clears every hitbox along it (checked on the
      // exact obstacle shapes, not the planner's grid cells); else the line as drawn; else the planner.
      // Smoothest first: your straight runs with the hand wobble taken out, then rounded into long curves.
      List<List<Translation2d>> drawings = new ArrayList<>();
      for (double tol : new double[] {0.6, 0.4, 0.25}) {
        var calm = RouteSmoothing.simplify(drawn, tol);
        for (int pass = 0; pass < 5; pass++) {
          calm = RouteSmoothing.chaikin(calm);
        }
        drawings.add(calm);
      }
      drawings.addAll(List.of(smooth, line, drawn));
      for (var drawing : drawings) {
        var candidate = RouteSpline.spline(RouteSmoothing.sparse(drawing),
            new Pose2d(target, AutoStart.arrivalHeading(target, robot.getRotation())), null, constraints);
        if (clearOfHitboxes(candidate, robot.getTranslation(), target)
            || grid.forBumpers(AutoStart.pointReach(Rotation2d.kZero)).isTraversable(candidate.getPathPoses())) {
          path = candidate;
          break;
        }
      }
      if (path != null) {
        return path;
      }
    }
    return null;
  }
}
