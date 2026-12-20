package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import java.util.List;
import org.junit.jupiter.api.Test;

class AutoRouteTest {
  private static final Pose2d START = new Pose2d(4.43, 7.44, Rotation2d.fromDegrees(-90));
  private static final Rotation2d TRAVEL = Rotation2d.kZero; // the sweep leaves along +x
  private static final double[][] SPOTS = {
      {6.5, 1.5}, {3.0, 1.0}, {8.0, 4.0}, {14.0, 3.0}, {15.5, 7.5}, {1.0, 7.5}, {9.0, 7.5}, {2.0, 4.0}};

  private static void assertPolylineOpen(AutoRoute grid, List<Translation2d> pts) {
    for (int i = 0; i < pts.size() - 1; i++) {
      for (double t = 0; t <= 1; t += 0.02) {
        var p = pts.get(i).interpolate(pts.get(i + 1), t);
        // a robot standing in the padding along a wall has to drive out of it
        if (p.getDistance(pts.get(0)) < 0.6) {
          continue;
        }
        assertTrue(grid.isFree(p.getX(), p.getY()), "route crosses an obstacle near " + p);
      }
    }
  }

  @Test
  void routesFromAnywhereStayOnOpenGroundAndComeInFromBehindTheStart() throws Exception {
    var grid = AutoRoute.fromDeploy();
    for (double[] spot : SPOTS) {
      var from = new Translation2d(spot[0], spot[1]);
      var lead = START.getTranslation().minus(new Translation2d(Constants.AutoStart.LEAD_IN_METERS, TRAVEL));
      var route = grid.route(from, lead, List.of(AutoStart.keepOutAhead(START, TRAVEL)));
      assertNotNull(route, "a route from " + from);
      assertPolylineOpen(grid, route);
      for (var p : route) {
        // never through the box over the first stretch of the path
        var box = AutoStart.keepOutAhead(START, TRAVEL);
        boolean inBox = p.getX() >= Math.min(box.getFirst().getX(), box.getSecond().getX())
            && p.getX() <= Math.max(box.getFirst().getX(), box.getSecond().getX())
            && p.getY() >= Math.min(box.getFirst().getY(), box.getSecond().getY())
            && p.getY() <= Math.max(box.getFirst().getY(), box.getSecond().getY());
        assertTrue(!inBox, "route corner " + p + " is in the keep-out box");
      }
    }
  }

  @Test
  void startPathsJoinMovingFromBehindAndStopWhenApproachingAgainstTravel() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var constraints = new PathConstraints(4, 4, 6, 12);
    for (double[] spot : SPOTS) {
      var robot = new Pose2d(spot[0], spot[1], Rotation2d.kZero);
      var path = AutoStart.routeToStart(grid, robot, START, TRAVEL, constraints);
      assertNotNull(path, "a path from " + spot[0] + "," + spot[1]);
      assertEquals(robot.getX(), path.getPoint(0).position.getX(), 1e-6);
      var last = path.getPoint(path.numPoints() - 1).position;
      assertEquals(0, last.getDistance(START.getTranslation()), 0.05);
      // In this narrow +X trench, approaching from the opposite end requires a stop or a
      // long detour around the hub. Only those entering from behind can carry speed through.
      boolean moving = robot.getX() < START.getX();
      assertEquals(moving ? Constants.AutoStart.JOIN_SPEED_MPS : 0, path.getGoalEndState().velocityMPS(),
          1e-9, "arrival from " + robot);
      var tangent = last.minus(path.getPoint(path.numPoints() - 2).position);
      assertTrue(moving ? tangent.getX() > 0 : tangent.getX() < 0, "arrival direction from " + robot);
      assertNoCollisions(path);
      assertTrue(path.preventFlipping, "already in field coordinates");
      for (int i = 0; i < path.numPoints(); i++) {
        var p = path.getPoint(i).position;
        if (p.getDistance(robot.getTranslation()) < 0.6) {
          continue; // a robot standing in the padding along a wall has to drive out of it
        }
        assertTrue(grid.isFree(p.getX(), p.getY()), "rounded path clips an obstacle at " + p);
      }
    }
  }

  private static void assertNoCollisions(PathPlannerPath path) {
    for (int i = 1; i < path.numPoints(); i++) {
      var a = path.getPoint(i - 1).position;
      var b = path.getPoint(i).position;
      for (int j = 0; j <= 20; j++) {
        var point = a.interpolate(b, j / 20.0);
        assertTrue(AvoidObstacles.gap(point) >= -1e-6, "robot clips an obstacle at " + point);
      }
    }
  }

  @Test
  void correctionReachesBothTowerPocketsWithoutClippingAnUprightOrWall() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var constraints = new PathConstraints(4, 4, 6, 12);
    var robot = new Pose2d(8.2, 2.5, Rotation2d.kZero);
    var blue = new Pose2d(0.486, 4.147, Rotation2d.kZero);
    var red = new Pose2d(16.055, 3.922, Rotation2d.kPi);
    for (var goal : List.of(red, blue)) {
      var travel = goal.getRotation().plus(Rotation2d.fromDegrees(102.6));
      var path = AutoStart.routeToStart(grid, robot, goal, travel, constraints);
      assertNotNull(path, "a safe approach to " + goal);
      assertEquals(goal.getRotation(), path.getGoalEndState().rotation());
      assertEquals(0, path.getPoint(path.numPoints() - 1).position.getDistance(goal.getTranslation()), 0.01);
      assertNoCollisions(path);
    }
  }

  @Test
  void routesToPointsHoldHeadingAndStopAtTheTargetInFieldCoordinates() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var constraints = new PathConstraints(4, 4, 6, 12);
    double[][] cases = {
        {2, 4, 14.5, 4}, {14.5, 4, 2, 4}, {14.5, 4, 14.3, 4.2}, {2, 4, 2.3, 4},
        {12.12, 2.05, 12.11, 0.63}, {4.6, 6.0, 4.43, 7.44},
        {8.2, 2.5, 16.055, 3.922}, {8.2, 2.5, 0.486, 4.147},
        {16.0509, 5.2431, 12.11, 0.63}};
    for (var c : cases) {
      // The 0.85 m square bumper fits in a tower pocket only when nearly axis-aligned.
      boolean narrowLane = c[3] < 1 || c[3] > 7;
      boolean tower = c[0] > 16 || c[2] < 1 || c[2] > 16;
      var robot = new Pose2d(c[0], c[1], Rotation2d.fromDegrees(tower || narrowLane ? 0 : 74));
      var target = new Translation2d(c[2], c[3]);
      var path = AutoStart.routeToPoint(grid, robot, target, constraints);
      assertNotNull(path, "a route from " + robot + " to " + target);
      assertTrue(path.preventFlipping);
      assertEquals(0, path.getPoint(0).position.getDistance(robot.getTranslation()), 1e-6);
      assertEquals(0, path.getPoint(path.numPoints() - 1).position.getDistance(target), 0.01);
      // holds its heading, except it squares up where it is tight (a trench or by a tower)
      assertEquals(AutoStart.arrivalHeading(target, robot.getRotation()).getDegrees(),
          path.getGoalEndState().rotation().getDegrees(), 1e-6);
      assertEquals(0, path.getGoalEndState().velocityMPS());
      assertNoCollisions(path);
    }
  }

  @Test
  void unreachablePointsHaveNoRoute() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var constraints = new PathConstraints(4, 4, 6, 12);
    var robot = new Pose2d(8, 4, Rotation2d.kZero);
    assertNull(AutoStart.routeToPoint(grid, robot, Constants.Field.RED_HUB, constraints));
    var angled = new Pose2d(8, 4, Rotation2d.fromDegrees(45));
    assertNull(AutoStart.routeToPoint(grid, angled, new Translation2d(8, 0.55), constraints));
    assertNull(AutoStart.routeToPoint(grid, robot, new Translation2d(0.2, 2), constraints));
    var cut = grid.withKeepOut(List.of(new edu.wpi.first.math.Pair<>(
        new Translation2d(9, 0), new Translation2d(10, 9))));
    assertNull(AutoStart.routeToPoint(cut, robot, new Translation2d(14, 4), constraints));
  }

  @Test
  void leavingTheSpaceBesideATowerUprightGoesAlongItNotThroughIt() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var lead = START.getTranslation().minus(new Translation2d(Constants.AutoStart.LEAD_IN_METERS, TRAVEL));
    // between the upright (x 1.07) and the wall; on the red side, the mirror
    double[][] pockets = {{0.73, 4.0}, {0.73, 3.8}, {0.8, 4.3}, {15.9, 4.3}, {15.85, 4.0}};
    for (double[] spot : pockets) {
      var from = new Translation2d(spot[0], spot[1]);
      var route = grid.route(from, lead, List.of(AutoStart.keepOutAhead(START, TRAVEL)));
      assertNotNull(route, "a route from " + from);
      for (int i = 0; i < route.size() - 1; i++) {
        for (double t = 0; t <= 1; t += 0.02) {
          var p = route.get(i).interpolate(route.get(i + 1), t);
          for (double[] up : Constants.AutoStart.TOWER_UPRIGHTS) {
            boolean across = Math.abs(p.getX() - up[0]) < 0.05 && p.getY() > up[1] && p.getY() < up[3];
            assertTrue(!across, "leaves " + from + " through the upright at " + p);
          }
        }
      }
    }
  }

  /**
   * A robot on a bump, right beside the trench wall, sits inside the grid's padded cells, so the
   * route first has to find a way out of them. It must not pick the way through the wall to the
   * lane on its far side (the robot would stall against it, and every replan would do it again).
   */
  @Test
  void leavingTheBumpBesideATrenchWallNeverGoesThroughTheWall() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var constraints = new PathConstraints(4, 4, 6, 12);
    // {robot x, y, heading degrees, start x, y, travel degrees}: the red lanes, either side
    double[][] cases = {
        {12.12, 2.05, 91, 12.11, 0.63, 180}, {12.86, 2.35, 103, 12.11, 0.63, 180},
        {11.9, 2.0, 0, 12.11, 0.63, 180}, {12.6, 1.94, 86, 12.11, 0.63, 180},
        {12.12, 6.0, 269, 12.11, 7.42, 180}, {11.9, 6.05, 0, 12.11, 7.42, 180},
        {4.6, 2.05, 91, 4.43, 0.65, 0}, {4.6, 6.0, 269, 4.43, 7.44, 0}};
    for (double[] c : cases) {
      var robot = new Pose2d(c[0], c[1], Rotation2d.fromDegrees(c[2]));
      var start = new Pose2d(c[3], c[4], Rotation2d.fromDegrees(c[5]));
      var path = AutoStart.routeToStart(grid, robot, start, start.getRotation(), constraints);
      assertNotNull(path, "a route from " + robot);
      // it may start touching the wall, but it never goes deeper into anything than that
      double floor = Math.min(AvoidObstacles.gap(robot.getTranslation()), 0) - 0.05;
      var poses = path.getPathPoses();
      for (int i = 0; i < poses.size() - 1; i++) {
        for (double t = 0; t <= 1; t += 0.05) {
          var p = poses.get(i).getTranslation().interpolate(poses.get(i + 1).getTranslation(), t);
          assertTrue(AvoidObstacles.gap(p) >= floor,
              "route from " + robot.getTranslation() + " goes into an obstacle at " + p
                  + " (gap " + AvoidObstacles.gap(p) + ")");
        }
      }
    }
  }

  /** True if the path goes over bump {@code index} (Constants.AutoStart.BUMPS). */
  private static boolean crossesBump(com.pathplanner.lib.path.PathPlannerPath path, int index) {
    double[] b = Constants.AutoStart.BUMPS[index];
    var poses = path.getPathPoses();
    for (int i = 0; i + 1 < poses.size(); i++) {
      for (double t = 0; t <= 1; t += 0.1) {
        var p = poses.get(i).getTranslation().interpolate(poses.get(i + 1).getTranslation(), t);
        if (p.getX() >= b[0] && p.getX() <= b[2] && p.getY() >= b[1] && p.getY() <= b[3]) {
          return true;
        }
      }
    }
    return false;
  }

  /**
   * A start in the tower's pocket (between the upright and the wall) that the auto leaves toward
   * the middle of the field. A robot on one side of the field must use that side's bump, not
   * cross to the far bump (and detour round the tower) when the near one is shorter.
   */
  @Test
  void aRobotUsesTheBumpOnItsOwnSideOfTheFieldToReachAStartBesideTheTower() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var constraints = new PathConstraints(4, 4, 6, 12);
    // {x, y} of robots in the lower half (blue frame); red goal first, then the half-turn of it
    double[][] lower = {{6.7, 1.6}, {8.2, 2.5}, {9.7, 2.5}, {5.2, 2.5}, {3.7, 0.7}, {2.2, 1.6}, {8.2, 1.6}};
    var redGoal = new Pose2d(16.541 - 0.49, 8.052 - 4.15, Rotation2d.fromDegrees(282.6));
    var blueGoal = new Pose2d(0.49, 4.15, Rotation2d.fromDegrees(102.6));
    for (double[] spot : lower) {
      var robot = new Pose2d(spot[0], spot[1], Rotation2d.kZero);
      var path = AutoStart.routeToStart(grid, robot, redGoal, redGoal.getRotation(), constraints);
      assertNotNull(path, "a route from " + robot);
      assertTrue(!crossesBump(path, 1) && !crossesBump(path, 3),
          "robot at " + robot.getTranslation() + " (lower half) crosses an upper bump");
      // the same, seen from the other end of the field
      var turned = new Pose2d(16.541 - spot[0], 8.052 - spot[1], Rotation2d.kZero);
      var path2 = AutoStart.routeToStart(grid, turned, blueGoal, blueGoal.getRotation(), constraints);
      assertNotNull(path2, "a route from " + turned);
      assertTrue(!crossesBump(path2, 0) && !crossesBump(path2, 2),
          "robot at " + turned.getTranslation() + " (upper half) crosses a lower bump");
    }
  }

  @Test
  void detoursAreSmoothAndShort() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var constraints = new PathConstraints(3, 2, 6, 12);
    var rnd = new java.util.Random(7);
    double roughness = 0, ratio = 0, sharp = 0;
    int n = 0;
    for (int k = 0; k < 400; k++) {
      var from = new Translation2d(1 + rnd.nextDouble() * 14.5, 1 + rnd.nextDouble() * 6);
      var to = new Translation2d(1 + rnd.nextDouble() * 14.5, 1 + rnd.nextDouble() * 6);
      var heading = Rotation2d.fromDegrees(rnd.nextInt(4) * 90);
      if (from.getDistance(to) < 2) continue;
      // starting inside an obstacle is not a route to judge
      if (AvoidObstacles.gap(from, AvoidObstacles.bumperReach(heading)) < 0.05) continue;
      var path = AutoStart.routeToPoint(grid, new Pose2d(from, heading), to, constraints);
      if (path == null) continue;
      // The robot keeps its heading, so judge the rotated bumper, not the round worst case.
      for (var pose : path.getPathPoses()) {
        assertTrue(AvoidObstacles.gap(pose.getTranslation(), AvoidObstacles.bumperReach(heading)) >= -0.03,
            "robot clips an obstacle at " + pose.getTranslation() + " heading " + heading + " by "
                + AvoidObstacles.gap(pose.getTranslation(), AvoidObstacles.bumperReach(heading)));
      }
      var poses = path.getPathPoses();
      double length = 0;
      for (int i = 1; i < poses.size(); i++) {
        length += poses.get(i).getTranslation().getDistance(poses.get(i - 1).getTranslation());
      }
      double rr = RouteGeometry.roughness(poses);
      roughness += rr;
      sharp += RouteGeometry.sharpness(poses);
      ratio += length / from.getDistance(to);
      n++;
    }
    assertTrue(n > 200, "valid pairs " + n);
    // Before smoothing these were about 3.0 and 1.14. Wobbly routes push the first number up; going round bumps adds bends.
    assertTrue(roughness / n < 4.2, "average roughness " + roughness / n);
    assertTrue(ratio / n < 1.3, "average length ratio " + ratio / n);
    assertTrue(sharp / n < 1.5, "average sharpness " + sharp / n);
  }

  @Test
  void pointsInsideObstaclesMoveToTheNearestFreeSpot() {
    var heading = Rotation2d.fromDegrees(0);
    var inHub = new Translation2d(4.625, 4.03);
    var moved = AutoStart.nearestReachable(inHub, heading);
    assertTrue(moved != null && AutoStart.pointIsReachable(moved, heading), "moved " + moved);
    assertTrue(moved.getDistance(inHub) < 2.5, "moved " + moved.getDistance(inHub));
    var free = new Translation2d(8.27, 4.03);
    assertTrue(AutoStart.nearestReachable(free, heading).equals(free));
    // a point against a wall is nudged inward, not far
    var wall = AutoStart.nearestReachable(new Translation2d(0.05, 4.03), heading);
    assertTrue(wall != null && wall.getDistance(new Translation2d(0.05, 4.03)) < 0.6);
  }

  @Test
  void aRouteNeverCrossesTwoBumps() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var constraints = new PathConstraints(3, 2, 6, 12);
    var rnd = new java.util.Random(7);
    int checked = 0;
    for (int k = 0; k < 300; k++) {
      boolean low = rnd.nextBoolean();
      var from = new Translation2d(12.7 + rnd.nextDouble() * 3.3, low ? 0.5 + rnd.nextDouble() * 2.2 : 5.8 + rnd.nextDouble() * 1.8);
      var to = new Translation2d(3 + rnd.nextDouble() * 9.6, low ? 4.5 + rnd.nextDouble() * 3.2 : 0.4 + rnd.nextDouble() * 3.4);
      var path = AutoStart.routeToPoint(grid, new Pose2d(from, Rotation2d.k180deg), to, constraints);
      if (path == null) continue;
      boolean nearBump = false; // a target against a bump is reached over it
      for (double[] b : Constants.AutoStart.bumps()) {
        if (to.getX() > b[0] - 0.8 && to.getX() < b[2] + 0.8 && to.getY() > b[1] - 0.8 && to.getY() < b[3] + 0.8) nearBump = true;
      }
      if (nearBump) continue;
      checked++;
      int bumps = 0;
      boolean on = false;
      for (var pose : path.getPathPoses()) {
        boolean now = false;
        for (double[] b : Constants.AutoStart.bumps()) {
          boolean endsHere = to.getX() >= b[0] && to.getX() <= b[2] && to.getY() >= b[1] && to.getY() <= b[3];
          if (!endsHere && pose.getX() > b[0] && pose.getX() < b[2] && pose.getY() > b[1] && pose.getY() < b[3]) now = true;
        }
        if (now && !on) bumps++;
        on = now;
      }
      assertTrue(bumps <= 1, "crosses " + bumps + " bumps from " + from + " to " + to);
    }
    assertTrue(checked > 100, "routes checked " + checked);
  }

  @Test
  void aCorrectedTripNeverClipsAHitbox() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var path = AutoStart.routeToPoint(grid, new Pose2d(0.48, 7.49, Rotation2d.fromDegrees(8)),
        new Translation2d(14.21, 7.53), new PathConstraints(4.3, 2.2, 6, 12));
    assertNotNull(path);
    assertTrue(grid.forBumpers(0.5).isTraversable(path.getPathPoses()), "route clips a hitbox");
  }

  @Test
  void aTurnedRobotSquaresUpBeforeTheTrench() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var path = AutoStart.routeToPoint(grid, new Pose2d(2.0, 7.3, Rotation2d.fromDegrees(40)),
        new Translation2d(7.0, 7.4), new PathConstraints(4.3, 2.2, 6, 12));
    assertNotNull(path);
    var squared = path.getRotationTargets().stream()
        .filter(t -> Math.abs(Math.IEEEremainder(t.rotation().getDegrees(), 90)) < 1).count();
    assertTrue(squared >= 1, "never squared up for the trench: " + path.getRotationTargets());
  }

  /** The heading PathPlanner holds at each waypoint: the start heading, easing between the rotation targets. */
  private static double headingAt(com.pathplanner.lib.path.PathPlannerPath path, Rotation2d start, double at) {
    double prevAt = 0;
    double prev = start.getRadians();
    for (var t : path.getRotationTargets()) {
      double next = prev + edu.wpi.first.math.MathUtil.angleModulus(t.rotation().getRadians() - prev);
      if (at <= t.position()) {
        double f = t.position() == prevAt ? 1 : (at - prevAt) / (t.position() - prevAt);
        return prev + (next - prev) * f;
      }
      prevAt = t.position();
      prev = next;
    }
    double end = path.getGoalEndState().rotation().getRadians();
    return prev + edu.wpi.first.math.MathUtil.angleModulus(end - prev);
  }

  @Test
  void theBotIsSquareInEveryTrenchAndTowerWaypoint() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var c = new PathConstraints(4.3, 2.2, 6, 12);
    double[][] trips = {{1.0, 7.3, 15.0, 7.3}, {1.0, 0.8, 15.0, 0.8}, {2, 4, 14.5, 4}, {14.5, 4, 2, 4},
        {3, 6, 14, 2}, {2, 1, 14, 7}, {8.2, 2.5, 0.5, 4.1}, {2.0, 7.3, 7.0, 7.4}};
    for (double deg : new double[] {40, 135, 180, 0}) {
      for (var t : trips) {
        var start = new Pose2d(t[0], t[1], Rotation2d.fromDegrees(deg));
        var path = AutoStart.routeToPoint(grid, start, new Translation2d(t[2], t[3]), c);
        if (path == null) {
          continue;
        }
        var wps = path.getWaypoints();
        for (int i = 1; i < wps.size(); i++) { // waypoint 0 is wherever the robot already is
          if (!AutoStart.tightSpot(wps.get(i).anchor())) {
            continue;
          }
          double h = Math.abs(Math.IEEEremainder(Math.toDegrees(headingAt(path, start.getRotation(), i)), 90));
          assertTrue(h < 12, "turned " + h + " deg at waypoint " + i + " " + wps.get(i).anchor()
              + " on " + java.util.Arrays.toString(t) + " from " + deg + " " + path.getRotationTargets());
        }
      }
    }
  }

  @Test
  void aTargetInsideAZoneIsReachedSquareAndStaysSquare() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var c = new PathConstraints(4.3, 2.2, 6, 12);
    for (double[] to : new double[][] {{5.0, 7.4}, {0.5, 3.7}, {4.6, 0.8}}) {
      var target = new Translation2d(to[0], to[1]);
      assertTrue(AutoStart.tightSpot(target), "test target is in a zone " + target);
      var path = AutoStart.routeThrough(grid, new Pose2d(2.0, 5.5, Rotation2d.fromDegrees(40)), java.util.List.of(target), c);
      assertNotNull(path, "route to " + target);
      assertEquals(0, Math.abs(Math.IEEEremainder(path.getGoalEndState().rotation().getDegrees(), 90)), 1e-6,
          "ends square at " + target);
      for (var t : path.getRotationTargets()) {
        if (t.position() > path.getWaypoints().size() - 3) {
          assertEquals(0, Math.abs(Math.IEEEremainder(t.rotation().getDegrees(), 90)), 1e-6, "turns back at the end " + target);
        }
      }
    }
  }

  @Test
  void aReplanOnTheMoveDoesNotSendTheBotBackwards() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var c = new PathConstraints(4.3, 2.2, 6, 12);
    // heading toward +x at 3 m/s, then a new target that lies behind and to one side
    RouteSpline.MOTION.set(new Translation2d(3, 0));
    try {
      for (double[] to : new double[][] {{6, 5}, {5, 2.5}, {7, 7}}) {
        var path = AutoStart.routeThrough(grid, new Pose2d(8, 4, Rotation2d.kZero), java.util.List.of(new Translation2d(to[0], to[1])), c);
        assertNotNull(path);
        var poses = path.getPathPoses();
        Translation2d ahead = null;
        for (var p : poses) {
          if (p.getTranslation().getDistance(poses.get(0).getTranslation()) >= 0.25) {
            ahead = p.getTranslation().minus(poses.get(0).getTranslation());
            break;
          }
        }
        assertTrue(ahead.getX() > -0.2, "started backwards toward " + java.util.Arrays.toString(to) + ": " + ahead);
      }
    } finally {
      RouteSpline.MOTION.remove();
    }
  }

  @Test
  void aCorrectionAlsoFixesTheTripBackwardsAndOnTheOtherSideOfTheField() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var c = new PathConstraints(4.3, 2.2, 6, 12);
    // saved: (0.49,0.5) -> (0.5,6.38) straight up the wall
    for (double[][] trip : new double[][][] {{{0.5, 6.38}, {0.5, 0.49}}, {{16.04, 7.57}, {16.04, 1.67}}}) {
      var path = LearnedRoutes.learnedRoute(grid, new Pose2d(trip[0][0], trip[0][1], Rotation2d.kZero),
          new Translation2d(trip[1][0], trip[1][1]), c);
      assertNotNull(path, "a learned route for " + java.util.Arrays.deepToString(trip));
    }
  }

  @Test
  void aJoinedRouteTouchesEveryPointInOrder() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var c = new PathConstraints(4.3, 2.2, 6, 12);
    var sets = java.util.List.of(
        java.util.List.of(new Translation2d(12.0, 7.3), new Translation2d(12.0, 0.8)),
        java.util.List.of(new Translation2d(12.0, 0.8), new Translation2d(4.6, 0.8), new Translation2d(4.6, 7.3)),
        java.util.List.of(new Translation2d(10, 4), new Translation2d(10, 6.5), new Translation2d(7, 6.5)));
    for (var pts : sets) {
      var path = AutoStart.routeThrough(grid, new Pose2d(4.6, 0.8, Rotation2d.kZero), pts, c);
      assertNotNull(path);
      assertTrue(RouteGeometry.hitsInOrder(path.getPathPoses(), pts, 0.25), "misses a point of " + pts);
    }
  }

  @Test
  void aSharpTurnAtAPointIsTakenAsItIsNotLooped() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var c = new PathConstraints(4.3, 2.2, 6, 12);
    var pts = java.util.List.of(new Translation2d(3.22, 5.21), new Translation2d(7.69, 5.36), new Translation2d(4.77, 2.07));
    var path = AutoStart.routeThrough(grid, new Pose2d(2.28, 0.64, Rotation2d.fromRadians(0.6)), pts, c);
    assertNotNull(path);
    assertTrue(RouteGeometry.hitsInOrder(path.getPathPoses(), pts, 0.25));
    assertTrue(RouteGeometry.loopLength(path.getPathPoses(), pts) < 0.3, "loops round a target");
    double furthest = 0;
    for (var p : path.getPathPoses()) {
      furthest = Math.max(furthest, p.getX());
    }
    assertTrue(furthest < 7.69 + 0.5, "overshoots the second point to x=" + furthest);
  }

  @Test
  void aLineThatCrossesItselfLosesItsLoop() {
    var line = java.util.List.of(new Translation2d(0, 0), new Translation2d(4, 0), new Translation2d(4, 1),
        new Translation2d(2, 1), new Translation2d(2, -1), new Translation2d(6, -1));
    var cut = RouteGeometry.cutLoops(line);
    assertTrue(cut.size() < line.size());
    assertEquals(0, RouteGeometry.selfCrossings(cut.stream().map(t -> new Pose2d(t, Rotation2d.kZero)).toList()));
    assertEquals(6, cut.get(cut.size() - 1).getX(), 1e-9);
  }

  @Test
  void aJoinedRouteStillUsesATrenchWhenItIsTheWayThrough() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var c = new PathConstraints(4.3, 2.2, 6, 12);
    var pts = java.util.List.of(new Translation2d(3.0, 7.4), new Translation2d(6.6, 7.4), new Translation2d(9.0, 7.4));
    var path = AutoStart.routeThrough(grid, new Pose2d(2.0, 7.4, Rotation2d.kZero), pts, c);
    assertNotNull(path);
    boolean inLane = path.getPathPoses().stream().anyMatch(p -> p.getX() > 4.2 && p.getX() < 5.0 && p.getY() > 6.7);
    assertTrue(inLane, "went round the trench instead of through it");
  }
}
