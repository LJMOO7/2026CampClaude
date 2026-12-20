package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import org.junit.jupiter.api.Test;

/** On the Crescendo field only the stage's legs and beams are obstacles, none of Rebuilt's. */
class CrescendoFieldTest {
  static {
    System.setProperty("field.game", "Crescendo"); // before AvoidObstacles or Constants load
  }

  @Test
  void onlyTheStageSpeakersAndSourcesAreObstacles() {
    assertEquals(14, AvoidObstacles.BOXES.size()); // 2 stages x 3 pads, 2 speakers x 3, 2 sources
    assertTrue(AvoidObstacles.gap(new Translation2d(8.27, 4.1)) > 1, "nothing at field centre");
    assertTrue(AvoidObstacles.gap(new Translation2d(4.6255, 6.6)) > 0.4, "no Rebuilt trench block");
    assertEquals(0, Constants.AutoStart.bumps().length);
  }

  @Test
  void thePadsAreSolidAndTheStageMiddleIsOpen() {
    assertTrue(AvoidObstacles.gap(new Translation2d(3.4, 4.1)) < 0, "pad");
    assertTrue(AvoidObstacles.gap(new Translation2d(5.62, 2.82)) < 0, "angled pad");
    assertTrue(AvoidObstacles.gap(new Translation2d(6.2, 4.1)) > 0.3, "open beside the stage");
  }

  @Test
  void routesGoRoundTheStageAndThroughRebuiltsHubSpace() throws Exception {
    var grid = AutoRoute.fromDeploy();
    var constraints = new PathConstraints(3, 2, 6, 12);
    var heading = Rotation2d.kZero;
    var path = AutoStart.routeToPoint(grid, new Pose2d(2.2, 4.1, heading), new Translation2d(7.5, 4.1), constraints);
    assertNotNull(path);
    for (var pose : path.getPathPoses()) {
      assertTrue(AvoidObstacles.gap(pose.getTranslation(), AvoidObstacles.bumperReach(heading)) >= -0.03,
          "clips the stage at " + pose.getTranslation());
    }
    // a straight shot through where Rebuilt's hub would be is fine here
    var open = AutoStart.routeToPoint(grid, new Pose2d(8, 6.5, heading), new Translation2d(12.5, 6.5), constraints);
    assertNotNull(open);
  }
}
