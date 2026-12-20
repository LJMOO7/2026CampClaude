package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class AvoidObstaclesTest {
  @Test
  void preventsRotatingABumperCornerIntoTheTrench() {
    for (double x : new double[] {4.625, 11.915}) {
      var pose = new Pose2d(x, 7.31, Rotation2d.kZero);
      var driveThrough = AvoidObstacles.adjust(pose, new ChassisSpeeds(3, 0, 0), new ChassisSpeeds(3, 0, 0));
      assertEquals(3, driveThrough.vxMetersPerSecond, 1e-9);
      for (double turn : new double[] {-4, 4}) {
        var safe = AvoidObstacles.adjust(pose, new ChassisSpeeds(3, 0, turn), driveThrough);
        assertTrue(Math.abs(safe.omegaRadiansPerSecond) < 1.0, "bumper corner swings toward the trench");
      }
    }
  }

  @Test
  void brakesBeforeAnAngledRobotReachesTheTrenchEdge() {
    var pose = new Pose2d(4.625, 7.38, Rotation2d.fromDegrees(30));
    var incoming = new ChassisSpeeds(0, -1.1, 0);
    var safe = AvoidObstacles.adjust(pose, incoming, incoming);
    assertTrue(safe.vyMetersPerSecond >= 0, "brake before the corner reaches the trench");
  }

  @Test
  void openFieldIsLeftAlone() {
    var v = AvoidObstacles.adjust(new Translation2d(8.27, 4.0), new Translation2d(3, 1));
    assertEquals(3, v.getX(), 1e-9);
    assertEquals(1, v.getY(), 1e-9);
  }

  @Test
  void drivingAtAnUprightSlidesAlongItInsteadOfIntoIt() {
    // just west of the blue upright (x 1.067, y 3.44..4.64), driving east at 3 m/s
    var pos = new Translation2d(0.75, 4.0);
    var v = AvoidObstacles.adjust(pos, new Translation2d(3, 0.5));
    assertTrue(v.getX() <= 0.05, "no more speed into the upright: " + v);
    assertEquals(0.5, v.getY(), 0.2); // keeps going along it
  }

  @Test
  void slowsEarlyForTheHub() {
    // 1 m west of the hub's face, driving at it at 3 m/s: it cuts the speed before
    // arriving, not after
    var v = AvoidObstacles.adjust(new Translation2d(4.6255 - 0.597 - 1.0, 4.0345), new Translation2d(3, 0));
    assertTrue(v.getX() < 3, "should already be easing off: " + v);
    var simulated = new Translation2d(4.6255 - 0.597 - 2.0, 4.0345);
    for (int i = 0; i < 400; i++) { // 8 s of it, at 20 ms
      var s = AvoidObstacles.adjust(simulated, new Translation2d(3, 0));
      simulated = simulated.plus(s.times(0.02));
      assertTrue(AvoidObstacles.gap(simulated) > -0.02, "touched the hub at " + simulated);
    }
  }

  @Test
  void aRobotAlreadyTouchingIsPushedOut() {
    var pos = new Translation2d(0.9, 4.0); // 0.17 from the upright
    var v = AvoidObstacles.adjust(pos, Translation2d.kZero);
    assertTrue(v.getX() < 0, "pushed away from the upright: " + v);
  }

  @Test
  void movingAwayIsNotHeldBack() {
    var v = AvoidObstacles.adjust(new Translation2d(3.0, 4.0), new Translation2d(-1, 0));
    assertEquals(-1, v.getX(), 1e-9);
  }
}
