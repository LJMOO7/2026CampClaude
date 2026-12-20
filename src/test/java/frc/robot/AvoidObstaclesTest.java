package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Translation2d;
import org.junit.jupiter.api.Test;

class AvoidObstaclesTest {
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
