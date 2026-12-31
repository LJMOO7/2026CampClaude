package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

class AutoStartTest {
  private static final Pose2d START = new Pose2d(4.43, 7.44, Rotation2d.fromDegrees(-90));

  private static Pose2d at(double dx, double dy, double degrees) {
    return new Pose2d(4.43 + dx, 7.44 + dy, Rotation2d.fromDegrees(degrees));
  }

  @Test
  void headingAcrossTheWrapIsMeasuredTheShortWay() {
    var start = new Pose2d(1, 1, Rotation2d.fromDegrees(179));
    assertEquals(2, AutoStart.offsetDegrees(new Pose2d(1, 1, Rotation2d.fromDegrees(-179)), start), 1e-9);
  }
}
