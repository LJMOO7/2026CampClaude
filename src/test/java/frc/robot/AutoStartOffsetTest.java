package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

class AutoStartOffsetTest {
  @Test
  void headingAcrossTheWrapIsMeasuredTheShortWay() {
    var start = new Pose2d(1, 1, Rotation2d.fromDegrees(179));
    assertEquals(2, Autonomous.offsetDegrees(new Pose2d(1, 1, Rotation2d.fromDegrees(-179)), start), 1e-9);
  }
}
