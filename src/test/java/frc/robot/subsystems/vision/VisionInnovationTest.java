package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

class VisionInnovationTest {
  @Test
  void scoresTheSameResidualAgainstEachCamerasUncertainty() {
    Pose2d predicted = new Pose2d(3, 2, Rotation2d.kZero);
    Pose2d measured = new Pose2d(5, 2, Rotation2d.kZero);

    assertTrue(VisionInnovation.score(predicted, measured, 0.5, 0.5, 1) > VisionInnovation.LIMIT_3D);
    assertTrue(VisionInnovation.score(predicted, measured, 4, 4, 8) <= VisionInnovation.LIMIT_3D);
  }

  @Test
  void wrapsHeadingAcrossHalfATurn() {
    Pose2d predicted = new Pose2d(3, 2, Rotation2d.fromDegrees(179));
    Pose2d measured = new Pose2d(3, 2, Rotation2d.fromDegrees(-179));

    assertTrue(VisionInnovation.headingScore(predicted, measured, 0.05) < 1);
  }

  @Test
  void rejectsTheCameraSentinelForAnUnusableFrame() {
    Pose2d pose = Pose2d.kZero;
    assertTrue(VisionInnovation.score(pose, pose, Double.MAX_VALUE, 1, 1) > VisionInnovation.LIMIT_3D);
  }
}
