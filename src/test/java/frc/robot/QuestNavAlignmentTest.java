package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.subsystems.questnav.QuestNavSubsystem;
import org.junit.jupiter.api.Test;

class QuestNavAlignmentTest {
  @Test
  void bigJumpIsAlignmentSmallDriftIsNot() {
    assertFalse(QuestNavSubsystem.isAlignmentJump(null, new Pose2d(13, 3, edu.wpi.first.math.geometry.Rotation2d.kZero)));
    assertFalse(QuestNavSubsystem.isAlignmentJump(new Pose2d(1, 1, edu.wpi.first.math.geometry.Rotation2d.kZero),
        new Pose2d(1.2, 1.1, edu.wpi.first.math.geometry.Rotation2d.kZero)));
    assertTrue(QuestNavSubsystem.isAlignmentJump(new Pose2d(0.7, 0.7, edu.wpi.first.math.geometry.Rotation2d.kZero),
        new Pose2d(13.6, 3.4, edu.wpi.first.math.geometry.Rotation2d.kZero)));
  }
}
