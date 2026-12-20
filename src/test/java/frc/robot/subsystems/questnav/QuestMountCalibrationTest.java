package frc.robot.subsystems.questnav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;

class QuestMountCalibrationTest {
  /** What the headset would read while the robot spins about (cx, cy) with the headset at (mx, my). */
  private static List<Pose2d> spin(double cx, double cy, double mx, double my, double frameDegrees,
      double fromDegrees, double toDegrees, int count, double noiseMeters, long seed) {
    Random random = new Random(seed);
    List<Pose2d> poses = new ArrayList<>();
    for (int i = 0; i < count; i++) {
      double robotHeading = Math.toRadians(fromDegrees + (toDegrees - fromDegrees) * i / (count - 1));
      Rotation2d heading = new Rotation2d(robotHeading + Math.toRadians(frameDegrees));
      // position = center + R(robot heading in the headset's frame) * mount
      Rotation2d r = new Rotation2d(robotHeading + Math.toRadians(frameDegrees));
      poses.add(new Pose2d(
          cx + r.getCos() * mx - r.getSin() * my + random.nextGaussian() * noiseMeters,
          cy + r.getSin() * mx + r.getCos() * my + random.nextGaussian() * noiseMeters,
          heading));
    }
    return poses;
  }

  @Test
  void findsTheMountOffsetFromACleanSpin() {
    var result = QuestMountCalibration.fit(spin(3, 4, 0.20, -0.10, 0, 0, 450, 300, 0, 1));
    assertNotNull(result);
    assertEquals(0.20, result.xMeters(), 1e-9);
    assertEquals(-0.10, result.yMeters(), 1e-9);
    assertEquals(0, result.rmsMeters(), 1e-9);
  }

  @Test
  void theHeadsetsOwnFieldFrameDoesNotMatter() {
    // The headset's field frame can be turned any amount from the robot's: the offset is the same.
    var result = QuestMountCalibration.fit(spin(-7, 2, -0.15, 0.30, 123, 0, 450, 300, 0, 2));
    assertEquals(-0.15, result.xMeters(), 1e-9);
    assertEquals(0.30, result.yMeters(), 1e-9);
  }

  @Test
  void stillCloseWithNoiseAndASpinThatDoesNotStartAtZero() {
    var result = QuestMountCalibration.fit(spin(1, 1, 0.25, 0.05, 0, 77, 77 + 450, 400, 0.003, 3));
    assertEquals(0.25, result.xMeters(), 0.01);
    assertEquals(0.05, result.yMeters(), 0.01);
    assertTrue(result.rmsMeters() > 0.001 && result.rmsMeters() < 0.01);
  }

  @Test
  void aCenteredHeadsetReadsZero() {
    var result = QuestMountCalibration.fit(spin(2, 2, 0, 0, 40, 0, 450, 200, 0, 4));
    assertEquals(0, result.xMeters(), 1e-9);
    assertEquals(0, result.yMeters(), 1e-9);
  }

  @Test
  void aShortSpinIsFlaggedByItsHeadingGap() {
    var result = QuestMountCalibration.fit(spin(0, 0, 0.2, 0, 0, 0, 120, 100, 0, 5));
    assertTrue(result.maxGapDegrees() > 200);
    var full = QuestMountCalibration.fit(spin(0, 0, 0.2, 0, 0, 0, 450, 300, 0, 6));
    assertTrue(full.maxGapDegrees() < 5);
  }

  @Test
  void tooFewReadingsOrNoTurningGivesNothing() {
    assertNull(QuestMountCalibration.fit(spin(0, 0, 0.2, 0, 0, 0, 450, 10, 0, 7)));
    List<Pose2d> still = new ArrayList<>();
    for (int i = 0; i < 50; i++) {
      still.add(new Pose2d(1, 1, Rotation2d.kZero));
    }
    assertNull(QuestMountCalibration.fit(still));
  }

  @Test
  void tiltIsRecoveredNoMatterWhichWayTheHeadsetFaces() {
    List<edu.wpi.first.math.geometry.Rotation3d> rotations = new ArrayList<>();
    for (int i = 0; i < 100; i++) {
      // Mounted tilted 0.05 rad about X and -0.3 rad about Y, then turned about the vertical with the robot.
      var tilt = new edu.wpi.first.math.geometry.Rotation3d(0.05, -0.3, 0);
      var turn = new edu.wpi.first.math.geometry.Rotation3d(0, 0, Math.toRadians(i * 4.5));
      rotations.add(tilt.rotateBy(turn));
    }
    var result = QuestMountCalibration.meanTilt(rotations);
    assertEquals(0.05, result.rollRadians(), 1e-9);
    assertEquals(-0.3, result.pitchRadians(), 1e-9);
  }
}
