package frc.robot.subsystems.questnav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.subsystems.questnav.QuestPoseGate.Kind;
import org.junit.jupiter.api.Test;

class QuestPoseGateTest {
  private static final int UNKNOWN = QuestNavSubsystem.ALIGNMENT_UNKNOWN;
  private static final int RESET = QuestNavSubsystem.ALIGNMENT_POSE_RESET;
  private static final int TAG = QuestNavSubsystem.ALIGNMENT_TAG_ALIGNED;

  private final QuestPoseGate gate = new QuestPoseGate();
  private double now = 10;

  private static Pose2d at(double x, double y) {
    return new Pose2d(x, y, Rotation2d.kZero);
  }

  /** One reading; the robot's own pose estimate agrees with it unless {@code drive} says otherwise. */
  private Kind read(Pose2d quest, int alignment, boolean seeingTag, Pose2d drive) {
    now += 0.02;
    return gate.decide(quest, alignment, seeingTag, drive, now).kind();
  }

  private Kind read(Pose2d quest, boolean seeingTag) {
    return read(quest, UNKNOWN, seeingTag, quest);
  }

  @Test
  void smoothTrackingIsJustFused() {
    for (int i = 0; i < 50; i++) {
      assertEquals(Kind.FUSE, read(at(3 + i * 0.02, 2), false));
    }
  }

  @Test
  void aTagSnapWithNoTagSeenIsUndoneNotBelieved() {
    read(at(3, 2), false);
    // The headset jumps 4 m (back to the last tag it saw) while the camera sees no tag.
    assertEquals(Kind.REANCHOR, read(at(7, 5), false));
    assertFalse(gate.tagAccepted());
  }

  @Test
  void everyRealTagIsTrustedFully() {
    read(at(3, 2), false);
    assertEquals(Kind.TAG_RESET, read(at(5, 4), true));
    assertTrue(gate.tagAccepted());
    assertEquals(Kind.FUSE_TAG, read(at(5.02, 4), true)); // still seeing it: trusted, carries on from there
    // Another real tag later is believed too.
    assertEquals(Kind.TAG_RESET, read(at(9, 1), true));
    // But a snap with no tag in view is still undone.
    assertEquals(Kind.REANCHOR, read(at(2, 7), false));
    assertTrue(gate.tagAccepted());
  }

  @Test
  void aSeenTagIsTrustedOverThePigeonEvenWhenTheHeadsetDoesNotReportAlignment() {
    // Alignment unknown (this headset version doesn't say), position close, heading 40 degrees off.
    Pose2d drive = new Pose2d(3, 2, Rotation2d.kZero);
    Pose2d quest = new Pose2d(3.05, 2, Rotation2d.fromDegrees(40));
    read(drive, false);
    assertEquals(Kind.TAG_RESET, read(quest, UNKNOWN, true, drive));
    assertTrue(gate.tagAccepted());
    // The robot took that pose, so the next readings agree and are fused with tight trust.
    for (int i = 0; i < 10; i++) {
      assertEquals(Kind.FUSE_TAG, read(quest, UNKNOWN, true, quest));
    }
  }

  @Test
  void aSeenTagThatIsCloseToTheRobotIsFusedNotReset() {
    Pose2d drive = new Pose2d(3, 2, Rotation2d.kZero);
    read(drive, false);
    assertEquals(Kind.FUSE_TAG, read(new Pose2d(3.05, 2.02, Rotation2d.fromDegrees(3)), UNKNOWN, true, drive));
  }

  @Test
  void withNoTagInViewAHeadingMismatchIsStillCrossChecked() {
    Pose2d drive = new Pose2d(3, 2, Rotation2d.kZero);
    Pose2d quest = new Pose2d(3, 2, Rotation2d.fromDegrees(60));
    read(drive, false);
    assertEquals(Kind.SKIP, read(quest, UNKNOWN, false, drive));
  }

  @Test
  void aManualResetMakesTheNextTagCount() {
    read(at(3, 2), false);
    assertEquals(Kind.TAG_RESET, read(at(5, 4), true));
    gate.manualReset();
    assertFalse(gate.tagAccepted());
    read(at(1, 1), false);
    assertEquals(Kind.TAG_RESET, read(at(8, 3), true));
  }

  @Test
  void theHeadsetTurningTagAlignedCountsEvenWithoutABigJump() {
    read(at(3, 2), RESET, false, at(3, 2));
    assertEquals(Kind.TAG_RESET, read(at(3.1, 2), TAG, true, at(3.1, 2)));
    gate.manualReset();
    read(at(3, 2), RESET, false, at(3, 2));
    // Tag Aligned with no tag actually in view: not believed.
    assertEquals(Kind.REANCHOR, read(at(3.1, 2), TAG, false, at(3.1, 2)));
  }

  @Test
  void anAlreadyTagAlignedHeadsetIsNotATagEvent() {
    // It reports Tag Aligned from the start and nothing changes: just tracking.
    read(at(3, 2), TAG, false, at(3, 2));
    for (int i = 0; i < 20; i++) {
      assertEquals(Kind.FUSE, read(at(3 + i * 0.01, 2), TAG, false, at(3, 2)));
    }
  }

  @Test
  void aHeadingThatDisagreesWithThePigeonIsIgnoredThenPutBack() {
    Pose2d drive = new Pose2d(3, 2, Rotation2d.kZero);
    Pose2d quest = new Pose2d(3, 2, Rotation2d.fromDegrees(40));
    // Not flagged for the first moments (a fast turn with a stale reading looks like this).
    var first = gate.decide(quest, UNKNOWN, false, drive, now);
    assertEquals(Kind.SKIP, first.kind());
    assertFalse(first.disagrees());
    now += 0.5;
    var later = gate.decide(quest, UNKNOWN, false, drive, now);
    assertEquals(Kind.SKIP, later.kind());
    assertTrue(later.disagrees());
    now += 2;
    var stuck = gate.decide(quest, UNKNOWN, false, drive, now);
    assertEquals(Kind.REANCHOR, stuck.kind());
    assertTrue(stuck.disagrees());
  }

  @Test
  void agreeingAgainClearsTheDisagreement() {
    Pose2d drive = new Pose2d(3, 2, Rotation2d.kZero);
    gate.decide(new Pose2d(3, 2, Rotation2d.fromDegrees(40)), UNKNOWN, false, drive, now);
    now += 0.5;
    var back = gate.decide(new Pose2d(3, 2, Rotation2d.fromDegrees(5)), UNKNOWN, false, drive, now);
    assertEquals(Kind.FUSE, back.kind());
    assertFalse(back.disagrees());
  }

  @Test
  void anchoringForgetsTheOldPoseSoTheNextReadingIsNotAJump() {
    read(at(3, 2), false);
    gate.anchored(); // the headset was just put somewhere else
    assertEquals(Kind.FUSE, read(at(12, 6), false));
  }
}
