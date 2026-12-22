package frc.robot.subsystems.questnav;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** The dashboard's Tag Aligned light, for a headset that doesn't report its alignment itself. */
class QuestNavAlignmentTest {
  private static final class Headset implements QuestNavIO {
    boolean connected = true;
    boolean tracking = true;
    int tagReadings = 0;
    Pose3d pose = at(3, 3);
    Translation2d tagPosition = QuestNavWebStatus.NO_POSITION;

    @Override
    public void updateInputs(QuestNavIOInputs inputs) {
      inputs.connected = connected;
      inputs.tracking = connected && tracking;
      inputs.useForPose = SmartDashboard.getBoolean(QuestNavSubsystem.USE_FOR_POSE_KEY, false);
      inputs.seeingTag = false; // that light lags, so nothing here may depend on it
      inputs.tagReadings = tagReadings;
      inputs.tagPosition = tagPosition;
      inputs.poses = connected ? new Pose3d[] {pose} : new Pose3d[0];
      inputs.timestamps = connected ? new double[] {Timer.getFPGATimestamp()} : new double[0];
      inputs.trackingFrames = connected ? new boolean[] {tracking} : new boolean[0];
    }
  }

  private final Headset headset = new Headset();
  private QuestNavSubsystem quest;
  private Pose2d robot = new Pose2d(3, 3, Rotation2d.kZero);

  /** The robot and the headset on it are both here. */
  private void move(double x, double y) {
    robot = new Pose2d(x, y, Rotation2d.kZero);
    headset.pose = at(x, y);
  }

  private static Pose3d at(double x, double y) {
    return QuestNavSubsystem.questPoseFromRobot(new Pose2d(x, y, Rotation2d.kZero));
  }

  /** One tag reading arrives, which puts the headset {@code error} meters from where it thinks it is. */
  private void seeTag(double error) {
    headset.tagReadings++;
    headset.tagPosition = headset.pose.toPose2d().getTranslation().plus(new Translation2d(error, 0));
  }

  private boolean tagAlignedAfter(double seconds) {
    SimHooks.stepTiming(seconds);
    quest.periodic();
    return SmartDashboard.getBoolean("QuestNav/Tag Aligned", false);
  }

  @BeforeEach
  void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    quest = new QuestNavSubsystem((pose, time, deviations) -> { },
        () -> robot, pose -> robot = pose, headset);
    SmartDashboard.putBoolean(QuestNavSubsystem.USE_FOR_POSE_KEY, false);
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().unregisterSubsystem(quest);
    SimHooks.resumeTiming();
  }

  @Test
  void aTagTheHeadsetAgreesWithTurnsItOnWithoutAnyJump() {
    SmartDashboard.putBoolean(QuestNavSubsystem.USE_FOR_POSE_KEY, true); // so the robot first tells the headset where it is
    assertFalse(tagAlignedAfter(0.02));
    assertFalse(tagAlignedAfter(1), "no tag seen yet");
    seeTag(0.1);
    assertTrue(tagAlignedAfter(0.02));
    assertTrue(tagAlignedAfter(5), "it stays aligned after the tag is out of view");
  }

  @Test
  void aTagTheHeadsetDisagreesWithDoesNotTurnItOn() {
    tagAlignedAfter(0.02);
    seeTag(0.4); // a bad estimate the headset did not use
    assertFalse(tagAlignedAfter(0.02));
    assertFalse(tagAlignedAfter(0.02));
  }

  @Test
  void aJumpTurnsItOffUntilATagAgreesAgain() {
    assertFalse(tagAlignedAfter(0.02));
    move(13, 3);
    assertFalse(tagAlignedAfter(0.02), "a jump with no tag means it lost its place");
    seeTag(0);
    assertTrue(tagAlignedAfter(0.02));
    move(1, 1);
    assertFalse(tagAlignedAfter(0.02), "it jumped away from where the tag put it");
  }

  @Test
  void drivingDuringAShortDropoutIsNotAJump() {
    seeTag(0);
    assertTrue(tagAlignedAfter(0.02));
    headset.connected = false;
    assertFalse(tagAlignedAfter(0.02), "disconnected");
    headset.connected = true;
    move(5, 3);
    assertTrue(tagAlignedAfter(1), "2 m in 1 s is just driving");
  }

  @Test
  void aResetFromTheRobotTurnsItOff() {
    SmartDashboard.putBoolean(QuestNavSubsystem.USE_FOR_POSE_KEY, true);
    tagAlignedAfter(0.02);
    seeTag(0);
    assertTrue(tagAlignedAfter(1));
    quest.setRobotPose(new Pose2d(3, 3, Rotation2d.kZero)); // now its position is the robot's guess
    assertFalse(tagAlignedAfter(0.02));
    assertFalse(tagAlignedAfter(1));
  }

  @Test
  void zeroingTheHeadingTurnsItOffEvenWhenTheHeadsetIsLeftAlone() {
    seeTag(0); // Use For Pose is off, so a reset doesn't touch the headset
    assertTrue(tagAlignedAfter(0.02));
    robot = new Pose2d(3, 3, Rotation2d.fromDegrees(20));
    quest.setRobotPose(robot);
    assertFalse(tagAlignedAfter(0.02), "at once");
    assertFalse(tagAlignedAfter(5));
  }

  @Test
  void anythingThatMovesTheRobotsPoseAwayTurnsItOff() {
    seeTag(0);
    assertTrue(tagAlignedAfter(0.02));
    robot = new Pose2d(3.5, 3, Rotation2d.kZero);
    assertTrue(tagAlignedAfter(0.1), "a moment out of step, as in a fast spin, is not a move");
    assertFalse(tagAlignedAfter(Constants.QuestNav.TAG_DISAGREE_SECONDS));
    robot = new Pose2d(3, 3, Rotation2d.kZero);
    assertTrue(tagAlignedAfter(0.02), "back on the tag's pose");
  }

  @Test
  void zeroingOntoTheSamePoseLeavesItOn() {
    seeTag(0);
    assertTrue(tagAlignedAfter(0.02));
    quest.setRobotPose(robot);
    assertTrue(tagAlignedAfter(0.02));
  }

  @Test
  void aReadingThatArrivesLateStillCountsWhileDriving() {
    tagAlignedAfter(0.02);
    var whenRead = headset.pose.toPose2d().getTranslation();
    for (int i = 1; i <= 20; i++) { // 0.4 s at 3 m/s
      move(3 + 0.06 * i, 3);
      assertFalse(tagAlignedAfter(0.02));
    }
    headset.tagReadings++;
    headset.tagPosition = whenRead;
    move(4.26, 3);
    assertTrue(tagAlignedAfter(0.02));
  }

  @Test
  void severalReadingsThatDisagreeTurnItOffButOneDoesNot() {
    seeTag(0);
    assertTrue(tagAlignedAfter(0.02));
    tagAlignedAfter(1);
    seeTag(0.9);
    assertTrue(tagAlignedAfter(0.35));
    seeTag(0.9);
    assertTrue(tagAlignedAfter(0.35));
    seeTag(0.9);
    assertFalse(tagAlignedAfter(0.35));
  }

  @Test
  void itIsOffWhileTrackingIsLost() {
    seeTag(0);
    assertTrue(tagAlignedAfter(0.02));
    headset.tracking = false;
    assertFalse(tagAlignedAfter(0.02));
  }

  @Test
  void aRebootTurnsItOff() {
    seeTag(0);
    assertTrue(tagAlignedAfter(0.02));
    headset.connected = false;
    assertFalse(tagAlignedAfter(Constants.QuestNav.REINITIALIZE_AFTER_SECONDS + 1));
    headset.connected = true;
    assertFalse(tagAlignedAfter(0.02));
  }

  @Test
  void bigJumpIsAlignmentSmallDriftIsNot() {
    var start = new Pose2d(0.7, 0.7, Rotation2d.kZero);
    assertFalse(QuestNavSubsystem.isAlignmentJump(null, start, 0.02));
    assertFalse(QuestNavSubsystem.isAlignmentJump(start, new Pose2d(0.9, 0.8, Rotation2d.kZero), 0.02));
    assertTrue(QuestNavSubsystem.isAlignmentJump(start, new Pose2d(13.6, 3.4, Rotation2d.kZero), 0.02));
  }
}
