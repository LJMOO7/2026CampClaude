package frc.robot.subsystems.questnav;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class QuestNavSubsystemTest {
  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
  }

  @Test
  void headsetPoseAndRobotPoseConvertBackAndForth() {
    Pose2d robot = new Pose2d(5.2, 3.1, Rotation2d.fromDegrees(37));
    Pose2d back = QuestNavSubsystem.robotPoseFromQuest(QuestNavSubsystem.questPoseFromRobot(robot));
    assertEquals(robot.getX(), back.getX(), 1e-9);
    assertEquals(robot.getY(), back.getY(), 1e-9);
    assertEquals(robot.getRotation().getRadians(), back.getRotation().getRadians(), 1e-9);
  }

  @Test
  void aBackwardHeadsetSitsBehindTheRobotAndFacesTheWayItDoesNot() {
    // Robot at (4, 2) facing field +x. The headset is mounted backward, behind the center.
    Pose3d quest = QuestNavSubsystem.questPoseFromRobot(new Pose2d(4, 2, Rotation2d.kZero));
    assertTrue(quest.getX() < 4, "headset is behind the robot's center");
    assertEquals(2, quest.getY(), 1e-9);
    assertEquals(180, Math.abs(quest.toPose2d().getRotation().getDegrees()), 1e-6);
    // And a reading from the headset gives the robot's pose back, turned any way.
    Pose2d robot = new Pose2d(7.3, 1.4, Rotation2d.fromDegrees(-112));
    Pose2d back = QuestNavSubsystem.robotPoseFromQuest(QuestNavSubsystem.questPoseFromRobot(robot));
    assertEquals(robot.getX(), back.getX(), 1e-9);
    assertEquals(robot.getY(), back.getY(), 1e-9);
    assertEquals(robot.getRotation().getDegrees(), back.getRotation().getDegrees(), 1e-6);
  }

  @Test
  void headsetSitsAtTheMountOffsetTurnedWithTheRobot() {
    var offset = Constants.QuestNav.ROBOT_TO_QUEST.getTranslation();
    // Facing 90 degrees (field +y), the headset's forward offset points along field +y.
    Pose3d quest = QuestNavSubsystem.questPoseFromRobot(new Pose2d(2, 2, Rotation2d.kCCW_90deg));
    assertEquals(2 - offset.getY(), quest.getX(), 1e-9);
    assertEquals(2 + offset.getX(), quest.getY(), 1e-9);
    assertEquals(offset.getZ(), quest.getZ(), 1e-9);
  }

  @Test
  void readingsOutsideTheFieldAreIgnored() {
    assertTrue(QuestNavSubsystem.isOnField(new Pose2d(1, 1, Rotation2d.kZero)));
    assertTrue(QuestNavSubsystem.isOnField(new Pose2d(-0.1, Constants.Field.WIDTH + 0.1, Rotation2d.kZero)));
    assertFalse(QuestNavSubsystem.isOnField(new Pose2d(-1, 4, Rotation2d.kZero)));
    assertFalse(QuestNavSubsystem.isOnField(new Pose2d(Constants.Field.LENGTH + 1, 4, Rotation2d.kZero)));
  }

  @Test
  void withNoHeadsetNothingReachesThePoseEstimate() {
    // QuestNav counts as connected if data arrived in the last 120 ms, and with no data at all
    // that is true until the sim clock is 120 ms old. Move the clock past it.
    SimHooks.pauseTiming();
    SimHooks.stepTiming(1.0);
    SimHooks.resumeTiming();
    int[] calls = {0};
    var questNav = new QuestNavSubsystem((pose, time, stdDevs) -> calls[0]++);
    SmartDashboard.putBoolean(QuestNavSubsystem.USE_FOR_POSE_KEY, true);
    SmartDashboard.updateValues();
    questNav.setRobotPose(new Pose2d(3, 3, Rotation2d.kZero));
    for (int i = 0; i < 10; i++) {
      questNav.periodic();
    }
    assertEquals(0, calls[0]);
    assertFalse(questNav.isConnected());
    assertNull(questNav.getLastRobotPose());
  }

  /** A headset that already sees a tag at {@code truth}, and records what it is told. */
  private static final class TagHeadset implements QuestNavIO {
    final Pose2d truth;
    boolean pending;
    boolean seeingTag = true;
    boolean connected = true;
    final java.util.List<Pose3d> sent = new java.util.ArrayList<>();

    TagHeadset(Pose2d truth) {
      this.truth = truth;
    }

    @Override
    public void updateInputs(QuestNavIOInputs inputs) {
      inputs.connected = connected;
      inputs.tracking = connected;
      inputs.useForPose = SmartDashboard.getBoolean(QuestNavSubsystem.USE_FOR_POSE_KEY, false);
      inputs.tagStatusPending = pending;
      inputs.seeingTag = seeingTag && !pending;
      inputs.poses = new Pose3d[] {QuestNavSubsystem.questPoseFromRobot(truth)};
      inputs.timestamps = new double[] {edu.wpi.first.wpilibj.Timer.getFPGATimestamp()};
      inputs.trackingFrames = new boolean[] {true};
    }

    @Override
    public void setPose(Pose3d pose) {
      sent.add(pose);
    }
  }

  @Test
  void aHeadsetThatSeesATagAtStartupMovesTheRobotThereByDefault() {
    var truth = new Pose2d(13.478, 2.955, Rotation2d.kZero);
    var robot = new Pose2d[] {new Pose2d(16, 4, Rotation2d.k180deg)}; // where the code starts
    var headset = new TagHeadset(truth);
    var quest = new QuestNavSubsystem((pose, time, deviations) -> {}, () -> robot[0], pose -> robot[0] = pose, headset);
    try {
      headset.pending = true; // the first look at the headset's tag log hasn't come back yet
      quest.periodic();
      quest.setRobotPose(robot[0]); // the alliance arrives and zeroes the heading
      quest.periodic();
      assertTrue(headset.sent.isEmpty(), "the headset's own position must not be overwritten with a guess");

      headset.pending = false;
      quest.periodic();
      assertTrue(headset.sent.isEmpty());
      assertEquals(0, robot[0].getTranslation().getDistance(truth.getTranslation()), 0.01);
      assertEquals(0, robot[0].getRotation().minus(truth.getRotation()).getDegrees(), 0.1);
      assertTrue(quest.isPoseTrusted());
    } finally {
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(quest);
    }
  }

  @Test
  void aHeadsetWithNoTagStartsFromTheRobotsPose() {
    var robot = new Pose2d(16, 4, Rotation2d.k180deg);
    var headset = new TagHeadset(new Pose2d(3, 3, Rotation2d.kZero));
    headset.seeingTag = false;
    var quest = new QuestNavSubsystem((pose, time, deviations) -> {}, () -> robot,
        pose -> { throw new AssertionError("nothing may reset the robot without a tag"); }, headset);
    try {
      quest.periodic();
      assertEquals(1, headset.sent.size());
      assertEquals(0, QuestNavSubsystem.robotPoseFromQuest(headset.sent.get(0)).getTranslation()
          .getDistance(robot.getTranslation()), 0.01);
    } finally {
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(quest);
    }
  }

  @Test
  void nothingIsSentToAHeadsetThatIsNotConnected() {
    var robot = new Pose2d(16, 4, Rotation2d.k180deg);
    var headset = new TagHeadset(new Pose2d(3, 3, Rotation2d.kZero));
    headset.seeingTag = false;
    headset.connected = false;
    var quest = new QuestNavSubsystem((pose, time, deviations) -> {}, () -> robot, pose -> {}, headset);
    try {
      quest.periodic();
      quest.setRobotPose(robot); // the alliance arrives before the headset does
      quest.periodic();
      assertTrue(headset.sent.isEmpty(), "it would be refused as too old once the headset connects");
      headset.connected = true;
      quest.periodic();
      assertEquals(1, headset.sent.size(), "sent as soon as the headset is there");
    } finally {
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(quest);
    }
  }

  @Test
  void aRefusedPoseIsSentAgainAndTheHeadsetIsNotUsedUntilThen() {
    SimHooks.pauseTiming();
    var robot = new Pose2d(16, 4, Rotation2d.k180deg);
    var headset = new TagHeadset(robot);
    headset.seeingTag = false;
    var quest = new QuestNavSubsystem((pose, time, deviations) -> {}, () -> robot, pose -> {}, headset);
    try {
      quest.periodic();
      assertEquals(1, headset.sent.size());
      SimHooks.stepTiming(0.1);
      quest.poseRefused("Pose Reset Command too old");
      quest.periodic();
      assertEquals(1, headset.sent.size(), "not every loop");
      assertFalse(SmartDashboard.getBoolean("QuestNav/Fusing Pose", true));
      SimHooks.stepTiming(Constants.QuestNav.REANCHOR_MIN_SECONDS);
      quest.periodic();
      assertEquals(2, headset.sent.size());
      assertTrue(SmartDashboard.getBoolean("QuestNav/Fusing Pose", false));
    } finally {
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(quest);
      SimHooks.resumeTiming();
    }
  }

  @Test
  void trustRequiresAFreshAcceptedFrameAndClearsWhenTrackingIsLost() {
    SimHooks.pauseTiming();
    var pose = new Pose2d(2, 4, Rotation2d.kZero);
    class TestHeadset implements QuestNavIO {
      boolean deliverFrame;
      boolean tracking = true;
      boolean useForPose = true;

      @Override
      public void updateInputs(QuestNavIOInputs inputs) {
        inputs.connected = true;
        inputs.tracking = tracking;
        inputs.useForPose = useForPose;
        inputs.poses = deliverFrame ? new Pose3d[] {QuestNavSubsystem.questPoseFromRobot(pose)} : new Pose3d[0];
        inputs.timestamps = deliverFrame
            ? new double[] {edu.wpi.first.wpilibj.Timer.getFPGATimestamp()} : new double[0];
        inputs.trackingFrames = deliverFrame ? new boolean[] {tracking} : new boolean[0];
      }
    }
    var headset = new TestHeadset();
    var quest = new QuestNavSubsystem((measurement, time, deviations) -> {}, () -> pose, ignored -> {}, headset);
    try {
      quest.periodic();
      assertFalse(quest.isPoseTrusted(), "anchoring alone is insufficient");
      SimHooks.stepTiming(Constants.QuestNav.RESET_SETTLE_SECONDS + 0.02);

      headset.deliverFrame = true;
      quest.periodic();
      assertTrue(quest.isPoseTrusted());
      headset.deliverFrame = false;
      SimHooks.stepTiming(0.26);
      quest.periodic();
      assertFalse(quest.isPoseTrusted(), "no recent frame");

      headset.deliverFrame = true;
      quest.periodic();
      assertTrue(quest.isPoseTrusted());
      headset.tracking = false;
      quest.periodic();
      assertFalse(quest.isPoseTrusted());
      headset.tracking = true;
      headset.useForPose = false;
      quest.periodic();
      assertFalse(quest.isPoseTrusted());
    } finally {
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(quest);
      SimHooks.resumeTiming();
    }
  }

  @Test
  void cameraIsPublishedOnlyWhenAStreamUrlIsSet() {
    var table = NetworkTableInstance.getDefault().getTable("CameraPublisher");
    QuestNavSubsystem.publishCamera("QuestNavTest", "");
    assertFalse(table.getSubTables().contains("QuestNavTest"));
    QuestNavSubsystem.publishCamera("QuestNavTest", "http://10.12.8.20:5800/stream.mjpg");
    assertArrayEquals(new String[] {"mjpg:http://10.12.8.20:5800/stream.mjpg"},
        table.getSubTable("QuestNavTest").getEntry("streams").getStringArray(new String[0]));
  }

  @Test
  void alignmentStateIsReadFromTheRawFrame() {
    // frame_count=7 (field 1), timestamp (field 2, 8 bytes), a 2-byte pose (field 3), alignment_state=3 (field 6)
    byte[] frame = {0x08, 0x07, 0x11, 1, 2, 3, 4, 5, 6, 7, 8, 0x1a, 0x02, 0x55, 0x66, 0x30, 0x03};
    assertEquals(QuestNavSubsystem.ALIGNMENT_TAG_ALIGNED, QuestNavSubsystem.alignmentState(frame));
    assertEquals("Tag Aligned", QuestNavSubsystem.alignmentName(QuestNavSubsystem.ALIGNMENT_TAG_ALIGNED));
    assertEquals(QuestNavSubsystem.ALIGNMENT_UNKNOWN, QuestNavSubsystem.alignmentState(new byte[0]));
    assertEquals(QuestNavSubsystem.ALIGNMENT_UNKNOWN,
        QuestNavSubsystem.alignmentState(new byte[] {0x08, 0x07}));
    assertEquals(QuestNavSubsystem.ALIGNMENT_UNKNOWN,
        QuestNavSubsystem.alignmentState(new byte[] {0x1a, 0x7f, 0x01}));
  }

  @Test
  void nothingIsFusedWithTheToggleOff() {
    for (boolean connected : new boolean[] {true, false}) {
      for (boolean anchored : new boolean[] {true, false}) {
        assertFalse(QuestNavSubsystem.shouldFuse(false, connected, anchored));
      }
    }
    assertTrue(QuestNavSubsystem.shouldFuse(true, true, true));
    assertFalse(QuestNavSubsystem.shouldFuse(true, true, false));
    assertFalse(QuestNavSubsystem.shouldFuse(true, false, true));
  }

  @Test
  void headsetPositionIsTrustedMoreThanWheelsButItsHeadingBarelyAtAll() {
    double odometry = 0.1; // the pose estimator's default for wheels + gyro
    assertTrue(Constants.QuestNav.STD_DEV_XY < odometry);
    assertTrue(Constants.QuestNav.STD_DEV_HEADING > odometry);
  }
}
