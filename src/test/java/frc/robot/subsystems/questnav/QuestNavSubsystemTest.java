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
    Pose2d truth;
    boolean pending;
    boolean seeingTag = true;
    boolean connected = true;
    double tagError = 0; // meters between the headset's own position and where the tag puts it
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
      if (inputs.seeingTag) {
        inputs.tagReadings++;
        inputs.tagPosition = QuestNavSubsystem.questPoseFromRobot(truth).toPose2d().getTranslation()
            .plus(new edu.wpi.first.math.geometry.Translation2d(tagError, 0));
      }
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
      quest.periodic(); // the tag reading agrees with the headset's position, so it is used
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
  void aRefusedPoseIsSentAgain() {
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
      SimHooks.stepTiming(Constants.QuestNav.REANCHOR_MIN_SECONDS);
      quest.periodic();
      assertEquals(2, headset.sent.size());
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
        inputs.seeingTag = true;
        inputs.tagReadings++;
        inputs.tagPosition = QuestNavSubsystem.questPoseFromRobot(pose).toPose2d().getTranslation();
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
      quest.periodic(); // the tag reading agreed, so now it is used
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

  /** A headset tracking on its own at {@code truth}, after it took the robot's pose. */
  private static void run(QuestNavSubsystem quest, double seconds) {
    for (int i = 0; i < Math.round(seconds / 0.02); i++) {
      SimHooks.stepTiming(0.02);
      quest.periodic();
    }
  }

  @Test
  void withoutATagTheHeadsetHasLowTrustUnlessThePigeonIsReallyWrong() {
    SimHooks.pauseTiming();
    var start = new Pose2d(3, 3, Rotation2d.kZero);
    var robot = new Pose2d[] {start};
    var trust = new java.util.ArrayList<edu.wpi.first.math.Matrix<?, ?>>();
    var headset = new TagHeadset(start);
    headset.seeingTag = false;
    var quest = new QuestNavSubsystem((pose, time, deviations) -> trust.add(deviations), () -> robot[0],
        pose -> robot[0] = pose, () -> 0, () -> true, () -> false, headset);
    try {
      run(quest, 1);
      headset.truth = new Pose2d(3.4, 3, Rotation2d.fromDegrees(10)); // it drifts
      run(quest, 3);
      assertFalse(trust.isEmpty(), "it is used, not blocked");
      for (var used : trust) {
        assertTrue(used.get(0, 0) > 5, "position " + used.get(0, 0)); // the wheels and Pigeon are 0.1
        assertTrue(used.get(2, 0) > 5, "heading " + used.get(2, 0));
      }
      assertEquals(start, robot[0], "never reset");
      assertFalse(quest.isPoseTrusted());

      headset.truth = start;
      run(quest, 0.5);
      int sent = headset.sent.size();
      robot[0] = new Pose2d(3, 3, Rotation2d.fromDegrees(50)); // the Pigeon jumps; the wheels didn't turn
      run(quest, 0.9);
      assertEquals(50, robot[0].getRotation().getDegrees(), 0.1, "not at once");
      run(quest, 0.3);
      assertEquals(0, robot[0].getRotation().getDegrees(), 0.1);
      assertEquals(sent, headset.sent.size(), "the headset is right: it is left alone");
    } finally {
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(quest);
      SimHooks.resumeTiming();
    }
  }

  /** A headset that goes where it is told, and sees a tag that shows where it really is. */
  private static final class RealHeadset implements QuestNavIO {
    Pose2d told;
    Pose2d truth;
    boolean seeingTag;
    int reading;
    double lastReading = 0;
    double misread = 0;
    int sent = 0;

    @Override
    public void updateInputs(QuestNavIOInputs inputs) {
      double now = edu.wpi.first.wpilibj.Timer.getFPGATimestamp();
      inputs.connected = true;
      inputs.tracking = true;
      inputs.useForPose = true;
      inputs.seeingTag = seeingTag;
      if (seeingTag && now - lastReading >= 0.35) {
        lastReading = now;
        inputs.tagReadings = ++reading;
        inputs.tagPosition = QuestNavSubsystem.questPoseFromRobot(truth).toPose2d().getTranslation()
            .plus(new edu.wpi.first.math.geometry.Translation2d(misread, 0));
        misread = 0;
      }
      inputs.poses = new Pose3d[] {QuestNavSubsystem.questPoseFromRobot(told)};
      inputs.timestamps = new double[] {now};
      inputs.trackingFrames = new boolean[] {true};
    }

    @Override
    public void setPose(Pose3d pose) {
      told = QuestNavSubsystem.robotPoseFromQuest(pose);
      sent++;
    }
  }

  @Test
  void aTagCorrectsAPoseThatWasSetWrongOnPurpose() {
    SimHooks.pauseTiming();
    var truth = new Pose2d(12, 5, Rotation2d.fromDegrees(30));
    for (double wrongBy : new double[] {0.45, 1, 6}) {
      var robot = new Pose2d[] {truth};
      var headset = new RealHeadset();
      headset.told = truth;
      headset.truth = truth;
      var quest = new QuestNavSubsystem[1];
      quest[0] = new QuestNavSubsystem((pose, time, deviations) -> {}, () -> robot[0], pose -> {
        robot[0] = pose;
        quest[0].setRobotPose(pose); // as the drivetrain does after every reset
      }, () -> 0, () -> true, () -> false, headset);
      try {
        run(quest[0], 1);
        robot[0] = new Pose2d(12 - wrongBy, 5, truth.getRotation());
        quest[0].setRobotPose(robot[0]);
        run(quest[0], 2);
        assertEquals(12 - wrongBy, robot[0].getX(), 0.01, "stays where it was put until a tag is seen");
        headset.seeingTag = true;
        run(quest[0], 1.2);
        assertEquals(0, robot[0].getTranslation().getDistance(truth.getTranslation()), 0.01, "wrong by " + wrongBy);
        assertEquals(30, robot[0].getRotation().getDegrees(), 0.1);
        assertEquals(0, headset.told.getTranslation().getDistance(truth.getTranslation()), 0.01, "the headset too");
        run(quest[0], 1);
        assertTrue(SmartDashboard.getBoolean("QuestNav/Tag Aligned", false));
        assertTrue(quest[0].isPoseTrusted());
        int sent = headset.sent;
        headset.misread = 2;
        run(quest[0], 2);
        assertEquals(sent, headset.sent, "one misread tag moves nothing");
        assertEquals(12, robot[0].getX(), 0.01);
      } finally {
        edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(quest[0]);
      }
    }
    SimHooks.resumeTiming();
  }

  @Test
  void aTagMovesNothingWithUseForPoseOff() {
    SimHooks.pauseTiming();
    var start = new Pose2d(3, 3, Rotation2d.kZero);
    var headset = new TagHeadset(start);
    headset.tagError = 1;
    var quest = new QuestNavSubsystem((pose, time, deviations) -> { throw new AssertionError("fused"); }, () -> start,
        pose -> { throw new AssertionError("moved"); }, () -> 0, () -> true, () -> false, headset);
    SmartDashboard.putBoolean(QuestNavSubsystem.USE_FOR_POSE_KEY, false);
    try {
      run(quest, 2);
      assertTrue(headset.sent.isEmpty());
    } finally {
      SmartDashboard.putBoolean(QuestNavSubsystem.USE_FOR_POSE_KEY, true);
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(quest);
      SimHooks.resumeTiming();
    }
  }

  /** WPILib's own estimator with the robot standing still, 10 degrees and 1 m off from the readings. */
  private static final class Estimator {
    final edu.wpi.first.math.kinematics.SwerveModulePosition[] wheels = new edu.wpi.first.math.kinematics.SwerveModulePosition[4];
    final edu.wpi.first.math.estimator.SwerveDrivePoseEstimator estimator;
    double time = 0;

    Estimator() {
      var kinematics = new edu.wpi.first.math.kinematics.SwerveDriveKinematics(
          new edu.wpi.first.math.geometry.Translation2d(0.3, 0.3), new edu.wpi.first.math.geometry.Translation2d(0.3, -0.3),
          new edu.wpi.first.math.geometry.Translation2d(-0.3, 0.3), new edu.wpi.first.math.geometry.Translation2d(-0.3, -0.3));
      java.util.Arrays.setAll(wheels, i -> new edu.wpi.first.math.kinematics.SwerveModulePosition());
      estimator = new edu.wpi.first.math.estimator.SwerveDrivePoseEstimator(kinematics, Rotation2d.kZero, wheels,
          new Pose2d(4, 3, Rotation2d.fromDegrees(10)));
    }

    Pose2d read(double seconds, edu.wpi.first.math.Matrix<edu.wpi.first.math.numbers.N3, edu.wpi.first.math.numbers.N1> trust) {
      time += seconds;
      estimator.updateWithTime(time, Rotation2d.kZero, wheels);
      estimator.addVisionMeasurement(new Pose2d(3, 3, Rotation2d.kZero), time, trust);
      return estimator.getEstimatedPosition();
    }
  }

  @Test
  void theHeadsetsOwnTrackingPullsSlowlyAtAnyFrameRate() {
    for (double period : new double[] {0.05, 0.02, 0.01}) {
      var robot = new Estimator();
      Pose2d pose = null;
      for (int i = 0; i < Math.round(1 / period); i++) pose = robot.read(period, QuestNavSubsystem.lowTrust(period, false, 0));
      assertEquals(0.905, pose.getX() - 3, 0.02, "about a tenth of the way after 1 s, period " + period);
      assertEquals(9.83, pose.getRotation().getDegrees(), 0.05);
    }
    var gap = new Estimator().read(5, QuestNavSubsystem.lowTrust(5, false, 0));
    assertEquals(1, gap.getX() - 3, 0.02, "no big pull after a gap");
  }

  @Test
  void afterASlideOrQuickTurnTheHeadsetCorrectsSmallErrorsFaster() {
    var settled = new Estimator();
    var turning = new Estimator();
    Pose2d after = null, during = null;
    for (int i = 0; i < 75; i++) { // 1.5 s
      after = settled.read(0.02, QuestNavSubsystem.lowTrust(0.02, true, 10));
      during = turning.read(0.02, QuestNavSubsystem.lowTrust(0.02, true, -300));
    }
    assertEquals(0.22, after.getX() - 3, 0.05, "most of the 1 m");
    assertEquals(4.7, after.getRotation().getDegrees(), 0.5, "half of the 10 degrees");
    assertTrue(during.getRotation().getDegrees() > 9.5, "the heading waits until the turn is over");
  }

  @Test
  void aTagCorrectsASmallHeadingErrorSmoothly() {
    var robot = new Estimator();
    var trust = edu.wpi.first.math.VecBuilder.fill(Constants.QuestNav.STD_DEV_XY_TAG,
        Constants.QuestNav.STD_DEV_XY_TAG, Constants.QuestNav.STD_DEV_HEADING_TAG);
    double after = 10;
    for (int i = 0; i < 200; i++) {
      double heading = robot.read(0.02, trust).getRotation().getDegrees();
      assertTrue(after - heading < 0.5, "no sudden turn");
      after = heading;
    }
    assertEquals(0, after, 1);
  }
}
