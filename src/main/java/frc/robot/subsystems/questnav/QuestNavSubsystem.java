package frc.robot.subsystems.questnav;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.Dashboard;
import frc.robot.util.LoopTiming;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

/**
 * QuestNav: reads the robot's field position from a Meta Quest headset mounted on the robot
 * and, when turned on, feeds it into the drivebase's pose estimate. Follows the QuestNav
 * quick start (https://questnav.gg/docs/getting-started/quick-start).
 *
 * <p>It is on by default (Constants.QuestNav.USE_FOR_POSE) and relies on the measured headset
 * mount, Constants.QuestNav.ROBOT_TO_QUEST. If the headset is moved, turn off QuestNav/Use For
 * Pose on the dashboard and measure the mount again.
 *
 * <p>Whenever the code redefines where the robot is (a pose or gyro reset), call
 * {@link #setRobotPose} so the headset agrees; RobotContainer does this for every reset.
 */
public class QuestNavSubsystem extends SubsystemBase {

  /** Where readings go: the drivebase's addVisionMeasurement. */
  @FunctionalInterface
  public interface VisionMeasurementConsumer {
    void accept(Pose2d robotPose, double timestampSeconds, Matrix<N3, N1> stdDevs);
  }

  static final String USE_FOR_POSE_KEY = "QuestNav/Use For Pose";

  private static final Matrix<N3, N1> STD_DEVS_TAG = VecBuilder.fill(
      Constants.QuestNav.STD_DEV_XY_TAG, Constants.QuestNav.STD_DEV_XY_TAG, Constants.QuestNav.STD_DEV_HEADING_TAG);
  private static final Matrix<N3, N1> STD_DEVS = VecBuilder.fill(
      Constants.QuestNav.STD_DEV_XY, Constants.QuestNav.STD_DEV_XY, Constants.QuestNav.STD_DEV_HEADING);

  private static final double ODOMETRY_STD_DEV = 0.1; // the pose estimator's own, for the wheels and Pigeon

  private final QuestNavIO io;
  private final QuestNavIOInputsAutoLogged inputs = new QuestNavIOInputsAutoLogged();
  private final VisionMeasurementConsumer measurements;
  // The robot's own pose estimate (its heading is the Pigeon's) and a way to reset it. Both may
  // be null (the headset is then just fused, with no cross-check and no tag reset).
  private final Supplier<Pose2d> robotPose;
  private final Consumer<Pose2d> resetRobotPose;
  private final DoubleSupplier wheelHeading;
  private final BooleanSupplier pigeonWorking;
  private final BooleanSupplier movedFastLately;
  private final QuestPoseGate gate = new QuestPoseGate();
  private boolean ownResetInProgress = false;
  private boolean disagrees = false;
  private double lastTrustedFrameTime = Double.NEGATIVE_INFINITY;
  private static final double MAX_TRUSTED_FRAME_AGE = 0.25;
  private double lastAnchorTime = Double.NEGATIVE_INFINITY;

  // Readings older than this (FPGA seconds) were sent before the headset took the last reset.
  private double ignoreReadingsBefore = Double.NEGATIVE_INFINITY;
  private Pose2d lastRobotPose = null;
  // The headset's own pose from the newest frame (no mount offset applied) and when it was
  // measured. The mount calibration reads these.
  private Pose2d lastQuestPose = null;
  private Rotation3d lastQuestRotation = null;
  private double lastQuestPoseTime = Double.NEGATIVE_INFINITY;
  private boolean wasConnected = false;
  // True once the headset has been told where the robot is (a reset, or the robot's pose when it
  // connected or Use For Pose went on). From then on its own tracking is compared with the Pigeon.
  private boolean anchored = false;
  private double lastConnectedTime = 0;

  private final Field2d questField = new Field2d();
  // This headset version doesn't report whether the tags aligned it, so the dashboard shows
  // what the robot can see: a pose reset it sent, or a tag reading that the headset's own position
  // agrees with. A jump means the headset moved itself: it needs a new reading to count again.
  private int inferredAlignment = ALIGNMENT_UNALIGNED;
  private Pose2d previousFramePose = null;
  private double previousFrameTime = 0;
  private double lastPoseMatchTime = Double.NEGATIVE_INFINITY;
  // Where the headset was lately: a tag reading arrives up to about half a second late.
  private record TimedPosition(double time, Translation2d position) {}
  private final java.util.ArrayDeque<TimedPosition> recentPositions = new java.util.ArrayDeque<>();
  private int tagReadings = 0;
  private double tagReadingTime = Double.NEGATIVE_INFINITY;
  // How far off the headset was by each of the last tag readings in a row that didn't agree with it.
  private final java.util.List<Translation2d> tagMisses = new java.util.ArrayList<>();

  private final StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
      .getStructTopic("/QuestNav/Robot Pose", Pose2d.struct).publish();

  // Real robot only: the sim has no headset.
  private final Alert disconnectedAlert = new Alert(
      "QuestNav Disconnected: The headset isn't sending data.", AlertType.kWarning);
  private final Alert lowBatteryAlert = new Alert(
      "QuestNav Battery Low: Charge the headset.", AlertType.kWarning);
  private final Alert disagreeAlert = new Alert(
      "QuestNav heading disagrees with the Pigeon.", AlertType.kWarning);
  // Stays up until the pose or heading is reset by hand.
  private final Alert pigeonWrongAlert = new Alert(
      "Pigeon Heading Was Wrong: Took the headset's pose instead. Check the Pigeon.", AlertType.kWarning);

  public QuestNavSubsystem(VisionMeasurementConsumer measurements) {
    this(measurements, null, null, null);
  }

  /**
   * @param robotPose the robot's own pose estimate: the headset is started from it, and its
   *     heading (the Pigeon's) is checked against the headset's
   * @param resetRobotPose resets the robot's pose (to the headset's, when a tag or a wrong Pigeon
   *     calls for it)
   * @param wheelHeading how far the wheels say the robot has turned (radians, from any start): decides
   *     whether the Pigeon or the headset is wrong when they disagree
   * @param pigeonWorking the Pigeon is responding
   * @param movedFastLately a slide or quick turn has just thrown the wheels' pose off a little
   */
  public QuestNavSubsystem(VisionMeasurementConsumer measurements, Supplier<Pose2d> robotPose,
      Consumer<Pose2d> resetRobotPose, DoubleSupplier wheelHeading, BooleanSupplier pigeonWorking,
      BooleanSupplier movedFastLately) {
    this(measurements, robotPose, resetRobotPose, wheelHeading, pigeonWorking, movedFastLately, null);
  }

  QuestNavSubsystem(VisionMeasurementConsumer measurements, Supplier<Pose2d> robotPose,
      Consumer<Pose2d> resetRobotPose, QuestNavIO inputIO) {
    this(measurements, robotPose, resetRobotPose, () -> Double.NaN, () -> true, () -> false, inputIO);
  }

  QuestNavSubsystem(VisionMeasurementConsumer measurements, Supplier<Pose2d> robotPose,
      Consumer<Pose2d> resetRobotPose, DoubleSupplier wheelHeading, BooleanSupplier pigeonWorking,
      BooleanSupplier movedFastLately, QuestNavIO inputIO) {
    this.movedFastLately = movedFastLately;
    this.wheelHeading = wheelHeading;
    this.pigeonWorking = pigeonWorking;
    this.measurements = measurements;
    this.robotPose = robotPose;
    this.resetRobotPose = resetRobotPose;
    SmartDashboard.putBoolean(USE_FOR_POSE_KEY, Constants.QuestNav.USE_FOR_POSE);
    SmartDashboard.putData("QuestNav Field", questField);
    publishCamera("QuestNav", Constants.QuestNav.CAMERA_STREAM_URL);
    SmartDashboard.putString(COMMAND_ERROR_KEY, "none");
    io = inputIO != null ? inputIO : createIO();
  }

  private QuestNavIO createIO() {
    if (Logger.hasReplaySource()) {
      return new QuestNavIO() {};
    }
    return new QuestNavIONetworkTables(this::poseRefused);
  }

  /**
   * Compares each new tag reading with where the headset says it was, as soon as it arrives. A tag is
   * always believed: if the headset is somewhere else, it and the robot are moved.
   */
  private void updateInferredAlignment(double now, boolean fusing) {
    boolean newReading = inputs.tagReadings != tagReadings;
    if (newReading) {
      tagReadings = inputs.tagReadings;
      tagReadingTime = now;
    }
    // A reading from before the last reset says nothing about where the headset is now.
    if (!inputs.tracking || tagReadingTime < ignoreReadingsBefore || recentPositions.isEmpty()
        || now - tagReadingTime > Constants.QuestNav.TAG_READING_SECONDS) {
      return;
    }
    // The closest it came to the tag's position lately, so driving isn't mistaken for being off.
    Translation2d off = null;
    for (var recent : recentPositions) {
      var difference = inputs.tagPosition.minus(recent.position());
      if (off == null || difference.getNorm() < off.getNorm()) off = difference;
    }
    if (off.getNorm() < Constants.QuestNav.TAG_AGREES_METERS) {
      inferredAlignment = ALIGNMENT_TAG_ALIGNED;
      tagMisses.clear();
    } else if (newReading && Double.isFinite(off.getNorm())) {
      final var latest = off;
      tagMisses.removeIf(miss -> miss.getDistance(latest) > Constants.QuestNav.TAG_AGREES_METERS);
      tagMisses.add(latest);
      if (tagMisses.size() >= (inferredAlignment == ALIGNMENT_TAG_ALIGNED
          ? Constants.QuestNav.TAG_MOVES_AFTER_ALIGNED : Constants.QuestNav.TAG_MOVES_AFTER)) {
        inferredAlignment = ALIGNMENT_UNALIGNED;
        if (fusing) moveToTag();
      }
    }
  }

  /** Moves the robot and headset by the average of the last tag readings. They don't include a heading. */
  private void moveToTag() {
    if (robotPose == null || resetRobotPose == null || lastRobotPose == null) return;
    var move = Translation2d.kZero;
    for (var miss : tagMisses) move = move.plus(miss.div(tagMisses.size()));
    var there = new Pose2d(lastRobotPose.getTranslation().plus(move), robotPose.get().getRotation());
    if (!isOnField(there)) return;
    System.out.println("[QuestNav] A tag puts the headset " + Math.round(move.getNorm() * 100)
        + " cm away: moved the robot and headset to " + there);
    moveRobotTo(there);
    anchorHeadset(there);
  }

  /** True if the robot's pose was reset, or drifted, away from where the headset says the robot is. */
  private boolean robotPoseMovedAway(double now) {
    Pose2d pose = robotPose == null ? null : robotPose.get();
    if (pose == null || lastRobotPose == null
        || (pose.getTranslation().getDistance(lastRobotPose.getTranslation()) < Constants.QuestNav.TAG_AGREES_METERS
            && Math.abs(pose.getRotation().minus(lastRobotPose.getRotation()).getDegrees())
                < Constants.QuestNav.TAG_AGREES_DEGREES)) {
      lastPoseMatchTime = now;
    }
    return now - lastPoseMatchTime >= Constants.QuestNav.TAG_DISAGREE_SECONDS;
  }

  /**
   * The headset refused the pose it was sent (usually because it arrived late), so it is still
   * somewhere else. Stop using it until periodic() has sent the pose again.
   */
  void poseRefused(String error) {
    anchored = false;
    String text = error + " (pose sent: " + lastPoseSent + ")";
    SmartDashboard.putString(COMMAND_ERROR_KEY, text);
    System.out.println("[QuestNav] command failed: " + text);
  }

  static final String COMMAND_ERROR_KEY = "QuestNav/Last Command Error";
  private Pose3d lastPoseSent = null;

  static final int ALIGNMENT_UNKNOWN = 0;
  static final int ALIGNMENT_UNALIGNED = 1;
  static final int ALIGNMENT_POSE_RESET = 2;
  static final int ALIGNMENT_TAG_ALIGNED = 3;
  static final int ALIGNMENT_REALIGNING = 4;

  /** The one gate for sending headset readings to the pose estimator: nothing goes with the toggle off. */
  static boolean shouldFuse(boolean useForPose, boolean connected, boolean anchored) {
    return useForPose && connected && anchored;
  }

  /** True if the headset's pose moved further in {@code seconds} than the robot could have driven it. */
  static boolean isAlignmentJump(Pose2d previous, Pose2d next, double seconds) {
    return previous != null && previous.getTranslation().getDistance(next.getTranslation())
        > Constants.QuestNav.ALIGNMENT_JUMP_METERS + Constants.MAX_SPEED * Math.max(0, seconds);
  }

  static String alignmentName(int state) {
    return switch (state) {
      case ALIGNMENT_UNALIGNED -> "Unaligned";
      case ALIGNMENT_POSE_RESET -> "Pose Reset";
      case ALIGNMENT_TAG_ALIGNED -> "Tag Aligned";
      case ALIGNMENT_REALIGNING -> "Realigning";
      default -> "Unknown";
    };
  }

  /**
   * Reads alignment_state (field 6, a varint) out of a serialized QuestNav frame. The headset
   * reports whether AprilTags have aligned its pose to the field, not which tag it sees.
   * Returns ALIGNMENT_UNKNOWN when the field is missing or the bytes are malformed.
   */
  static int alignmentState(byte[] frame) {
    int i = 0;
    while (i < frame.length) {
      long[] tag = readVarint(frame, i);
      if (tag == null) {
        return ALIGNMENT_UNKNOWN;
      }
      i = (int) tag[1];
      int field = (int) (tag[0] >>> 3);
      switch ((int) (tag[0] & 7)) {
        case 0 -> {
          long[] v = readVarint(frame, i);
          if (v == null) {
            return ALIGNMENT_UNKNOWN;
          }
          i = (int) v[1];
          if (field == 6) {
            return v[0] >= 0 && v[0] <= ALIGNMENT_REALIGNING ? (int) v[0] : ALIGNMENT_UNKNOWN;
          }
        }
        case 1 -> i += 8;
        case 5 -> i += 4;
        case 2 -> {
          long[] len = readVarint(frame, i);
          if (len == null) {
            return ALIGNMENT_UNKNOWN;
          }
          i = (int) len[1] + (int) len[0];
        }
        default -> {
          return ALIGNMENT_UNKNOWN;
        }
      }
    }
    return ALIGNMENT_UNKNOWN;
  }

  /** Returns {value, nextIndex}, or null if the varint runs off the end. */
  private static long[] readVarint(byte[] b, int start) {
    long value = 0;
    for (int shift = 0, i = start; i < b.length && shift < 64; shift += 7, i++) {
      value |= (long) (b[i] & 0x7f) << shift;
      if ((b[i] & 0x80) == 0) {
        return new long[] {value, i + 1};
      }
    }
    return null;
  }

  /**
   * Shows the headset's video on the dashboard as the "QuestNav" camera (Elastic's Cameras
   * tab). QuestNav doesn't send video, so this only works when something on the headset serves
   * an MJPEG stream at {@code url}. Does nothing when the url is empty.
   *
   * <p>The dashboard streams straight from the headset, so only the address is published, the way
   * CameraServer would. CameraServer itself would load OpenCV and start several threads, which the
   * roboRIO 1 doesn't have the memory for.
   */
  static void publishCamera(String name, String url) {
    if (url == null || url.isBlank()) {
      return;
    }
    var table = NetworkTableInstance.getDefault().getTable("CameraPublisher").getSubTable(name);
    table.getEntry("source").setString("ip:" + url);
    table.getEntry("description").setString(name);
    table.getEntry("connected").setBoolean(true);
    table.getEntry("streams").setStringArray(new String[] {"mjpg:" + url});
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("QuestNav", inputs);
    boolean connected = inputs.connected;
    boolean tracking = inputs.tracking;
    int battery = inputs.batteryPercent;
    boolean useForPose = inputs.useForPose;
    int reportedAlignment = inputs.alignment;
    boolean seeingTag = inputs.seeingTag;
    double now = Timer.getFPGATimestamp();
    if (!useForPose) {
      anchored = false; // switching it on again starts the headset from the robot's pose then
    }
    if (connected) {
      lastConnectedTime = now;
    } else if (now - lastConnectedTime > Constants.QuestNav.REINITIALIZE_AFTER_SECONDS) {
      // A headset that was gone for a while (reboot) has lost where it was.
      anchored = false;
      inferredAlignment = ALIGNMENT_UNALIGNED;
      previousFramePose = null;
      recentPositions.clear();
    }
    // The headset tracks itself. If it sees an AprilTag it already knows where it is, so
    // leave it alone: its next reading moves the robot there. Otherwise start it from the robot's
    // pose (the Pigeon's), not from whatever the AprilTags last told it. Wait for the first look
    // at its tag log, so a guess never overwrites a good position just after the code starts.
    if (useForPose && connected && !anchored && !inputs.tagStatusPending
        && robotPose != null && robotPose.get() != null) {
      if (tracking && seeingTag && resetRobotPose != null) {
        gate.anchored();
        anchored = true;
      } else if (now - lastAnchorTime >= Constants.QuestNav.REANCHOR_MIN_SECONDS) {
        anchorHeadset(robotPose.get());
      }
    }
    boolean fusing = shouldFuse(useForPose, connected, anchored);
    if (!fusing || !tracking) {
      lastTrustedFrameTime = Double.NEGATIVE_INFINITY;
    }

    // Always read the frames, so old ones don't pile up while fusion is off.
    for (int i = 0; i < inputs.poses.length; i++) {
      Pose3d questPose = inputs.poses[i];
      double timestamp = inputs.timestamps[i];
      if (!inputs.trackingFrames[i] || timestamp < ignoreReadingsBefore) {
        lastTrustedFrameTime = Double.NEGATIVE_INFINITY;
        continue;
      }
      lastQuestPose = questPose.toPose2d();
      lastQuestRotation = questPose.getRotation();
      lastQuestPoseTime = timestamp;
      Pose2d fromQuest = robotPoseFromQuest(questPose);
      double sincePrevious = timestamp - previousFrameTime;
      double turnRate = previousFramePose == null ? 0
          : fromQuest.getRotation().minus(previousFramePose.getRotation()).getDegrees() / Math.max(0.001, sincePrevious);
      if (isAlignmentJump(previousFramePose, fromQuest, sincePrevious)) {
        inferredAlignment = ALIGNMENT_UNALIGNED;
        recentPositions.clear();
      }
      recentPositions.addLast(new TimedPosition(timestamp, lastQuestPose.getTranslation()));
      while (timestamp - recentPositions.getFirst().time() > Constants.QuestNav.TAG_READING_SECONDS) {
        recentPositions.removeFirst();
      }
      previousFramePose = fromQuest;
      previousFrameTime = timestamp;
      if (!isOnField(fromQuest)) {
        lastTrustedFrameTime = Double.NEGATIVE_INFINITY;
        continue;
      }
      lastRobotPose = fromQuest;
      if (!fusing) {
        continue;
      }
      if (robotPose == null || resetRobotPose == null) {
        lastTrustedFrameTime = timestamp;
        measurements.accept(fromQuest, timestamp, STD_DEVS);
        continue;
      }
      // Seeing a tag isn't enough: the headset may not have used it, and be tracking on its own.
      boolean fromTag = seeingTag && ALIGNMENT_TAG_ALIGNED
          == (reportedAlignment != ALIGNMENT_UNKNOWN ? reportedAlignment : inferredAlignment);
      var decision = gate.decide(fromQuest, reportedAlignment, fromTag, robotPose.get(),
          wheelHeading.getAsDouble(), pigeonWorking.getAsBoolean(), now);
      disagrees = decision.disagrees();
      lastTrustedFrameTime = switch (decision.kind()) {
        case FUSE_TAG, FUSE_NO_PIGEON, TAG_RESET, PIGEON_RESET -> timestamp;
        case FUSE_LOW, SKIP, REANCHOR -> Double.NEGATIVE_INFINITY;
      };
      switch (decision.kind()) {
        case FUSE_NO_PIGEON -> measurements.accept(fromQuest, timestamp, STD_DEVS);
        case FUSE_TAG -> measurements.accept(fromQuest, timestamp, STD_DEVS_TAG);
        case FUSE_LOW -> measurements.accept(fromQuest, timestamp,
            lowTrust(sincePrevious, movedFastLately.getAsBoolean(), turnRate));
        case SKIP -> { }
        case TAG_RESET -> {
          // Trusted fully, so the robot and headset both start from it.
          System.out.println("[QuestNav] Saw a tag: reset the robot and headset to " + fromQuest);
          moveRobotTo(fromQuest);
        }
        case PIGEON_RESET -> {
          System.out.println("[QuestNav] The Pigeon's heading was wrong ("
              + Math.round(robotPose.get().getRotation().getDegrees()) + " deg): reset the robot to " + fromQuest);
          pigeonWrongAlert.set(true);
          moveRobotTo(fromQuest);
        }
        case REANCHOR -> {
          if (now - lastAnchorTime >= Constants.QuestNav.REANCHOR_MIN_SECONDS) {
            System.out.println("[QuestNav] " + (decision.disagrees() ? "Headset heading disagrees with the Pigeon"
                : "Headset jumped and no tag confirmed it") + ": put it back at the robot's pose");
            anchorHeadset(robotPose.get());
          }
        }
      }
    }
    updateInferredAlignment(now, fusing);
    int alignment = reportedAlignment != ALIGNMENT_UNKNOWN || !connected ? reportedAlignment : inferredAlignment;
    if (lastRobotPose != null) {
      posePublisher.set(lastRobotPose);
      questField.setRobotPose(lastRobotPose);
      Dashboard.putNumber("QuestNav/Pose X (m)", lastRobotPose.getX());
      Dashboard.putNumber("QuestNav/Pose Y (m)", lastRobotPose.getY());
      Dashboard.putNumber("QuestNav/Pose Heading (deg)", lastRobotPose.getRotation().getDegrees());
    }

    if (RobotBase.isReal()) {
      // Only after it has connected once, so a robot with no headset doesn't nag.
      wasConnected |= connected;
      disconnectedAlert.set(wasConnected && !connected);
      lowBatteryAlert.set(connected && battery >= 0 && battery <= Constants.QuestNav.LOW_BATTERY_PERCENT);
    }
    Dashboard.putBoolean("QuestNav/Connected", connected);
    Dashboard.putBoolean("QuestNav/Tracking", tracking);
    Dashboard.putBoolean("QuestNav/Fusing Pose", fusing);
    // Green only while the headset's position comes from an AprilTag and the robot's pose is still there.
    Dashboard.putBoolean("QuestNav/Tag Aligned",
        tracking && alignment == ALIGNMENT_TAG_ALIGNED && !robotPoseMovedAway(now));
    Dashboard.putBoolean("QuestNav/Seeing Tag", seeingTag);
    Dashboard.putBoolean("QuestNav/Tag Locked", gate.tagAccepted());
    if (!fusing) {
      disagrees = false;
    }
    Dashboard.putBoolean("QuestNav/Disagrees With Pigeon", disagrees);
    disagreeAlert.set(disagrees);
    Logger.recordOutput("QuestNav/FusingPose", fusing);
    Logger.recordOutput("QuestNav/HeadingDisagrees", disagrees);
    Dashboard.putBoolean("QuestNav/Pose Trusted", isPoseTrusted());
    Logger.recordOutput("QuestNav/PoseTrusted", isPoseTrusted());
    if (lastRobotPose != null) Logger.recordOutput("QuestNav/RobotPose", lastRobotPose);
    Dashboard.putNumber("QuestNav/Tag Distance (m)", inputs.tagDistanceMeters);
    Dashboard.putString("QuestNav/Alignment",
        alignmentName(alignment) + (reportedAlignment == ALIGNMENT_UNKNOWN && connected ? " (inferred)" : ""));
    // Blank (not -1) while disconnected or unreported, so the dashboard shows nothing.
    Dashboard.putString("QuestNav/Battery %", battery >= 0 ? Integer.toString(battery) : "");
    // The library keeps counting up the time since the last frame while disconnected.
    Dashboard.putNumber("QuestNav/Latency (ms)",
        Math.round(inputs.latencyMilliseconds * 10) / 10.0);
    // Near 0 when the headset got the robot's clock right. Anything else is already corrected.
    Dashboard.putNumber("QuestNav/Clock Correction (ms)", Math.round(inputs.clockCorrectionMilliseconds));
    LoopTiming.mark("QuestNav");
  }

  /**
   * The trust for a reading that isn't from a tag, {@code seconds} after the one before it. The pose
   * estimator takes 0.1 / (0.1 + std dev) of the difference; this makes that seconds / the settings.
   *
   * @param movedFast a slide or quick turn has just thrown the wheels' pose off a little
   * @param turnRate degrees per second
   */
  static Matrix<N3, N1> lowTrust(double seconds, boolean movedFast, double turnRate) {
    double step = Math.max(0.001, Math.min(seconds, 0.1)); // not a big pull after a gap
    boolean fastHeading = movedFast && Math.abs(turnRate) < Constants.QuestNav.FAST_TRACKING_MAX_TURN_RATE;
    double xy = ODOMETRY_STD_DEV * ((movedFast ? Constants.QuestNav.FAST_TRACKING_XY_SECONDS
        : Constants.QuestNav.TRACKING_XY_SECONDS) / step - 1);
    double heading = ODOMETRY_STD_DEV * ((fastHeading ? Constants.QuestNav.FAST_TRACKING_HEADING_SECONDS
        : Constants.QuestNav.TRACKING_HEADING_SECONDS) / step - 1);
    return VecBuilder.fill(xy, xy, heading);
  }

  /** Resets the robot's pose to the headset's, which stays as it is. */
  private void moveRobotTo(Pose2d fromQuest) {
    ownResetInProgress = true; // the reset's listener must not count as a manual one
    try {
      resetRobotPose.accept(fromQuest);
    } finally {
      ownResetInProgress = false;
    }
    lastRobotPose = fromQuest;
  }

  /**
   * A manual reset: the robot's pose was set outright (a gyro or pose reset), so the headset
   * is started from it and the next real AprilTag is accepted again. Nothing is sent to the
   * headset while QuestNav/Use For Pose is off, but the next tag is still accepted afresh.
   */
  public void setRobotPose(Pose2d robotPose) {
    if (ownResetInProgress) {
      return; // our own reset to the headset's pose: the headset is already there
    }
    pigeonWrongAlert.set(false);
    lastTrustedFrameTime = Double.NEGATIVE_INFINITY;
    lastPoseMatchTime = Double.NEGATIVE_INFINITY; // Tag Aligned goes off at once if this moved the robot
    gate.manualReset();
    boolean useForPose = Logger.hasReplaySource() ? inputs.useForPose
        : SmartDashboard.getBoolean(USE_FOR_POSE_KEY, Constants.QuestNav.USE_FOR_POSE);
    if (!useForPose) {
      anchored = false;
      return; // toggle off: leave the headset alone, so its own pose can be checked
    }
    if (!inputs.connected || inputs.tagStatusPending) {
      anchored = false;
      inferredAlignment = ALIGNMENT_POSE_RESET;
      // periodic() starts the headset once it's connected and it's known whether it sees a tag. Sent
      // now, a headset that connects later would refuse it: "Pose Reset Command too old".
      return;
    }
    anchorHeadset(robotPose);
  }

  /**
   * Tells the headset the robot is at {@code robotPose} (its pose there is the robot's, moved
   * by the mount offset). Readings from before it catches up are ignored for a moment.
   */
  private void anchorHeadset(Pose2d robotPose) {
    lastTrustedFrameTime = Double.NEGATIVE_INFINITY;
    lastRobotPose = null;
    previousFramePose = null;
    inferredAlignment = ALIGNMENT_POSE_RESET;
    recentPositions.clear();
    tagMisses.clear();
    lastPoseSent = questPoseFromRobot(robotPose);
    io.setPose(lastPoseSent);
    lastAnchorTime = Timer.getFPGATimestamp();
    ignoreReadingsBefore = lastAnchorTime + Constants.QuestNav.RESET_SETTLE_SECONDS;
    gate.anchored();
    anchored = true;
  }

  /**
   * True while the headset is setting the robot's pose: it is on a tag, or stands in for the Pigeon.
   * False with no tag in view, when the wheels and Pigeon set it and the headset has low trust.
   */
  public boolean isPoseTrusted() {
    double age = Timer.getFPGATimestamp() - lastTrustedFrameTime;
    return inputs.useForPose && inputs.connected && inputs.tracking && anchored
        && inputs.alignment != ALIGNMENT_UNALIGNED && inputs.alignment != ALIGNMENT_REALIGNING
        && age >= 0 && age <= MAX_TRUSTED_FRAME_AGE;
  }

  public boolean isConnected() {
    return inputs.connected;
  }

  public boolean isTracking() {
    return inputs.tracking;
  }

  /** The headset's own latest pose (the headset itself, not the robot), or null before the first one. */
  public Pose2d getLastQuestPose() {
    return lastQuestPose;
  }

  /** The headset's own latest 3D orientation, or null before the first one. */
  public Rotation3d getLastQuestRotation() {
    return lastQuestRotation;
  }

  /**
   * The headset's own heading as a robot heading, counterclockwise radians, or NaN if the
   * headset isn't connected, isn't tracking, or hasn't sent a pose in the last 0.25 s. Only
   * its changes mean anything: after a reset or a tag snap it is on the headset's own scale.
   */
  public double getHeadsetHeadingRadians() {
    if (lastQuestPose == null || !isConnected() || !isTracking()
        || Timer.getFPGATimestamp() - lastQuestPoseTime > 0.25) {
      return Double.NaN;
    }
    // Same turn as the robot's: the mount only adds a fixed yaw.
    return lastQuestPose.getRotation().getRadians();
  }

  /** FPGA time (seconds) the pose from {@link #getLastQuestPose} was measured. */
  public double getLastQuestPoseTime() {
    return lastQuestPoseTime;
  }

  /** The last robot pose the headset reported, or null before the first one. */
  public Pose2d getLastRobotPose() {
    return lastRobotPose;
  }

  /** The robot's pose from the headset's pose: undoes the mount offset. */
  static Pose2d robotPoseFromQuest(Pose3d questPose) {
    return questPose.transformBy(Constants.QuestNav.ROBOT_TO_QUEST.inverse()).toPose2d();
  }

  /** The headset's pose when the robot is at {@code robotPose}: applies the mount offset. */
  static Pose3d questPoseFromRobot(Pose2d robotPose) {
    return new Pose3d(robotPose).transformBy(Constants.QuestNav.ROBOT_TO_QUEST);
  }

  /** Inside the field walls, give or take Constants.QuestNav.FIELD_MARGIN. */
  static boolean isOnField(Pose2d pose) {
    double m = Constants.QuestNav.FIELD_MARGIN;
    return pose.getX() >= -m && pose.getX() <= Constants.Field.LENGTH + m
        && pose.getY() >= -m && pose.getY() <= Constants.Field.WIDTH + m
        && Double.isFinite(pose.getRotation().getRadians());
  }
}
