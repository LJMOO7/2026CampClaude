package frc.robot.subsystems.questnav;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.HttpCamera;
import edu.wpi.first.cscore.HttpCamera.HttpCameraKind;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.GenericSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;

/**
 * QuestNav: reads the robot's field position from a Meta Quest headset mounted on the robot
 * and, when turned on, feeds it into the drivebase's pose estimate. Follows the QuestNav
 * quick start (https://questnav.gg/docs/getting-started/quick-start).
 *
 * <p>Before using it on the robot: measure the headset mount and put it in
 * Constants.QuestNav.ROBOT_TO_QUEST, then turn on QuestNav/Use For Pose on the dashboard
 * (or Constants.QuestNav.USE_FOR_POSE).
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
      Constants.QuestNav.STD_DEV_XY_TAG, Constants.QuestNav.STD_DEV_XY_TAG,
      Constants.QuestNav.STD_DEV_HEADING_TAG);
  private static final Matrix<N3, N1> STD_DEVS_TRACKING = VecBuilder.fill(
      Constants.QuestNav.STD_DEV_XY_TRACKING, Constants.QuestNav.STD_DEV_XY_TRACKING,
      Constants.QuestNav.STD_DEV_HEADING_TRACKING);

  private final QuestNav questNav = new QuestNav();
  private final VisionMeasurementConsumer measurements;

  // Readings older than this (FPGA seconds) were sent before the headset took the last reset.
  private double ignoreReadingsBefore = Double.NEGATIVE_INFINITY;
  private Pose2d lastRobotPose = null;
  private boolean wasConnected = false;
  // True once AprilTags (or a pose reset) have tied the headset to the field. From then on its
  // own tracking is trusted, whatever the tags do afterward.
  private boolean initialized = false;
  private double lastConnectedTime = 0;

  private final Field2d questField = new Field2d();

  private final StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
      .getStructTopic("/QuestNav/Robot Pose", Pose2d.struct).publish();

  // The headset's raw frame data. The library ignores its alignment_state field (6), so read it here.
  private final GenericSubscriber frameData = NetworkTableInstance.getDefault()
      .getTopic("/QuestNav/frameData").genericSubscribe();

  // Real robot only: the sim has no headset.
  private final Alert disconnectedAlert = new Alert(
      "QuestNav Disconnected: The headset isn't sending data.", AlertType.kWarning);
  private final Alert lowBatteryAlert = new Alert(
      "QuestNav Battery Low: Charge the headset.", AlertType.kWarning);

  public QuestNavSubsystem(VisionMeasurementConsumer measurements) {
    this.measurements = measurements;
    SmartDashboard.putBoolean(USE_FOR_POSE_KEY, Constants.QuestNav.USE_FOR_POSE);
    SmartDashboard.putData("QuestNav Field", questField);
    publishCamera("QuestNav", Constants.QuestNav.CAMERA_STREAM_URL);
    questNav.onLowBattery(Constants.QuestNav.LOW_BATTERY_PERCENT,
        level -> {
          // The library reports 0% before any headset has ever connected; don't warn about that.
          if (questNav.isConnected()) {
            DriverStation.reportWarning("QuestNav battery low: " + level + "%", false);
          }
        });
  }

  static final int ALIGNMENT_UNKNOWN = 0;
  static final int ALIGNMENT_UNALIGNED = 1;
  static final int ALIGNMENT_POSE_RESET = 2;
  static final int ALIGNMENT_TAG_ALIGNED = 3;
  static final int ALIGNMENT_REALIGNING = 4;

  /** The one gate for sending headset readings to the pose estimator: nothing goes with the toggle off. */
  static boolean shouldFuse(boolean useForPose, boolean connected, boolean initialized, int alignment) {
    return useForPose && connected && (initialized || alignment == ALIGNMENT_UNKNOWN);
  }

  /**
   * How much to trust a reading. The headset only says Tag Aligned when it is confident the
   * tags agree with its pose; in any other state (unaligned, realigning, ...) its tags are
   * not trusted and only its own tracking is, lightly.
   */
  static Matrix<N3, N1> stdDevsFor(int alignment) {
    return alignment == ALIGNMENT_TAG_ALIGNED ? STD_DEVS_TAG : STD_DEVS_TRACKING;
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
   */
  static HttpCamera publishCamera(String name, String url) {
    if (url == null || url.isBlank()) {
      return null;
    }
    // CameraServer only publishes cameras created after it is first used, so touch it first.
    CameraServer.removeCamera(name);
    HttpCamera camera = new HttpCamera(name, url, HttpCameraKind.kMJPGStreamer);
    CameraServer.addCamera(camera);
    return camera;
  }

  @Override
  public void periodic() {
    // Required every loop by QuestNav: handles command replies and its callbacks.
    questNav.commandPeriodic();

    boolean connected = questNav.isConnected();
    boolean tracking = questNav.isTracking();
    int battery = connected ? questNav.getBatteryPercent().orElse(-1) : -1;
    boolean useForPose = SmartDashboard.getBoolean(USE_FOR_POSE_KEY, Constants.QuestNav.USE_FOR_POSE);

    int alignment = connected ? alignmentState(frameData.getRaw(new byte[0])) : ALIGNMENT_UNKNOWN;
    // Trust the headset's position once AprilTags (or a pose reset) have tied it to the field,
    // and keep using its own tracking afterward. A headset that was gone for a while (reboot)
    // has lost that, so it has to be aligned again.
    double now = Timer.getFPGATimestamp();
    if (connected) {
      lastConnectedTime = now;
      initialized |= alignment == ALIGNMENT_TAG_ALIGNED || alignment == ALIGNMENT_POSE_RESET;
    } else if (now - lastConnectedTime > Constants.QuestNav.REINITIALIZE_AFTER_SECONDS) {
      initialized = false;
    }
    boolean fusing = shouldFuse(useForPose, connected, initialized, alignment);

    // Always read the frames, so old ones don't pile up while fusion is off.
    for (PoseFrame frame : questNav.getAllUnreadPoseFrames()) {
      if (!frame.isTracking() || frame.dataTimestamp() < ignoreReadingsBefore) {
        continue;
      }
      Pose2d robotPose = robotPoseFromQuest(frame.questPose3d());
      if (!isOnField(robotPose)) {
        continue;
      }
      lastRobotPose = robotPose;
      if (fusing) {
        measurements.accept(robotPose, frame.dataTimestamp(),
            stdDevsFor(alignment));
      }
    }
    if (lastRobotPose != null) {
      posePublisher.set(lastRobotPose);
      questField.setRobotPose(lastRobotPose);
      SmartDashboard.putNumber("QuestNav/Pose X (m)", lastRobotPose.getX());
      SmartDashboard.putNumber("QuestNav/Pose Y (m)", lastRobotPose.getY());
      SmartDashboard.putNumber("QuestNav/Pose Heading (deg)", lastRobotPose.getRotation().getDegrees());
    }

    if (RobotBase.isReal()) {
      // Only after it has connected once, so a robot with no headset doesn't nag.
      wasConnected |= connected;
      disconnectedAlert.set(wasConnected && !connected);
      lowBatteryAlert.set(connected && battery >= 0 && battery <= Constants.QuestNav.LOW_BATTERY_PERCENT);
    }
    SmartDashboard.putBoolean("QuestNav/Connected", connected);
    SmartDashboard.putBoolean("QuestNav/Tracking", tracking);
    SmartDashboard.putBoolean("QuestNav/Fusing Pose", fusing);
    SmartDashboard.putBoolean("QuestNav/Tag Aligned", alignment == ALIGNMENT_TAG_ALIGNED);
    SmartDashboard.putString("QuestNav/Alignment", alignmentName(alignment));
    SmartDashboard.putNumber("QuestNav/Battery %", battery);
    // The library keeps counting up the time since the last frame while disconnected.
    SmartDashboard.putNumber("QuestNav/Latency (ms)",
        connected ? Math.round(questNav.getLatency() * 10) / 10.0 : 0);
  }

  /**
   * Tells the headset the robot is at {@code robotPose} (its pose there is the robot's, moved
   * by the mount offset). Readings from before it catches up are ignored for a moment.
   */
  public void setRobotPose(Pose2d robotPose) {
    lastRobotPose = null;
    questNav.setPose(questPoseFromRobot(robotPose));
    ignoreReadingsBefore = Timer.getFPGATimestamp() + Constants.QuestNav.RESET_SETTLE_SECONDS;
  }

  public boolean isConnected() {
    return questNav.isConnected();
  }

  public boolean isTracking() {
    return questNav.isTracking();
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
        && pose.getY() >= -m && pose.getY() <= Constants.Field.WIDTH + m;
  }
}
