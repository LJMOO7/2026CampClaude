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
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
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

  private static final Matrix<N3, N1> STD_DEVS = VecBuilder.fill(
      Constants.QuestNav.STD_DEV_XY, Constants.QuestNav.STD_DEV_XY, Constants.QuestNav.STD_DEV_HEADING);

  private final QuestNav questNav = new QuestNav();
  private final VisionMeasurementConsumer measurements;

  // Readings older than this (FPGA seconds) were sent before the headset took the last reset.
  private double ignoreReadingsBefore = Double.NEGATIVE_INFINITY;
  private Pose2d lastRobotPose = null;
  private boolean wasConnected = false;

  private final StructPublisher<Pose2d> posePublisher = NetworkTableInstance.getDefault()
      .getStructTopic("/QuestNav/Robot Pose", Pose2d.struct).publish();

  // Real robot only: the sim has no headset.
  private final Alert disconnectedAlert = new Alert(
      "QuestNav Disconnected: The headset isn't sending data.", AlertType.kWarning);
  private final Alert lowBatteryAlert = new Alert(
      "QuestNav Battery Low: Charge the headset.", AlertType.kWarning);

  public QuestNavSubsystem(VisionMeasurementConsumer measurements) {
    this.measurements = measurements;
    SmartDashboard.putBoolean(USE_FOR_POSE_KEY, Constants.QuestNav.USE_FOR_POSE);
    publishCamera("QuestNav", Constants.QuestNav.CAMERA_STREAM_URL);
    questNav.onLowBattery(Constants.QuestNav.LOW_BATTERY_PERCENT,
        level -> {
          // The library reports 0% before any headset has ever connected; don't warn about that.
          if (questNav.isConnected()) {
            DriverStation.reportWarning("QuestNav battery low: " + level + "%", false);
          }
        });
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
      if (useForPose && connected) {
        measurements.accept(robotPose, frame.dataTimestamp(), STD_DEVS);
      }
    }
    if (lastRobotPose != null) {
      posePublisher.set(lastRobotPose);
    }

    if (RobotBase.isReal()) {
      // Only after it has connected once, so a robot with no headset doesn't nag.
      wasConnected |= connected;
      disconnectedAlert.set(wasConnected && !connected);
      lowBatteryAlert.set(connected && battery >= 0 && battery <= Constants.QuestNav.LOW_BATTERY_PERCENT);
    }
    SmartDashboard.putBoolean("QuestNav/Connected", connected);
    SmartDashboard.putBoolean("QuestNav/Tracking", tracking);
    SmartDashboard.putNumber("QuestNav/Battery %", battery);
    SmartDashboard.putNumber("QuestNav/Latency (ms)", Math.round(questNav.getLatency() * 10) / 10.0);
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
