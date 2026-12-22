package frc.robot.subsystems.questnav;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.GenericSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import gg.questnav.questnav.QuestNav;
import java.util.function.Consumer;

final class QuestNavIONetworkTables implements QuestNavIO {
  private final QuestNav questNav = new QuestNav();
  private final QuestNavWebStatus webStatus =
      new QuestNavWebStatus(Constants.QuestNav.WEB_URL, Constants.QuestNav.TAG_SEEN_SECONDS);
  // The library ignores the alignment_state field, so read it from the raw frame.
  private final GenericSubscriber frameData = NetworkTableInstance.getDefault()
      .getTopic("/QuestNav/frameData").genericSubscribe();

  QuestNavIONetworkTables(Consumer<String> reportCommandError) {
    if (RobotBase.isReal()) {
      webStatus.start(Constants.QuestNav.TAG_POLL_MILLIS);
    }
    questNav.onLowBattery(Constants.QuestNav.LOW_BATTERY_PERCENT, level -> {
      if (questNav.isConnected()) {
        DriverStation.reportWarning("QuestNav battery low: " + level + "%", false);
      }
    });
    questNav.onCommandFailure(response -> reportCommandError.accept(response.getErrorMessage()));
  }

  @Override
  public void updateInputs(QuestNavIOInputs inputs) {
    questNav.commandPeriodic();
    inputs.connected = questNav.isConnected();
    // The library keeps the last frame's value, so a headset that dropped off would still say true.
    inputs.tracking = inputs.connected && questNav.isTracking();
    inputs.batteryPercent = inputs.connected ? questNav.getBatteryPercent().orElse(-1) : -1;
    inputs.useForPose = SmartDashboard.getBoolean(QuestNavSubsystem.USE_FOR_POSE_KEY, Constants.QuestNav.USE_FOR_POSE);
    inputs.alignment = inputs.connected
        ? QuestNavSubsystem.alignmentState(frameData.getRaw(new byte[0])) : QuestNavSubsystem.ALIGNMENT_UNKNOWN;
    inputs.seeingTag = inputs.connected && webStatus.seeingTag();
    inputs.tagStatusPending = RobotBase.isReal() && !webStatus.hasPolled();
    inputs.tagDistanceMeters = inputs.seeingTag ? webStatus.tagDistanceMeters() : 0;
    inputs.tagReadings = webStatus.tagReadings();
    inputs.tagPosition = webStatus.tagPosition();
    inputs.latencyMilliseconds = inputs.connected ? questNav.getLatency() : 0;

    var frames = questNav.getAllUnreadPoseFrames();
    inputs.poses = new Pose3d[frames.length];
    inputs.timestamps = new double[frames.length];
    inputs.trackingFrames = new boolean[frames.length];
    for (int i = 0; i < frames.length; i++) {
      inputs.poses[i] = frames[i].questPose3d();
      inputs.timestamps[i] = frames[i].dataTimestamp();
      inputs.trackingFrames[i] = frames[i].isTracking();
    }
  }

  @Override
  public void setPose(Pose3d pose) {
    questNav.setPose(pose);
  }
}
