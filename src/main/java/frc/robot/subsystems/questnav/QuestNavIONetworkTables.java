package frc.robot.subsystems.questnav;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.GenericSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.ProtobufPublisher;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.Topic;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import gg.questnav.questnav.QuestNav;
import gg.questnav.questnav.protos.generated.Commands;
import gg.questnav.questnav.protos.wpilib.CommandProto;
import java.util.concurrent.ThreadLocalRandom;
import java.util.function.Consumer;

final class QuestNavIONetworkTables implements QuestNavIO {
  private static final double CONNECTED_SECONDS = 0.12; // longest gap between frames
  private static final String UNKNOWN_VERSION = "unknown";

  private final QuestNav questNav = new QuestNav();
  private final QuestNavWebStatus webStatus =
      new QuestNavWebStatus(Constants.QuestNav.WEB_URL, Constants.QuestNav.TAG_SEEN_SECONDS);
  private final Topic frameTopic = NetworkTableInstance.getDefault().getTopic("/QuestNav/frameData");
  // The library ignores the alignment_state field, so read it from the raw frame.
  private final GenericSubscriber frameData = frameTopic.genericSubscribe(PubSubOption.pollStorage(1));
  // Pose resets are sent here, not with the library's setPose, which can't correct their send time.
  private final ProtobufPublisher<Commands.ProtobufQuestNavCommand> requests = NetworkTableInstance.getDefault()
      .getProtobufTopic("/QuestNav/request", new CommandProto()).publish(PubSubOption.sendAll(true));
  // Starts anywhere, so a reply left over from before the code restarted isn't taken for a new one.
  private int lastCommandId = ThreadLocalRandom.current().nextInt(1 << 30);

  private final QuestClock clock = new QuestClock();
  private double lastArrival = Double.NEGATIVE_INFINITY;
  private double lastFrameTime = 0;
  private boolean lastFrameTracking = false;
  private int alignment = QuestNavSubsystem.ALIGNMENT_UNKNOWN;
  private boolean connected = false;
  private boolean versionChecked = false;

  QuestNavIONetworkTables(Consumer<String> reportCommandError) {
    // Don't hand a headset that connects later an old pose reset: it refuses it as too old.
    requests.getTopic().setCached(false);
    if (RobotBase.isReal()) {
      webStatus.start(Constants.QuestNav.TAG_POLL_MILLIS);
    }
    questNav.onLowBattery(Constants.QuestNav.LOW_BATTERY_PERCENT, level -> {
      if (connected) {
        DriverStation.reportWarning("QuestNav battery low: " + level + "%", false);
      }
    });
    questNav.onCommandFailure(response -> {
      // The headset sends its last reply again whenever it connects. Only the newest reset matters.
      if (response.getCommandId() == lastCommandId) {
        reportCommandError.accept(response.getErrorMessage());
      }
    });
  }

  @Override
  public void updateInputs(QuestNavIOInputs inputs) {
    // NetworkTables drops values older than the last one it kept, so after the headset connects again
    // with an earlier clock its frames would vanish until the clock caught up. Don't keep any. (The
    // setting is lost whenever the headset disconnects.) The library's isConnected, isTracking and
    // getLatency need the kept value, so they are worked out from the frames here instead.
    if (frameTopic.exists() && frameTopic.isCached()) {
      frameTopic.setCached(false);
    }
    var frames = questNav.getAllUnreadPoseFrames();
    double now = NetworkTablesJNI.now() / 1e6;
    inputs.poses = new Pose3d[frames.length];
    inputs.timestamps = new double[frames.length];
    inputs.trackingFrames = new boolean[frames.length];
    for (int i = 0; i < frames.length; i++) {
      clock.frame(now, frames[i].dataTimestamp(), frames[i].appTimestamp());
      inputs.poses[i] = frames[i].questPose3d();
      inputs.timestamps[i] = lastFrameTime = frames[i].dataTimestamp() + clock.correction();
      inputs.trackingFrames[i] = lastFrameTracking = frames[i].isTracking();
      lastArrival = now;
    }
    for (var raw : frameData.readQueue()) {
      if (raw.isRaw()) alignment = QuestNavSubsystem.alignmentState(raw.getRaw());
    }
    connected = now - lastArrival < CONNECTED_SECONDS && clock.settled(now);
    questNav.commandPeriodic();
    checkVersion();

    inputs.connected = connected;
    // A headset that dropped off isn't tracking, whatever its last frame said.
    inputs.tracking = connected && lastFrameTracking;
    inputs.batteryPercent = connected ? questNav.getBatteryPercent().orElse(-1) : -1;
    inputs.useForPose = SmartDashboard.getBoolean(QuestNavSubsystem.USE_FOR_POSE_KEY, Constants.QuestNav.USE_FOR_POSE);
    inputs.alignment = connected ? alignment : QuestNavSubsystem.ALIGNMENT_UNKNOWN;
    inputs.seeingTag = connected && webStatus.seeingTag();
    inputs.tagStatusPending = RobotBase.isReal() && !webStatus.hasPolled();
    inputs.tagDistanceMeters = inputs.seeingTag ? webStatus.tagDistanceMeters() : 0;
    inputs.tagReadings = webStatus.tagReadings();
    inputs.tagPosition = webStatus.tagPosition();
    inputs.latencyMilliseconds = connected ? (now - lastFrameTime) * 1000 : 0;
    inputs.clockCorrectionMilliseconds = connected ? clock.correction() * 1000 : 0;
  }

  /** The library's own check needs its isConnected. */
  private void checkVersion() {
    String app = questNav.getQuestNavVersion();
    if (!connected) {
      versionChecked = false;
    } else if (!versionChecked && !app.equals(UNKNOWN_VERSION)) {
      versionChecked = true;
      if (!app.equals(questNav.getLibVersion())) {
        DriverStation.reportWarning("QuestNav versions don't match: the headset app is " + app
            + " and the robot's library is " + questNav.getLibVersion(), false);
      }
    }
  }

  @Override
  public void setPose(Pose3d pose) {
    var command = Commands.ProtobufQuestNavCommand.newInstance()
        .setType(Commands.QuestNavCommandType.POSE_RESET).setCommandId(++lastCommandId);
    Pose3d.proto.pack(command.getMutablePoseResetPayload().getMutableTargetPose(), pose);
    // The headset refuses resets over 120 ms old by its own clock, so send its time, not ours.
    requests.set(command, NetworkTablesJNI.now() - (long) (clock.correction() * 1e6));
    NetworkTableInstance.getDefault().flush();
  }
}
