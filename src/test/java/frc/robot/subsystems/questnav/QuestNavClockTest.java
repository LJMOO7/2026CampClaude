package frc.robot.subsystems.questnav;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import gg.questnav.questnav.protos.generated.Commands;
import gg.questnav.questnav.protos.generated.Data;
import gg.questnav.questnav.protos.wpilib.CommandProto;
import gg.questnav.questnav.protos.wpilib.CommandResponseProto;
import gg.questnav.questnav.protos.wpilib.FrameDataProto;
import java.io.IOException;
import java.net.ServerSocket;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/**
 * The headset measures the robot's clock once, when it connects, and keeps that until it connects
 * again. On a busy network that can be off by seconds. These run the real QuestNav library against a
 * pretend headset, over a real network connection, whose clock is off.
 */
class QuestNavClockTest {
  /** A free one each time, so two test runs on one computer don't connect to each other. */
  private static int port;

  @BeforeAll
  static void server() throws IOException {
    assertTrue(HAL.initialize(500, 0));
    try (var free = new ServerSocket(0)) {
      port = free.getLocalPort();
    }
    NetworkTableInstance.getDefault().startServer("", "127.0.0.1", 0, port);
  }

  @AfterAll
  static void stop() {
    NetworkTableInstance.getDefault().stopServer();
  }

  /** Follows the QuestNav app's rules: 100 frames a second, and pose resets over 120 ms old are refused. */
  private static final class Headset implements AutoCloseable {
    volatile double clockOff; // seconds its idea of the robot's clock is ahead
    volatile Pose2d robot = new Pose2d(1, 1, Rotation2d.fromDegrees(90)); // where it thinks the robot is
    volatile boolean repeatsOldRefusal = false;
    volatile int accepted = 0;
    volatile int refused = 0;
    private final NetworkTableInstance network = NetworkTableInstance.create();
    private volatile boolean running = true;
    private final Thread thread = new Thread(this::run, "pretend headset");

    Headset(double clockOff) {
      this.clockOff = clockOff;
      network.startClient4("QuestNav");
      network.setServer("127.0.0.1", port);
      thread.setDaemon(true);
      thread.start();
    }

    private void run() {
      var table = network.getTable("QuestNav");
      var frames = table.getProtobufTopic("frameData", new FrameDataProto())
          .publish(PubSubOption.sendAll(true), PubSubOption.periodic(0.01));
      var replies = table.getProtobufTopic("response", new CommandResponseProto())
          .publish(PubSubOption.sendAll(true), PubSubOption.periodic(0.01));
      var requests = table.getProtobufTopic("request", new CommandProto()).subscribe(
          Commands.ProtobufQuestNavCommand.newInstance(), PubSubOption.sendAll(true), PubSubOption.periodic(0.01));
      int count = 0;
      while (running) {
        long now = NetworkTablesJNI.now();
        long off = (long) (clockOff * 1e6);
        for (var request : requests.readQueue()) {
          long ageMillis = (now - request.timestamp + off) / 1000;
          var reply = Commands.ProtobufQuestNavCommandResponse.newInstance().setCommandId(request.value.getCommandId());
          if (ageMillis < 120) {
            robot = QuestNavSubsystem.robotPoseFromQuest(
                Pose3d.proto.unpack(request.value.getPoseResetPayload().getTargetPose()));
            accepted++;
            replies.set(reply.setSuccess(true), now + off);
          } else {
            refused++;
            replies.set(reply.setSuccess(false).setErrorMessage("Pose Reset Command too old. Age: " + ageMillis
                + " ms > 120 ms"), now + off);
          }
        }
        if (repeatsOldRefusal && count % 50 == 0) {
          replies.set(Commands.ProtobufQuestNavCommandResponse.newInstance().setCommandId(1).setSuccess(false)
              .setErrorMessage("an old refusal"), now + off);
        }
        var wobble = new Pose2d(robot.getX() + 0.01 * Math.sin(count * 0.3), robot.getY(), robot.getRotation());
        var frame = Data.ProtobufQuestNavFrameData.newInstance().setFrameCount(++count).setTimestamp(now / 1e6)
            .setIsTracking(true);
        Pose3d.proto.pack(frame.getMutablePose3D(), QuestNavSubsystem.questPoseFromRobot(wobble));
        frames.set(frame, now + off);
        network.flush();
        Timer.delay(0.01);
      }
    }

    @Override
    public void close() throws Exception {
      running = false;
      thread.join();
      network.close();
    }
  }

  private record Result(double longestFreeze, double connectedShare, double fusingShare, double apart, int accepted, int refused) {}

  /** Runs the robot's side for {@code seconds}, and measures the second half. */
  private static Result run(Headset headset, QuestNavSubsystem quest, Pose2d robot, double seconds) {
    double start = Timer.getFPGATimestamp(), lastChange = start + seconds / 2, longest = 0;
    int loops = 0, connected = 0, fusing = 0;
    Pose2d last = null;
    for (double now = start; now < start + seconds; now = Timer.getFPGATimestamp()) {
      quest.periodic();
      if (now > start + seconds / 2) {
        loops++;
        if (quest.isConnected()) connected++;
        if (SmartDashboard.getBoolean("QuestNav/Fusing Pose", false)) fusing++;
        var pose = quest.getLastRobotPose();
        if (pose != null && !pose.equals(last)) {
          lastChange = now;
          last = pose;
        }
        longest = Math.max(longest, now - lastChange);
      }
      Timer.delay(0.02);
    }
    double apart = last == null ? 99 : last.getTranslation().getDistance(robot.getTranslation());
    return new Result(longest, (double) connected / loops, (double) fusing / loops, apart, headset.accepted, headset.refused);
  }

  private static Result connectWithClockOff(double... clockOff) throws Exception {
    return connect(false, clockOff);
  }

  private static Result connect(boolean repeatsOldRefusal, double... clockOff) throws Exception {
    var robot = new Pose2d(5, 4, Rotation2d.kZero);
    var quest = new QuestNavSubsystem((pose, time, deviations) -> {}, () -> robot, pose -> {}, () -> 0, () -> true,
        () -> false);
    SmartDashboard.putBoolean(QuestNavSubsystem.USE_FOR_POSE_KEY, true);
    try (var headset = new Headset(clockOff[0])) {
      headset.repeatsOldRefusal = repeatsOldRefusal;
      Result result = run(headset, quest, robot, 2.4);
      for (int i = 1; i < clockOff.length; i++) {
        headset.clockOff = clockOff[i];
        result = run(headset, quest, robot, 2);
      }
      System.out.println("CLOCK off by " + java.util.Arrays.toString(clockOff) + " s: " + result);
      return result;
    } finally {
      edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().unregisterSubsystem(quest);
    }
  }

  private static void assertWorks(Result result) {
    assertTrue(result.longestFreeze() < 0.3, "froze: " + result);
    assertTrue(result.connectedShare() > 0.95, "connected: " + result);
    assertTrue(result.fusingShare() > 0.95, "used for the pose: " + result);
    assertTrue(result.apart() < 0.1, "the headset took the robot's pose: " + result);
    assertTrue(result.accepted() <= 2 && result.refused() == 0, "sent once and taken: " + result);
  }

  @Test
  void aGoodClockWorks() throws Exception {
    assertWorks(connectWithClockOff(0));
  }

  @Test
  void aClockThatIsAheadWorks() throws Exception {
    assertWorks(connectWithClockOff(0.4));
  }

  @Test
  void aClockThatIsBehindWorks() throws Exception {
    assertWorks(connectWithClockOff(-0.4));
  }

  @Test
  void aClockThatIsFarBehindWorks() throws Exception {
    assertWorks(connectWithClockOff(-3));
  }

  @Test
  void anOldRefusalIsIgnored() throws Exception {
    assertWorks(connect(true, 0));
  }

  @Test
  void aClockThatJumpsBackWorks() throws Exception {
    assertWorks(connectWithClockOff(4, 0));
  }
}
