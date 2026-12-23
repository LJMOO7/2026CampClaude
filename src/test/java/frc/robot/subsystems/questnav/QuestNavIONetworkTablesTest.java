package frc.robot.subsystems.questnav;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.ProtobufPublisher;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import gg.questnav.questnav.protos.generated.Data.ProtobufQuestNavFrameData;
import gg.questnav.questnav.protos.wpilib.FrameDataProto;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class QuestNavIONetworkTablesTest {
  @BeforeEach
  void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
  }

  @AfterEach
  void tearDown() {
    SimHooks.resumeTiming();
  }

  @Test
  void aHeadsetThatStopsSendingIsNotTracking() {
    var io = new QuestNavIONetworkTables(error -> { });
    var inputs = new QuestNavIO.QuestNavIOInputs();
    try (var headset = NetworkTableInstance.getDefault()
        .getProtobufTopic("/QuestNav/frameData", new FrameDataProto()).publish()) {
      sendFrames(headset, io, inputs, 1);
      assertFalse(inputs.connected, "waits for a few frames, to check the headset's clock");
      sendFrames(headset, io, inputs, 15);
      assertTrue(inputs.connected);
      assertTrue(inputs.tracking);

      // The last frame it sent still says "tracking", but nothing has arrived for a second.
      SimHooks.stepTiming(1.0);
      io.updateInputs(inputs);
      assertFalse(inputs.connected);
      assertFalse(inputs.tracking);

      sendFrames(headset, io, inputs, 15);
      assertTrue(inputs.connected);
      assertTrue(inputs.tracking, "tracking comes back with the headset");
    }
  }

  private static void sendFrames(ProtobufPublisher<ProtobufQuestNavFrameData> headset, QuestNavIO io,
      QuestNavIO.QuestNavIOInputs inputs, int count) {
    for (int i = 0; i < count; i++) {
      SimHooks.stepTiming(0.02);
      headset.set(ProtobufQuestNavFrameData.newInstance().setTimestamp(Timer.getFPGATimestamp()).setIsTracking(true));
      io.updateInputs(inputs);
    }
  }
}
