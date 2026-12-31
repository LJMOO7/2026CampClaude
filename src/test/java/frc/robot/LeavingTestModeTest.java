package frc.robot;

import static frc.robot.RobotHarness.dashboardButton;
import static frc.robot.RobotHarness.driver;
import static frc.robot.RobotHarness.mode;
import static frc.robot.RobotHarness.step;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.RobotHarness.Mode;
import gg.questnav.questnav.protos.generated.Data;
import gg.questnav.questnav.protos.wpilib.FrameDataProto;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Switching from Test mode straight to teleop, without disabling, gives the driver the drive. An auto earlier on doesn't matter. */
class LeavingTestModeTest {
  @BeforeAll
  static void start() {
    SmartDashboard.putString("Auto/Last Selected", "Rebuilt 1 Sweep");
    RobotHarness.start();
    connectHeadset();
  }

  /** A headset that is connected and tracking but never sees the robot turn, so Calibrate Mount keeps spinning. */
  private static void connectHeadset() {
    var frames = NetworkTableInstance.getDefault().getTable("QuestNav")
        .getProtobufTopic("frameData", new FrameDataProto()).publish(PubSubOption.sendAll(true));
    int[] count = {0};
    RobotHarness.beforeEachLoop = () -> {
      var frame = Data.ProtobufQuestNavFrameData.newInstance().setFrameCount(++count[0])
          .setTimestamp(Timer.getFPGATimestamp()).setIsTracking(true);
      Pose3d.proto.pack(frame.getMutablePose3D(), Pose3d.kZero);
      frames.set(frame);
    };
  }

  @BeforeEach
  void afterAnAuto() {
    RobotHarness.release();
    mode(Mode.DISABLED);
    step(5);
    RobotHarness.drive().resetOdometry(new Pose2d(2, 2, Rotation2d.kZero));
    mode(Mode.AUTO);
    step(5);
    assertEquals("Auto", action());
    mode(Mode.DISABLED);
    step(25);
    mode(Mode.TEST);
    step(5);
  }

  private static String action() {
    return RobotHarness.drive().control().actionName();
  }

  private static void teleopTakesTheDriveFrom(String name) {
    step(5);
    assertEquals(name, action(), "running in Test mode");
    mode(Mode.TELEOP);
    step(2);
    assertNull(action(), name + " carried on into teleop");
    RobotHarness.release();
    step(25);
    var drive = RobotHarness.drive();
    var from = drive.getPose();
    driver.setLeftY(-1);
    step(50);
    double meters = drive.getPose().getTranslation().getDistance(from.getTranslation());
    assertTrue(meters > 0.3, "the stick drives: " + meters + " m");
  }

  @Test
  void lockWheels() {
    driver.setXButton(true);
    teleopTakesTheDriveFrom("Lock wheels");
  }

  @Test
  void centerWheels() {
    driver.setBackButton(true);
    teleopTakesTheDriveFrom("Center wheels");
  }

  @Test
  void calibrateMount() {
    dashboardButton("QuestNav/Calibrate Mount", true);
    teleopTakesTheDriveFrom("Calibrate Mount");
  }

  @Test
  void tuneAutoAim() {
    dashboardButton("Tuning/Tune Auto Aim", true);
    teleopTakesTheDriveFrom("Tune Auto Aim");
  }

  @Test
  void tuneQuickTurn() {
    dashboardButton("Tuning/Tune Quick Turn", true);
    teleopTakesTheDriveFrom("Tune Quick Turn");
  }
}
