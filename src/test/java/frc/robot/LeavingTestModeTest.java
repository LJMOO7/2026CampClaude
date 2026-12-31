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
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Leaving Test mode, with or without disabling, ends what it was doing. An auto earlier on doesn't matter. */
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
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", false);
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

  /** Starts it, as the driver or the dashboard would. */
  private static void begin(String name) {
    switch (name) {
      case "Lock wheels" -> driver.setXButton(true);
      case "Drive 1 m" -> driver.setYButton(true);
      case "Center wheels" -> driver.setBackButton(true);
      case "Calibrate Mount" -> dashboardButton("QuestNav/Calibrate Mount", true);
      default -> dashboardButton("Tuning/" + name, true);
    }
  }

  /** Every way out of Test mode, with the buttons still held. */
  @Test
  void nothingFromTestModeCarriesOnIntoTheNextMode() {
    var settings = RobotHarness.drive().control().settings();
    double aimKp = settings.aimKp, aimKd = settings.aimKd, turnKp = settings.quickTurnKp, turnKd = settings.quickTurnKd;
    for (boolean testStart : new boolean[] {false, true}) {
      for (Mode next : new Mode[] {Mode.DISABLED, Mode.TELEOP, Mode.AUTO}) {
        for (String name : List.of("Lock wheels", "Drive 1 m", "Center wheels", "Calibrate Mount", "Tune Auto Aim",
            "Tune Quick Turn")) {
          String which = name + " into " + next + ", Test Start Anywhere " + testStart;
          afterAnAuto();
          SmartDashboard.putBoolean("Auto/Test Start Anywhere", testStart);
          begin(name);
          step(10);
          assertEquals(name, action(), which);
          mode(next);
          step(1);
          boolean autoRuns = next == Mode.AUTO && !testStart;
          assertEquals(autoRuns ? "Auto" : null, action(), which);
          assertEquals(List.of(aimKp, aimKd, turnKp, turnKd),
              List.of(settings.aimKp, settings.aimKd, settings.quickTurnKp, settings.quickTurnKd), which);
          step(50);
          assertEquals(autoRuns ? "Auto" : null, action(), which + ", a second later");
          var v = RobotHarness.drive().getRobotVelocity();
          if (autoRuns) {
            assertTrue(Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond) > 0.3, which + ": the auto drives");
          } else {
            assertEquals(0, Math.hypot(v.vxMetersPerSecond, v.vyMetersPerSecond), 0.02, which);
            assertEquals(0, v.omegaRadiansPerSecond, 0.05, which);
          }
        }
      }
    }
  }

  @Test
  void anAutoStartedStraightFromTestModeRunsToItsEnd() {
    int fromDisabled = loopsOfAuto(true), fromTest = loopsOfAuto(false);
    assertTrue(fromDisabled > 500, "it ran for " + fromDisabled + " loops");
    assertEquals(fromDisabled, fromTest, 25, "loops the auto took from disabled and from Test mode");
  }

  private static int loopsOfAuto(boolean disableFirst) {
    if (disableFirst) {
      mode(Mode.DISABLED);
      step(5);
    }
    mode(Mode.AUTO);
    step(1);
    int loops = 0;
    for (; "Auto".equals(action()) && loops < 3000; loops++) step(1);
    mode(Mode.DISABLED);
    step(25);
    mode(Mode.TEST);
    step(5);
    return loops;
  }
}
