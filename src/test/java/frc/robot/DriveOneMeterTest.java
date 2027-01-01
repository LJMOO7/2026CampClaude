package frc.robot;

import static frc.robot.RobotHarness.driver;
import static frc.robot.RobotHarness.mode;
import static frc.robot.RobotHarness.step;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.RobotHarness.Mode;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Test mode's Y: 1 m straight ahead from where the robot is when it is pressed, wherever that is. */
class DriveOneMeterTest {
  @BeforeAll
  static void start() {
    RobotHarness.start();
  }

  @BeforeEach
  void testMode() {
    RobotHarness.release();
    mode(Mode.DISABLED);
    step(5);
    mode(Mode.TEST);
    step(5);
  }

  private static void place(double x, double y, double degrees) {
    var drive = RobotHarness.drive();
    drive.resetOdometry(new Pose2d(x, y, Rotation2d.fromDegrees(degrees)));
    drive.zeroSimVelocity();
    step(5);
  }

  /** Holds Y until the robot stops by itself. {@return how far it went, forward and to the left} */
  private static Transform2d holdUntilDone() {
    var from = RobotHarness.drive().getPose();
    driver.setYButton(true);
    step(1);
    assertEquals("Drive 1 m", action());
    for (int i = 0; i < 600 && action() != null; i++) step(1);
    assertNull(action(), "still driving at " + RobotHarness.drive().getPose());
    step(25); // still held: it doesn't start again
    assertNull(action());
    driver.setYButton(false);
    step(5);
    return RobotHarness.drive().getPose().minus(from);
  }

  private static String action() {
    return RobotHarness.drive().control().actionName();
  }

  private static void assertOneMeter(Transform2d moved, String where) {
    assertEquals(1.0, moved.getX(), 0.1, "forward " + where);
    assertEquals(0, moved.getY(), 0.1, "sideways " + where);
  }

  @Test
  void drivesOneMeterFromAnywhereInAnyDirection() {
    double[][] starts = {{0.6, 0.6, 0}, {2, 2, 0}, {3, 1.5, 180}, {3, 1.5, 90}, {8.27, 4, 45}, {14.5, 2.5, -90}, {14, 6, 180}};
    for (double[] start : starts) {
      place(start[0], start[1], start[2]);
      assertOneMeter(holdUntilDone(), "from " + java.util.Arrays.toString(start));
    }
  }

  @Test
  void lettingGoStopsItAndTheNextPressMeasuresAgain() {
    place(2, 2, 0);
    var from = RobotHarness.drive().getPose();
    driver.setYButton(true);
    step(150);
    driver.setYButton(false);
    step(25);
    assertNull(action());
    double partWay = RobotHarness.drive().getPose().minus(from).getX();
    assertEquals(0.45, partWay, 0.25, "let go part way");
    step(50);
    assertEquals(partWay, RobotHarness.drive().getPose().minus(from).getX(), 0.02, "stays stopped");
    assertOneMeter(holdUntilDone(), "after letting go");
  }

  @Test
  void eachPressDrivesAnotherMeter() {
    place(6.5, 4, 0);
    assertOneMeter(holdUntilDone(), "first press");
    assertOneMeter(holdUntilDone(), "second press");
  }

  /** With Test Start Anywhere on, enabling autonomous starts no auto that would take the drive. */
  @Test
  void stopsWhenTestModeEndsWithoutADisable() {
    SmartDashboard.putBoolean("Auto/Test Start Anywhere", true);
    try {
      for (Mode next : new Mode[] {Mode.AUTO, Mode.TELEOP}) {
        mode(Mode.TEST);
        step(5);
        place(2, 2, 0);
        driver.setYButton(true);
        step(50);
        assertEquals("Drive 1 m", action());
        mode(next);
        step(2);
        assertNull(action(), "in " + next);
        step(25);
        var from = RobotHarness.drive().getPose();
        step(50);
        assertEquals(0, RobotHarness.drive().getPose().minus(from).getTranslation().getNorm(), 0.01, "still in " + next);
        driver.setYButton(false);
        mode(Mode.DISABLED);
        step(5);
      }
    } finally {
      SmartDashboard.putBoolean("Auto/Test Start Anywhere", false);
    }
  }
}
