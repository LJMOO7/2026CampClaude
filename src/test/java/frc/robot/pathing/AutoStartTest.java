package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

class AutoStartTest {
  private static final Pose2d START = new Pose2d(4.43, 7.44, Rotation2d.fromDegrees(-90));

  private static Pose2d at(double dx, double dy, double degrees) {
    return new Pose2d(4.43 + dx, 7.44 + dy, Rotation2d.fromDegrees(degrees));
  }

  @Test
  void onTheStartJustRuns() {
    assertEquals(AutoStart.Plan.RUN, AutoStart.plan(START, START, false));
  }

  @Test
  void withinTheMarginJustRuns() {
    assertEquals(AutoStart.Plan.RUN, AutoStart.plan(at(0.3, -0.3, -80), START, false));
  }

  @Test
  void headingAcrossTheWrapIsMeasuredTheShortWay() {
    var start = new Pose2d(1, 1, Rotation2d.fromDegrees(179));
    assertEquals(2, AutoStart.offsetDegrees(new Pose2d(1, 1, Rotation2d.fromDegrees(-179)), start), 1e-9);
  }

  @Test
  void pastTheMarginDrivesToTheStart() {
    assertEquals(AutoStart.Plan.DRIVE_TO_START, AutoStart.plan(at(1.0, 0, -90), START, false));
    assertEquals(AutoStart.Plan.DRIVE_TO_START, AutoStart.plan(at(0, 0, 0), START, false));
  }

  @Test
  void aWildPoseIsResetUnlessTesting() {
    assertEquals(AutoStart.Plan.RESET_TO_START, AutoStart.plan(at(6, 0, -90), START, false));
    assertEquals(AutoStart.Plan.DRIVE_TO_START, AutoStart.plan(at(6, 0, -90), START, true));
  }

  @Test
  void readsTheResetOdometryBoxFromTheAutoFile() throws Exception {
    var dir = java.nio.file.Files.createTempDirectory("autos");
    var on = dir.resolve("on.auto");
    var off = dir.resolve("off.auto");
    java.nio.file.Files.writeString(on, "{\"version\":\"2025.0\",\"resetOdom\":true}");
    java.nio.file.Files.writeString(off, "{\"version\":\"2025.0\",\"resetOdom\":false}");
    org.junit.jupiter.api.Assertions.assertTrue(AutoStart.resetsOdometry(on.toFile()));
    org.junit.jupiter.api.Assertions.assertFalse(AutoStart.resetsOdometry(off.toFile()));
    org.junit.jupiter.api.Assertions.assertFalse(AutoStart.resetsOdometry(dir.resolve("missing.auto").toFile()));
  }
}
