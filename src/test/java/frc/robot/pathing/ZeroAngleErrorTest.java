package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathShared;
import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.MathUsageId;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Nothing may log "x and y components of Rotation2d are zero" in the Driver Station. */
class ZeroAngleErrorTest {
  private static final List<String> ERRORS = new ArrayList<>();

  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    // What the robot shows in the Driver Station log.
    MathSharedStore.setMathShared(new MathShared() {
      @Override
      public void reportError(String error, StackTraceElement[] stackTrace) {
        ERRORS.add(error);
      }

      @Override
      public void reportUsage(MathUsageId id, int count) {}

      @Override
      public double getTimestamp() {
        return Timer.getTimestamp();
      }
    });
  }

  @BeforeEach
  void clear() {
    ERRORS.clear();
  }

  @Test
  void scoringARouteThatEndsOnASampledPoint() {
    // Every point is 0.5 m from the last, so the end is already one of the points that are judged.
    var line = List.of(new Pose2d(1, 1, Rotation2d.kZero), new Pose2d(1.5, 1, Rotation2d.kZero),
        new Pose2d(2, 1, Rotation2d.kZero));
    assertEquals(0, RouteGeometry.roughness(line), 1e-9);
    assertEquals(0, RouteGeometry.sharpness(line), 1e-9);
    assertEquals(List.of(), ERRORS);
  }
}
