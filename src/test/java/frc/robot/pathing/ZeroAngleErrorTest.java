package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.RobotConfig;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathShared;
import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.MathUsageId;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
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

  /**
   * A rotation point exactly on a path's start or end makes PathPlanner divide by zero: it logs the
   * error and turns the robot to 0 degrees there. Use the path's own start or end rotation instead, or
   * put the point at 0.05 or later.
   */
  @Test
  void noAutoPathHasARotationPointOnItsStartOrEnd() throws Exception {
    var config = RobotConfig.fromGUISettings();
    var names = AutoBuilder.getAllAutoNames();
    assertFalse(names.isEmpty());
    for (String auto : names) {
      for (var path : PathPlannerAuto.getPathGroupFromAutoFile(auto)) {
        var trajectory = path.generateTrajectory(new ChassisSpeeds(), Rotation2d.fromDegrees(37), config);
        assertEquals(List.of(), ERRORS, auto + ": " + path.name);
        assertEquals(37, trajectory.getInitialState().pose.getRotation().getDegrees(), 0.01, auto + ": " + path.name);
        assertEquals(path.getGoalEndState().rotation().getDegrees(),
            trajectory.getEndState().pose.getRotation().getDegrees(), 0.01, auto + ": " + path.name);
      }
    }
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
