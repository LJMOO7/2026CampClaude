package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** The planner on its own, without a drivetrain. */
class TripPlannerTest {
  private static final PathLimits LIMITS = new PathLimits(4.3, 2.2, 6, 12);
  private static final Pose2d START = new Pose2d(5.45, 5.08, Rotation2d.kCCW_90deg);
  private static final Translation2d FIRST = new Translation2d(10.77, 1.96);
  private static final Translation2d SECOND = new Translation2d(10.77, 1.01);

  @BeforeAll
  static void setup() {
    assertTrue(HAL.initialize(500, 0));
  }

  /** A velocity saved when the plan was asked for would be out of date by the time a waiting plan runs. */
  @Test
  void theVelocityIsReadWhileEachRouteIsPlannedAndNotBefore() {
    var readers = new ArrayList<Thread>();
    var planner = new TripPlanner(() -> {
      readers.add(Thread.currentThread());
      return new ChassisSpeeds();
    });
    assertEquals(0, readers.size(), "making a planner reads nothing");
    assertNotNull(planner.plan(START, LIMITS, List.of(FIRST), List.of()));
    assertEquals(1, readers.size());
    var rolling = planner.plan(START, LIMITS, List.of(FIRST), List.of(SECOND));
    assertTrue(rolling.getEnd().velocityMPS() > 0.1, "passes the first point on the move");
    assertEquals(3, readers.size(), "again for the route that ends on the move");
    assertTrue(readers.stream().allMatch(thread -> thread == Thread.currentThread()));
  }
}
