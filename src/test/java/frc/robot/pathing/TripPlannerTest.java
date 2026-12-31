package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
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
  private static final PathLimits LIMITS = new PathLimits(4.3, 2.2, 10, 12);
  /** No single curve goes on from the first of these to the second. */
  private static final Pose2d START = new Pose2d(5.45, 5.08, Rotation2d.kCCW_90deg);
  private static final Translation2d FIRST = new Translation2d(10.77, 1.96), SECOND = new Translation2d(10.77, 1.01);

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

  /** What one plan gives: the route, the speed it passes the point at and the legs after it. */
  @Test
  void aLegWithPointsAfterItEndsOnTheMoveAndShowsTheRest() {
    var planner = new TripPlanner(ChassisSpeeds::new);
    assertEquals(List.of(), planner.laterLegs());
    var route = planner.plan(START, LIMITS, List.of(FIRST), List.of(SECOND));
    assertEquals(2.04450483, route.getEnd().velocityMPS(), 1e-6);
    var later = planner.laterLegs();
    assertEquals(0, later.get(0).getTranslation().getDistance(FIRST), 0.01);
    assertEquals(0, later.get(later.size() - 1).getTranslation().getDistance(SECOND), 0.01);
    var last = planner.plan(START, LIMITS, List.of(FIRST), List.of());
    assertEquals(0, last.getEnd().velocityMPS());
    assertEquals(List.of(), planner.laterLegs());
  }

  /** Stopped a little off a point at the edge of the free space, there is no way on except from the point itself. */
  @Test
  void aRobotJustOffAPassedPointPlansFromThePoint() {
    var goal = new Translation2d(8.99, 6.09);
    var stopped = new Pose2d(12.90, 4.95, Rotation2d.k180deg);
    var planner = new TripPlanner(ChassisSpeeds::new);
    assertNull(planner.plan(stopped, LIMITS, List.of(goal), List.of()), "no way on from here");
    planner.passed(new Translation2d(12.97, 4.81));
    assertNotNull(planner.plan(stopped, LIMITS, List.of(goal), List.of()));
    planner.passed(new Translation2d(12.97, 4.4)); // too far back to be where the robot stopped
    assertNull(planner.plan(stopped, LIMITS, List.of(goal), List.of()));
  }

  /** The planning thread is used again, so one plan must not leave its speeds behind for the next. */
  @Test
  void aPlanLeavesNothingBehindOnItsThread() {
    var route = new TripPlanner(() -> new ChassisSpeeds(2, 0, 0)).plan(START, LIMITS, List.of(FIRST), List.of(SECOND));
    assertTrue(route.getEnd().velocityMPS() > 0.1, "ends on the move: " + route.getEnd());
    assertEquals(0, RouteSpline.END_SPEED.get());
    assertNull(RouteSpline.MOTION.get());
  }
}
