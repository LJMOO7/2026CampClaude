package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.List;
import org.junit.jupiter.api.Test;

class BezierRouteTest {
  private PathPlannerPath curve(double y) {
    var points = List.of(new Pose2d(1, y, Rotation2d.kZero), new Pose2d(2, y, Rotation2d.kZero));
    return new PathPlannerPath(PathPlannerPath.waypointsFromPoses(points),
        new PathConstraints(2, 2, 3, 3), null, new GoalEndState(0, Rotation2d.kZero));
  }

  @Test
  void recordingIsOptInBoundedAndScopedToOneTrip() {
    assertTrue(HAL.initialize(500, 0));
    var path = curve(1);
    for (int i = 0; i < 10_000; i++) BezierRoute.record(path);
    var capture = new DrivenCurveHistory();
    try (capture) {
      assertEquals(0, capture.total());
      assertTrue(capture.snapshot().isEmpty());
      for (int i = 0; i < 100; i++) {
        BezierRoute.record(curve(i / 20.0));
        assertTrue(capture.snapshot().size() <= 3);
      }
      assertEquals(100, capture.total(), "count every plan even when older shapes expire");
      var newest = capture.snapshot();
      assertEquals(3, newest.size());
      for (int i = 0; i < 3; i++) {
        assertEquals((97 + i) / 20.0, newest.get(i).get(0)[1], 1e-9, "oldest retained curve first");
      }
    }
    assertTrue(capture.snapshot().isEmpty());
    BezierRoute.record(path);
    assertEquals(100, capture.total(), "the observer was detached");
    try (var next = new DrivenCurveHistory()) {
      assertTrue(next.snapshot().isEmpty());
      assertEquals(0, next.total());
    }
  }
}
