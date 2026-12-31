package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.List;
import org.junit.jupiter.api.Test;

class BezierRouteTest {
  private RoutePath curve(double y) {
    var points = List.of(new Pose2d(1, y, Rotation2d.kZero), new Pose2d(2, y, Rotation2d.kZero));
    return new RoutePath(RoutePath.waypointsFromPoses(points),
        List.of(), List.of(), new PathLimits(2, 2, 3, 3), new RoutePath.End(0, Rotation2d.kZero));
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

  @Test
  void bezierCannotCutBackIntoWallPaddingOrCrossTheHub() {
    var corner = new Translation2d(0.425, 0.425);
    var open = new Translation2d(2, 3);
    var backToWall = java.util.List.of(corner, open, corner);
    assertEquals(1, BezierRoute.badLeg(backToWall, BezierRoute.handles(backToWall)));
    var acrossHub = java.util.List.of(new Translation2d(2, 4), new Translation2d(8, 4));
    assertEquals(0, BezierRoute.badLeg(acrossHub, BezierRoute.handles(acrossHub)));
  }
}
