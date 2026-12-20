package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.*;

import java.time.Duration;
import org.junit.jupiter.api.Test;
import org.opentest4j.AssertionFailedError;

class RoutePlannerWaitTest {
  @Test
  void frozenPlannerFailsWithADiagnosticInsteadOfHanging() {
    // A worker that never decrements its pending count represents a frozen planner.
    RouteDrive.PLANNING.incrementAndGet();
    try {
      assertTimeoutPreemptively(Duration.ofSeconds(10), () -> {
        var failure = assertThrows(AssertionFailedError.class, RoutePlannerWait::awaitCompletion);
        assertTrue(failure.getMessage().contains("Route planner did not finish within 5 seconds"));
        assertTrue(failure.getMessage().contains("1 plan(s) still pending"));
      });
    } finally {
      RouteDrive.PLANNING.decrementAndGet();
    }
  }
}
