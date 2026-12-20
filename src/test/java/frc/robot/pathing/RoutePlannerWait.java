package frc.robot.pathing;

import static org.junit.jupiter.api.Assertions.*;

import java.util.concurrent.TimeUnit;
import java.util.concurrent.locks.LockSupport;

/** Hold simulation time still while planning, with a real-time watchdog for a stuck worker. */
final class RoutePlannerWait {
  private RoutePlannerWait() {}

  static void awaitCompletion() {
    long started = System.nanoTime();
    while (RouteDrive.PLANNING.get() > 0) {
      assertTrue(System.nanoTime() - started < TimeUnit.SECONDS.toNanos(5),
          () -> "Route planner did not finish within 5 seconds; "
              + RouteDrive.PLANNING.get() + " plan(s) still pending (simulation time is paused)");
      LockSupport.parkNanos(TimeUnit.MILLISECONDS.toNanos(1));
      assertFalse(Thread.currentThread().isInterrupted(), "interrupted waiting for route planner");
    }
  }
}
