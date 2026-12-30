package frc.robot.util;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class LoopTimingTest {
  private long now = 1;
  private long cleanup;
  private final LoopTiming timing = new LoopTiming(() -> now, () -> cleanup);

  private void loop(double swerveMs, double commandsMs) {
    timing.startLoop();
    now += (long) (swerveMs * 1e6);
    timing.markPart("Swerve");
    now += (long) (commandsMs * 1e6);
    timing.endLoop("Commands");
  }

  @Test
  void blamesTheBiggestPartOfEachOverrunOnly() {
    loop(5, 5);
    assertEquals("", timing.causes(), "a loop on time isn't an overrun");
    loop(18, 4);
    loop(17, 5);
    loop(3, 30);
    assertEquals("Swerve 2, Commands 1", timing.causes());
    assertTrue(timing.lastOverrun().startsWith("33.0 ms: Swerve 3.0, Commands 30.0,"), timing.lastOverrun());
  }

  @Test
  void blamesMemoryCleanupOnlyWhenTheLoopWouldHaveBeenOnTimeWithoutIt() {
    timing.startLoop();
    now += 25_000_000;
    cleanup += 11;
    timing.endLoop("Swerve");
    assertEquals("Memory cleanup 1", timing.causes());
    timing.startLoop();
    now += 40_000_000;
    cleanup += 11;
    timing.endLoop("Swerve");
    assertEquals("Memory cleanup 1, Swerve 1", timing.causes());
  }

  @Test
  void marksOutsideTheLoopAreIgnored() {
    timing.markPart("Swerve");
    now += 50_000_000;
    timing.markPart("Swerve");
    loop(1, 1);
    assertEquals("", timing.causes());
  }
}
