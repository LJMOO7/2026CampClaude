package frc.robot.subsystems.questnav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class QuestClockTest {
  private final QuestClock clock = new QuestClock();
  private double now = 100;

  /** 50 loops a second; frames take 2 to 12 ms to arrive. The real app's clock is up to 45 ms off either way. */
  private void frames(double seconds, double clockOff) {
    for (int i = 0; i < seconds * 50; i++) {
      now += 0.02;
      double sent = now - 0.002 - 0.01 * (i % 5) / 4;
      clock.frame(now, sent + clockOff, sent - 60 + 0.045 * (i % 7 - 3) / 3);
      if (i > 5 && seconds > 0.5) assertEquals(-clockOff, clock.correction(), 0.005, "stays steady");
    }
  }

  @Test
  void findsHowFarOffTheHeadsetIs() {
    for (double off : new double[] {0, 0.4, -0.4, 4, -4, 0}) {
      frames(0.5, off);
      assertEquals(-off, clock.correction(), 0.005, "off by " + off);
    }
  }

  @Test
  void followsASlowDriftBothWays() {
    double off = 0;
    for (double rate : new double[] {1e-4, -1e-4}) { // 0.1 ms a second
      for (int i = 0; i < 600; i++) {
        off += rate;
        frames(1, off);
      }
      assertEquals(-off, clock.correction(), 0.005);
    }
  }

  @Test
  void aStutterInTheAppDoesNotLoseTheHeadset() {
    frames(1, 0);
    now += 0.15;
    clock.frame(now, now - 0.002, now - 60.15); // the app's clock stops while it is stuck
    assertTrue(clock.settled(now));
    assertEquals(0, clock.correction(), 0.005);
  }

  @Test
  void settlesAgainAfterTheHeadsetWasGone() {
    assertFalse(clock.settled(now), "no frames yet");
    frames(0.5, 0);
    assertTrue(clock.settled(now));
    now += 2;
    frames(0.02, 0.4);
    assertFalse(clock.settled(now));
    frames(0.3, 0.4);
    assertTrue(clock.settled(now));
  }
}
