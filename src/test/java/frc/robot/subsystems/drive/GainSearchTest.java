package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class GainSearchTest {
  /**
   * A made-up robot: too slow to settle below KP 1.2; above KP 5 it swings past unless KD is
   * at least 5% of the extra KP; turns take 3/KP s (but at least 0.4 s, its top turn speed)
   * plus 0.3 s per unit of KD.
   */
  static GainSearch run() {
    GainSearch s = new GainSearch(100, 20, 1);
    assertEquals(GainSearch.START_KP, s.kp(), 1e-9, "starts low");
    assertEquals(0, s.kd(), 1e-9, "starts without KD");
    while (!s.done()) {
      double kp = s.kp(), kd = s.kd();
      boolean swings = kd < (kp - 5) * 0.05;
      boolean settled = kp >= 1.2 || swings;
      s.report(settled, Math.max(0.4, 3 / kp) + 0.3 * kd, swings ? 8 : 0.2, false);
    }
    return s;
  }

  @Test
  void raisesKpThenAddsKd() {
    GainSearch s = run();
    assertTrue(s.found());
    assertTrue(s.bestKp() > 5, "KP raised past where it starts swinging: " + s.bestKp());
    assertTrue(s.bestKd() > 0, "KD tuned: " + s.bestKd());
    assertTrue(s.bestKd() >= (s.bestKp() - 5) * 0.05, "enough KD that it doesn't swing");
    assertTrue(s.trials() <= GainSearch.MAX_TRIALS);
    assertEquals(s.bestKp(), s.kp());
    assertEquals(s.bestKd(), s.kd());
  }

  @Test
  void neverRaisesKpWhileSwinging() {
    GainSearch s = new GainSearch(100, 20, 1);
    double kpWhenItSwung = -1;
    while (!s.done()) {
      double kp = s.kp();
      boolean swings = kp > 3 && s.kd() < 0.4;
      if (kpWhenItSwung > 0 && swings) {
        assertTrue(kp <= kpWhenItSwung + 1e-9, "added KD instead of KP");
      }
      if (swings && kpWhenItSwung < 0) kpWhenItSwung = kp;
      s.report(true, 3 / kp, swings ? 8 : 0.2, false);
      if (!swings) kpWhenItSwung = -1;
    }
    assertTrue(s.bestKd() >= 0.4 || s.bestKp() <= 3);
  }

  @Test
  void nothingWorksMeansNotFound() {
    GainSearch s = new GainSearch(100, 20, 1);
    while (!s.done()) s.report(true, 1, 0, true); // always shakes
    assertFalse(s.found());
  }

  /**
   * "RAISE_PATIENCE good trials in a row" starts over when KD has just fixed a swing and the
   * search goes back to raising KP: one trial that isn't faster must not stop it there.
   */
  @Test
  void patienceStartsOverAfterAddingKd() {
    GainSearch s = new GainSearch(100, 20, 1);
    s.report(true, 1.0, 0, false); // good, best so far: raise KP
    s.report(true, 1.0, 0, false); // good, not faster: one not-faster trial, raise KP again
    assertEquals(GainSearch.Phase.RAISE_KP, s.phase());
    s.report(true, 1.0, 8, false); // swings past: add KD
    assertEquals(GainSearch.Phase.ADD_KD, s.phase());
    s.report(true, 1.0, 0, false); // KD fixed it (good, not faster): back to raising KP
    assertEquals(GainSearch.Phase.RAISE_KP, s.phase());
    double kp = s.kp();
    s.report(true, 1.0, 0, false); // first not-faster trial at this KD/KP ratio
    assertEquals(GainSearch.Phase.RAISE_KP, s.phase(), "still raising KP after one trial that isn't faster");
    assertTrue(s.kp() > kp, "KP raised again: " + s.kp());
  }

  @Test
  void staysWithinLimits() {
    GainSearch s = new GainSearch(10, 1, 1);
    while (!s.done()) {
      assertTrue(s.kp() <= 10 && s.kd() <= 1);
      s.report(true, 3 / s.kp(), 0, false); // always fine, always faster
    }
    assertTrue(s.bestKp() <= 10);
  }
}
