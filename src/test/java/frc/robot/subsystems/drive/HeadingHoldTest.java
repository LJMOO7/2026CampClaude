package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class HeadingHoldTest {
  private static final double DT = 0.02;

  /** Runs idle (no driver turn) until the hold has captured its heading. Returns the time. */
  private static double settle(HeadingHold h, double heading, double quest) {
    double t = 0;
    for (int i = 0; i < 30; i++) {
      t += DT;
      h.track(heading, quest, t);
      h.hold(true, 0, t);
    }
    assertTrue(!Double.isNaN(h.getTarget()));
    return t;
  }

  @Test
  void noDriftNoCorrection() {
    var h = new HeadingHold();
    double t = settle(h, 0, 0);
    t += DT;
    h.track(0, 0, t);
    assertEquals(0, h.hold(true, 0, t), 1e-9);
  }

  @Test
  void pigeonDriftIsCorrectedAgainstTheTurnItShowed() {
    var h = new HeadingHold();
    double t = settle(h, 0, 0);
    // Robot slowly turns 3 deg ccw; both sensors see it.
    double turned = Math.toRadians(3);
    t += DT;
    h.track(turned, turned, t);
    double out = h.hold(true, 0, t);
    assertTrue(out < 0, "turn back clockwise, got " + out);
  }

  @Test
  void pigeonIsTrustedMoreThanTheHeadset() {
    var h = new HeadingHold();
    double t = settle(h, 0, 0);
    // Pigeon reads a 2 deg turn, the headset reads none.
    t += DT;
    h.track(Math.toRadians(2), 0, t);
    assertEquals(Math.toRadians(2) * HeadingHold.PIGEON_WEIGHT, h.getFused(), 1e-9);
  }

  @Test
  void headsetCoversForAPigeonThatStaysPut() {
    var h = new HeadingHold();
    double t = settle(h, 0, 0);
    t += DT;
    h.track(0, Math.toRadians(2), t); // Pigeon stuck, headset saw a turn
    assertEquals(Math.toRadians(2) * (1 - HeadingHold.PIGEON_WEIGHT), h.getFused(), 1e-9);
  }

  @Test
  void headsetTagSnapIsIgnored() {
    var h = new HeadingHold();
    double t = settle(h, 0, 0);
    t += DT;
    h.track(0, Math.toRadians(40), t); // headset jumps to a tag
    assertEquals(0, h.getFused(), 1e-9);
    t += DT;
    h.track(0, Math.toRadians(40), t); // and stays there: no turn
    assertEquals(0, h.getFused(), 1e-9);
  }

  @Test
  void pigeonResetIsIgnored() {
    var h = new HeadingHold();
    double t = settle(h, 0, 0);
    t += DT;
    h.track(Math.toRadians(90), 0, t);
    assertEquals(0, h.getFused(), 1e-9);
    assertEquals(0, h.hold(true, 0, t), 1e-9);
  }

  @Test
  void headsetMissingFallsBackToPigeon() {
    var h = new HeadingHold();
    double t = settle(h, 0, Double.NaN);
    t += DT;
    h.track(Math.toRadians(2), Double.NaN, t);
    assertEquals(Math.toRadians(2), h.getFused(), 1e-9);
  }

  @Test
  void doesNothingWhileStandingStillOrAfterDriverTurned() {
    var h = new HeadingHold();
    double t = settle(h, 0, 0);
    t += DT;
    h.track(Math.toRadians(3), Math.toRadians(3), t);
    assertEquals(0, h.hold(false, 0, t), 1e-9); // stopped: no correction, takes the new heading
    assertEquals(h.getFused(), h.getTarget(), 1e-9);
    h.release(t); // driver turns
    t += DT;
    h.track(Math.toRadians(30), Math.toRadians(30), t);
    assertEquals(0, h.hold(true, 0, t), 1e-9); // still settling
    assertTrue(Double.isNaN(h.getTarget()));
  }

  @Test
  void waitsForTheTurnToDieDownBeforeHolding() {
    var h = new HeadingHold();
    double t = 0;
    h.track(0, 0, t);
    h.release(t);
    for (int i = 0; i < 25; i++) { // 0.5 s, still spinning fast
      t += DT;
      h.track(0, 0, t);
      h.hold(true, Math.toRadians(60), t);
    }
    assertTrue(Double.isNaN(h.getTarget()), "still spinning");
    h.hold(true, 0, t);
    assertTrue(!Double.isNaN(h.getTarget()));
  }

  @Test
  void outputIsLimited() {
    var h = new HeadingHold();
    double t = settle(h, 0, 0);
    for (int i = 0; i < 20; i++) { // 19 deg over 20 loops, under the per-loop limits
      t += DT;
      h.track(Math.toRadians(i), Math.toRadians(i), t);
    }
    assertTrue(Math.abs(h.hold(true, 0, t)) <= HeadingHold.MAX_TURN + 1e-9);
  }
}
