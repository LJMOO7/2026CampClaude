package frc.robot.subsystems.leds;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.HashSet;
import java.util.Set;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class LEDSubsystemTest {
  static LEDSubsystem leds;

  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    leds = new LEDSubsystem(0);
  }

  @BeforeEach
  void clearAll() {
    for (LEDState s : LEDState.values()) leds.clear(s);
    pick("Normal (robot state)");
    update();
  }

  /** One update: 20 ms later, dashboard values in, then periodic. */
  static void update() {
    SimHooks.stepTiming(0.02);
    SmartDashboard.updateValues();
    leds.periodic();
  }

  /** Picks an option in the LEDs/Test Effect dropdown, like Elastic does. */
  static void pick(String option) {
    SmartDashboard.getEntry("LEDs/Test Effect/selected").setString(option);
  }

  static void assertSent(BlinkinPattern expected) {
    assertEquals(expected, leds.sentPattern());
    assertEquals(expected.pulseMicros, leds.outputMicros(), "pulse width for " + expected);
  }

  @Test
  void patternValuesMatchTheBlinkinTable() {
    BlinkinPattern[] all = BlinkinPattern.values();
    assertEquals(100, all.length, "the Blinkin has 100 patterns");
    Set<Double> seen = new HashSet<>();
    for (int i = 0; i < all.length; i++) {
      assertEquals(-0.99 + 0.02 * i, all[i].value, 1e-9, all[i].name()); // -0.99 to 0.99, steps of 0.02
      assertTrue(seen.add(all[i].value));
    }
    for (int i = 0; i < all.length; i++) {
      assertEquals(1005 + 10 * i, all[i].pulseMicros, all[i].name()); // manual: 1005 to 1995 us
    }
    // Spot checks against the manual's table.
    assertEquals(1075, BlinkinPattern.SHOT_RED.pulseMicros);
    assertEquals(1325, BlinkinPattern.LARSON_SCANNER_RED.pulseMicros);
    assertEquals(1515, BlinkinPattern.COLOR_1_HEARTBEAT_SLOW.pulseMicros);
    assertEquals(1805, BlinkinPattern.RED.pulseMicros);
    assertEquals(1885, BlinkinPattern.GREEN.pulseMicros);
    assertEquals(1935, BlinkinPattern.BLUE.pulseMicros);
    assertEquals(0.61, BlinkinPattern.RED.value, 1e-9);
    assertEquals(0.77, BlinkinPattern.GREEN.value, 1e-9);
    assertEquals(-0.11, BlinkinPattern.STROBE_RED.value, 1e-9);
    assertEquals(0.99, BlinkinPattern.BLACK.value, 1e-9);
  }

  @Test
  void higherPriorityWinsAndLowerComesBack() {
    assertEquals(LEDState.IDLE, leds.activeState(), "default with nothing requested");
    assertSent(LEDState.IDLE.pattern());
    leds.set(LEDState.TELEOP, true);
    leds.request(LEDState.FAULT);
    leds.set(LEDState.AIMING, true); // lower than FAULT, requested later
    update();
    assertEquals(LEDState.FAULT, leds.activeState());
    assertSent(BlinkinPattern.STROBE_RED);
    leds.clear(LEDState.FAULT);
    update();
    assertEquals(LEDState.AIMING, leds.activeState());
    assertSent(BlinkinPattern.YELLOW);
    leds.set(LEDState.AIMING, false);
    update();
    assertEquals(LEDState.TELEOP, leds.activeState());
    assertSent(BlinkinPattern.GREEN);
    leds.set(LEDState.TELEOP, false);
    update();
    assertEquals(LEDState.IDLE, leds.activeState());
    assertEquals("IDLE", SmartDashboard.getString("LEDs/State", ""));
  }

  @Test
  void disabledSendsRed() {
    leds.set(LEDState.DISABLED, true);
    update();
    assertSent(BlinkinPattern.RED);
  }

  @Test
  void temporaryRequestsExpire() {
    leds.set(LEDState.TELEOP, true);
    leds.request(LEDState.TURN_BLOCKED, 1.0);
    leds.request(LEDState.TURN_BLOCKED, 0.2); // shorter: doesn't cut the first short
    for (int i = 0; i < 45; i++) update(); // 0.9 s
    assertEquals(LEDState.TURN_BLOCKED, leds.activeState());
    for (int i = 0; i < 10; i++) update(); // 1.1 s
    assertEquals(LEDState.TELEOP, leds.activeState(), "back after it expires");
  }

  @Test
  void dropdownTestOverridesEverythingButFaults() {
    leds.set(LEDState.TELEOP, true);
    pick("Rainbow rainbow palette");
    update();
    assertEquals(LEDState.DASHBOARD_TEST, leds.activeState());
    assertSent(BlinkinPattern.RAINBOW_RAINBOW_PALETTE);
    leds.request(LEDState.FAULT);
    update();
    assertEquals(LEDState.FAULT, leds.activeState());
    leds.clear(LEDState.FAULT);
    pick("Normal (robot state)");
    update();
    assertEquals(LEDState.TELEOP, leds.activeState(), "Normal ends the test");
    assertSent(BlinkinPattern.GREEN);
  }

  @Test
  void offShowsBlackEvenOverFaults() {
    leds.request(LEDState.FAULT);
    pick("Off");
    update();
    assertSent(BlinkinPattern.BLACK);
    assertEquals("OFF", SmartDashboard.getString("LEDs/State", ""));
    pick("Normal (robot state)");
    update();
    assertEquals(LEDState.FAULT, leds.activeState());
    assertSent(BlinkinPattern.STROBE_RED);
  }

  @Test
  void customPatternShowsAtMechanismPriority() {
    leds.set(LEDState.TELEOP, true);
    leds.setCustomPattern(BlinkinPattern.HOT_PINK);
    update();
    assertSent(BlinkinPattern.HOT_PINK);
    leds.set(LEDState.AIMING, true); // alignment beats mechanism
    update();
    assertSent(BlinkinPattern.YELLOW);
    leds.set(LEDState.AIMING, false);
    leds.clearCustomPattern();
    update();
    assertSent(BlinkinPattern.GREEN);
  }

  @Test
  void everyStateHasADistinctLookExceptTheEnabledModes() {
    Set<BlinkinPattern> used = new HashSet<>();
    for (LEDState s : LEDState.values()) {
      if (s.pattern() == null || s == LEDState.AUTONOMOUS || s == LEDState.TEST_MODE) continue;
      assertTrue(used.add(s.pattern()), s + " shares its pattern");
    }
  }

  @Test
  void manualPulseSendsTheTypedWidth() {
    leds.set(LEDState.TELEOP, true);
    SmartDashboard.putNumber(LEDSubsystem.MANUAL_KEY, 1935); // Blue in the manual's table
    pick("Manual pulse (LEDs tab)");
    update();
    assertEquals(LEDState.DASHBOARD_TEST, leds.activeState());
    assertEquals(1935, leds.outputMicros());
    assertEquals(BlinkinPattern.BLUE, leds.sentPattern());
    assertEquals("Manual 1935 us (Blue)", SmartDashboard.getString("LEDs/Pattern", ""));
    SmartDashboard.putNumber(LEDSubsystem.MANUAL_KEY, 1312); // between patterns: sent as typed
    update();
    assertEquals(1312, leds.outputMicros());
    SmartDashboard.putNumber(LEDSubsystem.MANUAL_KEY, 2500); // clamped to the Blinkin's range
    update();
    assertEquals(2000, leds.outputMicros());
    SmartDashboard.putNumber(LEDSubsystem.MANUAL_KEY, 10);
    update();
    assertEquals(1000, leds.outputMicros());
    leds.request(LEDState.FAULT); // faults still win
    update();
    assertEquals(BlinkinPattern.STROBE_RED.pulseMicros, leds.outputMicros());
    leds.clear(LEDState.FAULT);
    pick("Normal (robot state)");
    update();
    assertEquals(BlinkinPattern.GREEN.pulseMicros, leds.outputMicros(), "Normal ends manual");
  }

  @Test
  void manualPulseIsSavedOnTheRobot() {
    assertTrue(SmartDashboard.isPersistent(LEDSubsystem.MANUAL_KEY));
  }

  @Test
  void nearestPatternMatchesTheTable() {
    assertEquals(BlinkinPattern.RED, BlinkinPattern.nearest(1805));
    assertEquals(BlinkinPattern.RED, BlinkinPattern.nearest(1801));
    assertEquals(BlinkinPattern.RAINBOW_RAINBOW_PALETTE, BlinkinPattern.nearest(1000));
    assertEquals(BlinkinPattern.BLACK, BlinkinPattern.nearest(2000));
  }
}
