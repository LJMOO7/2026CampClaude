package frc.robot.subsystems.leds;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.AddressableLEDSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import frc.robot.Constants;
import java.util.HashSet;
import java.util.Set;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class LEDSubsystemTest {
  static final int PORT = 0, LENGTH = 30;
  static LEDSubsystem leds;

  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    leds = new LEDSubsystem(PORT, LENGTH);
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

  /** The effect is on the strip, and for a solid color every LED shows it (dimmed). */
  static void assertSent(LEDEffect expected) {
    assertEquals(expected, leds.sentPattern());
    if (expected.kind == LEDEffect.Kind.SOLID) {
      for (int i = 0; i < leds.length(); i++) {
        assertColor(dim(expected.color), leds.ledColor(i), expected + " at LED " + i);
      }
    }
  }

  static Color dim(Color c) {
    double b = Constants.LEDs.BRIGHTNESS;
    return new Color(c.red * b, c.green * b, c.blue * b);
  }

  static void assertColor(Color expected, Color actual, String what) {
    double tol = 2.5 / 255; // the strip stores 8 bits per channel
    assertEquals(expected.red, actual.red, tol, what + " red");
    assertEquals(expected.green, actual.green, tol, what + " green");
    assertEquals(expected.blue, actual.blue, tol, what + " blue");
  }

  static boolean dark(Color c) {
    return c.red + c.green + c.blue < 1e-3;
  }

  @Test
  void stripIsStartedWithTheRightLength() {
    AddressableLEDSim sim = AddressableLEDSim.createForChannel(PORT);
    assertTrue(sim.getInitialized());
    assertTrue(sim.getRunning(), "the roboRIO keeps sending data, also while disabled");
    assertEquals(LENGTH, sim.getLength());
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
    assertSent(LEDEffect.STROBE_RED);
    leds.clear(LEDState.FAULT);
    update();
    assertEquals(LEDState.AIMING, leds.activeState());
    assertSent(LEDEffect.YELLOW);
    leds.set(LEDState.AIMING, false);
    update();
    assertEquals(LEDState.TELEOP, leds.activeState());
    assertSent(LEDEffect.GREEN);
    leds.set(LEDState.TELEOP, false);
    update();
    assertEquals(LEDState.IDLE, leds.activeState());
    assertEquals("IDLE", SmartDashboard.getString("LEDs/State", ""));
  }

  @Test
  void disabledShowsRed() {
    leds.set(LEDState.DISABLED, true);
    update();
    assertSent(LEDEffect.RED);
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
  void wantedStateIsAppliedOnTheNextDraw() {
    leds.request(LEDState.TELEOP);
    leds.periodic();
    leds.request(LEDState.FAULT);
    assertEquals(LEDState.FAULT, leds.wantedState());
    assertEquals(LEDState.TELEOP, leds.currentState());
    leds.periodic();
    assertEquals(LEDState.FAULT, leds.currentState());
    leds.clear(LEDState.FAULT);
    leds.periodic();
    assertEquals(LEDState.TELEOP, leds.currentState());
  }

  @Test
  void ioSnapshotTracksTheStateEffectAndOutputColors() {
    leds.request(LEDState.FAULT);
    update();
    assertEquals("FAULT", leds.loggedInputs().wantedState);
    assertEquals("FAULT", leds.loggedInputs().currentState);
    assertEquals("STROBE_RED", leds.loggedInputs().effect);
    assertTrue(leds.loggedInputs().rgb.length >= LENGTH * 3);
    assertEquals(leds.ledColor(0).red, leds.loggedInputs().rgb[0] / 255.0, 1.0 / 255.0);
  }

  @Test
  void strobeTurnsOnAndOff() {
    leds.request(LEDState.FAULT);
    boolean sawOn = false, sawOff = false;
    for (int i = 0; i < 20; i++) { // 0.4 s, several strobe cycles
      update();
      Color c = leds.ledColor(0);
      if (dark(c)) {
        sawOff = true;
      } else {
        assertColor(dim(LEDEffect.STROBE_RED.color), c, "strobe on");
        sawOn = true;
      }
    }
    assertTrue(sawOn && sawOff, "strobe should flash");
  }

  @Test
  void scannerMovesAlongTheStrip() {
    leds.request(LEDState.SWERVE_LOCK);
    update();
    int first = brightest();
    for (int i = 0; i < 10; i++) update(); // 0.2 s
    assertNotEquals(first, brightest(), "the scanner's eye should move");
  }

  static int brightest() {
    int best = 0;
    for (int i = 1; i < leds.length(); i++) {
      if (leds.ledColor(i).red > leds.ledColor(best).red) best = i;
    }
    return best;
  }

  @Test
  void dropdownTestOverridesEverythingButFaults() {
    leds.set(LEDState.TELEOP, true);
    pick("Rainbow");
    update();
    assertEquals(LEDState.DASHBOARD_TEST, leds.activeState());
    assertSent(LEDEffect.RAINBOW);
    assertEquals("Rainbow", SmartDashboard.getString("LEDs/Pattern", ""));
    leds.request(LEDState.FAULT);
    update();
    assertEquals(LEDState.FAULT, leds.activeState());
    leds.clear(LEDState.FAULT);
    pick("Normal (robot state)");
    update();
    assertEquals(LEDState.TELEOP, leds.activeState(), "Normal ends the test");
    assertSent(LEDEffect.GREEN);
  }

  @Test
  void offShowsBlackEvenOverFaults() {
    leds.request(LEDState.FAULT);
    pick("Off");
    update();
    assertSent(LEDEffect.OFF);
    assertEquals("OFF", SmartDashboard.getString("LEDs/State", ""));
    pick("Normal (robot state)");
    update();
    assertEquals(LEDState.FAULT, leds.activeState());
    assertSent(LEDEffect.STROBE_RED);
  }

  @Test
  void swerveLockShowsAtMechanismPriority() {
    leds.set(LEDState.TELEOP, true);
    leds.set(LEDState.SWERVE_LOCK, true);
    update();
    assertSent(LEDEffect.LARSON_SCANNER_RED);
    leds.set(LEDState.AIMING, true); // alignment beats mechanism
    update();
    assertSent(LEDEffect.YELLOW);
    leds.set(LEDState.AIMING, false);
    leds.set(LEDState.SWERVE_LOCK, false);
    update();
    assertSent(LEDEffect.GREEN);
  }

  @Test
  void everyStateHasADistinctLookExceptTheEnabledModes() {
    Set<LEDEffect> used = new HashSet<>();
    for (LEDState s : LEDState.values()) {
      if (s.pattern() == null || s == LEDState.AUTONOMOUS || s == LEDState.TEST_MODE) continue;
      assertTrue(used.add(s.pattern()), s + " shares its effect");
    }
  }

  @Test
  void everyEffectCanBeDrawn() {
    for (LEDEffect effect : LEDEffect.values()) {
      if (effect == LEDEffect.OFF) continue; // not in the dropdown; "Off" is tested in offShowsBlackEvenOverFaults
      pick(effect.label());
      update();
      assertSent(effect);
    }
  }
}
