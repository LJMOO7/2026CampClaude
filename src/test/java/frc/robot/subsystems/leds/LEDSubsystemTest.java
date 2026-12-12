package frc.robot.subsystems.leds;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.PWMSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.HashSet;
import java.util.Set;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class LEDSubsystemTest {
  static final int PORT = 3;
  static LEDSubsystem leds;
  static PWMSim pwm;

  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    leds = new LEDSubsystem(PORT);
    pwm = new PWMSim(PORT);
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

  /** The pattern the Blinkin's firmware picks for a pulse this wide (0.5 us timer ticks). */
  static int blinkinDecodes(int pulseMicroseconds) {
    int ticks = pulseMicroseconds * 2;
    assertTrue(ticks >= 1990 && ticks <= 4000, "a pulse the Blinkin accepts: " + pulseMicroseconds + " us");
    return Math.max(0, Math.min(99, (ticks - 2000) * 100 / 2000));
  }

  @Test
  void higherPriorityWinsAndLowerComesBack() {
    assertEquals(LEDState.IDLE, leds.activeState(), "default with nothing requested");
    leds.set(LEDState.TELEOP, true);
    leds.request(LEDState.FAULT);
    leds.set(LEDState.AIMING, true); // lower than FAULT, requested later
    update();
    assertEquals(LEDState.FAULT, leds.activeState());
    leds.clear(LEDState.FAULT);
    update();
    assertEquals(LEDState.AIMING, leds.activeState());
    leds.set(LEDState.AIMING, false);
    update();
    assertEquals(LEDState.TELEOP, leds.activeState());
    leds.set(LEDState.TELEOP, false);
    update();
    assertEquals(LEDState.IDLE, leds.activeState());
    assertEquals("IDLE", SmartDashboard.getString("LEDs/State", ""));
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
  void patternTableMatchesRevsTable() {
    // Values and pulse widths from REV's Blinkin LED pattern table.
    assertEquals(-0.99, BlinkinPattern.RAINBOW.value(), 1e-9);
    assertEquals(1005, BlinkinPattern.RAINBOW.pulseMicroseconds());
    assertEquals(-0.35, BlinkinPattern.LARSON_SCANNER_RED.value(), 1e-9);
    assertEquals(-0.11, BlinkinPattern.STROBE_RED.value(), 1e-9);
    assertEquals(0.61, BlinkinPattern.RED.value(), 1e-9);
    assertEquals(1805, BlinkinPattern.RED.pulseMicroseconds());
    assertEquals(0.87, BlinkinPattern.BLUE.value(), 1e-9);
    assertEquals(1935, BlinkinPattern.BLUE.pulseMicroseconds());
    assertEquals(0.99, BlinkinPattern.BLACK.value(), 1e-9);
    assertEquals(1995, BlinkinPattern.BLACK.pulseMicroseconds());
    Set<Integer> seen = new HashSet<>();
    for (BlinkinPattern p : BlinkinPattern.values()) {
      assertTrue(seen.add(p.index), p + " has its own place in the table");
      // The Blinkin picks this pattern, with 4 us to spare either way.
      assertEquals(p.index, blinkinDecodes(p.pulseMicroseconds()), p.toString());
      assertEquals(p.index, blinkinDecodes(p.pulseMicroseconds() - 4), p.toString());
      assertEquals(p.index, blinkinDecodes(p.pulseMicroseconds() + 4), p.toString());
    }
  }

  @Test
  void everyStateSendsItsPatternsPulseOnThePwmPort() {
    assertTrue(pwm.getInitialized(), "PWM port " + PORT + " is in use");
    for (LEDState state : LEDState.values()) {
      if (state.pattern == null) continue; // custom pattern and dashboard test: below
      for (LEDState s : LEDState.values()) leds.clear(s);
      leds.request(state);
      update();
      assertEquals(state.pattern, leds.sentPattern(), state.toString());
      assertEquals(state.pattern.pulseMicroseconds(), pwm.getPulseMicrosecond(), state.toString());
    }
  }

  @Test
  void dropdownTestOverridesEverythingButFaults() {
    leds.set(LEDState.TELEOP, true);
    pick("Solid blue");
    update();
    assertEquals(LEDState.DASHBOARD_TEST, leds.activeState());
    assertEquals(1935, pwm.getPulseMicrosecond(), "solid blue is 0.87 in REV's table: 1935 us");
    leds.request(LEDState.FAULT);
    update();
    assertEquals(LEDState.FAULT, leds.activeState());
    assertEquals(BlinkinPattern.STROBE_RED.pulseMicroseconds(), pwm.getPulseMicrosecond());
    leds.clear(LEDState.FAULT);
    pick("Normal (robot state)");
    update();
    assertEquals(LEDState.TELEOP, leds.activeState(), "Normal ends the test");
    assertEquals(BlinkinPattern.LIME.pulseMicroseconds(), pwm.getPulseMicrosecond());
  }

  @Test
  void offKeepsTheStripDarkEvenDuringAFault() {
    leds.request(LEDState.FAULT);
    pick("Off");
    update();
    assertEquals(BlinkinPattern.BLACK.pulseMicroseconds(), pwm.getPulseMicrosecond(), "black, not the fault");
    assertEquals("OFF", SmartDashboard.getString("LEDs/State", ""));
    pick("Normal (robot state)");
    update();
    assertEquals(LEDState.FAULT, leds.activeState());
    assertEquals(BlinkinPattern.STROBE_RED.pulseMicroseconds(), pwm.getPulseMicrosecond(), "showing again");
    assertEquals("FAULT", SmartDashboard.getString("LEDs/State", ""));
  }

  @Test
  void customPatternShowsUntilCleared() {
    leds.set(LEDState.TELEOP, true);
    leds.setCustomPattern(BlinkinPattern.RAINBOW);
    update();
    assertEquals(LEDState.CUSTOM_PATTERN, leds.activeState());
    assertEquals(1005, pwm.getPulseMicrosecond());
    leds.clearCustomPattern();
    update();
    assertEquals(LEDState.TELEOP, leds.activeState());
  }
}
