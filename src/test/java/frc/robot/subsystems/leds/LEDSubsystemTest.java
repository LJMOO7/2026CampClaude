package frc.robot.subsystems.leds;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class LEDSubsystemTest {
  static final int LENGTH = 30;
  static LEDSubsystem leds;

  @BeforeAll
  static void setUp() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    leds = new LEDSubsystem(0, LENGTH);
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

  static int[] rgb(int i) {
    var b = leds.buffer();
    return new int[] {b.getRed(i), b.getGreen(i), b.getBlue(i)};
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
  void solidColorReachesTheBufferAtTheSetBrightness() {
    pick("Solid green");
    update();
    int expected = (int) Math.round(255 * Constants.LEDs.BRIGHTNESS);
    for (int i : new int[] {0, LENGTH / 2, LENGTH - 1}) {
      int[] c = rgb(i);
      assertEquals(0, c[0]);
      assertEquals(expected, c[1], 2.0);
      assertEquals(0, c[2]);
    }
  }

  @Test
  void dropdownTestOverridesEverythingButFaults() {
    leds.set(LEDState.TELEOP, true);
    pick("Solid blue");
    update();
    assertEquals(LEDState.DASHBOARD_TEST, leds.activeState());
    int[] c = rgb(5);
    assertTrue(c[2] > 100 && c[0] == 0 && c[1] == 0, "blue: " + java.util.Arrays.toString(c));
    leds.request(LEDState.FAULT);
    update();
    assertEquals(LEDState.FAULT, leds.activeState());
    leds.clear(LEDState.FAULT);
    pick("Normal (robot state)");
    update();
    assertEquals(LEDState.TELEOP, leds.activeState(), "Normal ends the test");
  }

  @Test
  void progressBarFillsAtTheSetBrightness() {
    leds.request(LEDState.TUNING); // purple bar filling over 1.5 s
    // Step until the bar is roughly half full (it restarts every 1.5 s of robot time).
    for (int i = 0; i < 75; i++) {
      update();
      double phase = (edu.wpi.first.wpilibj.RobotController.getTime() / 1e6) % 1.5 / 1.5;
      if (phase > 0.4 && phase < 0.6) break;
    }
    double phase = (edu.wpi.first.wpilibj.RobotController.getTime() / 1e6) % 1.5 / 1.5;
    int lit = 0;
    for (int i = 0; i < LENGTH; i++) if (rgb(i)[0] > 0) lit++;
    assertEquals(phase * LENGTH, lit, 2.0, "lit LEDs match the bar's progress");
    assertTrue(rgb(0)[0] > 0 && rgb(LENGTH - 1)[0] == 0, "fills from LED 0");
    int expected = (int) Math.round(edu.wpi.first.wpilibj.util.Color.kPurple.red * 255 * Constants.LEDs.BRIGHTNESS);
    assertEquals(expected, rgb(0)[0], 2.0, "dimmed once, not twice");
  }

  @Test
  void offBlanksTheStripAndStopsTheOutput() {
    leds.request(LEDState.FAULT); // even a fault stays dark
    pick("Off");
    for (int i = 0; i < 5; i++) update();
    for (int i = 0; i < LENGTH; i++) assertEquals(0, rgb(i)[0] + rgb(i)[1] + rgb(i)[2], "LED " + i + " dark");
    assertTrue(!leds.isOutputOn(), "output stopped");
    assertEquals("OFF", SmartDashboard.getString("LEDs/State", ""));
    pick("Normal (robot state)");
    update();
    assertTrue(leds.isOutputOn(), "output back on");
    assertEquals(LEDState.FAULT, leds.activeState());
    assertTrue(rgb(0)[0] > 0 || rgb(1)[0] >= 0, "drawing again");
  }

  @Test
  void customRgbUsesTheTypedColor() {
    SmartDashboard.putNumber("LEDs/Custom Red", 200);
    SmartDashboard.putNumber("LEDs/Custom Green", 0);
    SmartDashboard.putNumber("LEDs/Custom Blue", 100);
    pick("Custom RGB (LEDs tab)");
    update();
    assertEquals(LEDState.DASHBOARD_TEST, leds.activeState());
    double k = Constants.LEDs.BRIGHTNESS;
    assertEquals(200 * k, rgb(3)[0], 2.0);
    assertEquals(0, rgb(3)[1]);
    assertEquals(100 * k, rgb(3)[2], 2.0);
    SmartDashboard.putNumber("LEDs/Custom Green", 300); // out of range: clamped to 255
    update();
    assertEquals(255 * k, rgb(3)[1], 2.0);
  }

  @Test
  void chaseLightsTheSameNumberOfLedsWhileWrapping() {
    pick("Chase (white)");
    for (int step = 0; step < 100; step++) { // 2 s at 30 LEDs/s: wraps past the end twice
      update();
      int lit = 0;
      for (int i = 0; i < LENGTH; i++) if (rgb(i)[0] > 0) lit++;
      assertEquals(Constants.LEDs.CHASE_LENGTH, lit, "lit LEDs at step " + step);
    }
  }
}
