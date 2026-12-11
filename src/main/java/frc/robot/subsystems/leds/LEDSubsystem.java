package frc.robot.subsystems.leds;

import static edu.wpi.first.units.Units.Percent;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.LEDs;
import java.util.EnumMap;

/**
 * Owns the addressable LED strip and decides what it shows. Any code can ask for an
 * indication ({@link LEDState}) with request/set/clear; each update the active state with
 * the highest {@link LEDPriority} is drawn, so a lower one can never cover a higher one, and
 * when a state is cleared or expires the next one (finally the default color) comes back.
 * Requests don't need commands or subsystem requirements, so nothing fights over the strip.
 *
 * <p>Dashboard: LEDs/Test Effect (dropdown) shows a test effect at TEST priority. "Normal
 * (robot state)" ends the test; "Off" blanks the strip and stops the LED output altogether
 * (even faults) until another choice is picked; "Custom RGB" shows the color typed into
 * LEDs/Custom Red, Green and Blue (0-255). LEDs/State and LEDs/Priority show what's on the
 * strip (sent only on change).
 */
public class LEDSubsystem extends SubsystemBase {
  private static final LEDState[] STATES = LEDState.values();
  // Dropdown choices that aren't effects (compared by identity).
  private static final LEDPattern NORMAL = (reader, writer) -> { };
  private static final LEDPattern OFF = (reader, writer) -> { };
  private static final LEDPattern CUSTOM = (reader, writer) -> { };
  // Frames of black sent before the output stops, so the strip shows dark, not its last colors.
  private static final int OFF_FRAMES = 2;

  private final AddressableLED led;
  private final AddressableLEDBuffer buffer;
  // State -> time (FPGA seconds) it stops; +infinity until cleared. IDLE is implied.
  private final EnumMap<LEDState, Double> activeUntil = new EnumMap<>(LEDState.class);
  // Each state's effect at the configured brightness, built once.
  private final EnumMap<LEDState, LEDPattern> dimmed = new EnumMap<>(LEDState.class);
  private final SendableChooser<LEDPattern> testEffect = new SendableChooser<>();
  private LEDPattern customPattern = dim(LEDPattern.kOff);
  private LEDPattern testPattern = null;
  private LEDPattern customTestPattern = null;
  private int customRed = -1, customGreen = -1, customBlue = -1;
  private boolean off = false;
  private int offFramesSent = 0;
  private boolean outputOn = true;
  private LEDState shown = null;
  private double lastUpdate = Double.NEGATIVE_INFINITY;

  public LEDSubsystem() {
    this(LEDs.PWM_PORT, LEDs.LENGTH);
  }

  LEDSubsystem(int pwmPort, int length) {
    led = new AddressableLED(pwmPort);
    buffer = new AddressableLEDBuffer(length);
    led.setLength(length);
    led.setData(buffer); // all off until the first update
    led.start();
    for (LEDState state : STATES) {
      if (state.pattern != null) {
        dimmed.put(state, dim(state.pattern));
      }
    }
    testEffect.setDefaultOption("Normal (robot state)", NORMAL);
    testEffect.addOption("Off", OFF);
    testEffect.addOption("Custom RGB (LEDs tab)", CUSTOM);
    addTest("Solid red", LEDEffects.solid(Color.kRed));
    addTest("Solid green", LEDEffects.solid(Color.kLime));
    addTest("Solid blue", LEDEffects.solid(Color.kBlue));
    addTest("Solid white", LEDEffects.solid(Color.kWhite));
    addTest("Solid orange", LEDEffects.solid(Color.kOrange));
    addTest("Solid purple", LEDEffects.solid(Color.kPurple));
    addTest("Rainbow", LEDEffects.rainbow());
    addTest("Wave (blue / white)", LEDEffects.wave(Color.kBlue, Color.kWhite));
    addTest("Gradient (red to blue)", LEDEffects.gradient(Color.kRed, Color.kBlue));
    addTest("Blink (red)", LEDEffects.blink(Color.kRed, LEDs.BLINK_SECONDS));
    addTest("Breathe (blue)", LEDEffects.breathe(Color.kBlue, LEDs.BREATHE_SECONDS));
    addTest("Progress (green, 3 s)", LEDEffects.sweep(Color.kLime, 3));
    addTest("Segments (orange / off)", LEDEffects.segments(Color.kOrange, Color.kBlack, LEDs.SEGMENT_LENGTH));
    addTest("Chase (white)", LEDEffects.chase(Color.kWhite, LEDs.CHASE_LENGTH, LEDs.CHASE_LEDS_PER_SECOND));
    SmartDashboard.putData("LEDs/Test Effect", testEffect);
    SmartDashboard.putNumber("LEDs/Custom Red", 255);
    SmartDashboard.putNumber("LEDs/Custom Green", 105);
    SmartDashboard.putNumber("LEDs/Custom Blue", 180);
  }

  private void addTest(String name, LEDPattern pattern) {
    testEffect.addOption(name, dim(pattern));
  }

  private static LEDPattern dim(LEDPattern pattern) {
    return pattern.atBrightness(Percent.of(LEDs.BRIGHTNESS * 100));
  }

  /** Shows the state until {@link #clear} (or set(state, false)). */
  public void request(LEDState state) {
    activeUntil.put(state, Double.POSITIVE_INFINITY);
  }

  /** Shows the state for the next seconds (extends, never shortens, an existing request). */
  public void request(LEDState state, double seconds) {
    double until = Timer.getFPGATimestamp() + seconds;
    Double current = activeUntil.get(state);
    if (current == null || current < until) {
      activeUntil.put(state, until);
    }
  }

  public void clear(LEDState state) {
    activeUntil.remove(state);
  }

  /**
   * For conditions checked every loop: on requests the state, off clears it. Don't use it
   * on a state that's also requested for a time: on makes that request permanent and off
   * cancels it.
   */
  public void set(LEDState state, boolean on) {
    if (on) {
      if (activeUntil.get(state) == null || activeUntil.get(state) != Double.POSITIVE_INFINITY) {
        request(state);
      }
    } else if (activeUntil.containsKey(state)) {
      clear(state);
    }
  }

  public boolean isRequested(LEDState state) {
    Double until = activeUntil.get(state);
    return until != null && until > Timer.getFPGATimestamp();
  }

  /** Shows a solid custom color (MECHANISM priority) until {@link #clearCustomColor}. */
  public void setCustomColor(Color color) {
    customPattern = dim(LEDPattern.solid(color));
    request(LEDState.CUSTOM_COLOR);
  }

  public void clearCustomColor() {
    clear(LEDState.CUSTOM_COLOR);
  }

  /** Command that shows the state while it runs. Requires nothing, so it never interrupts anything. */
  public Command indicate(LEDState state) {
    return Commands.startEnd(() -> request(state), () -> clear(state)).ignoringDisable(true)
        .withName("LEDs " + state);
  }

  /** Command that shows the state for a few seconds and ends at once. */
  public Command flash(LEDState state, double seconds) {
    return Commands.runOnce(() -> request(state, seconds)).ignoringDisable(true).withName("LEDs flash " + state);
  }

  /** The state on the strip now (highest priority active request, else IDLE). */
  public LEDState activeState() {
    double now = Timer.getFPGATimestamp();
    LEDState best = LEDState.IDLE;
    for (LEDState state : STATES) {
      Double until = activeUntil.get(state);
      if (until != null && until > now && state.priority.compareTo(best.priority) >= 0) {
        best = state;
      }
    }
    return best;
  }

  @Override
  public void periodic() {
    double now = Timer.getFPGATimestamp();
    if (now - lastUpdate < LEDs.UPDATE_SECONDS * 0.9) { // a loop a little early still updates
      return;
    }
    lastUpdate = now;
    updateDashboardTest();
    if (off) {
      showOff();
      return;
    }
    if (!outputOn) {
      led.start();
      outputOn = true;
      offFramesSent = 0;
    }
    for (LEDState state : STATES) { // drop expired temporary requests
      Double until = activeUntil.get(state);
      if (until != null && until <= now) {
        activeUntil.remove(state);
      }
    }
    LEDState best = activeState();
    patternFor(best).applyTo(buffer);
    led.setData(buffer);
    if (best != shown) {
      shown = best;
      SmartDashboard.putString("LEDs/State", best.name());
      SmartDashboard.putString("LEDs/Priority", best.priority.name());
    }
  }

  /** Dark strip, then output stopped; LEDs/State shows OFF. */
  private void showOff() {
    if (offFramesSent < OFF_FRAMES) {
      LEDPattern.kOff.applyTo(buffer);
      led.setData(buffer);
      offFramesSent++;
    } else if (outputOn) {
      led.stop();
      outputOn = false;
    }
    if (shown != null) {
      shown = null;
      SmartDashboard.putString("LEDs/State", "OFF");
      SmartDashboard.putString("LEDs/Priority", "NONE");
    }
  }

  /** False while the dropdown's Off has stopped the LED output. */
  public boolean isOutputOn() {
    return outputOn;
  }

  private LEDPattern patternFor(LEDState state) {
    if (state == LEDState.CUSTOM_COLOR) {
      return customPattern;
    }
    if (state == LEDState.DASHBOARD_TEST) {
      return testPattern != null ? testPattern : dimmed.get(LEDState.IDLE);
    }
    return dimmed.get(state);
  }

  /** The dropdown's choice: normal, off, the custom color, or an effect. */
  private void updateDashboardTest() {
    LEDPattern chosen = testEffect.getSelected();
    off = chosen == OFF;
    if (chosen == CUSTOM) {
      testPattern = customTestPattern();
    } else {
      testPattern = chosen == null || chosen == NORMAL || chosen == OFF ? null : chosen;
    }
    set(LEDState.DASHBOARD_TEST, testPattern != null);
  }

  /** The typed custom color, rebuilt only when a value changes. */
  private LEDPattern customTestPattern() {
    int r = channel("LEDs/Custom Red"), g = channel("LEDs/Custom Green"), b = channel("LEDs/Custom Blue");
    if (customTestPattern == null || r != customRed || g != customGreen || b != customBlue) {
      customRed = r;
      customGreen = g;
      customBlue = b;
      customTestPattern = dim(LEDEffects.solid(r, g, b));
    }
    return customTestPattern;
  }

  private static int channel(String key) {
    double value = SmartDashboard.getNumber(key, 0);
    return Double.isNaN(value) ? 0 : (int) Math.round(Math.max(0, Math.min(255, value)));
  }

  /** The colors last sent to the strip (for tests). */
  AddressableLEDBuffer buffer() {
    return buffer;
  }
}
