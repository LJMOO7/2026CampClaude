package frc.robot.subsystems.leds;

import static edu.wpi.first.units.Units.Percent;

import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import frc.robot.util.LoopTiming;
import org.littletonrobotics.junction.Logger;
import frc.robot.Constants.LEDs;
import java.util.EnumMap;

/**
 * Owns the addressable LED strip and decides what it shows. Any code can ask for an
 * indication ({@link LEDState}) with request/set/clear; each loop the active state with the
 * highest {@link LEDState.Priority} is drawn on the strip, so a lower one can never cover a higher
 * one, and when a state is cleared or expires the next one (finally the default effect) comes
 * back. Requests don't take over any subsystem, so nothing fights over the
 * LEDs.
 *
 * <p>Wiring: the strip's 12V and ground go to a fused channel on the REV PDH, and its data
 * wire goes to the signal pin of a roboRIO PWM port ({@link LEDs#PWM_PORT}). There is no
 * controller in between: the roboRIO sends each LED's color itself with WPILib's
 * {@link AddressableLED}. The roboRIO keeps sending while the robot is disabled, so DISABLED
 * (red) really shows. Only one addressable strip can be used per roboRIO.
 *
 * <p>Dashboard: LEDs/Test Effect (dropdown) shows any {@link LEDEffect} at TEST priority.
 * "Normal (robot state)" ends the test; "Off" shows black (even over faults) until another
 * choice is picked. LEDs/State, LEDs/Priority and LEDs/Pattern show what's on the strip.
 */
public class LEDSubsystem {
  private static final LEDState[] STATES = LEDState.values();
  private static final String NORMAL = "Normal (robot state)";

  private final LEDIO io;
  private final boolean replay = Logger.hasReplaySource();
  private final int ledLength;
  // State -> time (FPGA seconds) it stops; +infinity until cleared. IDLE is implied.
  private final EnumMap<LEDState, Double> activeUntil = new EnumMap<>(LEDState.class);
  private final SendableChooser<LEDEffect> testEffect = new SendableChooser<>();
  private final EnumMap<LEDEffect, LEDPattern> dimmed = new EnumMap<>(LEDEffect.class);
  private LEDEffect testPattern = null;
  private boolean off = false;
  private LEDEffect sent = null;
  private LEDState currentState;
  private final LEDIOInputsAutoLogged inputs = new LEDIOInputsAutoLogged();
  private final AddressableLEDBuffer buffer;

  public LEDSubsystem() {
    this(LEDs.PWM_PORT, LEDs.LENGTH);
  }

  LEDSubsystem(int pwmPort, int length) {
    io = replay ? LEDIO.replay() : LEDIO.addressable(pwmPort, length);
    ledLength = length;
    inputs.rgb = new int[length * 3];
    buffer = replay ? null : new AddressableLEDBuffer(length);
    for (LEDEffect effect : LEDEffect.values()) {
      dimmed.put(effect, effect.pattern().atBrightness(Percent.of(LEDs.BRIGHTNESS * 100)));
    }
    testEffect.setDefaultOption(NORMAL, null);
    testEffect.addOption("Off", LEDEffect.OFF); // wins over faults too
    for (LEDEffect effect : LEDEffect.values()) {
      if (effect != LEDEffect.OFF) testEffect.addOption(effect.label(), effect);
    }
    SmartDashboard.putData("LEDs/Test Effect", testEffect);
    SmartDashboard.putNumber("LEDs/PWM Port", pwmPort);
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
      request(state);
    } else {
      clear(state);
    }
  }

  /** Highest-priority active robot indication. */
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

  public LEDState wantedState() {
    return off ? LEDState.OFF : activeState();
  }

  public LEDState currentState() {
    return currentState == null ? LEDState.IDLE : currentState;
  }

  /** The effect last drawn on the strip. */
  public LEDEffect sentPattern() {
    return sent;
  }

  LEDIOInputsAutoLogged loggedInputs() {
    return inputs;
  }

  /** The color last written to one LED, after brightness (for tests). */
  public Color ledColor(int index) {
    var c = inputs.rgb;
    int base = index * 3;
    return new Color(c[base] / 255.0, c[base + 1] / 255.0, c[base + 2] / 255.0);
  }

  int length() { return ledLength; }

  public void periodic() {
    double now = Timer.getFPGATimestamp();
    updateDashboardTest();
    for (LEDState state : STATES) { // drop expired temporary requests
      Double until = activeUntil.get(state);
      if (until != null && until <= now) {
        activeUntil.remove(state);
      }
    }
    LEDState next = wantedState();
    LEDEffect effect = effectFor(next);
    // Drawn every loop so animations move; the roboRIO keeps sending the last data.
    if (!replay) {
      dimmed.get(effect).applyTo(buffer);
      for (int i = 0; i < buffer.getLength(); i++) {
        var color = buffer.getLED(i);
        inputs.rgb[i * 3] = (int) Math.round(color.red * 255);
        inputs.rgb[i * 3 + 1] = (int) Math.round(color.green * 255);
        inputs.rgb[i * 3 + 2] = (int) Math.round(color.blue * 255);
      }
    }
    inputs.wantedState = next.name();
    inputs.currentState = next.name();
    inputs.effect = effect.name();
    inputs.priority = off ? "NONE" : next.priority.name();
    inputs.off = off;
    Logger.processInputs("LEDs", inputs);
    io.update(inputs.rgb);
    if (next != currentState) {
      currentState = next;
      SmartDashboard.putString("LEDs/State", next.name());
      SmartDashboard.putString("LEDs/Priority", off ? "NONE" : next.priority.name());
    }
    if (effect != sent) {
      sent = effect;
      SmartDashboard.putString("LEDs/Pattern", effect.label());
    }
    LoopTiming.mark("LEDs");
  }

  private LEDEffect effectFor(LEDState state) {
    if (state == LEDState.DASHBOARD_TEST) {
      return testPattern != null ? testPattern : LEDState.IDLE.pattern;
    }
    return state.pattern;
  }

  /** The dropdown's choice: normal, off, or an effect. */
  private void updateDashboardTest() {
    LEDEffect chosen = testEffect.getSelected(); // null: show the robot's state
    off = chosen == LEDEffect.OFF;
    testPattern = off ? null : chosen;
    set(LEDState.DASHBOARD_TEST, testPattern != null);
  }
}
