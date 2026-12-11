package frc.robot.subsystems.leds;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.LEDs;
import java.util.EnumMap;

/**
 * Owns the REV Blinkin LED controller and decides what it shows. Any code can ask for an
 * indication ({@link LEDState}) with request/set/clear; each loop the active state with the
 * highest {@link LEDPriority} is sent to the Blinkin, so a lower one can never cover a higher
 * one, and when a state is cleared or expires the next one (finally the default pattern)
 * comes back. Requests don't need commands or subsystem requirements, so nothing fights over
 * the LEDs.
 *
 * <p>The Blinkin is driven like a Spark motor controller on a roboRIO PWM port: each
 * {@link BlinkinPattern} is one value from -1 to 1. While the robot is disabled the roboRIO
 * turns PWM outputs off, so the Blinkin shows its own no-signal default pattern instead of
 * DISABLED; set that default on the Blinkin itself (see the docs).
 *
 * <p>Dashboard: LEDs/Test Effect (dropdown) shows any Blinkin pattern at TEST priority.
 * "Normal (robot state)" ends the test; "Off" shows black (even over faults) until another
 * choice is picked. LEDs/State, LEDs/Priority and LEDs/Pattern show what's on the strip
 * (sent only on change).
 */
public class LEDSubsystem extends SubsystemBase {
  private static final LEDState[] STATES = LEDState.values();
  private static final String NORMAL = "Normal (robot state)";
  private static final String OFF = "Off";

  private final Spark blinkin;
  // State -> time (FPGA seconds) it stops; +infinity until cleared. IDLE is implied.
  private final EnumMap<LEDState, Double> activeUntil = new EnumMap<>(LEDState.class);
  private final SendableChooser<String> testEffect = new SendableChooser<>();
  private BlinkinPattern customPattern = BlinkinPattern.BLACK;
  private BlinkinPattern testPattern = null;
  private boolean off = false;
  private BlinkinPattern sent = null;
  private String shown = null;

  public LEDSubsystem() {
    this(LEDs.PWM_PORT);
  }

  LEDSubsystem(int pwmPort) {
    blinkin = new Spark(pwmPort);
    testEffect.setDefaultOption(NORMAL, NORMAL);
    testEffect.addOption(OFF, OFF);
    for (BlinkinPattern pattern : BlinkinPattern.values()) {
      testEffect.addOption(pattern.label(), pattern.name());
    }
    SmartDashboard.putData("LEDs/Test Effect", testEffect);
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

  /** Shows a Blinkin pattern (MECHANISM priority) until {@link #clearCustomPattern}. */
  public void setCustomPattern(BlinkinPattern pattern) {
    customPattern = pattern;
    request(LEDState.CUSTOM_PATTERN);
  }

  public void clearCustomPattern() {
    clear(LEDState.CUSTOM_PATTERN);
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

  /** The pattern last sent to the Blinkin. */
  public BlinkinPattern sentPattern() {
    return sent;
  }

  /** The value last sent to the Blinkin's PWM port (for tests). */
  double output() {
    return blinkin.get();
  }

  @Override
  public void periodic() {
    double now = Timer.getFPGATimestamp();
    updateDashboardTest();
    for (LEDState state : STATES) { // drop expired temporary requests
      Double until = activeUntil.get(state);
      if (until != null && until <= now) {
        activeUntil.remove(state);
      }
    }
    LEDState best = activeState();
    BlinkinPattern pattern = off ? BlinkinPattern.BLACK : patternFor(best);
    // Sent every loop: the Blinkin needs a steady signal.
    blinkin.set(pattern.value);
    sent = pattern;
    String name = off ? "OFF" : best.name();
    if (!name.equals(shown)) {
      shown = name;
      SmartDashboard.putString("LEDs/State", name);
      SmartDashboard.putString("LEDs/Priority", off ? "NONE" : best.priority.name());
    }
    SmartDashboard.putString("LEDs/Pattern", pattern.label());
  }

  private BlinkinPattern patternFor(LEDState state) {
    if (state == LEDState.CUSTOM_PATTERN) {
      return customPattern;
    }
    if (state == LEDState.DASHBOARD_TEST) {
      return testPattern != null ? testPattern : LEDState.IDLE.pattern;
    }
    return state.pattern;
  }

  /** The dropdown's choice: normal, off, or a Blinkin pattern. */
  private void updateDashboardTest() {
    String chosen = testEffect.getSelected();
    off = OFF.equals(chosen);
    testPattern = null;
    if (chosen != null && !chosen.equals(NORMAL) && !off) {
      try {
        testPattern = BlinkinPattern.valueOf(chosen);
      } catch (IllegalArgumentException e) {
        testPattern = null;
      }
    }
    set(LEDState.DASHBOARD_TEST, testPattern != null);
  }
}
