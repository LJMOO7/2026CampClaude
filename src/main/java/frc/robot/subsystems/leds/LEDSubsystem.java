package frc.robot.subsystems.leds;

import edu.wpi.first.wpilibj.PWM;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.LEDs;
import java.util.EnumMap;

/**
 * Tells the REV Blinkin LED driver what to show. The LED strip plugs into the Blinkin, not
 * the roboRIO: the roboRIO only sends the Blinkin a servo-style PWM pulse, and the pulse's
 * width picks one of the Blinkin's built-in patterns ({@link BlinkinPattern}).
 *
 * <p>Any code can ask for an indication ({@link LEDState}) with request/set/clear; each loop
 * the active state with the highest {@link LEDPriority} is sent, so a lower one can never
 * cover a higher one, and when a state is cleared or expires the next one (finally the
 * default) comes back. Requests don't need commands or subsystem requirements, so nothing
 * fights over the LEDs.
 *
 * <p>The roboRIO only sends PWM while the robot is enabled. While it's disabled the Blinkin
 * gets no signal: its status light blinks and it shows its own "no signal" pattern, which is
 * set on the Blinkin itself. That's normal, not a fault.
 *
 * <p>Dashboard: LEDs/Test Effect (dropdown) shows a test pattern at TEST priority. "Normal
 * (robot state)" ends the test; "Off" keeps the strip dark (even during faults) until another
 * choice is picked. LEDs/State, LEDs/Priority and LEDs/Pattern show what's being sent (sent
 * only on change).
 */
public class LEDSubsystem extends SubsystemBase {
  private static final LEDState[] STATES = LEDState.values();
  // Dropdown choices that aren't patterns (compared by identity).
  private static final Object NORMAL = new Object();
  private static final Object OFF = new Object();

  private final PWM blinkin;
  // State -> time (FPGA seconds) it stops; +infinity until cleared. IDLE is implied.
  private final EnumMap<LEDState, Double> activeUntil = new EnumMap<>(LEDState.class);
  private final SendableChooser<Object> testEffect = new SendableChooser<>();
  private BlinkinPattern customPattern = BlinkinPattern.BLACK;
  private BlinkinPattern testPattern = null;
  private boolean off = false;
  private String shownState = null;
  private BlinkinPattern sentPattern = null;

  public LEDSubsystem() {
    this(LEDs.PWM_PORT);
  }

  LEDSubsystem(int pwmPort) {
    // A plain PWM output sent as exact pulse widths: the middle of each pattern's band.
    blinkin = new PWM(pwmPort, false);
    blinkin.setPeriodMultiplier(PWM.PeriodMultiplier.k1X);
    testEffect.setDefaultOption("Normal (robot state)", NORMAL);
    testEffect.addOption("Off", OFF);
    for (BlinkinPattern pattern : BlinkinPattern.values()) {
      if (pattern != BlinkinPattern.BLACK) { // "Off" covers it
        testEffect.addOption(pattern.label, pattern);
      }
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

  /** Shows any Blinkin pattern (MECHANISM priority) until {@link #clearCustomPattern}. */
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

  /** The state being shown now (highest priority active request, else IDLE). */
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
    updateDashboardTest();
    for (LEDState state : STATES) { // drop expired temporary requests
      Double until = activeUntil.get(state);
      if (until != null && until <= now) {
        activeUntil.remove(state);
      }
    }
    LEDState best = activeState();
    BlinkinPattern pattern = off ? BlinkinPattern.BLACK : patternFor(best);
    // Sent every loop. The roboRIO itself holds the output back while the robot is disabled.
    blinkin.setPulseTimeMicroseconds(pattern.pulseMicroseconds());
    String stateName = off ? "OFF" : best.name();
    if (!stateName.equals(shownState)) {
      shownState = stateName;
      SmartDashboard.putString("LEDs/State", stateName);
      SmartDashboard.putString("LEDs/Priority", off ? "NONE" : best.priority.name());
    }
    if (pattern != sentPattern) {
      sentPattern = pattern;
      SmartDashboard.putString("LEDs/Pattern",
          String.format("%s (%.2f, %d us)", pattern.label, pattern.value(), pattern.pulseMicroseconds()));
    }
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

  /** The dropdown's choice: normal, off, or a pattern. */
  private void updateDashboardTest() {
    Object chosen = testEffect.getSelected();
    off = chosen == OFF;
    testPattern = chosen instanceof BlinkinPattern pattern ? pattern : null;
    set(LEDState.DASHBOARD_TEST, testPattern != null);
  }

  /** The pattern last sent to the Blinkin (for tests). */
  BlinkinPattern sentPattern() {
    return sentPattern;
  }
}
