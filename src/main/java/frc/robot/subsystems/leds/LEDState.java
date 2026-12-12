package frc.robot.subsystems.leds;

/**
 * Every LED indication the robot can ask for, with its priority and the Blinkin pattern that
 * shows it. Ask with {@link LEDSubsystem#request}/{@link LEDSubsystem#set}; the highest
 * priority active state is shown. To add one: add a constant here with a priority and a
 * {@link BlinkinPattern}, then request it where the condition is known.
 */
public enum LEDState {
  /** Nothing else requested. Always active. */
  IDLE(LEDPriority.DEFAULT, BlinkinPattern.ORANGE),

  // Robot state: green while enabled (any mode). The roboRIO sends no PWM while the robot is
  // disabled, so DISABLED never reaches the strip: the Blinkin shows its own "no signal"
  // pattern then (set on the Blinkin itself).
  DISABLED(LEDPriority.MODE, BlinkinPattern.RED),
  AUTONOMOUS(LEDPriority.MODE, BlinkinPattern.LIME),
  TELEOP(LEDPriority.MODE, BlinkinPattern.LIME),
  TEST_MODE(LEDPriority.MODE, BlinkinPattern.LIME),

  /** Pattern set with {@link LEDSubsystem#setCustomPattern}. */
  CUSTOM_PATTERN(LEDPriority.MECHANISM, null),
  TRAP_DOOR_OPEN(LEDPriority.MECHANISM, BlinkinPattern.ORANGE),
  AGITATING(LEDPriority.MECHANISM, BlinkinPattern.FIRE_LARGE),
  SWERVE_LOCK(LEDPriority.MECHANISM, BlinkinPattern.LIGHT_CHASE_RED),
  TUNING(LEDPriority.MECHANISM, BlinkinPattern.VIOLET),

  AIMING(LEDPriority.ALIGNMENT, BlinkinPattern.YELLOW),
  ON_TARGET(LEDPriority.ALIGNMENT, BlinkinPattern.BPM_FOREST),

  LOW_BATTERY(LEDPriority.WARNING, BlinkinPattern.HEARTBEAT_RED),
  TURN_BLOCKED(LEDPriority.WARNING, BlinkinPattern.STROBE_GOLD),

  /** Dashboard test pattern (LEDs tab dropdown). */
  DASHBOARD_TEST(LEDPriority.TEST, null),

  FAULT(LEDPriority.FAULT, BlinkinPattern.STROBE_RED);

  final LEDPriority priority;
  /** null: the subsystem supplies the pattern (custom pattern, dashboard test). */
  final BlinkinPattern pattern;

  LEDState(LEDPriority priority, BlinkinPattern pattern) {
    this.priority = priority;
    this.pattern = pattern;
  }

  public LEDPriority priority() {
    return priority;
  }
}
