package frc.robot.subsystems.leds;

import frc.robot.Constants.LEDs;

/**
 * Every LED indication the robot can ask for, with its priority and Blinkin pattern. Ask with
 * {@link LEDSubsystem#request}/{@link LEDSubsystem#set}; the highest priority active state
 * is shown. To add one: add a constant here with a priority and a {@link BlinkinPattern},
 * then request it where the condition is known.
 */
public enum LEDState {
  /** Nothing else requested. Always active. */
  IDLE(LEDPriority.DEFAULT, LEDs.DEFAULT_PATTERN),

  // Robot state: red while disabled, green while enabled (any mode).
  DISABLED(LEDPriority.MODE, BlinkinPattern.RED),
  AUTONOMOUS(LEDPriority.MODE, BlinkinPattern.GREEN),
  TELEOP(LEDPriority.MODE, BlinkinPattern.GREEN),
  TEST_MODE(LEDPriority.MODE, BlinkinPattern.GREEN),

  /** Pattern set with {@link LEDSubsystem#setCustomPattern}. */
  CUSTOM_PATTERN(LEDPriority.MECHANISM, null),
  TRAP_DOOR_OPEN(LEDPriority.MECHANISM, BlinkinPattern.GOLD),
  AGITATING(LEDPriority.MECHANISM, BlinkinPattern.FIRE_MEDIUM),
  SWERVE_LOCK(LEDPriority.MECHANISM, BlinkinPattern.LARSON_SCANNER_RED),
  TUNING(LEDPriority.MECHANISM, BlinkinPattern.VIOLET),

  AIMING(LEDPriority.ALIGNMENT, BlinkinPattern.YELLOW),
  ON_TARGET(LEDPriority.ALIGNMENT, BlinkinPattern.STROBE_WHITE),

  LOW_BATTERY(LEDPriority.WARNING, BlinkinPattern.STROBE_GOLD),
  TURN_BLOCKED(LEDPriority.WARNING, BlinkinPattern.STROBE_BLUE),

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

  public BlinkinPattern pattern() {
    return pattern;
  }
}
