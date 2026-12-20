package frc.robot.subsystems.leds;

import frc.robot.Constants.LEDs;

/**
 * Every LED indication the robot can ask for, with its priority and LED effect. Ask with
 * {@link LEDSubsystem#request}/{@link LEDSubsystem#set}; the highest priority active state
 * is shown. To add one: add a constant here with a priority and a {@link LEDEffect},
 * then request it where the condition is known.
 */
public enum LEDState {
  /** Nothing else requested. Always active. */
  IDLE(LEDPriority.DEFAULT, LEDs.DEFAULT_EFFECT),

  // Robot state: red while disabled, green while enabled (any mode).
  DISABLED(LEDPriority.MODE, LEDEffect.RED),
  AUTONOMOUS(LEDPriority.MODE, LEDEffect.GREEN),
  TELEOP(LEDPriority.MODE, LEDEffect.GREEN),
  TEST_MODE(LEDPriority.MODE, LEDEffect.GREEN),

  /** Effect set with {@link LEDSubsystem#setCustomPattern}. */
  CUSTOM_PATTERN(LEDPriority.MECHANISM, null),
  TRAP_DOOR_OPEN(LEDPriority.MECHANISM, LEDEffect.GOLD),
  AGITATING(LEDPriority.MECHANISM, LEDEffect.FIRE),
  SWERVE_LOCK(LEDPriority.MECHANISM, LEDEffect.LARSON_SCANNER_RED),
  TUNING(LEDPriority.MECHANISM, LEDEffect.VIOLET),

  AIMING(LEDPriority.ALIGNMENT, LEDEffect.YELLOW),
  ON_TARGET(LEDPriority.ALIGNMENT, LEDEffect.STROBE_WHITE),

  LOW_BATTERY(LEDPriority.WARNING, LEDEffect.STROBE_GOLD),
  TURN_BLOCKED(LEDPriority.WARNING, LEDEffect.STROBE_BLUE),

  /** Dashboard test pattern (LEDs tab dropdown). */
  DASHBOARD_TEST(LEDPriority.TEST, null),

  FAULT(LEDPriority.FAULT, LEDEffect.STROBE_RED),

  /** Explicit dashboard blackout. */
  OFF(LEDPriority.TEST, LEDEffect.OFF);

  final LEDPriority priority;
  /** null: the subsystem supplies the pattern (custom pattern, dashboard test). */
  final LEDEffect pattern;

  LEDState(LEDPriority priority, LEDEffect pattern) {
    this.priority = priority;
    this.pattern = pattern;
  }

  public LEDPriority priority() {
    return priority;
  }

  public LEDEffect pattern() {
    return pattern;
  }
}
