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
  IDLE(Priority.DEFAULT, LEDs.DEFAULT_EFFECT),

  // Robot state: red while disabled, green while enabled (any mode).
  DISABLED(Priority.MODE, LEDEffect.RED),
  AUTONOMOUS(Priority.MODE, LEDEffect.GREEN),
  TELEOP(Priority.MODE, LEDEffect.GREEN),
  TEST_MODE(Priority.MODE, LEDEffect.GREEN),

  TRAP_DOOR_OPEN(Priority.MECHANISM, LEDEffect.GOLD),
  AGITATING(Priority.MECHANISM, LEDEffect.FIRE),
  SWERVE_LOCK(Priority.MECHANISM, LEDEffect.LARSON_SCANNER_RED),
  TUNING(Priority.MECHANISM, LEDEffect.VIOLET),

  AIMING(Priority.ALIGNMENT, LEDEffect.YELLOW),
  ON_TARGET(Priority.ALIGNMENT, LEDEffect.STROBE_WHITE),

  LOW_BATTERY(Priority.WARNING, LEDEffect.STROBE_GOLD),
  TURN_BLOCKED(Priority.WARNING, LEDEffect.STROBE_BLUE),

  /** Dashboard test pattern (LEDs tab dropdown). */
  DASHBOARD_TEST(Priority.TEST, null),

  FAULT(Priority.FAULT, LEDEffect.STROBE_RED),

  /** Explicit dashboard blackout. */
  OFF(Priority.TEST, LEDEffect.OFF);

  /**
   * Which LED indication wins when several are requested at once: a higher level (later in
   * this list) always overrides a lower one. Within one level, the state listed later in
   * LEDState wins.
   */
  public enum Priority {
    /** Nothing else asked: the default color. */
    DEFAULT,
    /** Robot mode: disabled, autonomous, teleop, test. */
    MODE,
    /** A mechanism is doing something: trap door, agitating, swerve lock, tuning. */
    MECHANISM,
    /** Auto aim: aiming, on target. */
    ALIGNMENT,
    /** Something the driver should notice: blocked turn, low battery. */
    WARNING,
    /** Dashboard LED tests (LEDs tab in Elastic). */
    TEST,
    /** Faults: brownout, gyro disconnected. Always shown. */
    FAULT
  }

  final Priority priority;
  /** null: the subsystem supplies the pattern (dashboard test). */
  final LEDEffect pattern;

  LEDState(Priority priority, LEDEffect pattern) {
    this.priority = priority;
    this.pattern = pattern;
  }
}
