package frc.robot.subsystems.leds;

/**
 * Which LED indication wins when several are requested at once: a higher level (later in
 * this list) always overrides a lower one. Within one level, the state listed later in
 * {@link LEDState} wins.
 */
public enum LEDPriority {
  /** Nothing else asked: the default color. */
  DEFAULT,
  /** Robot mode: disabled, autonomous, teleop, test. */
  MODE,
  /** A mechanism is doing something: trap door, agitating, swerve lock, tuning, custom pattern. */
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
