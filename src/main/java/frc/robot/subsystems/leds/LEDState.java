package frc.robot.subsystems.leds;

import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.util.Color;
import frc.robot.Constants.LEDs;

/**
 * Every LED indication the robot can ask for, with its priority and effect. Ask with
 * {@link LEDSubsystem#request}/{@link LEDSubsystem#set}; the highest priority active state
 * is shown. To add one: add a constant here with a priority and an effect from
 * {@link LEDEffects}, then request it where the condition is known.
 */
public enum LEDState {
  /** Nothing else requested. Always active. */
  IDLE(LEDPriority.DEFAULT, LEDEffects.solid(LEDs.DEFAULT_COLOR)),

  // Robot state: red while disabled, green while enabled (any mode).
  DISABLED(LEDPriority.MODE, LEDEffects.solid(Color.kRed)),
  AUTONOMOUS(LEDPriority.MODE, LEDEffects.solid(Color.kLime)),
  TELEOP(LEDPriority.MODE, LEDEffects.solid(Color.kLime)),
  TEST_MODE(LEDPriority.MODE, LEDEffects.solid(Color.kLime)),

  /** Solid color set with {@link LEDSubsystem#setCustomColor}. */
  CUSTOM_COLOR(LEDPriority.MECHANISM, null),
  TRAP_DOOR_OPEN(LEDPriority.MECHANISM, LEDEffects.breathe(Color.kOrange, LEDs.BREATHE_SECONDS / 2)),
  AGITATING(LEDPriority.MECHANISM, LEDEffects.wave(Color.kOrange, Color.kBlack)),
  SWERVE_LOCK(LEDPriority.MECHANISM, LEDEffects.segments(Color.kRed, Color.kBlack, LEDs.SEGMENT_LENGTH)),
  TUNING(LEDPriority.MECHANISM, LEDEffects.sweep(Color.kPurple, 1.5)),

  AIMING(LEDPriority.ALIGNMENT, LEDEffects.solid(Color.kYellow)),
  ON_TARGET(LEDPriority.ALIGNMENT, LEDEffects.breathe(Color.kLime, LEDs.PULSE_SECONDS)),

  LOW_BATTERY(LEDPriority.WARNING, LEDEffects.blink(Color.kOrange, 0.5)),
  TURN_BLOCKED(LEDPriority.WARNING, LEDEffects.blink(Color.kYellow, LEDs.BLINK_SECONDS)),

  /** Dashboard test effect (LEDs tab dropdown). */
  DASHBOARD_TEST(LEDPriority.TEST, null),

  FAULT(LEDPriority.FAULT, LEDEffects.blink(Color.kRed, LEDs.BLINK_SECONDS));

  final LEDPriority priority;
  /** null: the subsystem supplies the pattern (custom color, dashboard test). */
  final LEDPattern pattern;

  LEDState(LEDPriority priority, LEDPattern pattern) {
    this.priority = priority;
    this.pattern = pattern;
  }

  public LEDPriority priority() {
    return priority;
  }
}
