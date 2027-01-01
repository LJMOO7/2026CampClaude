package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import java.util.function.BooleanSupplier;

/**
 * Notices when something goes from released to pressed. Call {@link #poll} once per loop, then ask. Already
 * held when the program starts doesn't count as a press, and one that isn't polled for a while remembers how
 * it was last seen.
 */
final class Button {
  private final BooleanSupplier down;
  private boolean was;
  private boolean is;

  Button(BooleanSupplier down) {
    this.down = down;
    is = down.getAsBoolean();
  }

  Button poll() {
    was = is;
    is = down.getAsBoolean();
    return this;
  }

  /** Pressed this loop with the robot enabled. A press while disabled is used up and does nothing. */
  boolean pressed() {
    return is && !was && DriverStation.isEnabled();
  }

  /** Released this loop, enabled or not. */
  boolean released() {
    return !is && was;
  }

  /** Went from released to pressed this loop, enabled or not. */
  boolean started() {
    return is && !was;
  }
}
