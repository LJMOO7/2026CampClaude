package frc.robot;

import edu.wpi.first.wpilibj.Timer;
import java.util.function.BooleanSupplier;

/**
 * Does something once when a button is pressed, then, if it is still held after
 * Constants.TOP_SPEED_REPEAT_DELAY, again every Constants.TOP_SPEED_REPEAT_SECONDS (like holding a key).
 */
final class RepeatWhileHeld {
  private final Button button;
  private final Runnable action;
  private final Timer timer = new Timer();
  private boolean holding;
  private boolean repeated;
  private int loopsBeforeTiming;

  RepeatWhileHeld(BooleanSupplier down, Runnable action) {
    button = new Button(down);
    this.action = action;
  }

  /** Reads the button, with the other buttons. */
  void poll() {
    button.poll();
    if (button.pressed()) {
      action.run();
      timer.restart();
      holding = true;
      repeated = false;
      loopsBeforeTiming = 0;
    } else if (button.released()) {
      cancel();
    }
  }

  /** Repeats when it is time, after the drive has had its turn in the loop. */
  void update() {
    if (!holding) return;
    // The pause is timed from the loop after a repeat (the second loop after the first one).
    if (loopsBeforeTiming > 0) {
      if (--loopsBeforeTiming == 0) timer.restart();
      return;
    }
    if (timer.hasElapsed(repeated ? Constants.TOP_SPEED_REPEAT_SECONDS : Constants.TOP_SPEED_REPEAT_DELAY)) {
      action.run();
      loopsBeforeTiming = repeated ? 1 : 2;
      repeated = true;
    }
  }

  /** Stops repeating until the next press. */
  void cancel() {
    holding = false;
  }
}
