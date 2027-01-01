package frc.robot.util;

import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.DriverStation;
import java.util.function.BooleanSupplier;

/**
 * A dashboard button that starts something and shows whether it is running; pressing it again stops it.
 * Publishes what WPILib's command button does, because that is the only kind of button Elastic draws.
 * Presses arrive on the robot thread, after the loop's own work.
 */
public final class DashboardButton implements Sendable {
  private final String name;
  private final boolean worksWhileDisabled;
  private final BooleanSupplier running;
  private final Runnable start;
  private final Runnable stop;

  /** @param worksWhileDisabled whether a press while the robot is disabled still calls {@code start} */
  public DashboardButton(String name, boolean worksWhileDisabled, BooleanSupplier running, Runnable start,
      Runnable stop) {
    this.name = name;
    this.worksWhileDisabled = worksWhileDisabled;
    this.running = running;
    this.start = start;
    this.stop = stop;
  }

  public boolean isRunning() {
    return running.getAsBoolean();
  }

  /** What the dashboard asked for: true to run, false to stop. */
  public void press(boolean run) {
    if (run == isRunning()) return;
    if (!run) {
      stop.run();
    } else if (worksWhileDisabled || DriverStation.isEnabled()) {
      start.run();
    }
  }

  @Override
  public void initSendable(SendableBuilder builder) {
    builder.setSmartDashboardType("Command");
    builder.addStringProperty(".name", () -> name, null);
    builder.addBooleanProperty("running", running, this::press);
    builder.addBooleanProperty(".isParented", () -> false, null);
    builder.addStringProperty("interruptBehavior", () -> "kCancelSelf", null);
    builder.addBooleanProperty("runsWhenDisabled", () -> worksWhileDisabled, null);
  }
}
