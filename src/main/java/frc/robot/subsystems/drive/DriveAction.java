package frc.robot.subsystems.drive;

/**
 * Something that takes the drive from the sticks: X-lock, an auto, a field pather trip, tuning or a Test
 * mode action. DriveControl runs at most one at a time; with none, the driver drives. An action with several
 * steps keeps its own enum of steps.
 */
public interface DriveAction {
  /** Shown on the dashboard while it runs, such as in Drive/Input Source. */
  String name();

  /** Called once when it takes the drive. The first update() follows in the same loop. */
  void start();

  /** Called every loop. */
  void update();

  /** Checked right after every update(). */
  boolean done();

  /** Called once when it gives up the drive. {@code interrupted}: cancelled, replaced or disabled before it was done. */
  void end(boolean interrupted);
}
