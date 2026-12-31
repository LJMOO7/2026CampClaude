package frc.robot.pather;
import edu.wpi.first.wpilibj2.command.Command;
/** THROWAWAY, not for commit. */
record OldTrip(Command c) implements frc.robot.subsystems.drive.DriveAction {
  public String name() { return c.getName(); }
  public void start() { c.initialize(); }
  public void update() { c.execute(); }
  public boolean done() { return c.isFinished(); }
  public void end(boolean i) { c.end(i); }
}
