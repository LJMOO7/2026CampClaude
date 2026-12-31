package frc.robot.subsystems.drive;

import edu.wpi.first.wpilibj2.command.Command;

/** Temporary: runs a DriveAction on the old scheduler until every caller is converted. Then this file goes. */
public final class ActionCommand extends Command {
  private final DriveAction action;

  public ActionCommand(SwerveSubsystem drive, DriveAction action) {
    this.action = action;
    addRequirements(drive);
    setName(action.name());
  }

  @Override
  public void initialize() {
    action.start();
  }

  @Override
  public void execute() {
    action.update();
  }

  @Override
  public boolean isFinished() {
    return action.done();
  }

  @Override
  public void end(boolean interrupted) {
    action.end(interrupted);
  }
}
