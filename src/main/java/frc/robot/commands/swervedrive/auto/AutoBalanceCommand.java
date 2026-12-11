package frc.robot.commands.swervedrive.auto;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;


/**
 * Auto Balance command using a simple PID controller. Created by Team 3512
 * <a href="https://github.com/frc3512/Robot-2023/blob/main/src/main/java/frc3512/robot/commands/AutoBalance.java">...</a>
 */
public class AutoBalanceCommand extends Command
{

  private final SwerveSubsystem swerveSubsystem;
  private final PIDController   controller;

  public AutoBalanceCommand(SwerveSubsystem swerveSubsystem)
  {
    this.swerveSubsystem = swerveSubsystem;
    controller = new PIDController(1.0, 0.0, 0.0);
    controller.setTolerance(1);
    controller.setSetpoint(0.0);
    addRequirements(this.swerveSubsystem);
  }

  @Override
  public void initialize()
  {

  }

  @Override
  public void execute()
  {

    double translationVal = MathUtil.clamp(controller.calculate(swerveSubsystem.getPitch().getDegrees(), 0.0), -0.5,
                                           0.5);
    swerveSubsystem.drive(new Translation2d(translationVal, 0.0), 0.0, true);
  }

  @Override
  public boolean isFinished()
  {
    return controller.atSetpoint();
  }

  @Override
  public void end(boolean interrupted)
  {
    swerveSubsystem.lock();
  }
}
