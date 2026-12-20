package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import org.littletonrobotics.junction.AutoLog;
import swervelib.SwerveDrive;

/** Measured YAGSL drivetrain inputs. The replay instance receives them from the log. */
interface DriveIO {
  @AutoLog
  class DriveIOInputs {
    public Pose2d estimatedPose = Pose2d.kZero;
    public ChassisSpeeds robotVelocity = new ChassisSpeeds();
    public SwerveModulePosition[] modulePositions = new SwerveModulePosition[0];
    public SwerveModuleState[] moduleStates = new SwerveModuleState[0];
  }

  void updateInputs(DriveIOInputs inputs);

  static DriveIO yagSl(SwerveDrive drive) {
    return inputs -> {
      inputs.estimatedPose = drive.getPose();
      inputs.robotVelocity = drive.getRobotVelocity();
      inputs.modulePositions = drive.getModulePositions();
      inputs.moduleStates = drive.getStates();
    };
  }
}
