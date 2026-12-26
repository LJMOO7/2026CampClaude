package frc.robot.subsystems.drive;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import frc.robot.Constants;

/**
 * Drives the last stretch straight onto a pose, correcting from where the robot really is. Based on DriveToPose
 * in FRC team 1987's 2025 code (github.com/FRCTeam1987/Robot2025_2): a firm position gain, a profiled turn and a
 * tight arrival check. Theirs has no speed limit and doesn't allow for coasting; here the speed is one the robot
 * can still brake from.
 */
public final class FinalApproach {
  private final ProfiledPIDController turn = new ProfiledPIDController(Constants.FinalApproach.TURN_KP, 0, 0,
      new TrapezoidProfile.Constraints(Constants.FinalApproach.MAX_TURN_RATE, Constants.FinalApproach.MAX_TURN_ACCEL));

  FinalApproach() {
    turn.enableContinuousInput(-Math.PI, Math.PI);
  }

  /** Start from the robot's present heading and turn rate, so the first request doesn't jump. */
  void reset(Pose2d pose, ChassisSpeeds measured) {
    turn.reset(pose.getRotation().getRadians(), measured.omegaRadiansPerSecond);
  }

  /** Field relative speeds towards the target, from the measured field relative speeds. */
  ChassisSpeeds calculate(Pose2d pose, Pose2d target, ChassisSpeeds measured) {
    // The robot keeps rolling for a moment after it is asked to slow down: aim from where that will leave it.
    Translation2d coast = new Translation2d(measured.vxMetersPerSecond, measured.vyMetersPerSecond)
        .times(Constants.FinalApproach.COAST_SECONDS);
    Translation2d error = target.getTranslation().minus(pose.getTranslation().plus(coast));
    double distance = error.getNorm();
    double speed = Math.min(Constants.FinalApproach.DRIVE_KP * distance,
        Math.sqrt(2 * Constants.FinalApproach.BRAKE_ACCEL * distance));
    Translation2d v = distance < 1e-6 ? Translation2d.kZero : error.times(speed / distance);
    double feedback = turn.calculate(pose.getRotation().getRadians(), target.getRotation().getRadians());
    return new ChassisSpeeds(v.getX(), v.getY(), feedback + turn.getSetpoint().velocity);
  }

  /** On the target and still: position, heading and speed all inside the limits. */
  public static boolean onTarget(Pose2d pose, Pose2d target, ChassisSpeeds measured) {
    return pose.getTranslation().getDistance(target.getTranslation()) < Constants.FinalApproach.POSITION_TOLERANCE_METERS
        && Math.abs(pose.getRotation().minus(target.getRotation()).getDegrees())
            < Constants.FinalApproach.HEADING_TOLERANCE_DEGREES
        && Math.hypot(measured.vxMetersPerSecond, measured.vyMetersPerSecond) < Constants.FinalApproach.STILL_MPS;
  }
}
