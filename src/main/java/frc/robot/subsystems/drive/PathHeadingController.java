package frc.robot.subsystems.drive;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Optional;
import java.util.function.Supplier;

/** Lets a path event temporarily choose the robot's heading. */
final class PathHeadingController extends PPHolonomicDriveController {
  private Supplier<Optional<Rotation2d>> headingTarget = Optional::empty;

  PathHeadingController(PIDConstants translation, PIDConstants rotation) {
    super(translation, rotation);
  }

  void setHeadingTarget(Supplier<Optional<Rotation2d>> headingTarget) {
    this.headingTarget = headingTarget;
  }

  @Override
  public ChassisSpeeds calculateRobotRelativeSpeeds(Pose2d currentPose, PathPlannerTrajectoryState target) {
    var heading = headingTarget.get();
    if (heading.isPresent()) {
      // Keep the trajectory's translation and feedforward. The sampled state may be reused.
      target = target.copyWithTime(target.timeSeconds);
      target.pose = new Pose2d(target.pose.getTranslation(), heading.get());
    }
    return super.calculateRobotRelativeSpeeds(currentPose, target);
  }
}
