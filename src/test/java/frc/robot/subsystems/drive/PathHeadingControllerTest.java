package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class PathHeadingControllerTest {
  @Test
  void changesOnlyTheHeadingWhileAimSuppliesATarget() {
    var controller = new PathHeadingController(new PIDConstants(5), new PIDConstants(5));
    var state = new PathPlannerTrajectoryState();
    state.pose = new Pose2d(1, 2, Rotation2d.fromRadians(0.2));
    state.fieldSpeeds = new ChassisSpeeds(1, 2, 0.3);

    var followingPath = controller.calculateRobotRelativeSpeeds(Pose2d.kZero, state);
    controller.setHeadingTarget(() -> Optional.of(Rotation2d.fromRadians(0.6)));
    var aiming = controller.calculateRobotRelativeSpeeds(Pose2d.kZero, state);
    assertEquals(followingPath.vxMetersPerSecond, aiming.vxMetersPerSecond, 1e-9);
    assertEquals(followingPath.vyMetersPerSecond, aiming.vyMetersPerSecond, 1e-9);
    assertEquals(3.3, aiming.omegaRadiansPerSecond, 1e-9);
    assertEquals(0.2, state.pose.getRotation().getRadians(), 1e-9);

    controller.setHeadingTarget(Optional::empty);
    var resumed = controller.calculateRobotRelativeSpeeds(Pose2d.kZero, state);
    assertEquals(followingPath.omegaRadiansPerSecond, resumed.omegaRadiansPerSecond, 1e-9);
  }
}
