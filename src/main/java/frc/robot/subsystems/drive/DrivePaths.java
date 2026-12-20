// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.pathing.AvoidObstacles;
import frc.robot.simulation.Traffic;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import swervelib.SwerveDrive;

/** PathPlanner drive callbacks, collision avoidance and limits. */
final class DrivePaths {
  private final SwerveSubsystem drive;
  private final SwerveDrive swerveDrive;

  DrivePaths(SwerveSubsystem drive) {
    this.drive = drive;
    this.swerveDrive = drive.getSwerveDrive();
  }

  private RobotConfig pathConfig;
  private final PathHeadingController pathController = new PathHeadingController(
      new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0));
  private volatile boolean avoidObstacles = false;

  /** For the sim report: what the path follower asked for last loop, and how far avoidance moved it. */
  private volatile double lastCommandedSpeed;
  private volatile double lastAvoidChange;

  public double getLastCommandedSpeed() {
    return lastCommandedSpeed;
  }

  public double getLastAvoidChange() {
    return lastAvoidChange;
  }

  private ChassisSpeeds avoid(ChassisSpeeds robotRelative) {
    Pose2d pose = drive.getPose();
    ChassisSpeeds field = ChassisSpeeds.fromRobotRelativeSpeeds(robotRelative, pose.getRotation());
    // A path follower that has fallen behind asks for far more than the robot can do; judge the
    // obstacles by what the robot will actually do.
    Translation2d wanted = new Translation2d(field.vxMetersPerSecond, field.vyMetersPerSecond);
    double top = swerveDrive.getMaximumChassisVelocity();
    if (wanted.getNorm() > top) {
      wanted = wanted.times(top / wanted.getNorm());
    }
    var safe = AvoidObstacles.adjust(pose,
        new ChassisSpeeds(wanted.getX(), wanted.getY(), field.omegaRadiansPerSecond),
        drive.getFieldVelocity());
    lastCommandedSpeed = Math.hypot(field.vxMetersPerSecond, field.vyMetersPerSecond);
    lastAvoidChange = Math.hypot(safe.vxMetersPerSecond - wanted.getX(), safe.vyMetersPerSecond - wanted.getY())
        + Math.abs(safe.omegaRadiansPerSecond - field.omegaRadiansPerSecond);
    return ChassisSpeeds.fromFieldRelativeSpeeds(safe, pose.getRotation());
  }

  public void setPathHeadingTarget(Supplier<Optional<Rotation2d>> headingTarget) {
    pathController.setHeadingTarget(headingTarget);
  }

  public void setupPathPlanner() {
    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings();
      pathConfig = config;

      AutoBuilder.configure(
          drive::getPose,
          pose -> {
            if (pathPlannerMayResetPose) {
              drive.resetOdometry(pose);
            }
          },
          drive::getRobotVelocity,
          (speedsRobotRelative, moduleFeedForwards) -> {
            speedsRobotRelative = Traffic.giveWay(speedsRobotRelative, drive.getPose());
            if (avoidObstacles) {
              speedsRobotRelative = avoid(speedsRobotRelative);
            }
            Logger.recordOutput("Drive/RobotRelativeRequest", speedsRobotRelative);
            // The original wheel forces may still push into the wall after a braking
            // correction. In that case follow just the adjusted velocity setpoints.
            if (!(avoidObstacles && lastAvoidChange > 1e-3) && Traffic.others.isEmpty()) {
              swerveDrive.drive(
                  speedsRobotRelative,
                  swerveDrive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                  moduleFeedForwards.linearForces());
            } else {
              swerveDrive.setChassisSpeeds(speedsRobotRelative);
            }
          },
          pathController,
          config,
          () -> DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red,
          drive
      );

    } catch (Exception e) {
      e.printStackTrace();
    }

    CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
  }

  private PathConstraints driveConstraints() {
    return new PathConstraints(
        swerveDrive.getMaximumChassisVelocity(), 5.0,
        swerveDrive.getMaximumChassisAngularVelocity(), Units.degreesToRadians(720));
  }

  public Command driveToPose(Pose2d pose) {
    return drive.control().driveToPoint(AutoBuilder.pathfindToPose(
        pose,
        driveConstraints(),
        edu.wpi.first.units.Units.MetersPerSecond.of(0) // Goal end velocity in meters/sec
    ));
  }

  /** The limits for driving to an auto's start. */
  public PathConstraints startConstraints() {
    return driveConstraints();
  }

  public RobotConfig pathConfig() {
    return pathConfig;
  }

  /** Follows {@code path} exactly as given (it is in field coordinates; not flipped). */
  public Command followPath(com.pathplanner.lib.path.PathPlannerPath path) {
    // With active avoidance while it drives (a safety net on top of the planned route).
    return AutoBuilder.followPath(path)
        .beforeStarting(() -> avoidObstacles = true)
        .finallyDo(() -> avoidObstacles = false);
  }

  private boolean pathPlannerMayResetPose = true;

  /**
   * Whether an auto's own Reset Odometry (PathPlanner sets the pose to the first point as the
   * auto begins) takes effect. Off while testing from anywhere, so nothing moves the robot.
   */
  public void setPathPlannerMayResetPose(boolean allowed) {
    pathPlannerMayResetPose = allowed;
  }
}
