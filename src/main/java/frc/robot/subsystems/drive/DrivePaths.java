// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants;
import frc.robot.pathing.AvoidObstacles;
import frc.robot.pathing.PathLimits;
import frc.robot.simulation.Traffic;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import swervelib.SwerveDrive;

/** Sends a path follower's speeds to the wheels, with collision avoidance. */
final class DrivePaths {
  private final SwerveSubsystem drive;
  private final SwerveDrive swerveDrive;
  private Supplier<Optional<Rotation2d>> headingTarget = Optional::empty;
  private boolean avoidObstacles;
  private double lastRequest; // m/s

  /** For the sim report: what the path follower asked for last loop, and how far avoidance moved it. */
  private volatile double lastCommandedSpeed;
  private volatile double lastAvoidChange;

  DrivePaths(SwerveSubsystem drive) {
    this.drive = drive;
    this.swerveDrive = drive.getSwerveDrive();
  }

  public double getLastCommandedSpeed() {
    return lastCommandedSpeed;
  }

  public double getLastAvoidChange() {
    return lastAvoidChange;
  }

  private ChassisSpeeds avoid(ChassisSpeeds robotRelative) {
    Pose2d pose = drive.getPose();
    ChassisSpeeds field = ChassisSpeeds.fromRobotRelativeSpeeds(robotRelative, pose.getRotation());
    // Judge the obstacles by what the robot will actually do.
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
    this.headingTarget = headingTarget;
  }

  /** The heading an Auto Aim event wants, if any. */
  Optional<Rotation2d> pathHeadingTarget() {
    return headingTarget.get();
  }

  /** @param avoidObstacles steer clear of obstacles, a safety net on top of a planned route */
  void start(boolean avoidObstacles) {
    this.avoidObstacles = avoidObstacles;
    lastAvoidChange = 0;
    var speed = drive.getRobotVelocity();
    if (Math.hypot(speed.vxMetersPerSecond, speed.vyMetersPerSecond) < 0.3) {
      lastRequest = 0;
    }
  }

  /** Drives at these robot relative speeds. */
  void output(ChassisSpeeds speeds) {
    speeds = speedUpGently(speeds);
    speeds = Traffic.giveWay(speeds, drive.getPose());
    if (avoidObstacles) {
      speeds = avoid(speeds);
    }
    Logger.recordOutput("Drive/RobotRelativeRequest", speeds);
    swerveDrive.setChassisSpeeds(speeds);
  }

  /**
   * BLine's acceleration limit also has to cover steering, so it is set higher than the wheels can grip when
   * launching. This limits only how fast the speed rises; turning and braking are left alone.
   */
  private ChassisSpeeds speedUpGently(ChassisSpeeds speeds) {
    double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    double allowed = lastRequest + Constants.BLine.SPEED_UP_MPS2 * 0.02;
    lastRequest = Math.min(speed, allowed);
    if (speed <= allowed) return speeds;
    double scale = allowed / speed;
    return new ChassisSpeeds(speeds.vxMetersPerSecond * scale, speeds.vyMetersPerSecond * scale,
        speeds.omegaRadiansPerSecond);
  }

  void stop() {
    lastRequest = 0;
    swerveDrive.setChassisSpeeds(new ChassisSpeeds());
  }

  /** The most the drivetrain can do, for planning trips. */
  public PathLimits startConstraints() {
    return new PathLimits(
        swerveDrive.getMaximumChassisVelocity(), 5.0,
        swerveDrive.getMaximumChassisAngularVelocity(), Units.degreesToRadians(720));
  }
}
