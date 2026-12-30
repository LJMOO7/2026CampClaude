// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.util.Dashboard;

/** Detect a sustained failure to rotate, allowing time for wheel steering and changes of speed. */
final class TurnGuard {
  private final SwerveSubsystem drivebase;
  private final TurnSettings settings;

  TurnGuard(SwerveSubsystem drivebase, TurnSettings settings) {
    this.drivebase = drivebase;
    this.settings = settings;
  }

  // Blocked-turn check (see turnBlocked). NaN = not currently looking blocked.
  private double turnBlockedSince = Double.NaN;
  private Rotation2d blockCheckHeading = null;
  private double blockCheckTime = 0;
  private double smoothedVx = 0, smoothedVy = 0;
  // Expected turn rate (rad/s): the command smoothed over settings.blockedResponseSeconds.
  private double expectedTurnRate = 0;

  void reset() {
    blockCheckHeading = null;
    turnBlockedSince = Double.NaN;
    expectedTurnRate = 0;
  }

  double expectedRate() {
    return expectedTurnRate;
  }

  boolean trippedWithin(double seconds) {
    return Timer.getFPGATimestamp() - lastBlockedTime <= seconds;
  }

  void updateAlert() {
    boolean visible = trippedWithin(TURN_BLOCKED_SHOWN_SECONDS);
    Dashboard.putBoolean("Drive/Turn Blocked", visible);
    turnBlockedAlert.set(visible);
  }

  /**
   * Something in the way? Called each loop while the robot turns itself (auto aim or the D-pad down
   * quick turn) with the turn rate it's asking for and the driving speeds. True once it has been asking
   * to turn at least Constants.Blocked.MIN_TURN_DEG_PER_S but actually turning (per the gyro) less than
   * Constants.Blocked.FRACTION of that for Constants.Blocked.SECONDS. Then the caller stops turning, so
   * the motors don't keep straining against whatever is there.
   * <p>Uses the gyro, not the wheels: a blocked robot's wheels can keep spinning (slipping) while the
   * robot itself doesn't turn.
   */
  boolean turnBlocked(double commandedRate, ChassisSpeeds driving) {
    double now = Timer.getFPGATimestamp();
    Rotation2d heading = drivebase.getPose().getRotation();
    double actualRate = 0;
    if (blockCheckHeading != null && now - blockCheckTime > 1e-6 && now - blockCheckTime < 0.1) {
      actualRate = heading.minus(blockCheckHeading).getRadians() / (now - blockCheckTime);
    } else {
      turnBlockedSince = Double.NaN; // no recent reading: start over
    }
    double dt = now - blockCheckTime;
    blockCheckHeading = heading;
    blockCheckTime = now;
    // What it should be turning by now: the command smoothed over settings.blockedResponseSeconds, since
    // the wheels take a moment to steer and speed up before the robot turns.
    if (Double.isNaN(turnBlockedSince) && Math.abs(expectedTurnRate) < 1e-9) {
      expectedTurnRate = 0;
    }
    // Speeding up, braking or reversing: the wheels' grip goes into changing the robot's speed, so it
    // barely turns until it's near the speed asked for. That isn't being blocked. Don't count it, and
    // expect turning to start from where it is now. Pinned, its speed isn't changing (even if short of
    // the speed asked for), so it still counts.
    ChassisSpeeds measured = drivebase.getFieldVelocity();
    double speedGap = Math.hypot(driving.vxMetersPerSecond - measured.vxMetersPerSecond,
        driving.vyMetersPerSecond - measured.vyMetersPerSecond);
    // Speed smoothed over ~0.1 s: how far the speed is from it says how fast it's changing.
    double smoothing = dt > 0 && dt < 0.1 ? Math.min(1, dt / 0.1) : 1;
    smoothedVx += smoothing * (measured.vxMetersPerSecond - smoothedVx);
    smoothedVy += smoothing * (measured.vyMetersPerSecond - smoothedVy);
    double acceleration = Math.hypot(measured.vxMetersPerSecond - smoothedVx,
        measured.vyMetersPerSecond - smoothedVy) / 0.1; // m/s^2, roughly
    if (speedGap > settings.blockedSpeedChangeGap && acceleration > settings.blockedSpeedChangeAccel) {
      expectedTurnRate = actualRate;
      turnBlockedSince = Double.NaN;
      return false;
    }
    double alpha = dt > 0 && dt < 0.1 ? Math.min(1, dt / settings.blockedResponseSeconds) : 0;
    expectedTurnRate += alpha * (possibleTurnRate(commandedRate, driving) - expectedTurnRate);

    boolean pushing = Math.abs(expectedTurnRate) >= Math.toRadians(settings.blockedMinDegPerSecond);
    // Turning the expected way at less than FRACTION of the expected rate (or the wrong way).
    boolean stuck = actualRate * Math.signum(expectedTurnRate) < settings.blockedFraction * Math.abs(expectedTurnRate);
    if (!(pushing && stuck)) {
      turnBlockedSince = Double.NaN;
      return false;
    }
    if (Double.isNaN(turnBlockedSince)) {
      turnBlockedSince = now;
    }
    if (now - turnBlockedSince >= settings.blockedSeconds) {
      turnBlockedSince = Double.NaN;
      blockedCount++;
      SmartDashboard.putNumber("Drive/Turn Blocked Count", blockedCount);
      Dashboard.putBoolean("Drive/Turn Blocked", true);
      lastBlockedTime = now;
      return true;
    }
    return false;
  }

  /**
   * How fast the robot can actually turn when asked to turn at {@code turnRate} while driving at {@code
   * driving} (field-relative). Driving and turning share the wheels: if together they ask a wheel to go
   * faster than it can, the drive scales every wheel down (as YAGSL does), so the turn is slower too.
   * Driving fast, like the keyboard's full-speed WASD, leaves less for turning; the blocked check
   * expects that slower turn instead of mistaking it for something in the way.
   */
  private double possibleTurnRate(double turnRate, ChassisSpeeds driving) {
    var swerve = drivebase.getSwerveDrive();
    ChassisSpeeds robotRelative = ChassisSpeeds.fromFieldRelativeSpeeds(
        driving.vxMetersPerSecond, driving.vyMetersPerSecond, turnRate, drivebase.getPose().getRotation());
    var states = swerve.kinematics.toSwerveModuleStates(robotRelative);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, swerve.getMaximumModuleDriveVelocity());
    return swerve.kinematics.toChassisSpeeds(states).omegaRadiansPerSecond;
  }

  // Dashboard: Drive/Turn Blocked and the alert both show for this long after a blocked turn is stopped
  // (they clear together), so it can be read.
  private static final double TURN_BLOCKED_SHOWN_SECONDS = 5;
  private int blockedCount = 0;
  private final Alert turnBlockedAlert = new Alert("Turn Stopped: Something blocked the turn.", AlertType.kWarning);
  private double lastBlockedTime = Double.NEGATIVE_INFINITY;
}
