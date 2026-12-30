// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import swervelib.SwerveDrive;
import frc.robot.util.Dashboard;

/** Driver speed profiles, D-pad steps and the live Elastic speed entry, all in feet per second. */
final class DriveSpeeds {
  private final SwerveDrive swerveDrive;

  DriveSpeeds(SwerveDrive swerveDrive) {
    this.swerveDrive = swerveDrive;
  }

  private double maximumChassisAngularVelocity;
  private double maximumChassisLinearVelocity;

  // Top speeds in feet per second (kept in feet so D-pad steps stay whole numbers).
  // D-pad left/right on the driver controller changes the one for the current mode
  // (adjustTopSpeed). Slow mode starts at SLOW_MULTIPLIER of the fast speed each time
  // it's switched on.
  private double fastSpeedFeet = 0;
  private double slowSpeedFeet = 0;
  private boolean slowMode = false;
  private static final double SLOW_MULTIPLIER = 0.2;

  // Fills in the speeds from the swerve config the first time they're needed.
  private void readBaseSpeeds() {
    if (maximumChassisAngularVelocity == 0) {
      maximumChassisAngularVelocity = swerveDrive.getMaximumChassisAngularVelocity();
      maximumChassisLinearVelocity = swerveDrive.getMaximumChassisVelocity();
    }
    if (fastSpeedFeet == 0) {
      // Rounded: the meters/feet conversion leaves tiny errors like 14.999999999999998.
      fastSpeedFeet = Math.round(Units.metersToFeet(maximumChassisLinearVelocity) * 1000) / 1000.0;
    }
  }

  // Applies the current mode's top speed to the swerve drive. Max turn speed scales
  // with it: half the full top speed turns at half the full turn speed.
  private void applySpeeds() {
    readBaseSpeeds();
    double speed = Units.feetToMeters(slowMode ? slowSpeedFeet : fastSpeedFeet);
    double fraction = Math.min(speed / maximumChassisLinearVelocity, 1);
    swerveDrive.setMaximumAllowableSpeeds(speed, maximumChassisAngularVelocity * fraction);
  }

  /** True while slow mode is on (driver Y toggles it). */
  public boolean isSlowMode() {
    return slowMode;
  }

  public void setFastSpeed() {
    slowMode = false;
    applySpeeds();
  }

  public void setSlowSpeed() {
    readBaseSpeeds();
    slowMode = true;
    // 20% of fast, but never below Constants.MIN_SLOW_SPEED (or above the fast speed).
    double slow = Math.max(fastSpeedFeet * SLOW_MULTIPLIER, Units.metersToFeet(Constants.MIN_SLOW_SPEED));
    slowSpeedFeet = Math.round(Math.min(slow, fastSpeedFeet) * 1000) / 1000.0;
    applySpeeds();
  }

  /**
   * Raises or lowers the current mode's top speed to the next whole step (multiple of
   * {@code stepFeetPerSecond}): from 2.6, up goes to 3 and down to 2; from 3, up goes
   * to 4 and down to 2. Positive step = up, negative = down.
   * Fast mode stays between Constants.MIN_TOP_SPEED and Constants.MAX_SPEED; slow mode
   * between Constants.MIN_SLOW_SPEED and the fast speed. A step past those is ignored.
   */
  public void adjustTopSpeed(double stepFeetPerSecond) {
    readBaseSpeeds();
    double current = slowMode ? slowSpeedFeet : fastSpeedFeet;
    double step = Math.abs(stepFeetPerSecond);
    double eps = 1e-6;
    double next = stepFeetPerSecond > 0
        ? (Math.floor(current / step + eps) + 1) * step
        : (Math.ceil(current / step - eps) - 1) * step;
    double min = Units.metersToFeet(slowMode ? Constants.MIN_SLOW_SPEED : Constants.MIN_TOP_SPEED);
    double max = slowMode ? fastSpeedFeet : Units.metersToFeet(maximumChassisLinearVelocity);
    if (next >= min - eps && next <= max + eps) {
      next = Math.round(next * 1000) / 1000.0;
      if (slowMode) {
        slowSpeedFeet = next;
      } else {
        fastSpeedFeet = next;
      }
    }
    applySpeeds();
  }

  /**
   * Sets the current mode's top speed to {@code feetPerSecond}, kept within the same
   * limits as adjustTopSpeed (fast: Constants.MIN_TOP_SPEED to MAX_SPEED; slow:
   * Constants.MIN_SLOW_SPEED to the fast speed). Used when Max Speed is typed in on the
   * dashboard.
   */
  public void setTopSpeed(double feetPerSecond) {
    readBaseSpeeds();
    double min = Units.metersToFeet(slowMode ? Constants.MIN_SLOW_SPEED : Constants.MIN_TOP_SPEED);
    double max = slowMode ? fastSpeedFeet : Units.metersToFeet(maximumChassisLinearVelocity);
    double next = Math.round(MathUtil.clamp(feetPerSecond, min, max) * 100) / 100.0;
    if (slowMode) {
      slowSpeedFeet = next;
    } else {
      fastSpeedFeet = next;
    }
    applySpeeds();
  }

  private static final String MAX_SPEED_KEY = "swerve/Max Speed (ft per s)";
  // Last Max Speed the robot published; a different value on the dashboard means
  // someone typed one in.
  private double publishedMaxSpeed = Double.NaN;

  void publish(ChassisSpeeds velocity) {
    // Current top speed in feet per second: the fast or slow mode speed, which the
    // D-pad changes (fast starts at Constants.MAX_SPEED; slow at 20% of fast).
    // Rounded to 2 decimals: the meters/feet conversion leaves tiny errors like 1.0000000000000002.
    // It can also be typed in on the dashboard (Elastic: type it, then the submit
    // button): that sets the current mode's top speed, within its limits.
    double typed = SmartDashboard.getNumber(MAX_SPEED_KEY, publishedMaxSpeed);
    if (!Double.isNaN(publishedMaxSpeed) && Math.abs(typed - publishedMaxSpeed) > 1e-6) {
      setTopSpeed(typed);
    }
    publishedMaxSpeed = Math.round(Units.metersToFeet(swerveDrive.getMaximumChassisVelocity()) * 100) / 100.0;
    SmartDashboard.putNumber(MAX_SPEED_KEY, publishedMaxSpeed);
    // How fast the robot is actually moving (any direction, not turning), in feet per second.
    Dashboard.putNumber("swerve/Speed (ft per s)",
        Math.round(Units.metersToFeet(Math.hypot(velocity.vxMetersPerSecond, velocity.vyMetersPerSecond)) * 100) / 100.0);
    // How fast the robot is actually turning (either direction), in degrees per second.
    Dashboard.putNumber("swerve/Turn Speed (deg per s)",
        Math.round(Math.abs(Math.toDegrees(velocity.omegaRadiansPerSecond)) * 10) / 10.0);
  }
}
