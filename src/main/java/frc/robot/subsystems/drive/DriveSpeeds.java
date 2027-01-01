// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static frc.robot.util.Dashboard.round;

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
    maximumChassisAngularVelocity = swerveDrive.getMaximumChassisAngularVelocity();
    maximumChassisLinearVelocity = swerveDrive.getMaximumChassisVelocity();
    // Rounded: the meters/feet conversion leaves tiny errors like 14.999999999999998.
    fastSpeedFeet = round(Units.metersToFeet(maximumChassisLinearVelocity), 3);
  }

  private final double maximumChassisAngularVelocity;
  private final double maximumChassisLinearVelocity;

  // Top speeds in feet per second (kept in feet so D-pad steps stay whole numbers).
  // D-pad left/right on the driver controller changes the one for the current mode
  // (adjustTopSpeed). Slow mode starts at SLOW_MULTIPLIER of the fast speed each time
  // it's switched on.
  private double fastSpeedFeet;
  private double slowSpeedFeet = 0;
  private boolean slowMode = false;
  private static final double SLOW_MULTIPLIER = 0.2;

  // Applies the current mode's top speed to the swerve drive. Max turn speed scales
  // with it: half the full top speed turns at half the full turn speed.
  private void applySpeeds() {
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
    slowMode = true;
    // 20% of fast, but never below Constants.MIN_SLOW_SPEED (or above the fast speed).
    double slow = Math.max(fastSpeedFeet * SLOW_MULTIPLIER, Units.metersToFeet(Constants.MIN_SLOW_SPEED));
    slowSpeedFeet = round(Math.min(slow, fastSpeedFeet), 3);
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
    double current = slowMode ? slowSpeedFeet : fastSpeedFeet;
    double step = Math.abs(stepFeetPerSecond);
    double eps = 1e-6;
    double next = stepFeetPerSecond > 0
        ? (Math.floor(current / step + eps) + 1) * step
        : (Math.ceil(current / step - eps) - 1) * step;
    if (next >= minFeet() - eps && next <= maxFeet() + eps) {
      setCurrent(round(next, 3));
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
    setCurrent(round(MathUtil.clamp(feetPerSecond, minFeet(), maxFeet()), 2));
    applySpeeds();
  }

  // The current mode's limits and top speed.
  private double minFeet() {
    return Units.metersToFeet(slowMode ? Constants.MIN_SLOW_SPEED : Constants.MIN_TOP_SPEED);
  }

  private double maxFeet() {
    return slowMode ? fastSpeedFeet : Units.metersToFeet(maximumChassisLinearVelocity);
  }

  private void setCurrent(double feet) {
    if (slowMode) {
      slowSpeedFeet = feet;
    } else {
      fastSpeedFeet = feet;
    }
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
    publishedMaxSpeed = round(Units.metersToFeet(swerveDrive.getMaximumChassisVelocity()), 2);
    SmartDashboard.putNumber(MAX_SPEED_KEY, publishedMaxSpeed);
    // How fast the robot is actually moving (any direction, not turning), in feet per second.
    Dashboard.putNumber("swerve/Speed (ft per s)",
        round(Units.metersToFeet(Math.hypot(velocity.vxMetersPerSecond, velocity.vyMetersPerSecond)), 2));
    // How fast the robot is actually turning (either direction), in degrees per second.
    Dashboard.putNumber("swerve/Turn Speed (deg per s)",
        round(Math.abs(Math.toDegrees(velocity.omegaRadiansPerSecond)), 1));
  }
}
