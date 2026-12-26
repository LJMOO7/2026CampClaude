// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

/** Heading controllers shared by teleop and test-mode gain searches. All rates are in rad/s. */
final class TurnController {
  private final SwerveSubsystem drivebase;
  final TurnSettings settings;
  final TurnGuard guard;

  TurnController(SwerveSubsystem drivebase) {
    this.drivebase = drivebase;
    settings = new TurnSettings(drivebase.getSwerveDrive().getMaximumChassisAngularVelocity());
    guard = new TurnGuard(drivebase, settings);
  }

  private boolean isRedAlliance() {
    return DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
  }

  // Once in the zone, the robot counts as in until it's this far out, so small movements (and odometry
  // wobble) right at the line can't flip In Zone or aiming on and off. Used for both the In Zone tile
  // and aiming, so they always agree.
  private static final double ZONE_EXIT_MARGIN = 0.10; // meters
  private boolean inZone = false;

  /**
   * Judge bumper reach facing the hub to prevent rotating in and out of the zone. Use ZONE_EXIT_MARGIN.
   */
  boolean updateInZone() {
    inZone = depthIntoZone(facingHub()) > (inZone ? -ZONE_EXIT_MARGIN : 0);
    return inZone;
  }

  /**
   * How far the robot sticks into your alliance zone past the zone line (meters), counting the robot as
   * if it faced {@code heading}. Positive = part of it is in the zone; negative = the whole robot is
   * that far out.
   */
  private double depthIntoZone(Rotation2d heading) {
    Pose2d pose = drivebase.getPose();
    // How far the robot's corners reach along the field's length at this heading.
    double reach = Constants.ROBOT_LENGTH_WITH_BUMPERS / 2 * Math.abs(heading.getCos())
        + Constants.ROBOT_WIDTH_WITH_BUMPERS / 2 * Math.abs(heading.getSin());
    return isRedAlliance()
        ? pose.getX() + reach - (Constants.Field.LENGTH - Constants.Field.ALLIANCE_ZONE_DEPTH)
        : Constants.Field.ALLIANCE_ZONE_DEPTH - (pose.getX() - reach);
  }

  /** Direction from the robot to your hub. */
  Rotation2d facingHub() {
    return hubPosition().minus(drivebase.getPose().getTranslation()).getAngle();
  }

  /** Your alliance's hub on the field. */
  private Translation2d hubPosition() {
    return isRedAlliance() ? Constants.Field.RED_HUB : Constants.Field.BLUE_HUB;
  }

  // True while a Tuning button's test is running. Tuning turns at full speed even in slow mode, so the
  // gains it finds fit the robot's full turn speed.
  boolean tuning = false;

  /**
   * Fastest auto aim or the quick turn may turn (rad/s): {@code normal}, but in slow mode no faster than
   * the driver can turn in slow mode (slow mode lowers the swerve drive's max turn speed along with its
   * top speed; see DriveSpeeds.applySpeeds). Not while tuning.
   */
  private double ownTurnLimit(double normal) {
    if (drivebase.isSlowMode() && !tuning) {
      return Math.min(normal, drivebase.getSwerveDrive().getMaximumChassisAngularVelocity());
    }
    return normal;
  }

  boolean tuningAimTrial;
  double lastAimTurnRate;

  // Turn rate (rad/s) from the gyro, read once per loop by updateTurnRate. Used for the KD (damping)
  // part of auto aim and the quick turn. Not the wheel encoders: the SPARK MAX's speed reading lags
  // about 0.1 s, and damping on an old reading makes the real robot swing back and forth past its
  // target. (The sim's wheel speeds have no lag, which is why the sim never showed it.) The Pigeon 2
  // measures turn rate directly. If the IMU is ever inverted in swervedrive.json, negate the real
  // reading here too.
  double gyroTurnRate = 0;

  void updateTurnRate() {
    gyroTurnRate = drivebase.getGyroYawRateRadiansPerSecond();
    if (drivebase.poseOnlyStopsWheels()) {
      // Pose-only driving on the real robot: the robot (and its gyro) stays still while the position
      // turns, so measure the position's turn, or every turn would look blocked.
      gyroTurnRate = drivebase.getPoseOnlyTurnRate();
    }
  }

  // NaN while waiting for the first double-press window. Once set, track a continuous target so a second
  // request can add another quarter turn in the same direction.
  private double quickTurnTarget = Double.NaN;
  private double quickTurnHeading;
  private Rotation2d quickTurnLastHeading;
  private boolean quickTurnSettled; // not asking to turn
  private boolean quickTurnLanded; // settled, and has come to rest on the target
  private static final double AT_REST_DEGREES_PER_SECOND = 2;
  // Least the quick turn asks for near its target (rad/s): grows while friction holds the robot back.
  private double quickTurnPush;
  private double quickTurnPendingPress = Double.NaN;

  void cancelQuickTurn() {
    quickTurnPendingPress = Double.NaN;
    quickTurnTarget = Double.NaN;
    quickTurnSettled = false;
  }

  boolean turningOrWaiting() {
    return !Double.isNaN(quickTurnPendingPress) || !quickTurnSettled;
  }

  boolean hasTarget() {
    return !Double.isNaN(quickTurnTarget);
  }

  double quickTurnError() {
    return quickTurnTarget - quickTurnHeading;
  }

  void startTrial(Rotation2d heading, int direction) {
    quickTurnLastHeading = heading;
    quickTurnHeading = heading.getRadians();
    quickTurnTarget = quickTurnHeading + direction * Math.PI / 2;
    quickTurnSettled = false;
  }

  /**
   * D-pad down pressed: see quickTurnPendingPress. While already turning or holding a heading, the next
   * turn goes on from that heading (one stop further).
   */
  void quickTurnPressed() {
    double now = Timer.getFPGATimestamp();
    if (!Double.isNaN(quickTurnPendingPress)
        && now - quickTurnPendingPress <= Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS) {
      quickTurnPendingPress = Double.NaN;
      startQuickTurn(-1); // double press: clockwise
    } else {
      quickTurnPendingPress = now;
    }
  }

  /**
   * Every loop: a single press turns counterclockwise once the double-press window has passed.
   */
  void updateQuickTurnPress() {
    if (!Double.isNaN(quickTurnPendingPress)
        && Timer.getFPGATimestamp() - quickTurnPendingPress > Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS) {
      quickTurnPendingPress = Double.NaN;
      startQuickTurn(1); // single press: counterclockwise
    }
  }

  /**
   * Starts a quick turn to the next field heading of 0, 90, 180 or 270 degrees in {@code direction} (-1
   * clockwise, +1 counterclockwise): the one nearest to 90 degrees that way from where the robot faces
   * now, so the turn is 45 to 135 degrees.
   */
  private void startQuickTurn(int direction) {
    if (hasTarget()) {
      // Already turning to or holding a stop: go one stop further from it.
      quickTurnTarget += direction * Math.PI / 2;
      quickTurnSettled = false;
      return;
    }
    quickTurnLastHeading = drivebase.getPose().getRotation();
    quickTurnHeading = quickTurnLastHeading.getRadians();
    // Round to the nearest multiple of 90 degrees.
    quickTurnTarget = Math.round((quickTurnHeading + direction * Math.PI / 2) / (Math.PI / 2)) * (Math.PI / 2);
    quickTurnSettled = false;
  }

  /**
   * Turn rate (rad/s) for the quick turn (Constants.QUICK_TURN_KP/KD, tuned in sim so it stops without
   * swinging past). Once there it holds the heading.
   */
  double quickTurnRate() {
    Rotation2d heading = drivebase.getPose().getRotation();
    quickTurnHeading += heading.minus(quickTurnLastHeading).getRadians();
    quickTurnLastHeading = heading;
    double error = quickTurnTarget - quickTurnHeading;
    double measuredRate = gyroTurnRate;
    // Close enough: hold still. Turning, it keeps going until within the small settle band. Once it has
    // landed (come to rest in that band), it corrects only if pushed past the wider hold band, so it
    // doesn't twitch. If it coasts out of the settle band before landing, it corrects that. (It keeps
    // holding until the right stick moves, auto aim starts, or D-pad down is pressed again.)
    // Both are judged on where it is and on where it will stop: after the turn command goes to 0, the
    // robot keeps turning for about QUICK_TURN_COAST_SECONDS at its current rate. Judged by only one of
    // them, it would undo its own stop while still coasting.
    double errorDeg = Math.abs(Math.toDegrees(error));
    double stopError = error - measuredRate * settings.quickTurnCoastSeconds;
    double stopErrorDeg = Math.abs(Math.toDegrees(stopError));
    if (quickTurnSettled) {
      quickTurnLanded |= Math.abs(Math.toDegrees(measuredRate)) < AT_REST_DEGREES_PER_SECOND
          && errorDeg <= settings.quickTurnSettleDegrees;
      double limit = quickTurnLanded ? Constants.QUICK_TURN_HOLD_DEGREES : settings.quickTurnSettleDegrees;
      quickTurnSettled = Math.min(errorDeg, stopErrorDeg) <= limit;
    } else {
      quickTurnLanded = false;
      quickTurnSettled = Math.max(errorDeg, stopErrorDeg) < settings.quickTurnSettleDegrees;
    }
    if (quickTurnSettled) {
      quickTurnPush = 0;
      return 0;
    }
    // Slow down on the way in so it can stop on the target: no faster than it could brake from (sqrt(2 *
    // decel * distance)), and proportional (KP) right near it.
    double rate = Math.copySign(Math.min(Math.sqrt(2 * settings.quickTurnDecel * Math.abs(error)),
        settings.quickTurnKp * Math.abs(error)), error) - settings.quickTurnKd * measuredRate;
    // Swerve modules ignore tiny speeds (YAGSL anti-jitter), so a small correction near the target would
    // do nothing and leave it a fraction of a degree off. Push at least QUICK_TURN_MIN_DEGREES_PER_SECOND
    // toward the target, and harder the longer friction keeps it from turning that fast (see
    // QUICK_TURN_STALL_GAIN). Turning faster than that takes the extra push away again.
    double min = Math.toRadians(settings.quickTurnMinDegreesPerSecond);
    double rateToTarget = measuredRate * Math.signum(error);
    quickTurnPush = MathUtil.clamp(
        quickTurnPush + Constants.QUICK_TURN_STALL_GAIN * (min - rateToTarget) * TimedRobot.kDefaultPeriod,
        min, Math.toRadians(Constants.QUICK_TURN_MAX_PUSH_DEGREES_PER_SECOND));
    // Not while it is already going to coast to the target or past it: pushing then would undo KD's
    // braking and swing it past.
    boolean coastingIn = stopErrorDeg < settings.quickTurnSettleDegrees || stopError * error < 0;
    if (Math.abs(rate) < quickTurnPush && !coastingIn) {
      rate = Math.copySign(quickTurnPush, error);
    }
    double limit = ownTurnLimit(settings.maxAimTurnRate);
    return MathUtil.clamp(rate, -limit, limit);
  }

  /**
   * Turn rate (rad/s) that points the robot's front at the hub, aiming from where the robot will be in
   * Aim.LOOKAHEAD_SECONDS.
   * <p>Predicting where it will be: the robot keeps its measured speed, but never more than the driver
   * is asking for ({@code requested}). So when the driver lets go of the stick, the prediction knows
   * right away that the robot is stopping (it only coasts for about Aim.SPEED_CHANGE_SECONDS), instead
   * of waiting for the measured speed to drop, which made the aim lag behind and swing past when
   * stopping.
   * <p>It also adds how fast the hub's direction will be changing as the robot drives past it, so it
   * doesn't lag behind while moving.
   */
  double hubAimTurnRate(ChassisSpeeds requested) {
    Translation2d hub = hubPosition();
    Pose2d pose = drivebase.getPose();
    ChassisSpeeds measured = drivebase.getFieldVelocity();
    Translation2d measuredVelocity = new Translation2d(measured.vxMetersPerSecond, measured.vyMetersPerSecond);
    Translation2d requestedVelocity = new Translation2d(requested.vxMetersPerSecond, requested.vyMetersPerSecond);
    // Where the robot is heading: the driver's request, but no faster than it's actually going. Braking
    // or reversing (the request points against the way it's moving), it is still moving the old way for
    // a moment, so use that. Otherwise the aim would flip to turning the other way while the robot
    // slides on, and the blocked-turn check would see a robot that isn't following its turn command.
    Translation2d expectedVelocity;
    if (requestedVelocity.getX() * measuredVelocity.getX() + requestedVelocity.getY() * measuredVelocity.getY() < 0) {
      expectedVelocity = measuredVelocity;
    } else if (requestedVelocity.getNorm() > measuredVelocity.getNorm()) {
      expectedVelocity = requestedVelocity.times(measuredVelocity.getNorm() / requestedVelocity.getNorm());
    } else {
      expectedVelocity = requestedVelocity;
    }
    double coast = Math.min(settings.aimSpeedChangeSeconds, settings.aimLookaheadSeconds);
    Translation2d predicted = pose.getTranslation()
        .plus(measuredVelocity.times(coast))
        .plus(expectedVelocity.times(settings.aimLookaheadSeconds - coast));
    Translation2d toHub = hub.minus(predicted);
    double distanceSquared = Math.max(toHub.getNorm() * toHub.getNorm(), 0.25); // avoid blowing up right at the hub
    // How fast the direction to the hub will be turning as the robot moves (rad/s).
    double hubDirectionRate = (toHub.getY() * expectedVelocity.getX() - toHub.getX() * expectedVelocity.getY())
        / distanceSquared;
    double error = toHub.getAngle().minus(pose.getRotation()).getRadians(); // -pi..pi
    // Damping: how fast the aim error is shrinking or growing. Slows the turn as it closes in, so it
    // doesn't swing past.
    double errorRate = hubDirectionRate - gyroTurnRate;
    double turnRate = hubDirectionRate + settings.aimKp * error + settings.aimKd * errorRate;
    // Swerve modules ignore tiny speeds (YAGSL anti-jitter), so near the target the small correction did
    // nothing and aim stopped up to about 1 degree off. Like the quick turn, push at least
    // Aim.MIN_TURN_DEG_PER_S toward the target until it will stop (after coasting
    // QUICK_TURN_COAST_SECONDS at its current rate) within Aim.SETTLE_DEGREES.
    double stopError = error - gyroTurnRate * settings.quickTurnCoastSeconds;
    double minRate = Math.toRadians(Constants.Aim.MIN_TURN_DEG_PER_S);
    if (Math.abs(stopError) > Math.toRadians(Constants.Aim.SETTLE_DEGREES) && Math.abs(turnRate) < minRate) {
      turnRate = Math.copySign(minRate, stopError);
    }
    SmartDashboard.putNumber("Aim/Lead Error (deg)", round(Math.toDegrees(error), 1));
    double limit = ownTurnLimit(settings.aimMaxTurnRate);
    lastAimTurnRate = MathUtil.clamp(turnRate, -limit, limit);
    return lastAimTurnRate;
  }

  private static double round(double value, int decimals) {
    double scale = Math.pow(10, decimals);
    return Math.round(value * scale) / scale;
  }

  boolean onTarget() {
    return Math.abs(facingHub().minus(drivebase.getHeading()).getDegrees()) < AIM_ON_TARGET_DEGREES;
  }

  void updateDashboard(boolean held, boolean aiming, boolean pathAiming) {
    guard.updateAlert();
    Pose2d pose = drivebase.getPose();
    double errorDeg = facingHub().minus(pose.getRotation()).getDegrees();
    SmartDashboard.putBoolean("Aim/Aiming", aiming || pathAiming);
    SmartDashboard.putBoolean("Aim/Trigger Held", held);
    SmartDashboard.putBoolean("Aim/In Zone", updateInZone());
    SmartDashboard.putBoolean("Aim/On Target", Math.abs(errorDeg) < AIM_ON_TARGET_DEGREES);
    SmartDashboard.putNumber("Aim/Error (deg)", round(errorDeg, 1));
    double turnRate = pathAiming ? gyroTurnRate : aiming ? lastAimTurnRate : 0;
    SmartDashboard.putNumber("Drive/Turn Rate (deg per s)", round(Math.toDegrees(turnRate), 1));
    SmartDashboard.putNumber("Aim/Hub Distance (m)", round(hubPosition().getDistance(pose.getTranslation()), 2));
    SmartDashboard.putNumber("Aim/Into Zone (m)", round(depthIntoZone(facingHub()), 2));
    if (!aiming) {
      SmartDashboard.putNumber("Aim/Lead Error (deg)", 0);
    }
  }

  // Within this many degrees of facing the hub counts as on target (dashboard only).
  private static final double AIM_ON_TARGET_DEGREES = 5.0;
}
