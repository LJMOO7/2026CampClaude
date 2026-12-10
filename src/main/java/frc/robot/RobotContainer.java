// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.OpenTrapDoor;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;

import java.io.File;
import java.util.function.Supplier;
import swervelib.SwerveInputStream;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a "declarative" paradigm, very
 * little robot logic should actually be handled in the {@link Robot} periodic
 * methods (other than the scheduler calls).
 * Instead, the structure of the robot (including subsystems, commands, and
 * trigger mappings) should be declared here.
 */
public class RobotContainer {

  // Replace with CommandPS4Controller or CommandJoystick if needed
  final CommandXboxController driverXbox = new CommandXboxController(0);
  final CommandXboxController opXbox = new CommandXboxController(1);
  // The robot's subsystems and commands are defined here...
  private final SwerveSubsystem drivebase = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(),
      "swerve/neo"));

  private final frc.robot.subsystems.OpenTrapDoor OpenTrapDoor = new OpenTrapDoor();

  /**
   * Converts driver input into a field-relative ChassisSpeeds that is controlled
   * by angular velocity.
   */
  // Whether the operator controller does anything (driving and trapdoor).
  // Toggled by the driver's D-pad up.
  private boolean operatorEnabled = true;

  /**
   * Chooses which controller's sticks drive the robot. The driver always has
   * priority: the operator only drives while the operator is enabled and
   * the driver's sticks are centered.
   */
  private CommandXboxController activeDriveController() {
    return (operatorEnabled && !driverIsDriving()) ? opXbox : driverXbox;
  }

  private boolean isRedAlliance() {
    return DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
  }

  // Extra distance aiming keeps going past the line once it has started, so small
  // movements right at the line can't flip it on and off.
  private static final double AIM_ZONE_EXIT_MARGIN = 0.03; // meters

  /**
   * How far the robot sticks into your alliance zone past the zone line (meters), counting
   * the robot as if it faced {@code heading}. Positive = part of it is in the zone;
   * negative = the whole robot is that far out.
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
  private Rotation2d facingHub() {
    return hubPosition().minus(drivebase.getPose().getTranslation()).getAngle();
  }

  // True once aiming has started; see aimingAtHub.
  private boolean aimingLatched = false;

  /**
   * Aim at the hub while the driver holds right trigger and
   * part of the robot is in your alliance zone.
   *
   * <p>"In the zone" is judged as if the robot already faced the hub, since that is where
   * aiming turns it. Turning changes how far the robot's corners reach, so judging it at
   * the current heading made aiming flip on and off right at the line (the robot shook):
   * a corner swings in, aiming turns the robot to the hub, the corner swings out, and so on.
   * Judged facing the hub, only driving moves the robot in or out, not turning.
   * Once started, aiming keeps going until the robot is a few cm past the line, so small
   * movements right at the line can't flip it either.
   */
  private boolean aimingAtHub() {
    boolean held = driverXbox.getRightTriggerAxis() > 0.5;
    if (!held) {
      aimingLatched = false;
      aimBlocked = false; // releasing the trigger lets auto aim try again
    } else if (aimBlocked) {
      // Safety: something blocked the robot while aiming, so aiming is off until the
      // trigger is released and pressed again.
      aimingLatched = false;
    } else {
      aimingLatched = depthIntoZone(facingHub()) > (aimingLatched ? -AIM_ZONE_EXIT_MARGIN : 0);
    }
    return aimingLatched;
  }

  /** True while the driver's sticks are outside the deadband (drive or turn). */
  private boolean driverIsDriving() {
    return Math.abs(driverXbox.getLeftX()) >= OperatorConstants.DEADBAND
        || Math.abs(driverXbox.getLeftY()) >= OperatorConstants.DEADBAND
        || Math.abs(driverXbox.getRightX()) >= OperatorConstants.DEADBAND;
  }

  /**
   * Dashboard: Operator/Overridden is true while the operator is enabled but the
   * driver is using their sticks, so the operator's sticks are being ignored.
   */
  private void updateOperatorStatus() {
    // While disabled the sticks do nothing, so nothing is overridden.
    SmartDashboard.putBoolean("Operator/Overridden",
        DriverStation.isEnabled() && operatorEnabled && driverIsDriving());
  }

  SwerveInputStream driveAngularVelocity = SwerveInputStream.of(drivebase.getSwerveDrive(),
      () -> activeDriveController().getLeftY() * -1,
      () -> activeDriveController().getLeftX() * -1)
      .withControllerRotationAxis(() -> activeDriveController().getRightX() * -1)
      .deadband(OperatorConstants.DEADBAND)
      .scaleTranslation(1.0)
      .allianceRelativeControl(true);

  // Fastest the robot can turn (rad/s), read before slow mode can lower it, so aiming
  // stays quick in slow mode too.
  private final double maxAimTurnRate = drivebase.getSwerveDrive().getMaximumChassisAngularVelocity();
  // Aim settings, copied from Constants.Aim so tests can try other values.
  double aimLookaheadSeconds = Constants.Aim.LOOKAHEAD_SECONDS;
  double aimKp = Constants.Aim.KP;
  double aimSpeedChangeSeconds = Constants.Aim.SPEED_CHANGE_SECONDS;
  double aimKd = Constants.Aim.KD;

  // Quick turn (D-pad down): turning toward quickTurnTarget, in radians counted
  // continuously (not wrapped to +-180) so a turn always goes the way it was asked to.
  private boolean quickTurnActive = false;
  // True once the quick turn reached its target (within QUICK_TURN_SETTLE_DEGREES) and is
  // holding still; it corrects again only if pushed more than QUICK_TURN_HOLD_DEGREES off.
  private boolean quickTurnSettled = false;
  // Quick turn gains, copied from Constants so tests can try other values.
  double quickTurnKp = Constants.QUICK_TURN_KP;
  double quickTurnKd = Constants.QUICK_TURN_KD;
  double quickTurnDecel = Constants.QUICK_TURN_DECEL;
  double quickTurnMinDegreesPerSecond = Constants.QUICK_TURN_MIN_DEGREES_PER_SECOND;
  double quickTurnSettleDegrees = Constants.QUICK_TURN_SETTLE_DEGREES;
  double quickTurnCoastSeconds = Constants.QUICK_TURN_COAST_SECONDS;
  private double quickTurnTarget = 0;
  private double quickTurnHeading = 0; // continuous heading, radians
  private Rotation2d quickTurnLastHeading = Rotation2d.kZero;

  // Blocked-turn check (see turnBlocked). NaN = not currently looking blocked.
  private double turnBlockedSince = Double.NaN;
  private Rotation2d blockCheckHeading = null;
  private double blockCheckTime = 0;
  // Auto aim stopped because the robot was blocked; cleared when right trigger is released.
  private boolean aimBlocked = false;
  // Blocked-turn settings, copied from Constants.Blocked so tests can try other values.
  double blockedMinDegPerSecond = Constants.Blocked.MIN_TURN_DEG_PER_S;
  double blockedFraction = Constants.Blocked.FRACTION;
  double blockedSeconds = Constants.Blocked.SECONDS;
  double blockedResponseSeconds = Constants.Blocked.RESPONSE_SECONDS;
  // Expected turn rate (rad/s): the command smoothed over blockedResponseSeconds.
  private double expectedTurnRate = 0;

  /**
   * Drive speeds from the sticks, except that while aiming at the hub (right trigger in
   * your alliance zone) the turning is automatic. The sticks still drive.
   */
  Supplier<ChassisSpeeds> driveWithHubAim = () -> {
    ChassisSpeeds speeds = driveAngularVelocity.get();
    if (aimingAtHub()) {
      quickTurnActive = false; // auto aim takes over
      quickTurnPendingPress = Double.NaN;
      double turn = hubAimTurnRate(speeds);
      if (turnBlocked(turn, speeds)) {
        aimBlocked = true;
        return speeds;
      }
      return new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, turn);
    }
    if (Math.abs(activeDriveController().getRightX()) >= OperatorConstants.DEADBAND) {
      // Driver is turning by hand: cancel any quick turn, including one waiting to start.
      quickTurnActive = false;
      quickTurnPendingPress = Double.NaN;
    }
    if (quickTurnActive) {
      double turn = quickTurnRate();
      if (turnBlocked(turn, speeds)) {
        quickTurnActive = false;
        return speeds;
      }
      return new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, turn);
    }
    turnBlockedSince = Double.NaN;
    expectedTurnRate = 0; // not turning itself: start from rest next time
    return speeds;
  };

  /**
   * Something in the way? Called each loop while the robot turns itself (auto aim or the
   * D-pad down quick turn) with the turn rate it's asking for and the driving speeds. True once it has been
   * asking to turn at least Constants.Blocked.MIN_TURN_DEG_PER_S but actually turning
   * (per the gyro) less than Constants.Blocked.FRACTION of that for
   * Constants.Blocked.SECONDS. Then the caller stops turning, so the motors don't keep
   * straining against whatever is there.
   *
   * <p>Uses the gyro, not the wheels: a blocked robot's wheels can keep spinning (slipping)
   * while the robot itself doesn't turn.
   */
  private boolean turnBlocked(double commandedRate, ChassisSpeeds driving) {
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
    // What it should be turning by now: the command smoothed over blockedResponseSeconds,
    // since the wheels take a moment to steer and speed up before the robot turns.
    if (Double.isNaN(turnBlockedSince) && Math.abs(expectedTurnRate) < 1e-9) {
      expectedTurnRate = 0;
    }
    double alpha = dt > 0 && dt < 0.1 ? Math.min(1, dt / blockedResponseSeconds) : 0;
    expectedTurnRate += alpha * (possibleTurnRate(commandedRate, driving) - expectedTurnRate);

    boolean pushing = Math.abs(expectedTurnRate) >= Math.toRadians(blockedMinDegPerSecond);
    // Turning the expected way at less than FRACTION of the expected rate (or the wrong way).
    boolean stuck = actualRate * Math.signum(expectedTurnRate) < blockedFraction * Math.abs(expectedTurnRate);
    if (!(pushing && stuck)) {
      turnBlockedSince = Double.NaN;
      return false;
    }
    if (Double.isNaN(turnBlockedSince)) {
      turnBlockedSince = now;
    }
    if (now - turnBlockedSince >= blockedSeconds) {
      turnBlockedSince = Double.NaN;
      blockedCount++;
      SmartDashboard.putNumber("Drive/Turn Blocked Count", blockedCount);
      SmartDashboard.putBoolean("Drive/Turn Blocked", true);
      lastBlockedTime = now;
      return true;
    }
    return false;
  }

  /**
   * How fast the robot can actually turn when asked to turn at {@code turnRate} while
   * driving at {@code driving} (field-relative). Driving and turning share the wheels: if
   * together they ask a wheel to go faster than it can, the drive scales every wheel down
   * (as YAGSL does), so the turn is slower too. Driving fast, like the keyboard's full-speed
   * WASD, leaves less for turning; the blocked check expects that slower turn instead of
   * mistaking it for something in the way.
   */
  private double possibleTurnRate(double turnRate, ChassisSpeeds driving) {
    var swerve = drivebase.getSwerveDrive();
    ChassisSpeeds robotRelative = ChassisSpeeds.fromFieldRelativeSpeeds(
        driving.vxMetersPerSecond, driving.vyMetersPerSecond, turnRate, drivebase.getPose().getRotation());
    var states = swerve.kinematics.toSwerveModuleStates(robotRelative);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, swerve.getMaximumModuleDriveVelocity());
    return swerve.kinematics.toChassisSpeeds(states).omegaRadiansPerSecond;
  }

  // Dashboard: Drive/Turn Blocked stays true for 2 s after a blocked turn is stopped.
  private int blockedCount = 0;
  private final Alert turnBlockedAlert =
      new Alert("Turn stopped: something was blocking the robot from turning.", AlertType.kWarning);
  private double lastBlockedTime = Double.NEGATIVE_INFINITY;

  // When D-pad down was pressed with no turn decided yet (NaN = none). One press turns
  // counterclockwise once the double-press window passes; a second press within it turns
  // clockwise instead.
  private double quickTurnPendingPress = Double.NaN;

  /**
   * D-pad down pressed: see quickTurnPendingPress. While already turning or holding a
   * heading, the next turn goes on from that heading (one stop further).
   */
  private void quickTurnPressed() {
    double now = Timer.getFPGATimestamp();
    if (!Double.isNaN(quickTurnPendingPress)
        && now - quickTurnPendingPress <= Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS) {
      quickTurnPendingPress = Double.NaN;
      startQuickTurn(-1); // double press: clockwise
    } else {
      quickTurnPendingPress = now;
    }
  }

  /** Every loop: a single press turns counterclockwise once the double-press window has passed. */
  private void updateQuickTurnPress() {
    if (!Double.isNaN(quickTurnPendingPress)
        && Timer.getFPGATimestamp() - quickTurnPendingPress > Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS) {
      quickTurnPendingPress = Double.NaN;
      startQuickTurn(1); // single press: counterclockwise
    }
  }

  /**
   * Starts a quick turn to the next field heading of 0, 90, 180 or 270 degrees in
   * {@code direction} (-1 clockwise, +1 counterclockwise): the one nearest to 90 degrees
   * that way from where the robot faces now, so the turn is 45 to 135 degrees.
   */
  private void startQuickTurn(int direction) {
    if (quickTurnActive) {
      // Already turning to or holding a stop: go one stop further from it.
      quickTurnTarget += direction * Math.PI / 2;
      quickTurnSettled = false;
      return;
    }
    quickTurnLastHeading = drivebase.getPose().getRotation();
    quickTurnHeading = quickTurnLastHeading.getRadians();
    // Round to the nearest multiple of 90 degrees.
    quickTurnTarget = Math.round((quickTurnHeading + direction * Math.PI / 2) / (Math.PI / 2)) * (Math.PI / 2);
    quickTurnActive = true;
    quickTurnSettled = false;
  }

  /**
   * The robot's heading was just redefined (gyro reset, position reset, vision reading).
   * Forget the heading the quick turn was holding: it was measured the old way, so keeping
   * it would turn the robot back to where it faced before. Also starts the blocked-turn
   * check over, since the jump isn't real turning.
   */
  private void headingWasReset() {
    quickTurnActive = false;
    quickTurnPendingPress = Double.NaN;
    blockCheckHeading = null;
    turnBlockedSince = Double.NaN;
  }

  /** Runs {@code reset} (something that redefines the heading), then headingWasReset. */
  private Command resettingHeading(Runnable reset) {
    return Commands.runOnce(() -> {
      reset.run();
      headingWasReset();
    });
  }

  /**
   * Turn rate (rad/s) for the quick turn (Constants.QUICK_TURN_KP/KD, tuned in sim so it
   * stops without swinging past). Once there it holds the heading.
   */
  private double quickTurnRate() {
    Rotation2d heading = drivebase.getPose().getRotation();
    quickTurnHeading += heading.minus(quickTurnLastHeading).getRadians();
    quickTurnLastHeading = heading;
    double error = quickTurnTarget - quickTurnHeading;
    double measuredRate = drivebase.getSwerveDrive().getRobotVelocity().omegaRadiansPerSecond;
    // Close enough: hold still. Turning, it keeps going until within the small settle
    // band, so it ends on the target rather than at the edge of the hold band. Holding, it
    // corrects only if pushed past the hold band, so it doesn't jitter. (It keeps holding
    // until the right stick moves, auto aim starts, or D-pad down is pressed again.)
    // Settled is judged on where it will stop: after the turn command goes to 0, the
    // robot keeps turning for about QUICK_TURN_COAST_SECONDS at its current rate.
    double errorDeg = Math.abs(Math.toDegrees(error));
    double stopErrorDeg = Math.abs(Math.toDegrees(error - measuredRate * quickTurnCoastSeconds));
    if (quickTurnSettled && errorDeg > Constants.QUICK_TURN_HOLD_DEGREES) {
      quickTurnSettled = false;
    } else if (!quickTurnSettled && stopErrorDeg < quickTurnSettleDegrees) {
      quickTurnSettled = true;
    }
    if (quickTurnSettled) {
      return 0;
    }
    // Slow down on the way in so it can stop on the target: no faster than it could
    // brake from (sqrt(2 * decel * distance)), and proportional (KP) right near it.
    double rate = Math.copySign(Math.min(Math.sqrt(2 * quickTurnDecel * Math.abs(error)),
        quickTurnKp * Math.abs(error)), error) - quickTurnKd * measuredRate;
    // Swerve modules ignore tiny speeds (YAGSL anti-jitter), so a small correction near
    // the target would do nothing and leave it a fraction of a degree off. Push at least
    // QUICK_TURN_MIN_RATE toward the target.
    double min = Math.toRadians(quickTurnMinDegreesPerSecond);
    if (Math.abs(rate) < min) {
      rate = Math.copySign(min, error);
    }
    return MathUtil.clamp(rate, -maxAimTurnRate, maxAimTurnRate);
  }

  /**
   * Turn rate (rad/s) that points the robot's front at the hub, aiming from where the
   * robot will be in Aim.LOOKAHEAD_SECONDS.
   *
   * <p>Predicting where it will be: the robot keeps its measured speed, but never more than
   * the driver is asking for ({@code requested}). So when the driver lets go of the stick,
   * the prediction knows right away that the robot is stopping (it only coasts for about
   * Aim.SPEED_CHANGE_SECONDS), instead of waiting for the measured speed to drop, which made
   * the aim lag behind and swing past when stopping.
   *
   * <p>It also adds how fast the hub's direction will be changing as the robot drives past
   * it, so it doesn't lag behind while moving.
   */
  /** Your alliance's hub on the field. */
  private Translation2d hubPosition() {
    return isRedAlliance() ? Constants.Field.RED_HUB : Constants.Field.BLUE_HUB;
  }

  // Last turn rate auto aim asked for (rad/s), shown on the dashboard.
  private double lastAimTurnRate = 0;

  private static double round(double value, int decimals) {
    double scale = Math.pow(10, decimals);
    return Math.round(value * scale) / scale;
  }

  /** Auto aim status for the dashboard (Elastic "Auto Aim" list), every loop. */
  private void updateAimStatus() {
    if (Timer.getFPGATimestamp() - lastBlockedTime > 2) {
      SmartDashboard.putBoolean("Drive/Turn Blocked", false);
    }
    turnBlockedAlert.set(Timer.getFPGATimestamp() - lastBlockedTime <= 2);
    // While disabled the trigger does nothing, so it isn't shown as held or aiming,
    // and aiming starts fresh once enabled.
    boolean enabled = DriverStation.isEnabled();
    boolean held = enabled && driverXbox.getRightTriggerAxis() > 0.5;
    boolean aiming;
    if (enabled) {
      aiming = aimingAtHub();
    } else {
      aimingLatched = false;
      aiming = false;
    }
    Pose2d pose = drivebase.getPose();
    double errorDeg = facingHub().minus(pose.getRotation()).getDegrees();
    SmartDashboard.putBoolean("Aim/Aiming", aiming);
    SmartDashboard.putBoolean("Aim/Trigger Held", held);
    SmartDashboard.putBoolean("Aim/In Zone", depthIntoZone(facingHub()) > 0);
    SmartDashboard.putBoolean("Aim/On Target", Math.abs(errorDeg) < AIM_ON_TARGET_DEGREES);
    SmartDashboard.putNumber("Aim/Error (deg)", round(errorDeg, 1));
    SmartDashboard.putNumber("Drive/Turn Rate (deg per s)", aiming ? round(Math.toDegrees(lastAimTurnRate), 1) : 0);
    SmartDashboard.putNumber("Aim/Hub Distance (m)", round(hubPosition().getDistance(pose.getTranslation()), 2));
    SmartDashboard.putNumber("Aim/Into Zone (m)", round(depthIntoZone(facingHub()), 2));
    if (!aiming) {
      SmartDashboard.putNumber("Aim/Lead Error (deg)", 0);
    }
  }

  // Within this many degrees of facing the hub counts as on target (dashboard only).
  private static final double AIM_ON_TARGET_DEGREES = 5.0;

  private double hubAimTurnRate(ChassisSpeeds requested) {
    Translation2d hub = hubPosition();
    Pose2d pose = drivebase.getPose();
    ChassisSpeeds measured = drivebase.getFieldVelocity();
    Translation2d measuredVelocity = new Translation2d(measured.vxMetersPerSecond, measured.vyMetersPerSecond);
    Translation2d requestedVelocity = new Translation2d(requested.vxMetersPerSecond, requested.vyMetersPerSecond);
    // Where the robot is heading: the driver's request, but no faster than it's actually going.
    Translation2d expectedVelocity = requestedVelocity.getNorm() > measuredVelocity.getNorm()
        ? requestedVelocity.times(measuredVelocity.getNorm() / requestedVelocity.getNorm())
        : requestedVelocity;
    double coast = Math.min(aimSpeedChangeSeconds, aimLookaheadSeconds);
    Translation2d predicted = pose.getTranslation()
        .plus(measuredVelocity.times(coast))
        .plus(expectedVelocity.times(aimLookaheadSeconds - coast));
    Translation2d toHub = hub.minus(predicted);
    double distanceSquared = Math.max(toHub.getNorm() * toHub.getNorm(), 0.25); // avoid blowing up right at the hub
    // How fast the direction to the hub will be turning as the robot moves (rad/s).
    double hubDirectionRate = (toHub.getY() * expectedVelocity.getX() - toHub.getX() * expectedVelocity.getY())
        / distanceSquared;
    double error = toHub.getAngle().minus(pose.getRotation()).getRadians(); // -pi..pi
    // Damping: how fast the aim error is shrinking or growing. Slows the turn as it
    // closes in, so it doesn't swing past.
    double errorRate = hubDirectionRate - measured.omegaRadiansPerSecond;
    double turnRate = hubDirectionRate + aimKp * error + aimKd * errorRate;
    SmartDashboard.putNumber("Aim/Lead Error (deg)", round(Math.toDegrees(error), 1));
    lastAimTurnRate = MathUtil.clamp(turnRate, -maxAimTurnRate, maxAimTurnRate);
    return lastAimTurnRate;
  }

  SwerveInputStream driveAngularVelocitySlow = driveAngularVelocity.copy().scaleTranslation(0.2);

  /**
   * Clone's the angular velocity input stream and converts it to a fieldRelative
   * input stream.
   */
  SwerveInputStream driveDirectAngle = driveAngularVelocity.copy().withControllerHeadingAxis(driverXbox::getRightX,
      driverXbox::getRightY)
      .headingWhile(true);

  /**
   * Clone's the angular velocity input stream and converts it to a robotRelative
   * input stream.
   */
  SwerveInputStream driveRobotOriented = driveAngularVelocity.copy().robotRelative(true)
      .allianceRelativeControl(false);

  SwerveInputStream driveAngularVelocityKeyboard = SwerveInputStream.of(drivebase.getSwerveDrive(),
      () -> -driverXbox.getLeftY(),
      () -> -driverXbox.getLeftX())
      .withControllerRotationAxis(() -> driverXbox.getRawAxis(
          2))
      .deadband(OperatorConstants.DEADBAND)
      .scaleTranslation(1.0)
      .allianceRelativeControl(true);
  // Derive the heading axis with math!
  SwerveInputStream driveDirectAngleKeyboard = driveAngularVelocityKeyboard.copy()
      .withControllerHeadingAxis(() -> Math.sin(
          driverXbox.getRawAxis(
              2) *
              Math.PI)
          *
          (Math.PI *
              2),
          () -> Math.cos(
              driverXbox.getRawAxis(
                  2) *
                  Math.PI)
              *
              (Math.PI *
                  2))
      .headingWhile(true)
      .translationHeadingOffset(true)
      .translationHeadingOffset(Rotation2d.fromDegrees(
          0));
  private int driveState = 0;
  /**
   * A left trigger press. Stops agitating if it's running; otherwise opens the trapdoor,
   * or, for the driver, starts agitating if this is the second press of a double-tap.
   */
  private void trapdoorPressed(Command agitate, boolean allowDoubleTap) {
    double now = Timer.getFPGATimestamp();
    if (agitate.isScheduled()) {
      agitate.cancel(); // ends open, since the trigger is held
      lastTrapdoorPress = Double.NEGATIVE_INFINITY; // this press can't start a double-tap
    } else if (allowDoubleTap && now - lastTrapdoorPress <= Constants.TrapDoor.kDoubleTapSeconds) {
      CommandScheduler.getInstance().schedule(agitate);
      lastTrapdoorPress = Double.NEGATIVE_INFINITY;
    } else {
      OpenTrapDoor.reachSetpoint(Constants.TrapDoor.kOpenPosition);
      // Only a driver press can be the first half of a double-tap.
      lastTrapdoorPress = allowDoubleTap ? now : Double.NEGATIVE_INFINITY;
    }
  }

  /**
   * Runs {@code action} once right away, then, if the button is still held after
   * Constants.TOP_SPEED_REPEAT_DELAY, again every Constants.TOP_SPEED_REPEAT_SECONDS
   * (like holding a key). Use with whileTrue.
   */
  private static Command repeatWhileHeld(Runnable action) {
    return Commands.sequence(
        Commands.runOnce(action),
        Commands.waitSeconds(Constants.TOP_SPEED_REPEAT_DELAY),
        Commands.sequence(
            Commands.runOnce(action),
            Commands.waitSeconds(Constants.TOP_SPEED_REPEAT_SECONDS)).repeatedly());
  }

  // When left trigger was last pressed, for spotting a double-tap (agitate).
  private double lastTrapdoorPress = Double.NEGATIVE_INFINITY;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();
    SmartDashboard.putBoolean("Drive/Locked", false);
    SmartDashboard.putBoolean("Drive/Speed", true);
    SmartDashboard.putBoolean("Operator/Enabled", operatorEnabled);
    // Update Operator/Overridden every loop, even while disabled. Bound to the
    // scheduler's button loop (not a command), so Robot's cancelAll() can't stop it.
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::updateOperatorStatus);
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::updateAimStatus);
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::updateQuickTurnPress);
    DriverStation.silenceJoystickConnectionWarning(true);
    NamedCommands.registerCommand("test", Commands.print("I EXIST"));
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be
   * created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with
   * an arbitrary predicate, or via the
   * named factories in
   * {@link edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses
   * for
   * {@link CommandXboxController
   * Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller PS4}
   * controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick
   * Flight joysticks}.
   */
  @SuppressWarnings("unused")
  private void configureBindings() {
    Command driveFieldOrientedDirectAngle = drivebase.driveFieldOriented(driveDirectAngle);
    Command driveFieldOrientedAnglularVelocity = drivebase.driveFieldOriented(driveWithHubAim)
        .withName("normal Speed");
    Command driveFieldOrientedAnglularVelocitySlow = drivebase.driveFieldOriented(driveAngularVelocitySlow)
        .withName("slower speed");

    Command driveRobotOrientedAngularVelocity = drivebase.driveFieldOriented(driveRobotOriented);
    Command driveSetpointGen = drivebase.driveWithSetpointGeneratorFieldRelative(
        driveDirectAngle);
    Command driveFieldOrientedDirectAngleKeyboard = drivebase.driveFieldOriented(driveDirectAngleKeyboard);
    Command driveFieldOrientedAnglularVelocityKeyboard = drivebase.driveFieldOriented(driveAngularVelocityKeyboard);
    Command driveSetpointGenKeyboard = drivebase.driveWithSetpointGeneratorFieldRelative(
        driveDirectAngleKeyboard);

    if (RobotBase.isSimulation()) {
      drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity); // TEMP: revert to driveFieldOrientedDirectAngleKeyboard after testing
    } else {
      drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity);
    }

    if (Robot.isSimulation()) {
      Pose2d target = new Pose2d(new Translation2d(1, 4),
          Rotation2d.fromDegrees(90));
      // drivebase.getSwerveDrive().field.getObject("targetPose").setPose(target);
      driveDirectAngleKeyboard.driveToPose(() -> target,
          new ProfiledPIDController(5,
              0,
              0,
              new Constraints(5, 2)),
          new ProfiledPIDController(5,
              0,
              0,
              new Constraints(Units.degreesToRadians(360),
                  Units.degreesToRadians(180))));
      driverXbox.start().onTrue(resettingHeading(() -> drivebase.resetOdometry(new Pose2d(3, 3, new Rotation2d()))));
      driverXbox.button(1).whileTrue(drivebase.sysIdDriveMotorCommand());
      // X: pretend a camera saw the robot at (3, 3) facing 65 degrees. Sim only,
      // since on the real robot it would throw off the robot's position.
      // Hold X for FAKE_VISION_CLEAR_HOLD_SECONDS: remove all fake readings, including
      // the one this press added.
      driverXbox.x().onTrue(resettingHeading(drivebase::addFakeVisionReading));
      driverXbox.x().debounce(Constants.FAKE_VISION_CLEAR_HOLD_SECONDS)
          .onTrue(resettingHeading(drivebase::removeFakeVisionReadings));
      // Disabled: B (button 2) is the defense lock toggle.
      // driverXbox.button(2).whileTrue(Commands.runEnd(() -> driveDirectAngleKeyboard.driveToPoseEnabled(true),
      //     () -> driveDirectAngleKeyboard.driveToPoseEnabled(false)));

      // driverXbox.b().whileTrue(
      // drivebase.driveToPose(
      // new Pose2d(new Translation2d(4, 4), Rotation2d.fromDegrees(0)))
      // );

    }
    if (DriverStation.isTest()) {
      drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity); // Overrides drive command above!

      driverXbox.x().whileTrue(Commands.runOnce(drivebase::lock, drivebase).repeatedly());
      driverXbox.y().whileTrue(drivebase.driveToDistanceCommand(1.0, 0.2));
      driverXbox.start().onTrue((Commands.runOnce(drivebase::zeroGyro)));
      driverXbox.back().whileTrue(drivebase.centerModulesCommand());
      driverXbox.rightBumper().onTrue(Commands.none());
    } else {
      driverXbox.y()
          .onTrue(Commands.runOnce(() -> {
            if (driveState == 0) {
              drivebase.setSlowSpeed();
              driveState = 1;
            } else {
              drivebase.setFastSpeed();
              driveState = 0;
            }
            SmartDashboard.putBoolean("Drive/Speed", driveState == 0);
          }));

      // D-pad down: turn to the next field heading of 0, 90, 180 or 270 degrees.
      // One press: counterclockwise (starts once the double-press window,
      // QUICK_TURN_DOUBLE_PRESS_SECONDS, passes). Double press: clockwise. It then
      // holds that heading, and the next press turns on from there. The left stick still
      // drives; moving the right stick or starting auto aim stops it.
      // Down-left and down-right count too: a quick press often lands on a diagonal.
      new Trigger(() -> {
        int pov = driverXbox.getHID().getPOV();
        return pov == 135 || pov == 180 || pov == 225;
      }).onTrue(Commands.runOnce(this::quickTurnPressed));

      // D-pad left/right: top speed down/up to the next whole TOP_SPEED_STEP_FEET (1 ft/s).
      // Hold to keep stepping: after TOP_SPEED_REPEAT_DELAY, every TOP_SPEED_REPEAT_SECONDS.
      // Shown as Max Speed on the dashboard.
      driverXbox.povLeft().whileTrue(repeatWhileHeld(
          () -> drivebase.adjustTopSpeed(-Constants.TOP_SPEED_STEP_FEET)));
      driverXbox.povRight().whileTrue(repeatWhileHeld(
          () -> drivebase.adjustTopSpeed(Constants.TOP_SPEED_STEP_FEET)));

      // Left trigger (driver, or operator when enabled) runs the trapdoor:
      //  - Press and hold: open while held, close on release.
      //  - Driver only: double-tap (two presses within kDoubleTapSeconds) agitates,
      //    shaking the trapdoor a little toward closed and back to knock a stuck item out.
      //    It keeps going after the trigger is released.
      //  - Press while agitating (driver or operator): stop. The trapdoor stays open while
      //    that press is held and closes on release.
      // Turning the operator off while they hold it counts as a release.
      Trigger driverTrapdoor = driverXbox.leftTrigger();
      Trigger operatorTrapdoor = opXbox.leftTrigger().and(() -> operatorEnabled);
      Trigger trapdoorHeld = driverTrapdoor.or(operatorTrapdoor);
      Command agitate = OpenTrapDoor.agitate(trapdoorHeld);
      driverTrapdoor.onTrue(Commands.runOnce(() -> trapdoorPressed(agitate, true)));
      operatorTrapdoor.onTrue(Commands.runOnce(() -> trapdoorPressed(agitate, false)));
      trapdoorHeld.onFalse(Commands.runOnce(() -> {
        // While agitating, releasing the trigger doesn't stop it.
        if (!agitate.isScheduled()) {
          OpenTrapDoor.reachSetpoint(Constants.TrapDoor.kClosedPosition);
        }
      }));
      // Operator right trigger (when enabled) agitates while held, like left trigger
      // opens while held. On release it stops, and the trapdoor closes unless a left
      // trigger is held.
      opXbox.rightTrigger().and(() -> operatorEnabled)
          .onTrue(Commands.runOnce(() -> {
            if (!agitate.isScheduled()) {
              CommandScheduler.getInstance().schedule(agitate);
            }
            lastTrapdoorPress = Double.NEGATIVE_INFINITY; // no double-tap across this
          }))
          .onFalse(Commands.runOnce(agitate::cancel));
      // Zero facing away from the driver. On red alliance that is 180 degrees,
      // so plain zeroGyro() would flip field-relative driving.
      // Also drops any heading the D-pad quick turn was holding, so the robot stays
      // facing where it is instead of turning back.
      driverXbox.a().onTrue(resettingHeading(drivebase::zeroGyroWithAlliance));
      driverXbox.start().whileTrue(Commands.none());
      driverXbox.back().whileTrue(Commands.none());
      // Toggle the whole operator controller on/off (driving and trapdoor).
      driverXbox.povUp().onTrue(Commands.runOnce(() -> {
        operatorEnabled = !operatorEnabled;
        SmartDashboard.putBoolean("Operator/Enabled", operatorEnabled);
      }));
      // Defense lock (toggle): turn the wheels into an X and hold them so other robots
      // can't push this one. Press again to unlock: the wheels straighten and the sticks
      // drive again. While locked, this command owns the drivebase, so the sticks do nothing.
      // Xbox B = right face button (A on a Switch controller).
      driverXbox.b().toggleOnTrue(
          Commands.run(drivebase::lock, drivebase)
              .beforeStarting(() -> SmartDashboard.putBoolean("Drive/Locked", true))
              .finallyDo(() -> {
                drivebase.straightenWheels();
                SmartDashboard.putBoolean("Drive/Locked", false);
              })
              .withName("X lock"));
      driverXbox.rightBumper().onTrue(Commands.none());
    }
    // Operator bindings: joystick drive (through activeDriveController) and
    // trapdoor (left trigger, bound above together with the driver's).
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return drivebase.getAutonomousCommand("New Auto");
  }

  public void setMotorBrake(boolean brake) {
    drivebase.setMotorBrake(brake);
  }
}
