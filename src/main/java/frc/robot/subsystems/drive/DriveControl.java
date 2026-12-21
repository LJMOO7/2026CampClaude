package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.SwerveSubsystem.DriveState.*;

import com.pathplanner.lib.commands.PathPlannerAuto;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import frc.robot.pathing.AvoidObstacles;
import frc.robot.simulation.Traffic;
import frc.robot.subsystems.drive.SwerveSubsystem.DriveState;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Drive ownership and transitions. All requests run on the scheduler thread.
 *
 * <ul>
 *   <li>X lock preempts everything. Unlock returns to sticks or the selected pose-only mode.
 *   <li>Pose-only redirects stick and turn commands to the estimate and prevents route starts.
 *   <li>A scheduled trip or point command takes the drive from the sticks and drops previous
 *       turn targets. Only its owner can advance it, cancel it or hand it back. A trip switches
 *       to point control for final positioning and can resume path following for another leg.
 *   <li>On sticks, in-zone aim wins over a quick turn and manual rotation. Manual rotation
 *       cancels a quick turn, including the double-tap window. Translation never cancels it.
 * </ul>
 */
public final class DriveControl {
  private static final String HEADING_HOLD_KEY = "Drive/Heading Hold";
  private final SwerveSubsystem drive;
  private final TurnController turns;
  private final HeadingHold headingHold = new HeadingHold();
  private final Command xLock;
  private boolean relockOnEnable;
  private boolean aimBlocked;
  private boolean pathAutoAimRequested;
  private boolean aimingBetweenPaths;
  private DriveState wanted = DRIVING;
  private DriveState current = DRIVING;
  private double requestedTurnRate;

  DriveControl(SwerveSubsystem drive) {
    this.drive = drive;
    turns = new TurnController(drive);
    SmartDashboard.setDefaultBoolean(HEADING_HOLD_KEY, true);
    xLock = Commands.run(drive::holdXLock, drive)
        .beforeStarting(() -> drive.setXLocked(true))
        .finallyDo(() -> {
          if (DriverStation.isDisabled()) {
            relockOnEnable = true;
          } else {
            drive.straightenWheels();
            drive.setXLocked(false);
          }
        }).withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming).withName("X lock");
  }

  DriveState wantedState() {
    return wanted;
  }

  DriveState currentState() {
    return current;
  }

  private DriveState stickMode() {
    return drive.isPoseOnly() ? POSE_ONLY : DRIVING;
  }

  private boolean followingRoute() {
    return wanted == PATHER_TRIP || wanted == DRIVE_TO_POINT;
  }

  private void enter(DriveState next) {
    wanted = next;
    if (next == current) return;
    if (current == QUICK_TURN) turns.cancelQuickTurn();
    turns.guard.reset();
    headingHold.release(Timer.getFPGATimestamp());
    current = next;
  }

  public void headingWasReset() {
    if (current == QUICK_TURN || current == HUB_AIM) enter(stickMode());
    turns.cancelQuickTurn();
    turns.guard.reset();
    headingHold.release(Timer.getFPGATimestamp());
  }

  private boolean sticksOwnDrive() {
    Command owner = drive.getCurrentCommand();
    return current != X_LOCK && !followingRoute() && (owner == null || owner == drive.getDefaultCommand());
  }

  public void quickTurnPressed() {
    if (!sticksOwnDrive() || DriverStation.isDisabled()) return;
    enter(QUICK_TURN);
    turns.quickTurnPressed();
  }

  /** Called after the bindings have polled both controllers, including while disabled. */
  public void updateDriver(boolean aimHeld, boolean turningByHand) {
    turns.updateTurnRate();
    if (!aimHeld) aimBlocked = false;
    if (DriverStation.isDisabled()) {
      headingWasReset();
    } else if (sticksOwnDrive()) {
      if (aimHeld && !aimBlocked && turns.updateInZone()) {
        enter(HUB_AIM);
      } else if (current == QUICK_TURN && !turningByHand) {
        turns.updateQuickTurnPress();
      } else {
        enter(stickMode());
        if (turningByHand) headingHold.release(Timer.getFPGATimestamp());
      }
    }
    boolean pathAiming = DriverStation.isEnabled() && pathAutoAimRequested
        && !PathPlannerAuto.currentPathName.isEmpty() && turns.updateInZone();
    turns.updateDashboard(DriverStation.isEnabled() && aimHeld, isAiming() || aimingBetweenPaths, pathAiming);
    turns.settings.updateDashboard();
  }

  public Command driverCommand(Supplier<ChassisSpeeds> sticks, DoubleSupplier headset, BooleanSupplier ready) {
    return drive.driveFieldOriented(() -> {
      ChassisSpeeds request = ready.getAsBoolean()
          ? driverSpeeds(sticks.get(), headset.getAsDouble()) : new ChassisSpeeds();
      requestedTurnRate = request.omegaRadiansPerSecond;
      return request;
    }).finallyDo(() -> {
      requestedTurnRate = 0;
      headingWasReset();
    }).withName("normal Speed");
  }

  private ChassisSpeeds driverSpeeds(ChassisSpeeds speeds, double headset) {
    double now = Timer.getFPGATimestamp();
    headingHold.track(drive.getGyroYawRadians(), headset, now);
    return switch (current) {
      case HUB_AIM -> steer(speeds, turns.hubAimTurnRate(speeds), now);
      case QUICK_TURN -> turns.hasTarget()
          ? steer(speeds, turns.quickTurnRate(), now) : withHeadingHold(speeds, now);
      case DRIVING, POSE_ONLY -> withHeadingHold(speeds, now);
      case X_LOCK, PATHER_TRIP, DRIVE_TO_POINT -> new ChassisSpeeds();
    };
  }

  private ChassisSpeeds steer(ChassisSpeeds speeds, double rate, double now) {
    headingHold.release(now);
    if (turns.guard.turnBlocked(rate, speeds)) {
      if (current == HUB_AIM) aimBlocked = true;
      enter(stickMode());
      return speeds;
    }
    return new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, rate);
  }

  private ChassisSpeeds withHeadingHold(ChassisSpeeds speeds, double now) {
    if (!SmartDashboard.getBoolean(HEADING_HOLD_KEY, true) || drive.poseOnlyStopsWheels()
        || Math.abs(speeds.omegaRadiansPerSecond) > 1e-9) {
      headingHold.release(now);
      return speeds;
    }
    boolean translating = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) > 0.1;
    double turn = headingHold.hold(translating, turns.gyroTurnRate, now);
    SmartDashboard.putNumber("Drive/Heading Hold Error (deg)", Double.isNaN(headingHold.getTarget()) ? 0
        : Math.toDegrees(MathUtil.angleModulus(headingHold.getTarget() - headingHold.getFused())));
    return turn == 0 ? speeds : new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, turn);
  }

  public boolean isAiming() {
    return current == HUB_AIM || turns.tuningAimTrial;
  }

  public boolean onTarget() {
    return turns.onTarget();
  }

  public boolean quickTurnInProgress() {
    return current == QUICK_TURN && turns.turningOrWaiting();
  }

  public boolean blockedWithin(double seconds) {
    return turns.guard.trippedWithin(seconds);
  }

  public void aimDuringPath() {
    pathAutoAimRequested = true;
    drive.setPathHeadingTarget(() -> turns.updateInZone() ? Optional.of(turns.facingHub()) : Optional.empty());
  }

  /** Run the same hub aim during an auto wait, while no path is controlling the wheels. */
  public void aimBetweenPaths() {
    if (!PathPlannerAuto.currentPathName.isEmpty() || followingRoute()) {
      aimingBetweenPaths = false;
      return;
    }
    if (!DriverStation.isEnabled() || current == X_LOCK || drive.isPoseOnly()
        || !pathAutoAimRequested || !turns.updateInZone()) {
      stopAimBetweenPaths();
      return;
    }
    aimingBetweenPaths = true;
    var request = new ChassisSpeeds();
    request.omegaRadiansPerSecond = turns.hubAimTurnRate(request);
    var pose = drive.getPose();
    drive.driveFieldOriented(AvoidObstacles.adjust(pose,
        Traffic.giveWayField(request, pose), drive.getFieldVelocity()));
  }

  private void stopAimBetweenPaths() {
    if (aimingBetweenPaths) {
      aimingBetweenPaths = false;
      if (PathPlannerAuto.currentPathName.isEmpty() && !followingRoute()) {
        drive.drive(new ChassisSpeeds());
      }
    }
  }

  public void stopPathAutoAim() {
    pathAutoAimRequested = false;
    stopAimBetweenPaths();
    drive.setPathHeadingTarget(Optional::empty);
  }

  /** Only the scheduler can transfer route ownership. Planning a preview never changes state. */
  public Command patherTrip(Command trip) {
    return motion(PATHER_TRIP, trip);
  }

  public Command driveToPoint(Command point) {
    return motion(DRIVE_TO_POINT, point);
  }

  private Command motion(DriveState mode, Command command) {
    if (!command.getRequirements().contains(drive)) {
      throw new IllegalArgumentException("A motion command must require its drivebase");
    }
    return new WrapperCommand(command) {
      private boolean accepted;

      @Override
      public void initialize() {
        accepted = current != X_LOCK && !drive.isPoseOnly() && !followingRoute();
        if (!accepted) return;
        enter(mode);
        stopPathAutoAim();
        super.initialize();
      }

      @Override
      public void execute() {
        if (accepted && wanted == mode) super.execute();
      }

      @Override
      public boolean isFinished() {
        return !accepted || wanted != mode || super.isFinished();
      }

      @Override
      public void end(boolean interrupted) {
        if (!accepted) return;
        boolean canceled = interrupted || wanted != mode;
        super.end(canceled);
        if (canceled) drive.drive(new ChassisSpeeds());
        if (wanted == mode) enter(stickMode());
      }
    };
  }

  /** Close the last few centimetres using position feedback while the trip retains the drive. */
  public Command settleAt(Supplier<Pose2d> goal) {
    return settleAt(goal, () -> false);
  }

  public Command settleAt(Supplier<Pose2d> goal, BooleanSupplier resumeTrip) {
    return new FunctionalCommand(
        () -> {
          if (wanted == PATHER_TRIP && !resumeTrip.getAsBoolean()) current = DRIVE_TO_POINT;
        },
        () -> {
          // WPILib checks isFinished after execute. A newly appended point must bypass
          // this tick's slow settling request and preserve the follower's last output.
          if (resumeTrip.getAsBoolean()) {
            if (wanted == PATHER_TRIP) current = PATHER_TRIP;
            return;
          }
          if (current != DRIVE_TO_POINT || (wanted != PATHER_TRIP && wanted != DRIVE_TO_POINT)) return;
          Pose2d pose = drive.getPose();
          Pose2d target = goal.get();
          Translation2d error = target.getTranslation().minus(pose.getTranslation());
          double speed = Math.min(0.5, 2.5 * error.getNorm());
          Translation2d v = error.getNorm() < 1e-6 ? Translation2d.kZero : error.times(speed / error.getNorm());
          double turn = 3.0 * target.getRotation().minus(pose.getRotation()).getRadians();
          var request = Traffic.giveWayField(new ChassisSpeeds(v.getX(), v.getY(), turn), pose);
          drive.driveFieldOriented(AvoidObstacles.adjust(pose, request, drive.getFieldVelocity()));
        },
        interrupted -> {
          if (wanted == PATHER_TRIP) current = PATHER_TRIP;
        },
        () -> (wanted != PATHER_TRIP && wanted != DRIVE_TO_POINT) || resumeTrip.getAsBoolean(), drive);
  }

  private void interruptRoute() {
    if (!followingRoute()) return;
    Command owner = drive.getCurrentCommand();
    if (owner != null) owner.cancel();
  }

  void poseOnlyChanged() {
    if (current == X_LOCK) return;
    if (drive.isPoseOnly()) interruptRoute();
    if (current != QUICK_TURN && current != HUB_AIM) enter(stickMode());
  }

  void setXLocked(boolean lock) {
    if (lock) {
      interruptRoute();
      enter(X_LOCK);
    } else if (current == X_LOCK) {
      enter(stickMode());
    }
  }

  public Command xLockCommand() {
    return xLock;
  }

  public void restoreXLock() {
    if (relockOnEnable) {
      relockOnEnable = false;
      CommandScheduler.getInstance().schedule(xLock);
    }
  }

  void coast() {
    if (relockOnEnable) drive.setXLocked(false);
  }

  public Command tuneTurning(boolean quick, BooleanSupplier driverMoving, BooleanSupplier operatorMoving) {
    return new TuneTurning(drive, turns, quick, driverMoving, operatorMoving);
  }

  public TurnSettings settings() {
    return turns.settings;
  }

  public double requestedTurnRate() {
    return requestedTurnRate;
  }

  public double expectedTurnRate() {
    return turns.guard.expectedRate();
  }
}
