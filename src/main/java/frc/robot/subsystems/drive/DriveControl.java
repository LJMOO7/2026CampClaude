package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.SwerveSubsystem.DriveState.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import frc.robot.pathing.AvoidObstacles;
import frc.robot.pathing.Traffic;
import frc.robot.subsystems.drive.SwerveSubsystem.DriveState;
import frc.robot.util.Dashboard;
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
  private final FinalApproach finalApproach = new FinalApproach();
  private final DriveAction xLock;
  private final Command xLockCommand;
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
    xLock = new XLock();
    xLockCommand = new ActionCommand(drive, xLock)
        .withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming);
  }

  /** Locks the wheels in an X until B is pressed again. Remembers the lock when the robot is disabled. */
  private final class XLock implements DriveAction {
    private boolean started;

    @Override
    public String name() {
      return "X lock";
    }

    @Override
    public void start() {
      started = false;
      drive.setXLocked(true);
    }

    @Override
    public void update() {
      if (started) drive.holdXLock(); // the wheels turn from the loop after the press
      started = true;
    }

    @Override
    public boolean done() {
      return false;
    }

    @Override
    public void end(boolean interrupted) {
      if (DriverStation.isDisabled()) {
        relockOnEnable = true;
      } else {
        drive.straightenWheels();
        drive.setXLocked(false);
      }
    }
  }

  // The one action that has the drive, or null: then the driver has it (driving), or nobody (disabled).
  private DriveAction action;
  private boolean onTrip;
  private boolean ending;
  private boolean driving;
  private Supplier<ChassisSpeeds> sticks;
  private DoubleSupplier headset;
  private BooleanSupplier ready;

  /** What drives while no action runs. */
  public void setDriver(Supplier<ChassisSpeeds> sticks, DoubleSupplier headset, BooleanSupplier ready) {
    this.sticks = sticks;
    this.headset = headset;
    this.ready = ready;
  }

  /**
   * Gives the drive to {@code next} at once, ending what had it. Refused while disabled, while X-locked or if
   * it already runs. Call it from buttons, mode changes and the dashboard, never from inside an action.
   */
  public boolean request(DriveAction next) {
    return take(next, false);
  }

  /** The same for a field pather trip, which pose-only driving also refuses. */
  public boolean requestTrip(DriveAction trip) {
    return !drive.isPoseOnly() && current != X_LOCK && take(trip, true);
  }

  private boolean take(DriveAction next, boolean trip) {
    if (DriverStation.isDisabled() || ending || action == xLock || action == next) return false;
    cancelAll();
    action = next;
    onTrip = trip;
    if (trip) {
      enter(PATHER_TRIP);
      stopPathAutoAim();
    }
    next.start();
    return true;
  }

  /** Ends {@code running} if it has the drive. */
  public void cancel(DriveAction running) {
    if (running != null && action == running) finish(true);
  }

  /** Ends whatever has the drive, driver control included. That starts again by itself while enabled. */
  public void cancelAll() {
    if (action != null) finish(true);
    if (driving) {
      driving = false;
      requestedTurnRate = 0;
      headingWasReset();
    }
  }

  public boolean isRunning(DriveAction candidate) {
    return candidate != null && action == candidate;
  }

  /** The running action's name, or null while the driver or nobody has the drive. */
  public String actionName() {
    return action == null ? null : action.name();
  }

  /** Once per loop, after the buttons: runs whatever has the drive. */
  public void update() {
    if (DriverStation.isDisabled()) {
      cancelAll();
      return;
    }
    if (action != null) {
      if (!lostTrip()) action.update();
      if (action == null) {
        // Its own update ended it, for example by turning on pose-only driving.
      } else if (lostTrip()) {
        finish(true);
      } else if (action.done()) {
        finish(false);
      }
    } else if (driving) {
      drive.driveFromSticks(driverRequest());
    }
    if (action == null) driving = true; // its first output is in the next loop
  }

  /** Something else changed the drive's state, so the trip may not go on. */
  private boolean lostTrip() {
    return onTrip && wanted != PATHER_TRIP;
  }

  /** The action still counts as running while it ends. */
  private void finish(boolean interrupted) {
    if (ending) return;
    ending = true;
    action.end(interrupted);
    if (onTrip) {
      if (interrupted) drive.drive(new ChassisSpeeds());
      if (wanted == PATHER_TRIP) enter(stickMode());
    }
    action = null;
    onTrip = false;
    ending = false;
  }

  private ChassisSpeeds driverRequest() {
    ChassisSpeeds request = ready.getAsBoolean()
        ? driverSpeeds(sticks.get(), headset.getAsDouble()) : new ChassisSpeeds();
    requestedTurnRate = request.omegaRadiansPerSecond;
    return request;
  }

  public void toggleXLock() {
    if (action == xLock) {
      cancel(xLock);
    } else {
      request(xLock);
    }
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
    return action == null && current != X_LOCK && !followingRoute() && (owner == null || owner == drive.getDefaultCommand());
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
        && drive.isFollowingAutoPath() && turns.updateInZone();
    turns.updateDashboard(DriverStation.isEnabled() && aimHeld, isAiming() || aimingBetweenPaths, pathAiming);
    turns.settings.updateDashboard();
  }

  public Command driverCommand(Supplier<ChassisSpeeds> sticks, DoubleSupplier headset, BooleanSupplier ready) {
    setDriver(sticks, headset, ready);
    return drive.driveFieldOriented(this::driverRequest).finallyDo(() -> {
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
    Dashboard.putNumber("Drive/Heading Hold Error (deg)", Double.isNaN(headingHold.getTarget()) ? 0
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
    if (drive.isFollowingAutoPath() || followingRoute()) {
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
      if (!drive.isFollowingAutoPath() && !followingRoute()) {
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
          if (!resumeTrip.getAsBoolean()) beginSettling();
        },
        () -> {
          // WPILib checks isFinished after execute. A newly appended point must bypass
          // this tick's slow settling request and preserve the follower's last output.
          if (resumeTrip.getAsBoolean()) {
            endSettling();
          } else {
            settle(goal.get());
          }
        },
        interrupted -> endSettling(),
        () -> !followingRoute() || resumeTrip.getAsBoolean(), drive);
  }

  /** The trip's last few centimetres: steer by position feedback, which settle does each loop, until endSettling. */
  public void beginSettling() {
    if (wanted == PATHER_TRIP) current = DRIVE_TO_POINT;
    finalApproach.reset(drive.getPose(), drive.getFieldVelocity());
  }

  public void settle(Pose2d goal) {
    if (current != DRIVE_TO_POINT || !followingRoute()) return;
    Pose2d pose = drive.getPose();
    var request = Traffic.giveWayField(finalApproach.calculate(pose, goal, drive.getFieldVelocity()), pose);
    var safe = AvoidObstacles.adjust(pose, request, drive.getFieldVelocity());
    drive.driveFieldOriented(drive.simFriction(drive.simRamp(safe)));
  }

  /** Back to following the trip's path. */
  public void endSettling() {
    if (wanted == PATHER_TRIP) current = PATHER_TRIP;
  }

  private void interruptRoute() {
    if (!followingRoute()) return;
    if (action != null) {
      cancel(action);
      return;
    }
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
    return xLockCommand;
  }

  /** At teleop enable: locks again if disabling ended the lock. */
  public void relock() {
    if (relockOnEnable) {
      relockOnEnable = false;
      request(xLock);
    }
  }

  /** Temporary: relock() for the old scheduler. */
  public void restoreXLock() {
    if (relockOnEnable) {
      relockOnEnable = false;
      CommandScheduler.getInstance().schedule(xLockCommand);
    }
  }

  void coast() {
    if (relockOnEnable) drive.setXLocked(false);
  }

  public DriveAction tuneTurning(boolean quick, BooleanSupplier driverMoving, BooleanSupplier operatorMoving) {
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
