// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.RadiansPerSecond;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.util.FlippingUtil;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.event.EventLoop;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.pathing.AutoStart;
import frc.robot.pathing.AvoidObstacles;
import frc.robot.pathing.DriverPather;
import frc.robot.pathing.RouteDrive;
import frc.robot.simulation.AutoScenarios;
import frc.robot.subsystems.drive.GainSearch;
import frc.robot.subsystems.drive.HeadingHold;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.subsystems.leds.LEDState;
import frc.robot.subsystems.leds.LEDSubsystem;
import frc.robot.subsystems.questnav.QuestMountCalibrationCommand;
import frc.robot.subsystems.questnav.QuestNavSubsystem;
import frc.robot.subsystems.trapdoor.OpenTrapDoor;
import java.io.File;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;
import swervelib.SwerveInputStream;

public class RobotContainer {

  final CommandXboxController driverXbox = new CommandXboxController(0);
  final CommandXboxController opXbox = new CommandXboxController(1);
  private final SwerveSubsystem drivebase = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(),
      "swerve/neo"));

  private final OpenTrapDoor OpenTrapDoor = new OpenTrapDoor();
  // Addressable LED strip on a roboRIO PWM port (Constants.LEDs). Package-private
  // for tests.
  final LEDSubsystem leds = new LEDSubsystem();
  // Meta Quest headset that tracks the robot's field position (QuestNav). Its
  // readings go
  // into the drivebase's pose estimate once QuestNav/Use For Pose is on.
  // The robot's pose and Pigeon feed the headset's cross-check; the first
  // AprilTag after a manual
  // reset resets the robot to the tag's pose (also dropping a held quick-turn
  // heading).
  final QuestNavSubsystem questNav = new QuestNavSubsystem(drivebase::addVisionMeasurement, drivebase::getPose,
      pose -> {
        drivebase.resetOdometry(pose);
        headingWasReset();
      });
  private final Debouncer lowBatteryForLeds = new Debouncer(3.0); // same 11.5 V / 3 s as the alert
  // The Pigeon reads disconnected for a moment at boot: only a gyro that was
  // connected and
  // then dropped out for 0.5 s counts as a fault.
  private final Debouncer gyroLostForLeds = new Debouncer(0.5);
  private boolean gyroSeenForLeds = false;

  // Whether the operator controller does anything (driving and trapdoor).
  // Toggled by the driver's D-pad up.
  private boolean operatorEnabled = true;
  private boolean simDriverReady;
  private boolean simOperatorReady;

  // A held bridge key or a deflected pad at enable must return to neutral first.
  // Check the two independently so a stuck operator input can't take away the
  // driver.
  private void updateSimDriveInputs() {
    boolean teleop = DriverStation.isTeleopEnabled();
    simDriverReady = teleop && driverXbox.getHID().isConnected() && (simDriverReady || !driverIsDriving());
    simOperatorReady = teleop && operatorEnabled && opXbox.getHID().isConnected()
        && (simOperatorReady || !operatorIsDriving());

    Command current = drivebase.getCurrentCommand();
    String source;
    if (DriverStation.isDisabled())
      source = "Disabled";
    else if (current != null && current != drivebase.getDefaultCommand())
      source = current.getName();
    else if (driverIsDriving())
      source = teleop && !simDriverReady ? "Center driver stick" : "Driver stick";
    else if (operatorEnabled && operatorIsDriving())
      source = teleop && !simOperatorReady ? "Center operator stick" : "Operator stick";
    else if (aimingLatched)
      source = "Hub aim";
    else if (quickTurnInProgress())
      source = "Quick turn";
    else
      source = "Sticks centered";
    SmartDashboard.putString("Drive/Input Source", source);
    SmartDashboard.putString("Drive/Input Detail", inputDetail());
  }

  /**
   * Which controller and axis is deflected right now, for chasing a robot that
   * moves with nobody
   * touching it ("Driver LX -1.00" names port 0's left stick, "Operator" port 1).
   * Shows "none"
   * when everything is at rest.
   */
  private String inputDetail() {
    StringBuilder out = new StringBuilder();
    for (var pad : new CommandXboxController[] { driverXbox, opXbox }) {
      String who = pad == driverXbox ? "Driver" : "Operator";
      double[] axes = { pad.getLeftX(), pad.getLeftY(), pad.getRightX(), pad.getRightY(),
          pad.getLeftTriggerAxis(), pad.getRightTriggerAxis() };
      String[] names = { "LX", "LY", "RX", "RY", "LT", "RT" };
      for (int i = 0; i < axes.length; i++) {
        if (Math.abs(axes[i]) >= 0.05) {
          out.append(out.length() > 0 ? ", " : "").append(who).append(' ').append(names[i])
              .append(String.format(" %.2f", axes[i]));
        }
      }
    }
    return out.length() == 0 ? "none" : out.toString();
  }

  /**
   * Chooses which controller's sticks drive the robot. The driver always has
   * priority: the operator only drives while the operator is enabled and
   * the driver's sticks are centered.
   */
  private CommandXboxController activeDriveController() {
    return (operatorEnabled && !driverIsDriving()) ? opXbox : driverXbox;
  }

  /**
   * True while the driver's own turning is in charge, so the operator can't turn
   * the robot:
   * the driver is auto aiming, or the driver's quick turn is waiting to start or
   * still
   * turning. The operator keeps driving (translation) and gets turning back as
   * soon as the
   * auto aim ends (trigger released, or the robot left the aiming zone) or the
   * quick turn
   * has reached its heading.
   */
  private boolean operatorTurnLocked() {
    return aimingLatched || quickTurnInProgress();
  }

  /**
   * The driver's quick turn is waiting to start or still turning (not yet at its
   * heading).
   */
  private boolean quickTurnInProgress() {
    return !Double.isNaN(quickTurnPendingPress) || (quickTurnActive && !quickTurnSettled);
  }

  /**
   * True while an operator who is driving can't move the robot at all: the
   * driver's quick
   * turn is under way, so the robot stops, turns, and then the operator gets
   * control back.
   * (During auto aim the operator can still drive; only the turning is locked.)
   */
  private boolean operatorDriveLocked() {
    return activeDriveController() == opXbox && quickTurnInProgress();
  }

  /**
   * The turn stick (-1..1) of whoever is driving. While the driver's auto aim or
   * quick turn
   * is turning the robot, an operator's turn stick counts as centered.
   */
  private double driveRotationAxis() {
    CommandXboxController c = activeDriveController();
    if (c == opXbox && operatorTurnLocked()) {
      return 0.0;
    }
    return c.getRightX();
  }

  private boolean isRedAlliance() {
    return DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
  }

  // Once in the zone, the robot counts as in until it's this far out, so small
  // movements
  // (and odometry wobble) right at the line can't flip In Zone or aiming on and
  // off.
  // Used for both the In Zone tile and aiming, so they always agree.
  private static final double ZONE_EXIT_MARGIN = 0.10; // meters
  private boolean inZone = false;

  /**
   * In your alliance zone (judged facing the hub; see aimingAtHub), with
   * ZONE_EXIT_MARGIN.
   */
  private boolean updateInZone() {
    inZone = depthIntoZone(facingHub()) > (inZone ? -ZONE_EXIT_MARGIN : 0);
    return inZone;
  }

  /**
   * How far the robot sticks into your alliance zone past the zone line (meters),
   * counting
   * the robot as if it faced {@code heading}. Positive = part of it is in the
   * zone;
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
   * <p>
   * "In the zone" is judged as if the robot already faced the hub, since that is
   * where
   * aiming turns it. Turning changes how far the robot's corners reach, so
   * judging it at
   * the current heading made aiming flip on and off right at the line (the robot
   * shook):
   * a corner swings in, aiming turns the robot to the hub, the corner swings out,
   * and so on.
   * Judged facing the hub, only driving moves the robot in or out, not turning.
   * In Zone (and so aiming) stays on until the robot is ZONE_EXIT_MARGIN past the
   * line, so
   * small movements right at the line can't flip it either.
   */
  private boolean aimingAtHub() {
    boolean held = leftOrRightTrigger(driverXbox, false) > 0.5;
    if (!held) {
      aimingLatched = false;
      aimBlocked = false; // releasing the trigger lets auto aim try again
    } else if (aimBlocked) {
      // Safety: something blocked the robot while aiming, so aiming is off until the
      // trigger is released and pressed again.
      aimingLatched = false;
    } else {
      aimingLatched = updateInZone();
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
   * True while the operator's sticks are outside the deadband (drive or turn).
   */
  private boolean operatorIsDriving() {
    return Math.abs(opXbox.getLeftX()) >= OperatorConstants.DEADBAND
        || Math.abs(opXbox.getLeftY()) >= OperatorConstants.DEADBAND
        || Math.abs(opXbox.getRightX()) >= OperatorConstants.DEADBAND;
  }

  /**
   * Dashboard: Operator/Overridden is true while the operator is enabled but
   * their sticks are
   * being ignored: the driver is using theirs, the driver's auto aim has the
   * turning and the
   * operator is pushing their turn stick, or the driver's quick turn has the
   * robot and the
   * operator is pushing any stick.
   */
  private void updateOperatorStatus() {
    // Overridden: the operator's sticks are being ignored, either because the
    // driver is using
    // theirs, or because the driver's auto aim or quick turn is turning the robot
    // and the
    // operator is trying to turn it. While disabled the sticks do nothing, so
    // nothing is
    // overridden.
    boolean turnOverridden = operatorTurnLocked()
        && Math.abs(opXbox.getRightX()) >= OperatorConstants.DEADBAND;
    if (quickTurnInProgress()) {
      // The quick turn stops the operator from driving too.
      turnOverridden |= Math.abs(opXbox.getLeftX()) >= OperatorConstants.DEADBAND
          || Math.abs(opXbox.getLeftY()) >= OperatorConstants.DEADBAND;
    }
    SmartDashboard.putBoolean("Operator/Overridden",
        DriverStation.isEnabled() && operatorEnabled && (driverIsDriving() || turnOverridden));
  }

  /**
   * Converts driver input into a field-relative ChassisSpeeds that is controlled
   * by angular velocity.
   */
  SwerveInputStream driveAngularVelocity = SwerveInputStream.of(drivebase.getSwerveDrive(),
      () -> operatorDriveLocked() ? 0.0 : activeDriveController().getLeftY() * -1,
      () -> operatorDriveLocked() ? 0.0 : activeDriveController().getLeftX() * -1)
      .withControllerRotationAxis(() -> driveRotationAxis() * -1)
      .deadband(OperatorConstants.DEADBAND)
      .scaleTranslation(1.0)
      .allianceRelativeControl(true);

  // Fastest the robot can turn (rad/s), read before slow mode can lower it. In
  // slow mode
  // auto aim and the quick turn are capped lower (see ownTurnLimit).
  private final double maxAimTurnRate = drivebase.getSwerveDrive().getMaximumChassisAngularVelocity();

  // True while a Tuning button's test is running. Tuning turns at full speed even
  // in
  // slow mode, so the gains it finds fit the robot's full turn speed.
  private boolean tuning = false;

  /**
   * Fastest auto aim or the quick turn may turn (rad/s): {@code normal}, but in
   * slow mode no
   * faster than the driver can turn in slow mode (slow mode lowers the swerve
   * drive's max
   * turn speed along with its top speed; see SwerveSubsystem.applySpeeds). Not
   * while tuning.
   */
  private double ownTurnLimit(double normal) {
    if (drivebase.isSlowMode() && !tuning) {
      return Math.min(normal, drivebase.getSwerveDrive().getMaximumChassisAngularVelocity());
    }
    return normal;
  }

  // Aim settings, copied from Constants.Aim so tests can try other values. KP, KD
  // and the
  // max turn speed can also be typed in on the dashboard (Elastic "Tuning" tab);
  // see
  // updateTurnTuningBoxes.
  double aimLookaheadSeconds = Constants.Aim.LOOKAHEAD_SECONDS;
  double aimKp = Constants.Aim.KP;
  double aimSpeedChangeSeconds = Constants.Aim.SPEED_CHANGE_SECONDS;
  double aimKd = Constants.Aim.KD;
  // Fastest auto aim may turn (rad/s). Starts at the robot's full turn speed.
  double aimMaxTurnRate = maxAimTurnRate;

  /**
   * A number that can be typed in on the dashboard (Elastic: type, then submit).
   * Each loop,
   * update(current) returns the typed value if it changed and is within min..max,
   * otherwise
   * current, and shows the result. Values out of range are refused and the box
   * goes back
   * to the value in use. Typed values last until the robot code restarts.
   */
  private static final class DashboardNumber {
    private final String key;
    private final double min, max;
    private double shown = Double.NaN;

    DashboardNumber(String key, double min, double max) {
      this.key = key;
      this.min = min;
      this.max = max;
    }

    double update(double current) {
      double typed = SmartDashboard.getNumber(key, shown);
      if (typed != shown && typed >= min && typed <= max) {
        current = typed;
      }
      shown = current;
      SmartDashboard.putNumber(key, current);
      return current;
    }
  }

  // Elastic "Tuning" tab. Copy values you like into Constants.
  private final DashboardNumber aimKpBox = new DashboardNumber("Tuning/Aim KP", 0, 100);
  private final DashboardNumber aimKdBox = new DashboardNumber("Tuning/Aim KD", 0, 20);
  private final DashboardNumber aimMaxTurnBox = new DashboardNumber("Tuning/Aim Max Turn (deg per s)",
      5, round(Math.toDegrees(maxAimTurnRate), 1));
  private final DashboardNumber quickTurnKpBox = new DashboardNumber("Tuning/Quick Turn KP", 0, 100);
  private final DashboardNumber quickTurnKdBox = new DashboardNumber("Tuning/Quick Turn KD", 0, 20);

  /**
   * Every loop, even disabled: gains typed in on the Tuning tab, and the ones in
   * use.
   */
  private void updateTurnTuningBoxes() {
    aimKp = aimKpBox.update(aimKp);
    aimKd = aimKdBox.update(aimKd);
    double shownMaxTurn = round(Math.toDegrees(aimMaxTurnRate), 1);
    double maxTurn = aimMaxTurnBox.update(shownMaxTurn);
    if (maxTurn != shownMaxTurn) {
      aimMaxTurnRate = Math.min(Math.toRadians(maxTurn), maxAimTurnRate);
    }
    quickTurnKp = quickTurnKpBox.update(quickTurnKp);
    quickTurnKd = quickTurnKdBox.update(quickTurnKd);
  }

  // Turn rate (rad/s) from the gyro, read once per loop by updateTurnRate. Used
  // for the
  // KD (damping) part of auto aim and the quick turn. Not the wheel encoders: the
  // SPARK
  // MAX's speed reading lags about 0.1 s, and damping on an old reading makes the
  // real
  // robot swing back and forth past its target. (The sim's wheel speeds have no
  // lag,
  // which is why the sim never showed it.) The Pigeon 2 measures turn rate
  // directly.
  // If the IMU is ever inverted in swervedrive.json, negate the real reading here
  // too.
  private double gyroTurnRate = 0;

  private void updateTurnRate() {
    var swerve = drivebase.getSwerveDrive();
    var sim = swerve.getMapleSimDrive();
    gyroTurnRate = sim.isPresent()
        ? sim.get().getGyroSimulation().getMeasuredAngularVelocity().in(RadiansPerSecond)
        : swerve.getGyro().getYawAngularVelocity().in(RadiansPerSecond);
    if (drivebase.poseOnlyStopsWheels()) {
      // Pose-only driving on the real robot: the robot (and its gyro) stays still
      // while the
      // position turns, so measure the position's turn, or every turn would look
      // blocked.
      gyroTurnRate = drivebase.getPoseOnlyTurnRate();
    }
  }

  // Quick turn (D-pad down): turning toward quickTurnTarget, in radians counted
  // continuously (not wrapped to +-180) so a turn always goes the way it was
  // asked to.
  private boolean quickTurnActive = false;
  // True once the quick turn reached its target (within
  // QUICK_TURN_SETTLE_DEGREES) and is
  // holding still; it corrects again only if pushed more than
  // QUICK_TURN_HOLD_DEGREES off.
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
  // Auto aim stopped because the robot was blocked; cleared when right trigger is
  // released.
  private boolean aimBlocked = false;
  // Blocked-turn settings, copied from Constants.Blocked so tests can try other
  // values.
  double blockedMinDegPerSecond = Constants.Blocked.MIN_TURN_DEG_PER_S;
  double blockedFraction = Constants.Blocked.FRACTION;
  double blockedSeconds = Constants.Blocked.SECONDS;
  double blockedResponseSeconds = Constants.Blocked.RESPONSE_SECONDS;
  double blockedSpeedChangeGap = Constants.Blocked.SPEED_CHANGE_GAP;
  double blockedSpeedChangeAccel = Constants.Blocked.SPEED_CHANGE_ACCEL;
  private double smoothedVx = 0, smoothedVy = 0;
  // Expected turn rate (rad/s): the command smoothed over blockedResponseSeconds.
  private double expectedTurnRate = 0;

  /**
   * Drive speeds from the sticks, except that while aiming at the hub (right
   * trigger in
   * your alliance zone) the turning is automatic. The sticks still drive.
   */
  Supplier<ChassisSpeeds> driveWithHubAim = () -> {
    if (RobotBase.isSimulation() && DriverStation.isTeleopEnabled()
        && (driverIsDriving() ? !simDriverReady : operatorEnabled && operatorIsDriving() && !simOperatorReady)) {
      return new ChassisSpeeds();
    }
    ChassisSpeeds speeds = driveAngularVelocity.get();
    double holdNow = Timer.getFPGATimestamp();
    this.headingHold.track(drivebase.getSwerveDrive().getYaw().getRadians(), questNav.getHeadsetHeadingRadians(),
        holdNow);
    if (aimingAtHub()) {
      this.headingHold.release(holdNow);
      quickTurnActive = false; // auto aim takes over
      quickTurnPendingPress = Double.NaN;
      double turn = hubAimTurnRate(speeds);
      if (turnBlocked(turn, speeds)) {
        aimBlocked = true;
        return speeds;
      }
      return new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, turn);
    }
    if (Math.abs(driveRotationAxis()) >= OperatorConstants.DEADBAND) {
      // Driver is turning by hand: cancel any quick turn, including one waiting to
      // start.
      quickTurnActive = false;
      quickTurnPendingPress = Double.NaN;
      this.headingHold.release(holdNow);
    }
    if (quickTurnActive) {
      this.headingHold.release(holdNow);
      double turn = quickTurnRate();
      if (turnBlocked(turn, speeds)) {
        quickTurnActive = false;
        return speeds;
      }
      return new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, turn);
    }
    turnBlockedSince = Double.NaN;
    expectedTurnRate = 0; // not turning itself: start from rest next time
    return withHeadingHold(speeds, holdNow);
  };

  // Holds the robot's heading while the driver translates without turning,
  // measured by the
  // Pigeon and the headset together (see HeadingHold). Dashboard toggle:
  // Drive/Heading Hold.
  private final HeadingHold headingHold = new HeadingHold();
  private static final String HEADING_HOLD_KEY = "Drive/Heading Hold";
  {
    SmartDashboard.setDefaultBoolean(HEADING_HOLD_KEY, true);
  }

  private ChassisSpeeds withHeadingHold(ChassisSpeeds speeds, double now) {
    boolean enabled = SmartDashboard.getBoolean(HEADING_HOLD_KEY, true)
        && !drivebase.poseOnlyStopsWheels();
    if (!enabled || Math.abs(driveRotationAxis()) >= OperatorConstants.DEADBAND) {
      headingHold.release(now);
      return speeds;
    }
    boolean translating = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) > 0.1;
    double turn = headingHold.hold(translating, gyroTurnRate, now);
    SmartDashboard.putNumber("Drive/Heading Hold Error (deg)", Double.isNaN(headingHold.getTarget()) ? 0
        : Math.toDegrees(MathUtil.angleModulus(headingHold.getTarget() - headingHold.getFused())));
    return turn == 0 ? speeds : new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, turn);
  }

  /**
   * Something in the way? Called each loop while the robot turns itself (auto aim
   * or the
   * D-pad down quick turn) with the turn rate it's asking for and the driving
   * speeds. True once it has been
   * asking to turn at least Constants.Blocked.MIN_TURN_DEG_PER_S but actually
   * turning
   * (per the gyro) less than Constants.Blocked.FRACTION of that for
   * Constants.Blocked.SECONDS. Then the caller stops turning, so the motors don't
   * keep
   * straining against whatever is there.
   *
   * <p>
   * Uses the gyro, not the wheels: a blocked robot's wheels can keep spinning
   * (slipping)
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
    // What it should be turning by now: the command smoothed over
    // blockedResponseSeconds,
    // since the wheels take a moment to steer and speed up before the robot turns.
    if (Double.isNaN(turnBlockedSince) && Math.abs(expectedTurnRate) < 1e-9) {
      expectedTurnRate = 0;
    }
    // Speeding up, braking or reversing: the wheels' grip goes into changing the
    // robot's
    // speed, so it barely turns until it's near the speed asked for. That isn't
    // being
    // blocked. Don't count it, and expect turning to start from where it is now.
    // Pinned,
    // its speed isn't changing (even if short of the speed asked for), so it still
    // counts.
    ChassisSpeeds measured = drivebase.getFieldVelocity();
    double speedGap = Math.hypot(driving.vxMetersPerSecond - measured.vxMetersPerSecond,
        driving.vyMetersPerSecond - measured.vyMetersPerSecond);
    // Speed smoothed over ~0.1 s: how far the speed is from it says how fast it's
    // changing.
    double smoothing = dt > 0 && dt < 0.1 ? Math.min(1, dt / 0.1) : 1;
    smoothedVx += smoothing * (measured.vxMetersPerSecond - smoothedVx);
    smoothedVy += smoothing * (measured.vyMetersPerSecond - smoothedVy);
    double acceleration = Math.hypot(measured.vxMetersPerSecond - smoothedVx,
        measured.vyMetersPerSecond - smoothedVy) / 0.1; // m/s^2, roughly
    if (speedGap > blockedSpeedChangeGap && acceleration > blockedSpeedChangeAccel) {
      expectedTurnRate = actualRate;
      turnBlockedSince = Double.NaN;
      return false;
    }
    double alpha = dt > 0 && dt < 0.1 ? Math.min(1, dt / blockedResponseSeconds) : 0;
    expectedTurnRate += alpha * (possibleTurnRate(commandedRate, driving) - expectedTurnRate);

    boolean pushing = Math.abs(expectedTurnRate) >= Math.toRadians(blockedMinDegPerSecond);
    // Turning the expected way at less than FRACTION of the expected rate (or the
    // wrong way).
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
      leds.request(LEDState.TURN_BLOCKED, Constants.LEDs.TURN_BLOCKED_SECONDS);
      return true;
    }
    return false;
  }

  /**
   * How fast the robot can actually turn when asked to turn at {@code turnRate}
   * while
   * driving at {@code driving} (field-relative). Driving and turning share the
   * wheels: if
   * together they ask a wheel to go faster than it can, the drive scales every
   * wheel down
   * (as YAGSL does), so the turn is slower too. Driving fast, like the keyboard's
   * full-speed
   * WASD, leaves less for turning; the blocked check expects that slower turn
   * instead of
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

  // Dashboard: Drive/Turn Blocked and the alert both show for this long after a
  // blocked turn
  // is stopped (they clear together), so it can be read.
  private static final double TURN_BLOCKED_SHOWN_SECONDS = 5;
  private int blockedCount = 0;
  private final Alert turnBlockedAlert = new Alert("Turn Stopped: Something blocked the turn.", AlertType.kWarning);
  private double lastBlockedTime = Double.NEGATIVE_INFINITY;

  // When D-pad down was pressed with no turn decided yet (NaN = none). One press
  // turns
  // counterclockwise once the double-press window passes; a second press within
  // it turns
  // clockwise instead.
  private double quickTurnPendingPress = Double.NaN;

  /**
   * D-pad down pressed: see quickTurnPendingPress. While already turning or
   * holding a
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

  /**
   * Every loop: while disabled, forget any quick turn, including a press still
   * waiting out
   * the double-press window, so enabling never starts turning on its own. Bound
   * before
   * updateQuickTurnPress, so a press from just before disabling can't start a
   * turn.
   */
  private void forgetQuickTurnWhileDisabled() {
    if (DriverStation.isDisabled()) {
      headingWasReset();
    }
  }

  /**
   * Every loop: a single press turns counterclockwise once the double-press
   * window has passed.
   */
  private void updateQuickTurnPress() {
    if (!Double.isNaN(quickTurnPendingPress)
        && Timer.getFPGATimestamp() - quickTurnPendingPress > Constants.QUICK_TURN_DOUBLE_PRESS_SECONDS) {
      quickTurnPendingPress = Double.NaN;
      startQuickTurn(1); // single press: counterclockwise
    }
  }

  /**
   * Starts a quick turn to the next field heading of 0, 90, 180 or 270 degrees in
   * {@code direction} (-1 clockwise, +1 counterclockwise): the one nearest to 90
   * degrees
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
   * The robot's heading was just redefined (gyro reset, position reset, vision
   * reading).
   * Forget the heading the quick turn was holding: it was measured the old way,
   * so keeping
   * it would turn the robot back to where it faced before. Also starts the
   * blocked-turn
   * check over, since the jump isn't real turning.
   */
  private void headingWasReset() {
    quickTurnActive = false;
    quickTurnPendingPress = Double.NaN;
    blockCheckHeading = null;
    turnBlockedSince = Double.NaN;
  }

  // Sim only: shown while fake vision readings (driver X) are in.
  private final Alert poseOnlyAlert = new Alert(
      "Pose-Only Driving: Sticks move only the position.",
      AlertType.kWarning);
  private final Alert fakeVisionAlert = new Alert(
      "Fake Vision (Sim): Fake readings are active.",
      AlertType.kWarning);

  /**
   * Runs {@code reset} (something that redefines the heading), then
   * headingWasReset.
   */
  private Command resettingHeading(Runnable reset) {
    return Commands.runOnce(() -> {
      reset.run();
      headingWasReset();
    });
  }

  /**
   * Turn rate (rad/s) for the quick turn (Constants.QUICK_TURN_KP/KD, tuned in
   * sim so it
   * stops without swinging past). Once there it holds the heading.
   */
  private double quickTurnRate() {
    Rotation2d heading = drivebase.getPose().getRotation();
    quickTurnHeading += heading.minus(quickTurnLastHeading).getRadians();
    quickTurnLastHeading = heading;
    double error = quickTurnTarget - quickTurnHeading;
    double measuredRate = gyroTurnRate;
    // Close enough: hold still. Turning, it keeps going until within the small
    // settle
    // band, so it ends on the target rather than at the edge of the hold band.
    // Holding, it
    // corrects only if pushed past the hold band, so it doesn't jitter. (It keeps
    // holding
    // until the right stick moves, auto aim starts, or D-pad down is pressed
    // again.)
    // Settled is judged on where it will stop: after the turn command goes to 0,
    // the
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
    // Swerve modules ignore tiny speeds (YAGSL anti-jitter), so a small correction
    // near
    // the target would do nothing and leave it a fraction of a degree off. Push at
    // least
    // QUICK_TURN_MIN_RATE toward the target.
    double min = Math.toRadians(quickTurnMinDegreesPerSecond);
    if (Math.abs(rate) < min) {
      rate = Math.copySign(min, error);
    }
    double limit = ownTurnLimit(maxAimTurnRate);
    lastQuickTurnRate = MathUtil.clamp(rate, -limit, limit);
    return lastQuickTurnRate;
  }

  // Last turn rate the quick turn asked for (rad/s). Package-private for tests.
  double lastQuickTurnRate = 0;

  // The alliance last loop, empty until the driver station first says.
  private Optional<DriverStation.Alliance> lastAlliance = Optional.empty();

  void forgetAllianceForTest() {
    lastAlliance = Optional.empty();
  }

  /**
   * Every loop: when the driver station first says which alliance the robot is
   * on, and
   * whenever that changes, sets the robot up for that alliance.
   *
   * <p>
   * Sim: teleports to your alliance's origin corner, except while autonomous is
   * enabled:
   * the auto has just put the robot at its path's start, and a teleport to the
   * corner after
   * that would undo it.
   *
   * <p>
   * Real robot: only while disabled, zeroes the heading for the alliance, the
   * same as
   * tapping A, so field-oriented driving is right without tapping A first. Like
   * A, it
   * assumes the robot faces away from your alliance wall at that moment; tapping
   * A zeroes
   * it again any time. Never while enabled: a change seen while enabled is only
   * noted,
   * since by then the robot faces wherever it was driven.
   */
  private void followAllianceChange() {
    followAllianceChange(RobotBase.isSimulation());
  }

  /**
   * See followAllianceChange(). Package-private so tests can try the real robot's
   * version.
   */
  void followAllianceChange(boolean simulation) {
    var alliance = DriverStation.getAlliance();
    if (alliance.isEmpty() || lastAlliance.equals(alliance)) {
      return;
    }
    if (simulation) {
      if (!DriverStation.isAutonomousEnabled()) {
        drivebase.resetOdometry(spawnPose());
        headingWasReset();
      }
    } else if (DriverStation.isDisabled()) {
      drivebase.zeroGyroWithAlliance();
      headingWasReset();
    }
    lastAlliance = alliance;
  }

  /**
   * LED indications for the robot's state, every loop (also while disabled).
   * Aiming and a
   * blocked turn are requested where they're detected (updateAimStatus,
   * turnBlocked).
   */
  private void updateLeds() {
    leds.set(LEDState.DISABLED, DriverStation.isDisabled());
    leds.set(LEDState.AUTONOMOUS, DriverStation.isAutonomousEnabled());
    leds.set(LEDState.TELEOP, DriverStation.isTeleopEnabled());
    leds.set(LEDState.TEST_MODE, DriverStation.isTestEnabled());
    if (RobotController.isBrownedOut()) {
      leds.request(LEDState.FAULT, 5.0); // like the Brownout alert, stays up 5 s
    } else if (RobotBase.isReal()) {
      boolean disconnected = drivebase.isGyroDisconnected();
      gyroSeenForLeds |= !disconnected;
      if (gyroLostForLeds.calculate(gyroSeenForLeds && disconnected)) {
        leds.request(LEDState.FAULT, 0.1); // renewed every loop while disconnected
      }
    }
    leds.set(LEDState.LOW_BATTERY, lowBatteryForLeds.calculate(RobotController.getBatteryVoltage() < 11.5));
    leds.set(LEDState.TRAP_DOOR_OPEN, OpenTrapDoor.isOpen());
    leds.set(LEDState.AGITATING, OpenTrapDoor.isAgitating());
    leds.set(LEDState.SWERVE_LOCK, drivebase.isXLocked());
    leds.set(LEDState.TUNING, tuneAutoAim.isScheduled() || tuneQuickTurn.isScheduled());
  }

  /**
   * Tucked into your alliance's origin corner, facing away from your wall: blue's
   * is the
   * field's (0, 0), red's is the diagonally opposite corner. The position is the
   * robot's
   * center, so it's half the robot's size in from each wall.
   */
  private Pose2d originCornerPose() {
    double x = Constants.ROBOT_LENGTH_WITH_BUMPERS / 2;
    double y = Constants.ROBOT_WIDTH_WITH_BUMPERS / 2;
    return isRedAlliance()
        ? new Pose2d(Constants.Field.LENGTH - x, Constants.Field.WIDTH - y, Rotation2d.k180deg)
        : new Pose2d(x, y, Rotation2d.kZero);
  }

  /**
   * Where the sim robot starts: in your origin corner flat against both walls.
   */
  private Pose2d spawnPose() {
    var corner = originCornerPose();
    double room = 0; // flat against both walls
    double dx = corner.getX() < Constants.Field.LENGTH / 2 ? room : -room;
    double dy = corner.getY() < Constants.Field.WIDTH / 2 ? room : -room;
    return new Pose2d(corner.getX() + dx, corner.getY() + dy, corner.getRotation());
  }

  /** Middle of your alliance zone, on the hub's line, facing the hub. */
  Pose2d zoneCenterPose() {
    double fromWall = Constants.Field.ALLIANCE_ZONE_DEPTH / 2;
    return isRedAlliance()
        ? new Pose2d(Constants.Field.LENGTH - fromWall, Constants.Field.RED_HUB.getY(), Rotation2d.k180deg)
        : new Pose2d(fromWall, Constants.Field.BLUE_HUB.getY(), Rotation2d.kZero);
  }

  /** Your alliance's hub on the field. */
  private Translation2d hubPosition() {
    return isRedAlliance() ? Constants.Field.RED_HUB : Constants.Field.BLUE_HUB;
  }

  // Last turn rate auto aim asked for (rad/s), shown on the dashboard.
  double lastAimTurnRate = 0; // package-private so tests can reset it

  double lastAimTurnRateForTest() {
    return lastAimTurnRate;
  }

  double expectedTurnRateForTest() {
    return expectedTurnRate;
  }

  private static double round(double value, int decimals) {
    double scale = Math.pow(10, decimals);
    return Math.round(value * scale) / scale;
  }

  /** Auto aim status for the dashboard (Teleoperated tab), every loop. */
  private void updateAimStatus() {
    boolean blockedShown = Timer.getFPGATimestamp() - lastBlockedTime <= TURN_BLOCKED_SHOWN_SECONDS;
    if (!blockedShown) {
      SmartDashboard.putBoolean("Drive/Turn Blocked", false);
    }
    turnBlockedAlert.set(blockedShown);
    // While disabled the trigger does nothing, so it isn't shown as held or aiming,
    // and aiming starts fresh once enabled.
    boolean enabled = DriverStation.isEnabled();
    boolean held = enabled && leftOrRightTrigger(driverXbox, false) > 0.5;
    boolean aiming;
    if (enabled) {
      aiming = aimingAtHub() || tuningAimTrial;
    } else {
      aimingLatched = false;
      aiming = false;
    }
    Pose2d pose = drivebase.getPose();
    double errorDeg = facingHub().minus(pose.getRotation()).getDegrees();
    SmartDashboard.putBoolean("Aim/Aiming", aiming);
    SmartDashboard.putBoolean("Aim/Trigger Held", held);
    SmartDashboard.putBoolean("Aim/In Zone", updateInZone());
    SmartDashboard.putBoolean("Aim/On Target", Math.abs(errorDeg) < AIM_ON_TARGET_DEGREES);
    leds.set(LEDState.AIMING, aiming);
    leds.set(LEDState.ON_TARGET, aiming && Math.abs(errorDeg) < AIM_ON_TARGET_DEGREES);
    SmartDashboard.putNumber("Aim/Error (deg)", round(errorDeg, 1));
    SmartDashboard.putNumber("Drive/Turn Rate (deg per s)", aiming ? round(Math.toDegrees(lastAimTurnRate), 1) : 0);
    SmartDashboard.putNumber("Aim/Hub Distance (m)", round(hubPosition().getDistance(pose.getTranslation()), 2));
    SmartDashboard.putNumber("Aim/Into Zone (m)", round(depthIntoZone(facingHub()), 2));
    if (!aiming) {
      SmartDashboard.putNumber("Aim/Lead Error (deg)", 0);
    }
  }

  // Within this many degrees of facing the hub counts as on target (dashboard
  // only).
  private static final double AIM_ON_TARGET_DEGREES = 5.0;

  /**
   * PathPlanner named command "Auto Aim", for an event marker on a path. From
   * this marker on,
   * the path keeps driving where it was going but turns the robot to face the
   * hub, only
   * while the robot is in your alliance zone (the same rule as the driver's auto
   * aim).
   * Outside the zone, and before the marker or after "Stop Auto Aim", the path's
   * own
   * headings (rotation targets) apply. Heading is PathPlanner's own controller,
   * not the
   * driver's tuned auto aim.
   */
  private Command aimAtHubCommand() {
    return Commands.runOnce(
        () -> drivebase.setPathHeadingTarget(
            () -> updateInZone() ? Optional.of(facingHub()) : Optional.empty()))
        .withName("Auto Aim");
  }

  /**
   * PathPlanner named command "Stop Auto Aim": the path goes back to its own
   * headings.
   */
  private Command stopAimAtHubCommand() {
    return Commands.runOnce(this::stopPathAutoAim).withName("Stop Auto Aim");
  }

  /**
   * Ends a path's "Auto Aim"; also called when an auto ends or the robot is
   * disabled.
   */
  public void stopPathAutoAim() {
    drivebase.setPathHeadingTarget(Optional::empty);
  }

  /**
   * Turn rate (rad/s) that points the robot's front at the hub, aiming from where
   * the
   * robot will be in Aim.LOOKAHEAD_SECONDS.
   *
   * <p>
   * Predicting where it will be: the robot keeps its measured speed, but never
   * more than
   * the driver is asking for ({@code requested}). So when the driver lets go of
   * the stick,
   * the prediction knows right away that the robot is stopping (it only coasts
   * for about
   * Aim.SPEED_CHANGE_SECONDS), instead of waiting for the measured speed to drop,
   * which made
   * the aim lag behind and swing past when stopping.
   *
   * <p>
   * It also adds how fast the hub's direction will be changing as the robot
   * drives past
   * it, so it doesn't lag behind while moving.
   */
  private double hubAimTurnRate(ChassisSpeeds requested) {
    Translation2d hub = hubPosition();
    Pose2d pose = drivebase.getPose();
    ChassisSpeeds measured = drivebase.getFieldVelocity();
    Translation2d measuredVelocity = new Translation2d(measured.vxMetersPerSecond, measured.vyMetersPerSecond);
    Translation2d requestedVelocity = new Translation2d(requested.vxMetersPerSecond, requested.vyMetersPerSecond);
    // Where the robot is heading: the driver's request, but no faster than it's
    // actually going.
    // Braking or reversing (the request points against the way it's moving), it is
    // still
    // moving the old way for a moment, so use that. Otherwise the aim would flip to
    // turning
    // the other way while the robot slides on, and the blocked-turn check would see
    // a robot
    // that isn't following its turn command.
    Translation2d expectedVelocity;
    if (requestedVelocity.getX() * measuredVelocity.getX() + requestedVelocity.getY() * measuredVelocity.getY() < 0) {
      expectedVelocity = measuredVelocity;
    } else if (requestedVelocity.getNorm() > measuredVelocity.getNorm()) {
      expectedVelocity = requestedVelocity.times(measuredVelocity.getNorm() / requestedVelocity.getNorm());
    } else {
      expectedVelocity = requestedVelocity;
    }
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
    double errorRate = hubDirectionRate - gyroTurnRate;
    double turnRate = hubDirectionRate + aimKp * error + aimKd * errorRate;
    // Swerve modules ignore tiny speeds (YAGSL anti-jitter), so near the target the
    // small
    // correction did nothing and aim stopped up to about 1 degree off. Like the
    // quick turn,
    // push at least Aim.MIN_TURN_DEG_PER_S toward the target until it will stop
    // (after
    // coasting QUICK_TURN_COAST_SECONDS at its current rate) within
    // Aim.SETTLE_DEGREES.
    double stopError = error - gyroTurnRate * quickTurnCoastSeconds;
    double minRate = Math.toRadians(Constants.Aim.MIN_TURN_DEG_PER_S);
    if (Math.abs(stopError) > Math.toRadians(Constants.Aim.SETTLE_DEGREES) && Math.abs(turnRate) < minRate) {
      turnRate = Math.copySign(minRate, stopError);
    }
    SmartDashboard.putNumber("Aim/Lead Error (deg)", round(Math.toDegrees(error), 1));
    double limit = ownTurnLimit(aimMaxTurnRate);
    lastAimTurnRate = MathUtil.clamp(turnRate, -limit, limit);
    return lastAimTurnRate;
  }

  /**
   * Tuning tab buttons: finds KP and KD for auto aim or the quick turn by turning
   * the
   * robot in place with different gains each time (see GainSearch: starts at a
   * low KP and
   * no KD, raises KP, adds KD when it swings past). Quick turn: 90 degrees back
   * and forth.
   * Auto aim: turns to face away from the hub (a gentle fixed turn, not part of
   * the test),
   * then aims at the hub with the real auto aim, so the Aim tiles in Elastic
   * (Aiming,
   * Align Error, On Target) show each try.
   * Keeps the fastest gains that settle without swinging past, and shows them on
   * the tab;
   * copy them into Constants. Only runs in Test mode (see TestModeOnly). The
   * blocked-turn
   * safety is off while tuning (bad gains on purpose would set it off), so keep
   * the space
   * clear. Moving a driver or operator stick, the gyro disconnecting, or leaving
   * Test mode
   * stops it and puts the gains back.
   */
  private final class TuneTurning extends Command {
    static final double PAUSE_SECONDS = 0.5; // still, between turns
    static final double TIMEOUT_SECONDS = 3.0; // a turn that hasn't settled by then is bad
    static final double SETTLED_SECONDS = 0.5; // settled: within settledDegrees for this long
    // Ends a trial early (as bad) once it has swung past the target this many times
    // or
    // this far, so gains that are way off don't shake the robot for long.
    static final int MAX_CROSSINGS = 3;
    static final double MAX_SWING_PAST_DEGREES = 30;
    // Auto aim: before each try, turn to face this far from the hub (alternating
    // sides, so
    // it aims back one way, then the other) with a gentle controller.
    static final double TURN_AWAY_DEGREES = 170;
    static final double TURN_AWAY_KP = 3.0, TURN_AWAY_KD = 0.3;
    static final double TURN_AWAY_DONE_DEGREES = 5;
    static final double TURN_AWAY_TIMEOUT_SECONDS = 4;

    private enum Step {
      PAUSE, TURN_AWAY, TRIAL
    }

    private final boolean quickTurn;
    private final String name;
    // Settled within, and most it may swing past, in degrees: 1 for the quick turn,
    // 2 for
    // auto aim. Auto aim's On Target tile allows 5, but its minimum push
    // (Aim.MIN_TURN_DEG_PER_S) brings it within Aim.SETTLE_DEGREES, so 2 is a fair
    // test.
    private final double settledDegrees, allowedSwingPast;
    private int crossings;
    private boolean oscillated;
    private double lastErrorSign;
    private GainSearch search;
    private double startKp, startKd;
    private int direction; // the way the trial turns: +1 counterclockwise, -1 clockwise
    private int awaySide;
    private Step step;
    private double phaseStart, lastOutside, swingPast;
    private String stopped;

    TuneTurning(boolean quickTurn) {
      this.quickTurn = quickTurn;
      this.name = quickTurn ? "Quick turn" : "Auto aim";
      this.settledDegrees = quickTurn ? 1.0 : 2.0;
      this.allowedSwingPast = quickTurn ? 1.0 : 2.0;
      addRequirements(drivebase);
      setName(quickTurn ? "Tune Quick Turn" : "Tune Auto Aim");
    }

    private void setGains(double kp, double kd) {
      if (quickTurn) {
        quickTurnKp = kp;
        quickTurnKd = kd;
      } else {
        aimKp = kp;
        aimKd = kd;
      }
    }

    @Override
    public void initialize() {
      startKp = quickTurn ? quickTurnKp : aimKp;
      startKd = quickTurn ? quickTurnKd : aimKd;
      search = new GainSearch(100, 20, allowedSwingPast);
      setGains(search.kp(), search.kd());
      direction = 1;
      awaySide = 1;
      step = quickTurn ? Step.PAUSE : Step.TURN_AWAY;
      stopped = null;
      quickTurnActive = false;
      quickTurnPendingPress = Double.NaN;
      phaseStart = Timer.getFPGATimestamp();
      tuning = true;
      status(name + ": starting. Safety is off: keep 1 m clear around the robot; move a stick to stop.");
    }

    @Override
    public void execute() {
      double now = Timer.getFPGATimestamp();
      if (driverIsDriving()) {
        stopped = "driver moved a stick";
        return;
      }
      if (operatorIsDriving()) {
        stopped = "operator moved a stick";
        return;
      }
      // Real robot only: the sim turns with maple-sim's simulated gyro, not the
      // Pigeon 2.
      if (RobotBase.isReal() && drivebase.isGyroDisconnected()) {
        stopped = "gyro disconnected";
        return;
      }
      if (!DriverStation.isTest()) {
        stopped = "robot left Test mode";
        return;
      }
      if (step == Step.PAUSE) {
        drivebase.drive(new ChassisSpeeds());
        if (now - phaseStart >= PAUSE_SECONDS) {
          startTrial(now);
        }
        return;
      }
      if (step == Step.TURN_AWAY) {
        turnAway(now);
        return;
      }
      double error; // radians, target minus heading
      double rate;
      if (quickTurn) {
        rate = quickTurnRate();
        error = quickTurnTarget - quickTurnHeading;
      } else {
        rate = hubAimTurnRate(new ChassisSpeeds()); // the real auto aim, standing still
        error = facingHub().minus(drivebase.getPose().getRotation()).getRadians();
      }
      drivebase.drive(new ChassisSpeeds(0, 0, rate));
      double errorDeg = Math.toDegrees(error);
      swingPast = Math.max(swingPast, -errorDeg * direction);
      if (Math.abs(errorDeg) > settledDegrees) {
        lastOutside = now;
        double sign = Math.signum(errorDeg);
        if (lastErrorSign != 0 && sign != lastErrorSign) {
          crossings++;
        }
        lastErrorSign = sign;
      }
      boolean settled = now - lastOutside >= SETTLED_SECONDS;
      boolean wild = crossings >= MAX_CROSSINGS || swingPast > MAX_SWING_PAST_DEGREES;
      oscillated = crossings >= MAX_CROSSINGS;
      if (settled || wild || now - phaseStart >= TIMEOUT_SECONDS) {
        finishTrial(now, settled);
      }
    }

    /**
     * Auto aim: turn to face TURN_AWAY_DEGREES from the hub, then pause, then the
     * trial.
     */
    private void turnAway(double now) {
      Rotation2d heading = drivebase.getPose().getRotation();
      Rotation2d away = facingHub().plus(Rotation2d.fromDegrees(awaySide * TURN_AWAY_DEGREES));
      double error = away.minus(heading).getRadians();
      double limit = Math.min(aimMaxTurnRate, maxAimTurnRate / 2);
      double rate = MathUtil.clamp(TURN_AWAY_KP * error - TURN_AWAY_KD * gyroTurnRate, -limit, limit);
      drivebase.drive(new ChassisSpeeds(0, 0, rate));
      boolean there = Math.abs(Math.toDegrees(error)) < TURN_AWAY_DONE_DEGREES
          && Math.abs(Math.toDegrees(gyroTurnRate)) < 10;
      if (there || now - phaseStart >= TURN_AWAY_TIMEOUT_SECONDS) {
        awaySide = -awaySide;
        step = Step.PAUSE;
        phaseStart = now;
      }
    }

    private void startTrial(double now) {
      Rotation2d h = drivebase.getPose().getRotation();
      if (quickTurn) {
        quickTurnLastHeading = h;
        quickTurnHeading = h.getRadians();
        quickTurnTarget = quickTurnHeading + direction * Math.PI / 2;
        quickTurnActive = true;
        quickTurnSettled = false;
      } else {
        // Aims back at the hub: the way it turns is the sign of the aim error.
        direction = facingHub().minus(h).getRadians() >= 0 ? 1 : -1;
        tuningAimTrial = true; // shows as Aiming in Elastic
      }
      step = Step.TRIAL;
      phaseStart = now;
      lastOutside = now;
      swingPast = 0;
      crossings = 0;
      lastErrorSign = 0;
      oscillated = false;
    }

    private void finishTrial(double now, boolean settled) {
      double seconds = lastOutside - phaseStart;
      double kp = search.kp(), kd = search.kd();
      search.report(settled, seconds, swingPast, oscillated);
      String result = settled ? String.format("%.2f s, %.1f° past", seconds, swingPast)
          : String.format("didn't settle, %.1f° past", swingPast);
      String verdict = search.lastSwung() ? "swings past"
          : !settled ? "too slow"
              : search.lastBetter() ? "best so far" : "good";
      String next = switch (search.phase()) {
        case RAISE_KP -> "next: more KP";
        case ADD_KD -> "next: more KD";
        case TRIM_KD -> "next: less KD";
        default -> "finishing";
      };
      status(String.format("%s trial %d: KP %.2f KD %.2f → %s (%s; %s)", name, search.trials(), kp, kd, result,
          verdict, next));
      quickTurnActive = false;
      tuningAimTrial = false;
      if (quickTurn) {
        direction = -direction; // back the other way, so it stays facing about the same way
      }
      step = quickTurn ? Step.PAUSE : Step.TURN_AWAY;
      phaseStart = now;
      if (!search.done()) {
        setGains(search.kp(), search.kd());
      }
    }

    @Override
    public boolean isFinished() {
      return stopped != null || search.done();
    }

    @Override
    public void end(boolean interrupted) {
      drivebase.drive(new ChassisSpeeds());
      tuning = false;
      quickTurnActive = false;
      tuningAimTrial = false;
      if (search.done() && search.found() && stopped == null && !interrupted) {
        setGains(search.bestKp(), search.bestKd());
        status(String.format("%s done: KP %.2f, KD %.2f (settles in %.2f s). In use now; copy into %s.",
            name, search.bestKp(), search.bestKd(), search.bestSeconds(),
            quickTurn ? "Constants QUICK_TURN_KP / QUICK_TURN_KD" : "Constants.Aim.KP / KD"));
      } else {
        setGains(startKp, startKd);
        String why = stopped != null ? stopped
            : interrupted ? "interrupted (disabled?)"
                : "no gains settled without swinging past; check the Turn Speed graph and the drive";
        status(String.format("%s stopped: %s. Gains put back to KP %.2f, KD %.2f.", name, why, startKp, startKd));
      }
    }

    private void status(String text) {
      SmartDashboard.putString("Tuning/Status", text);
      System.out.println("[Tuning] " + text);
    }
  }

  // True while Tune Auto Aim is aiming at the hub (a trial), so Elastic shows it
  // as Aiming.
  private boolean tuningAimTrial = false;

  /**
   * Dashboard button for a tuning command: starts it only in Test mode (sim and
   * real robot),
   * since tuning turns the robot on its own with the blocked-turn safety off. In
   * any other
   * mode a press only shows a message in Tuning/Status. The button itself needs
   * no
   * subsystem, so a refused press doesn't even interrupt the drive command. While
   * the
   * tuning runs, the button shows as running; pressing it again (or disabling)
   * stops it.
   */
  private static final class TestModeOnly extends Command {
    private final Command tune;
    private final String statusKey;

    TestModeOnly(Command tune) {
      this(tune, "Tuning/Status");
    }

    /** {@code statusKey}: the dashboard text that explains a refused press. */
    TestModeOnly(Command tune, String statusKey) {
      this.tune = tune;
      this.statusKey = statusKey;
      setName(tune.getName());
    }

    // Runs while disabled too, so a press then still explains why nothing happens.
    @Override
    public boolean runsWhenDisabled() {
      return true;
    }

    @Override
    public void initialize() {
      if (DriverStation.isTest() && DriverStation.isEnabled()) {
        CommandScheduler.getInstance().schedule(tune);
        return;
      }
      String text = DriverStation.isTest()
          ? "Tuning needs the robot enabled: enable it in Test mode, then press " + tune.getName() + " again."
          : "Tuning only works in Test mode: select Test in the Driver Station, enable, then press "
              + tune.getName() + " again.";
      SmartDashboard.putString(statusKey, text);
      System.out.println("[Tuning] " + text);
    }

    @Override
    public boolean isFinished() {
      return !tune.isScheduled();
    }

    @Override
    public void end(boolean interrupted) {
      if (interrupted) {
        tune.cancel();
      }
    }
  }

  // Dashboard buttons (Elastic Tuning tab), Test mode only. Package-private for
  // tests.
  final Command tuneAutoAim = new TestModeOnly(new TuneTurning(false));
  final Command tuneQuickTurn = new TestModeOnly(new TuneTurning(true));
  // Elastic QuestNav tab, Test mode only: spins the robot in place and measures
  // the headset's mount X/Y.
  final Command calibrateQuestMount = new TestModeOnly(
      new QuestMountCalibrationCommand(questNav, drivebase), QuestMountCalibrationCommand.STATUS_KEY);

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
   * Runs {@code action} once right away, then, if the button is still held after
   * Constants.TOP_SPEED_REPEAT_DELAY, again every
   * Constants.TOP_SPEED_REPEAT_SECONDS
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

  /**
   * How far open the left trigger asks the trapdoor to be, 0 to 1: the driver's
   * or the
   * enabled operator's, whichever is pressed further. Just past the deadband is 0
   * (barely
   * open), fully pressed is 1.
   */
  /**
   * A trigger's value, 0 if the controller on that port can't have triggers. Only
   * a pad that
   * reports the full Xbox layout (6 axes: triggers on 2 and 3) has them. A plain
   * gamepad
   * reports 4 axes with its right stick on axis 3, which an Xbox controller reads
   * as the
   * right trigger, so without this check moving that stick would press the
   * trigger.
   */
  private static double leftOrRightTrigger(CommandXboxController c, boolean left) {
    if (DriverStation.getStickAxisCount(c.getHID().getPort()) < 6) {
      return 0.0;
    }
    return left ? c.getLeftTriggerAxis() : c.getRightTriggerAxis();
  }

  double trapdoorTriggerFraction() {
    double axis = leftOrRightTrigger(driverXbox, true);
    if (operatorEnabled) {
      axis = Math.max(axis, leftOrRightTrigger(opXbox, true));
    }
    double deadband = Constants.TrapDoor.kTriggerDeadband;
    return MathUtil.clamp((axis - deadband) / (1 - deadband), 0, 1);
  }

  private static final String NO_AUTO = "None";
  private static final String TEST_START_KEY = "Auto/Test Start Anywhere";
  private static final String LAST_AUTO_KEY = "Auto/Last Selected";
  private static final String KEEP_RUNNING_KEY = "Auto/Keep Running Scenarios";
  private SendableChooser<String> autoChooser;
  private final DriverPather pather = new DriverPather(drivebase, driverXbox.getHID(),
      () -> {
        headingWasReset();
        headingHold.release(Timer.getFPGATimestamp());
        stopPathAutoAim();
      });

  public RobotContainer() {
    // Named commands first: the chooser loads every auto, and an auto needs them
    // registered.
    NamedCommands.registerCommand("Auto Aim", aimAtHubCommand());
    NamedCommands.registerCommand("Stop Auto Aim", stopAimAtHubCommand());
    // Holds auto names, not commands: every start builds a fresh auto (see
    // startAutoCommand).
    autoChooser = new SendableChooser<>();
    autoChooser.addOption(NO_AUTO, NO_AUTO);
    var autoNames = AutoBuilder.getAllAutoNames();
    for (String name : autoNames) {
      autoChooser.addOption(name, name);
      if (RobotBase.isReal() && drivebase.pathConfig() != null) {
        // Load the paths and their ideal trajectories before the periodic loop starts.
        // A fresh auto command is still built with the current alliance when enabled.
        try {
          for (var path : PathPlannerAuto.getPathGroupFromAutoFile(name)) {
            path.getIdealTrajectory(drivebase.pathConfig());
          }
        } catch (Exception e) {
          DriverStation.reportWarning("Couldn't preload auto " + name + ": " + e, false);
        }
      }
    }
    // Fresh installations start on None. Restore a valid choice saved by the dashboard.
    String defaultAuto = AutoStart.rememberedAuto(
        SmartDashboard.getString(LAST_AUTO_KEY, NO_AUTO), autoNames, NO_AUTO, NO_AUTO);
    SmartDashboard.putString(LAST_AUTO_KEY, defaultAuto);
    SmartDashboard.setPersistent(LAST_AUTO_KEY);
    autoChooser.setDefaultOption(defaultAuto, defaultAuto);
    autoChooser.onChange(name -> SmartDashboard.putString(LAST_AUTO_KEY, name));
    SmartDashboard.putData("Auto Chooser", autoChooser);
    // Persistent: the switch keeps its setting across restarts (saved in
    // networktables.json).
    // Safe to leave on: it does nothing when FMS is attached.
    SmartDashboard.setDefaultBoolean(TEST_START_KEY, false);
    SmartDashboard.setPersistent(TEST_START_KEY);
    SmartDashboard.putData("Auto/Run Auto From Here", Commands.either(
        startAutoCommand(),
        Commands.runOnce(() -> SmartDashboard.putString("Auto/Start Status",
            "Turn on Test Start Anywhere first (and not on the field).")),
        this::testStartEnabled).withName("Run Auto From Here"));
    SmartDashboard.putString("Auto/Start Status", "Waiting for the auto to start");
    if (RobotBase.isSimulation()) {
      SmartDashboard.putData("Auto/Run Scenarios", scenarioCommand());
      SmartDashboard.putString("Auto/Scenario", "Press Run Scenarios to watch the hard starts");
    }
    configureBindings();
    // Every pose or gyro reset also tells the headset where the robot is, so its
    // readings
    // don't pull the pose back to where it was before the reset.
    drivebase.onPoseReset(questNav::setRobotPose);
    drivebase.setXLocked(false); // also publishes the Locked tile
    SmartDashboard.putBoolean("Drive/Speed", true);
    SmartDashboard.putBoolean("Operator/Enabled", operatorEnabled);
    // Update Operator/Overridden every loop, even while disabled. Bound to the
    // scheduler's button loop (not a command), so Robot's cancelAll() can't stop
    // it.
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::updateTurnRate); // first: others use it
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::updateOperatorStatus);
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::updateAimStatus);
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::updateLeds);
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::updateTurnTuningBoxes);
    SmartDashboard.putData("Tuning/Tune Auto Aim", tuneAutoAim);
    SmartDashboard.putData("Tuning/Tune Quick Turn", tuneQuickTurn);
    SmartDashboard.putData("QuestNav/Calibrate Mount", calibrateQuestMount);
    SmartDashboard.putString("Tuning/Status",
        "In Test mode (enabled, 1 m clear), press Tune Auto Aim or Tune Quick Turn.");
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::forgetQuickTurnWhileDisabled);
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::updateQuickTurnPress);
    DriverStation.silenceJoystickConnectionWarning(true);
  }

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

    // Sticks drive, with auto aim and the quick turn (driveWithHubAim). Sim and
    // real robot.
    drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity);

    if (Robot.isSimulation()) {
      CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::updateSimDriveInputs);
      Pose2d target = new Pose2d(new Translation2d(1, 4),
          Rotation2d.fromDegrees(90));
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
      // Start (+ on a Switch controller): put the robot in the middle of your
      // alliance zone,
      // on the hub's line, facing the hub.
      driverXbox.start().onTrue(resettingHeading(() -> drivebase.resetOdometry(zoneCenterPose())));
      // X: pretend a camera saw the robot at (3, 3) facing 65 degrees. Sim only,
      // since on the real robot it would throw off the robot's position.
      // Hold X for FAKE_VISION_CLEAR_HOLD_SECONDS: remove all fake readings,
      // including
      // the one this press added. (Keyboard: C is X when the keyboard drives.)
      driverXbox.x().onTrue(resettingHeading(drivebase::addFakeVisionReading));
      driverXbox.x().debounce(Constants.FAKE_VISION_CLEAR_HOLD_SECONDS)
          .onTrue(resettingHeading(drivebase::removeFakeVisionReadings));
      // Warning on the dashboard while fake readings are moving the robot's position.
      CommandScheduler.getInstance().getDefaultButtonLoop()
          .bind(() -> fakeVisionAlert.set(drivebase.hasFakeVision()));
    }
    // When the driver station first says the alliance, and when it changes: in the
    // sim
    // (the bridge app's Alliance Station) move to that origin corner; on the real
    // robot,
    // while disabled, zero the heading for it like tapping A. See
    // followAllianceChange.
    CommandScheduler.getInstance().getDefaultButtonLoop().bind(this::followAllianceChange);
    // Two sets of buttons: Test mode's and everything else's. Each is polled only
    // while the Driver
    // Station is in its mode, so switching modes switches the buttons (no robot
    // restart needed).
    EventLoop testLoop = new EventLoop();
    EventLoop teleopLoop = new EventLoop();
    CommandScheduler.getInstance().getDefaultButtonLoop()
        .bind(() -> (DriverStation.isTest() ? testLoop : teleopLoop).poll());
    {
      driverXbox.x(testLoop).whileTrue(Commands.runOnce(drivebase::lock, drivebase).repeatedly());
      driverXbox.y(testLoop).whileTrue(drivebase.driveToDistanceCommand(1.0, 0.2));
      driverXbox.start(testLoop).onTrue((Commands.runOnce(drivebase::zeroGyro)));
      driverXbox.back(testLoop).whileTrue(drivebase.centerModulesCommand());
      driverXbox.rightBumper(testLoop).onTrue(Commands.none());
    }
    {
      driverXbox.y(teleopLoop)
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
      // holds that heading, and the next press turns on from there. The left stick
      // still
      // drives; moving the right stick or starting auto aim stops it.
      // Down-left and down-right count too: a quick press often lands on a diagonal.
      new Trigger(teleopLoop, () -> {
        int pov = driverXbox.getHID().getPOV();
        return pov == 135 || pov == 180 || pov == 225;
      }).onTrue(Commands.runOnce(this::quickTurnPressed));

      // D-pad left/right: top speed down/up to the next whole TOP_SPEED_STEP_FEET (1
      // ft/s).
      // Hold to keep stepping: after TOP_SPEED_REPEAT_DELAY, every
      // TOP_SPEED_REPEAT_SECONDS.
      // Shown as Max Speed on the dashboard.
      driverXbox.pov(0, 270, teleopLoop).whileTrue(repeatWhileHeld(
          () -> drivebase.adjustTopSpeed(-Constants.TOP_SPEED_STEP_FEET)));
      driverXbox.pov(0, 90, teleopLoop).whileTrue(repeatWhileHeld(
          () -> drivebase.adjustTopSpeed(Constants.TOP_SPEED_STEP_FEET)));

      // Left trigger (driver, or operator when enabled) runs the trapdoor:
      // - Press and hold: open as far as the trigger is pressed (half pressed = half
      // open, fully pressed = fully open), following the trigger; close on release.
      // If both are held, the one pressed further wins.
      // - Driver left bumper: toggles agitating, shaking the trapdoor a little toward
      // closed and back to knock a stuck item out. It keeps going until stopped.
      // The left trigger doesn't affect it; when it stops, the trapdoor stays open if
      // a left trigger is held and closes otherwise.
      // Turning the operator off while they hold it counts as a release.
      Trigger driverTrapdoor = new Trigger(teleopLoop,
          () -> leftOrRightTrigger(driverXbox, true) > Constants.TrapDoor.kTriggerDeadband);
      Trigger operatorTrapdoor = new Trigger(teleopLoop,
          () -> leftOrRightTrigger(opXbox, true) > Constants.TrapDoor.kTriggerDeadband)
          .and(() -> operatorEnabled);
      Trigger trapdoorHeld = driverTrapdoor.or(operatorTrapdoor);
      Command agitate = OpenTrapDoor.agitate(trapdoorHeld);
      driverXbox.leftBumper(teleopLoop).onTrue(Commands.runOnce(() -> {
        if (agitate.isScheduled()) {
          agitate.cancel();
        } else {
          CommandScheduler.getInstance().schedule(agitate);
        }
      }));
      // While held (and not agitating), follow the trigger. Every loop, after the
      // press/release bindings above. Not while disabled: the door can't move then,
      // and
      // a setpoint changed while disabled would make it jump on enable.
      teleopLoop.bind(() -> {
        if (trapdoorHeld.getAsBoolean() && !agitate.isScheduled() && DriverStation.isEnabled()) {
          OpenTrapDoor.openFraction(trapdoorTriggerFraction());
        }
      });
      // Runs while disabled too: a release while disabled must still close it, or the
      // trapdoor would stay told to be open and swing open when the robot is enabled.
      trapdoorHeld.onFalse(Commands.runOnce(() -> {
        // While agitating, releasing the trigger doesn't stop it.
        if (!agitate.isScheduled()) {
          OpenTrapDoor.reachSetpoint(Constants.TrapDoor.kClosedPosition);
        }
      }).ignoringDisable(true));
      // Operator right trigger (when enabled) agitates while held, like left trigger
      // opens while held. On release it stops, and the trapdoor closes unless a left
      // trigger is held.
      new Trigger(teleopLoop, () -> leftOrRightTrigger(opXbox, false) > 0.5).and(() -> operatorEnabled)
          .onTrue(Commands.runOnce(() -> {
            if (!agitate.isScheduled()) {
              CommandScheduler.getInstance().schedule(agitate);
            }
          }))
          .onFalse(Commands.runOnce(agitate::cancel));
      // Zero facing away from the driver. On red alliance that is 180 degrees,
      // so plain zeroGyro() would flip field-relative driving.
      // Also drops any heading the D-pad quick turn was holding, so the robot stays
      // facing where it is instead of turning back.
      driverXbox.a(teleopLoop).onTrue(resettingHeading(drivebase::zeroGyroWithAlliance));
      // Hold A for RESET_POSE_HOLD_SECONDS: also move to your alliance's origin
      // corner
      // (originCornerPose). In the sim the robot teleports there; on the real robot
      // only
      // the code's position changes, so put the robot in that corner first.
      driverXbox.a(teleopLoop).debounce(Constants.RESET_POSE_HOLD_SECONDS).onTrue(resettingHeading(
          () -> drivebase.resetOdometry(originCornerPose())));
      driverXbox.start(teleopLoop).whileTrue(Commands.none());
      // Back (- on a Switch controller): toggle pose-only driving, to fix the robot's
      // position by hand when it's lost (no AprilTags to correct it). The wheels stay
      // stopped and the sticks slide and turn only the position on the field: line
      // the
      // robot on the Field tile up with where it really is, then press Back again to
      // drive
      // normally from there. In the sim it drives normally (there's no real robot to
      // line
      // up with). No keyboard key.
      driverXbox.back(teleopLoop).onTrue(Commands.runOnce(() -> {
        drivebase.setPoseOnly(!drivebase.isPoseOnly());
        poseOnlyAlert.set(drivebase.isPoseOnly());
      }));
      // Toggle the whole operator controller on/off (driving and trapdoor).
      driverXbox.pov(0, 0, teleopLoop).onTrue(Commands.runOnce(() -> {
        operatorEnabled = !operatorEnabled;
        SmartDashboard.putBoolean("Operator/Enabled", operatorEnabled);
      }));
      // Defense lock (toggle): turn the wheels into an X and hold them so other
      // robots
      // can't push this one. Press again to unlock: the wheels straighten and the
      // sticks
      // drive again. While locked, this command owns the drivebase, so the sticks do
      // nothing.
      // Xbox B = right face button (A on a Switch controller).
      // Disabling while locked ends this command, but the lock is remembered: the
      // wheels
      // stay in the X (the motors are off) and the tile keeps showing Locked until
      // the
      // motors coast 10 s later (setMotorBrake). The next teleop enable locks again.
      xLock = Commands.run(drivebase::lock, drivebase)
          .beforeStarting(() -> drivebase.setXLocked(true))
          .finallyDo(() -> {
            if (DriverStation.isDisabled()) {
              relockOnEnable = true;
            } else {
              drivebase.straightenWheels();
              drivebase.setXLocked(false);
            }
          })
          .withName("X lock");
      driverXbox.b(teleopLoop).toggleOnTrue(xLock);
      RobotModeTriggers.teleop().onTrue(Commands.runOnce(() -> {
        if (relockOnEnable) {
          relockOnEnable = false;
          CommandScheduler.getInstance().schedule(xLock);
        }
      }));
      CommandScheduler.getInstance().getDefaultButtonLoop().bind(pather::poll);
    }
    // Operator bindings: joystick drive (through activeDriveController) and
    // trapdoor (left trigger, bound above together with the driver's).

    // When autonomous starts, forget any quick turn so it can't turn the robot back
    // afterward.
    // The gyro is not zeroed here: the auto sets the starting pose (heading
    // included) itself.
    RobotModeTriggers.autonomous().onTrue(Commands.runOnce(this::headingWasReset));
    // On disable, ask the drive for zero speed. The real robot's motors cut out by
    // themselves, but the sim keeps running them at the last request, so a stick
    // held while
    // disabling kept the sim robot driving.
    RobotModeTriggers.disabled().onTrue(Commands.runOnce(() -> drivebase.drive(new ChassisSpeeds()))
        .ignoringDisable(true));
  }

  /**
   * What Robot runs every time autonomous is enabled, so change the auto while
   * disabled and it
   * applies at the next enable. It resets the pose to the auto's start if the
   * auto has Reset
   * Odometry checked in PathPlanner, then runs it (see
   * {@link #startAutoCommand}).
   *
   * <p>
   * With Test Start Anywhere on it runs nothing: you drive the robot, then press
   * Run Auto
   * From Here to start the auto from where it is.
   */
  public Command getAutonomousCommand() {
    if (testStartEnabled()) {
      SmartDashboard.putString("Auto/Start Status",
          "Test Start Anywhere is on: drive the robot, then press Run Auto From Here");
      return null;
    }
    return startAutoCommand();
  }

  /**
   * The test switch on the Autonomous tab; never counts on the field (FMS
   * attached).
   */
  private boolean testStartEnabled() {
    return !DriverStation.isFMSAttached() && SmartDashboard.getBoolean(TEST_START_KEY, false);
  }

  /**
   * The chosen auto, started from wherever the robot is. Built when it starts
   * (not before)
   * so it knows the alliance, and fresh each time since a command can't be reused
   * after it
   * has been put inside another.
   *
   * <p>
   * The auto does not reset the pose to its first point (resetOdom is off in
   * PathPlanner),
   * so a robot that is not on the start either rejoins the path (within the
   * margin in
   * {@link Constants.AutoStart}) or first drives to the start (farther off). In
   * the sim, with
   * Test Start Anywhere off, the robot is placed on the start as a person would;
   * with it on,
   * the robot stays where it is, so the correction can be tested.
   */
  Command startAutoCommand() {
    return Commands.defer(this::buildAuto, Set.of(drivebase)).withName("Auto");
  }

  /** The auto may start only when the correction actually reaches the join. */
  private Command driveToStart(String name, Pose2d start, Command auto) {
    try {
      return new RouteDrive(drivebase, start, travelOf(name),
          text -> SmartDashboard.putString("Auto/Start Status", text)).thenRun(auto);
    } catch (Exception e) {
      DriverStation.reportWarning("Couldn't read the start of " + name + ": " + e, false);
      SmartDashboard.putString("Auto/Start Status", "Missing start direction · stopped");
      return Commands.runOnce(() -> drivebase.drive(new ChassisSpeeds()), drivebase);
    }
  }

  /**
   * The way the auto leaves its start (in the sim, scenarios may use another
   * auto's).
   */
  private Rotation2d travelOf(String autoName) throws Exception {
    if (RobotBase.isSimulation() && AutoScenarios.goal != null) {
      return Rotation2d.fromDegrees(AutoScenarios.goal.travelDeg());
    }
    var first = PathPlannerAuto.getPathGroupFromAutoFile(autoName).get(0);
    return AutoBuilder.shouldFlip()
        ? FlippingUtil.flipFieldRotation(first.getInitialHeading())
        : first.getInitialHeading();
  }

  /**
   * Sim only: runs the hard situations from {@link AutoScenarios} one after
   * another with the
   * chosen auto: puts the robot on each spot, drives it to the auto's start, and
   * says how it
   * went. Watch it on the Field widget; results are in Auto/Scenario and
   * Auto/Scenario Results.
   */
  Command scenarioCommand() {
    var fixedSpots = AutoScenarios.spots();
    int total = fixedSpots.size() + AutoScenarios.randomCount();
    // this pass's spots: the fixed ones, then new made-up ones each pass (filled in
    // at the pass start)
    var spots = new java.util.ArrayList<AutoScenarios.Spot>(fixedSpots);
    for (int i = fixedSpots.size(); i < total; i++) {
      spots.add(new AutoScenarios.Spot("Random", 8, 4, 0));
    }
    var run = new AutoScenarios.Run();
    var lines = new java.util.ArrayList<String>();
    var report = new java.util.ArrayList<java.util.Map<String, Object>>();
    var reportFile = java.nio.file.Path.of("tools", "scenario-report", "data.json");
    boolean[] previousToggle = { false };
    int[] scenarioCycles = { 0 };
    int[] pass = { 0 };
    String[] currentLabel = { "" };
    boolean[] stop = { false };
    var controlFile = java.nio.file.Path.of("tools", "scenario-report", "control.json");
    var steps = new java.util.ArrayList<Command>();
    SmartDashboard.putBoolean(KEEP_RUNNING_KEY, SmartDashboard.getBoolean(KEEP_RUNNING_KEY, false));
    steps.add(Commands.runOnce(() -> {
      pass[0]++;
      AutoScenarios.goal = AutoScenarios.goalForPass(pass[0]);
      // Pass 1 is the chosen auto; later passes each use one of the made-up starts on
      // the starting line.
      var testAutos = new java.util.ArrayList<String>();
      for (String n : AutoBuilder.getAllAutoNames()) {
        if (n.startsWith(AutoScenarios.TEST_AUTO_PREFIX)) {
          testAutos.add(n);
        }
      }
      java.util.Collections.sort(testAutos);
      AutoScenarios.autoOverride = AutoScenarios.forcedAuto() != null ? AutoScenarios.forcedAuto()
          : (pass[0] > 1 && !testAutos.isEmpty() && AutoScenarios.ROTATE_AUTOS)
              ? testAutos.get((pass[0] - 2) % testAutos.size())
              : null;
      var made = AutoScenarios.randomSpots(pass[0]);
      for (int k = 0; k < made.size(); k++) {
        spots.set(fixedSpots.size() + k, made.get(k));
      }
      lines.clear();
      report.clear();
      AutoScenarios.writeReport(reportFile, "Pass " + pass[0] + ": starting", report, null, total);
      if (pass[0] == 1) {
        previousToggle[0] = SmartDashboard.getBoolean(TEST_START_KEY, false);
      }
      SmartDashboard.putBoolean(TEST_START_KEY, true);
      SmartDashboard.putString("Auto/Scenario Results", "");
    }));
    for (int i = 0; i < total; i++) {
      final int index = i;
      steps.add(Commands.runOnce(() -> {
        var spot = spots.get(index);
        String label = (index + 1) + "/" + total + " " + spot.name();
        currentLabel[0] = label;
        SmartDashboard.putString("Auto/Scenario", label);
        try {
          String name = selectedAuto();
          var auto = new PathPlannerAuto(name);
          Pose2d start = AutoScenarios.goal != null ? AutoScenarios.goal.pose() : AutoStart.startPose(auto);
          Rotation2d travel = travelOf(name);
          run.goalName = AutoScenarios.goal != null ? AutoScenarios.goal.name()
              : (AutoScenarios.autoOverride != null ? AutoScenarios.autoOverride : "the auto's start");
          drivebase.resetOdometry(AutoScenarios.pose(spot));
          drivebase.zeroSimVelocity();
          scenarioCycles[0] = 0;
          headingWasReset();
          run.reset(start.getTranslation(), new Translation2d(1, 0).rotateBy(travel),
              AvoidObstacles.gap(AutoScenarios.pose(spot).getTranslation()));
          run.driveMeters = AutoScenarios.pose(spot).getTranslation().getDistance(start.getTranslation());
        } catch (Exception e) {
          DriverStation.reportWarning("Scenario setup failed: " + e, false);
        }
      }));
      steps.add(Commands.waitSeconds(0.6));
      steps.add(Commands.deadline(
          Commands.waitUntil(() -> run.arrived).withTimeout(AutoScenarios.MAX_SECONDS),
          Commands.defer(() -> AutoScenarios.goal == null ? startAutoCommand() : goalCommand(), Set.of(drivebase)),
          Commands.run(() -> {
            var p = drivebase.getPose();
            var v = drivebase.getFieldVelocity();
            run.sample(0.02, p.getTranslation(), new Translation2d(v.vxMetersPerSecond, v.vyMetersPerSecond),
                p.getRotation().getRadians(), drivebase.getLastCommandedSpeed(), drivebase.getLastAvoidChange());
            if (++scenarioCycles[0] % 10 == 0) { // live, for the report page
              AutoScenarios.writeReport(reportFile, "Pass " + pass[0] + ": " + currentLabel[0], report,
                  AutoScenarios.entry(spots.get(index), run, false), total);
            }
          })));
      steps.add(Commands.runOnce(() -> {
        var spot = spots.get(index);
        String line = run.summary(spot);
        lines.add(line);
        System.out.println("[Scenario] " + line);
        SmartDashboard.putString("Auto/Scenario Results", AutoScenarios.all(lines));
        report.add(AutoScenarios.entry(spot, run, true));
        AutoScenarios.writeReport(reportFile, "Pass " + pass[0] + ": " + currentLabel[0] + " done", report, null,
            total);
      }));
    }
    steps.add(Commands.runOnce(() -> {
      long bad = lines.stream().filter(l -> !l.contains(": OK ")).count();
      boolean again = AutoScenarios.keepRunning(controlFile, SmartDashboard.getBoolean(KEEP_RUNNING_KEY, false));
      stop[0] = !again;
      AutoScenarios.saveResults(java.nio.file.Path.of("tools", "scenario-report", "results"), pass[0], report);
      String done = "Pass " + pass[0] + " done: " + (lines.size() - bad) + " ok, " + bad
          + " not ok of " + lines.size() + (again ? " (running again)" : "");
      SmartDashboard.putString("Auto/Scenario", done);
      AutoScenarios.writeReport(reportFile, done, report, null, total);
    }));
    steps.add(Commands.waitSeconds(1.5)); // a moment to read the result before the next pass
    return Commands.sequence(steps.toArray(new Command[0]))
        .repeatedly()
        .until(() -> stop[0])
        .beforeStarting(() -> {
          pass[0] = 0;
          stop[0] = false;
        })
        .finallyDo(() -> {
          AutoScenarios.goal = null;
          AutoScenarios.autoOverride = null;
          SmartDashboard.putBoolean(TEST_START_KEY, previousToggle[0]);
        })
        .withName("Run Scenarios");
  }

  /**
   * Sim only: drives to the scenario goal, then leaves it in a straight line,
   * like an auto would.
   */
  private Command goalCommand() {
    Pose2d goal = AutoScenarios.goal.pose();
    var out = new Pose2d(goal.getTranslation().plus(new Translation2d(3.0, goal.getRotation())), goal.getRotation());
    var leave = new com.pathplanner.lib.path.PathPlannerPath(
        com.pathplanner.lib.path.PathPlannerPath.waypointsFromPoses(java.util.List.of(goal, out)),
        drivebase.startConstraints(),
        null, new com.pathplanner.lib.path.GoalEndState(0, goal.getRotation()));
    leave.preventFlipping = true;
    return driveToStart("scenario goal", goal, drivebase.followPath(leave));
  }

  /**
   * The chosen auto (in the sim, scenario passes may use one of the made-up
   * starts instead).
   */
  private String selectedAuto() {
    if (RobotBase.isSimulation() && AutoScenarios.autoOverride != null) {
      return AutoScenarios.autoOverride;
    }
    return autoChooser.getSelected();
  }

  private Command buildAuto() {
    String name = selectedAuto();
    if (name == null || NO_AUTO.equals(name)) {
      SmartDashboard.putString("Auto/Start Status", "No auto selected");
      return Commands.none();
    }
    drivebase.setPathPlannerMayResetPose(!testStartEnabled());
    PathPlannerAuto auto = new PathPlannerAuto(name);
    Pose2d start = AutoStart.startPose(auto);
    if (start == null) {
      SmartDashboard.putString("Auto/Start Status", "Auto has no start pose: running it as is");
      return auto;
    }
    // Test Start Anywhere on: nothing moves the robot's pose, not even an auto with
    // Reset
    // Odometry checked (PathPlanner's own reset as the auto begins is switched off
    // too).
    boolean testing = testStartEnabled();
    drivebase.setPathPlannerMayResetPose(!testing);
    // Reset Odometry checked on the auto: it says the robot is on its start, so the
    // pose is set
    // there (PathPlanner would do the same as the auto begins). In the sim, with
    // the test switch
    // off, the robot is also placed on the start as a person would.
    boolean boxChecked = AutoStart.resetsOdometry(name);
    if (!testing && (boxChecked || RobotBase.isSimulation())) {
      drivebase.resetOdometry(start);
      drivebase.zeroSimVelocity();
      headingWasReset();
    }
    Pose2d now = drivebase.getPose();
    double meters = AutoStart.offsetMeters(now, start);
    double degrees = AutoStart.offsetDegrees(now, start);
    SmartDashboard.putNumber("Auto/Start Offset (m)", round(meters, 2));
    SmartDashboard.putNumber("Auto/Start Offset (deg)", round(degrees, 1));
    String off = String.format("%.2f m, %.0f deg off the start", meters, degrees);
    switch (AutoStart.plan(now, start, testing)) {
      case DRIVE_TO_START:
        SmartDashboard.putString("Auto/Start Status", off + ": driving to the start first");
        return driveToStart(name, start, auto);
      case RESET_TO_START:
        SmartDashboard.putString("Auto/Start Status",
            off + ": too far, so the pose is probably wrong. Reset it to the start");
        drivebase.resetOdometry(start);
        headingWasReset();
        return auto;
      default:
        SmartDashboard.putString("Auto/Start Status", boxChecked && !testing
            ? "Reset Odometry is checked: pose set to the start, running"
            : off + ": running, rejoins the path");
        return auto;
    }
  }

  public void setMotorBrake(boolean brake) {
    drivebase.setMotorBrake(brake);
    if (!brake && relockOnEnable) {
      // Coasting: the X lock is released (the wheels can be pushed and turned by
      // hand)
      // until the next teleop enable puts it back.
      drivebase.setXLocked(false);
    }
  }

  // The B-button X lock (null in test-mode bindings), and whether a disable
  // interrupted it
  // so the next teleop enable locks again.
  private Command xLock;
  private boolean relockOnEnable = false;
}
