package frc.robot.pathing;

import static frc.robot.subsystems.drive.SwerveSubsystem.DriveState.*;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotContainer;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.subsystems.drive.SwerveSubsystem.DriveState;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Exercise transitions through the same button loop, command requirements and physics used in sim. */
class DriveStateTest {
  private static final CommandScheduler scheduler = CommandScheduler.getInstance();
  private static final Pose2d START = new Pose2d(2, 2, Rotation2d.kZero);
  private static final Pose2d TARGET = new Pose2d(3.3, 2, Rotation2d.kZero);
  private static SwerveSubsystem drive;
  private static XboxControllerSim pad;
  private static DoubleArrayPublisher picks;

  @BeforeAll
  static void startRobot() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.notifyNewData();
    drive = new RobotContainer().drivebase();
    pad = new XboxControllerSim(0);
    picks = NetworkTableInstance.getDefault().getDoubleArrayTopic("/SmartDashboard/Pather/Request")
        .publish(PubSubOption.keepDuplicates(true));
  }

  private static void tick(int count) {
    for (int i = 0; i < count; i++) {
      SimHooks.stepTiming(0.02);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      scheduler.run();
    }
  }

  @BeforeEach
  void reset() {
    scheduler.cancelAll();
    pad.setPOV(-1);
    pad.setRightBumperButton(false);
    pad.setRightTriggerAxis(0);
    pad.setRightX(0);
    pad.setLeftY(0);
    pad.setBButton(false);
    pad.setBackButton(false);
    drive.setPoseOnly(false);
    picks.set(new double[0]);
    DriverStationSim.setEnabled(false);
    tick(3);
    DriverStationSim.setEnabled(true);
    tick(3);
    drive.resetOdometry(START);
    drive.zeroSimVelocity();
    tick(15);
    state(DRIVING);
  }

  private void state(DriveState expected) {
    assertEquals(expected, drive.wantedState(), "wanted state");
    assertEquals(expected, drive.currentState(), "current state");
  }

  private void pressDown() {
    pad.setPOV(180);
    tick(1);
    pad.setPOV(-1);
    tick(1);
  }

  private void startTrip() {
    picks.set(new double[] {TARGET.getX(), TARGET.getY()});
    tick(2);
    pad.setRightBumperButton(true);
    tick(1);
    pad.setRightBumperButton(false);
    tick(1);
    assertTrue(SmartDashboard.getBoolean("Pather/Active", false));
    state(PATHER_TRIP);
  }

  @Test
  void quickTurnOwnsTheDoubleTapWindowAndYieldsToManualRotation() {
    pressDown();
    state(QUICK_TURN);
    assertEquals(0, drive.control().requestedTurnRate(), 1e-6);
    pad.setRightX(0.7);
    tick(1);
    state(DRIVING);
    pad.setRightX(0);
    tick(20);
    state(DRIVING);
    pressDown();
    pressDown();
    pad.setLeftY(-0.5);
    tick(3);
    state(QUICK_TURN);
    assertTrue(drive.control().requestedTurnRate() < 0, "clockwise while translating");
    pad.setRightX(-0.8);
    tick(1);
    state(DRIVING);
    assertTrue(drive.control().requestedTurnRate() > 0, "manual turn takes effect immediately");
  }

  @Test
  void inZoneAimTakesOverAndNeverResumesTheOldQuickTurn() {
    pressDown();
    tick(16);
    state(QUICK_TURN);
    pad.setRightTriggerAxis(1);
    pad.setRightX(0.9);
    tick(1);
    state(HUB_AIM);
    assertTrue(drive.control().requestedTurnRate() > 0, "aim wins over right stick");
    pressDown();
    state(HUB_AIM);
    pad.setRightX(0);
    pad.setRightTriggerAxis(0);
    tick(20);
    state(DRIVING);
    assertEquals(0, drive.control().requestedTurnRate(), 1e-6);
    pad.setRightTriggerAxis(1);
    tick(2);
    state(HUB_AIM);
    drive.resetOdometry(new Pose2d(8, 4, Rotation2d.kZero));
    tick(2);
    state(DRIVING);
  }

  @Test
  void tripReleasesHeadingIgnoresTurnRequestsAndYieldsToDriverStick() {
    pressDown();
    startTrip();
    pad.setRightTriggerAxis(1);
    pressDown();
    state(PATHER_TRIP);
    assertFalse(drive.control().isAiming());
    pad.setRightTriggerAxis(0);
    pad.setLeftY(-0.6);
    tick(2);
    state(DRIVING);
    pad.setLeftY(0);
    tick(20);
    state(DRIVING);
    assertFalse(SmartDashboard.getBoolean("Pather/Active", true));
    assertEquals(0, drive.control().requestedTurnRate(), 1e-6);
  }

  @Test
  void lockAndPoseOnlyPreemptTripsAndPreventRestarts() {
    pad.setRightTriggerAxis(1);
    tick(2);
    state(HUB_AIM);
    startTrip();
    pad.setBButton(true);
    tick(2);
    state(X_LOCK);
    pad.setBButton(false);
    pad.setRightBumperButton(true);
    pressDown();
    state(X_LOCK);
    assertFalse(SmartDashboard.getBoolean("Pather/Active", true));
    pad.setRightBumperButton(false);
    pad.setRightTriggerAxis(0);
    pad.setBButton(true);
    tick(2);
    pad.setBButton(false);
    state(DRIVING);
    startTrip();
    pad.setBackButton(true);
    tick(2);
    pad.setBackButton(false);
    state(POSE_ONLY);
    pad.setRightBumperButton(true);
    tick(2);
    state(POSE_ONLY);
    assertFalse(SmartDashboard.getBoolean("Pather/Active", true));
  }

  @Test
  void pointCorrectionOwnsTheDriveUntilInterruptedAndCannotLaunchAutoAfterward() {
    pressDown();
    boolean[] launched = {false};
    var correction = new RouteDrive(drive, TARGET, Rotation2d.kZero, ignored -> {})
        .thenRun(Commands.runOnce(() -> launched[0] = true));
    scheduler.schedule(correction);
    state(DRIVE_TO_POINT);
    pad.setRightTriggerAxis(1);
    pressDown();
    state(DRIVE_TO_POINT);
    picks.set(new double[] {3, 1});
    tick(1);
    pad.setRightBumperButton(true);
    tick(1);
    state(DRIVE_TO_POINT);
    pad.setBButton(true);
    tick(2);
    state(X_LOCK);
    assertFalse(correction.isScheduled());
    assertFalse(launched[0]);
  }

  @Test
  void appendedPointBypassesSettlingOutputBeforeTheFinishCheck() {
    boolean[] appended = {false};
    var approach = drive.control().settleAt(() -> TARGET, () -> appended[0]);
    var trip = drive.control().patherTrip(approach.andThen(Commands.idle(drive)));
    scheduler.schedule(trip);
    tick(1);
    assertEquals(DRIVE_TO_POINT, drive.currentState());
    drive.driveFieldOriented(new edu.wpi.first.math.kinematics.ChassisSpeeds(3.6, 0, 0));
    appended[0] = true;
    tick(1);
    state(PATHER_TRIP);
    assertEquals(3.6, swervelib.telemetry.SwerveDriveTelemetry.desiredChassisSpeedsObj.vxMetersPerSecond, 1e-6,
        "the hand-off must preserve the previous request instead of emitting a slow settling tick");
  }

  @Test
  void pointControlReturnsToTripForTheNextLegAndDisableStopsBoth() {
    var approach = drive.control().settleAt(() -> TARGET).withTimeout(0.1);
    var trip = drive.control().patherTrip(approach.andThen(Commands.idle(drive)));
    scheduler.schedule(trip);
    tick(2);
    assertEquals(PATHER_TRIP, drive.wantedState());
    assertEquals(DRIVE_TO_POINT, drive.currentState());
    assertTrue(swervelib.telemetry.SwerveDriveTelemetry.desiredChassisSpeedsObj.vxMetersPerSecond > 0.1);
    tick(6);
    state(PATHER_TRIP);
    DriverStationSim.setEnabled(false);
    tick(2);
    state(DRIVING);
    assertFalse(trip.isScheduled());
  }

  @Test
  void pathfindToPoseCanBeCanceledAndDoesNotOverridePoseOnly() {
    var point = drive.driveToPose(TARGET);
    scheduler.schedule(point);
    state(DRIVE_TO_POINT);
    drive.setPoseOnly(true);
    tick(2);
    assertFalse(point.isScheduled());
    state(POSE_ONLY);
    scheduler.schedule(drive.driveToPose(TARGET));
    tick(2);
    state(POSE_ONLY);
    assertSame(drive.getDefaultCommand(), drive.getCurrentCommand());
  }
}
