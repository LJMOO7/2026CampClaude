package frc.robot.pather;

import static frc.robot.subsystems.drive.SwerveSubsystem.DriveState.*;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.RobotHarness;
import frc.robot.subsystems.drive.DriveAction;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.subsystems.drive.SwerveSubsystem.DriveState;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Exercise transitions through the same buttons, drive ownership and physics used in sim. */
class DriveStateTest {
  private static final Pose2d START = new Pose2d(2, 2, Rotation2d.kZero);
  private static final Pose2d TARGET = new Pose2d(3.3, 2, Rotation2d.kZero);
  private static SwerveSubsystem drive;
  private static XboxControllerSim pad;
  private static DoubleArrayPublisher picks;

  @BeforeAll
  static void startRobot() {
    RobotHarness.start();
    drive = RobotHarness.drive();
    pad = RobotHarness.driver;
    picks = NetworkTableInstance.getDefault().getDoubleArrayTopic("/SmartDashboard/Pather/Request")
        .publish(PubSubOption.keepDuplicates(true));
  }

  private static void tick(int count) {
    RobotHarness.step(count);
  }

  @BeforeEach
  void reset() {
    RobotHarness.stopEverything();
    picks.set(new double[0]);
    tick(3);
    RobotHarness.mode(RobotHarness.Mode.TELEOP);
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

  /** Starts a trip and stops at the first loop of its final approach. */
  private void startSettling() {
    startTrip();
    for (int i = 0; i < 200 && drive.currentState() != DRIVE_TO_POINT; i++) tick(1);
    settling();
  }

  private void settling() {
    assertEquals(PATHER_TRIP, drive.wantedState());
    assertEquals(DRIVE_TO_POINT, drive.currentState());
  }

  private static double requestedVx() {
    return swervelib.telemetry.SwerveDriveTelemetry.desiredChassisSpeedsObj.vxMetersPerSecond;
  }

  @Test
  void settlingAtAPointOwnsTheDriveUntilInterrupted() {
    pressDown();
    startSettling();
    pad.setRightTriggerAxis(1);
    pressDown();
    settling();
    pad.setBButton(true);
    tick(2);
    state(X_LOCK);
    assertFalse(SmartDashboard.getBoolean("Pather/Active", true));
  }

  @Test
  void aTripWaitsForWhateverElseHasTheDrive() {
    var other = new DriveAction() {
      @Override public String name() { return "Something else"; }
      @Override public void start() {}
      @Override public void update() {}
      @Override public boolean done() { return false; }
      @Override public void end(boolean interrupted) {}
    };
    assertTrue(drive.control().request(other));
    picks.set(new double[] {3, 1});
    tick(1);
    pad.setRightBumperButton(true);
    tick(1);
    assertEquals("Drive is busy: Something else", SmartDashboard.getString("Pather/Status", ""));
    assertTrue(drive.control().isRunning(other));
    pad.setBButton(true);
    tick(2);
    state(X_LOCK);
    assertFalse(drive.control().isRunning(other));
  }

  @Test
  void aPointAddedWhileSettlingSkipsThatLoopsSettlingRequest() {
    startSettling();
    drive.driveFieldOriented(new edu.wpi.first.math.kinematics.ChassisSpeeds(3.6, 0, 0));
    picks.set(new double[] {5, 2});
    tick(1);
    state(PATHER_TRIP);
    assertEquals(3.6, requestedVx(), 1e-6,
        "the hand-off must preserve the previous request instead of emitting a slow settling tick");
  }

  @Test
  void settlingReturnsToTheTripForTheNextLegAndDisableStopsBoth() {
    startSettling();
    tick(1);
    settling();
    assertTrue(requestedVx() > 0.1);
    picks.set(new double[] {5, 2});
    tick(6);
    state(PATHER_TRIP);
    assertTrue(SmartDashboard.getBoolean("Pather/Active", false));
    RobotHarness.mode(RobotHarness.Mode.DISABLED);
    tick(2);
    state(DRIVING);
    assertFalse(SmartDashboard.getBoolean("Pather/Active", true));
  }

  @Test
  void settlingCanBeCanceledAndATripDoesNotOverridePoseOnly() {
    startSettling();
    drive.setPoseOnly(true);
    tick(2);
    assertFalse(SmartDashboard.getBoolean("Pather/Active", true));
    state(POSE_ONLY);
    assertFalse(drive.control().requestTrip(new RouteDrive(drive, TARGET, text -> {})));
    tick(2);
    state(POSE_ONLY);
    assertNull(drive.control().actionName());
  }
}
