package frc.robot;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * The operator can't turn the robot while the driver's auto aim or quick turn is turning it,
 * and getting in the way doesn't stop either one. Drives the real robot code in the physics sim.
 */
class OperatorOverrideTest {
  static RobotContainer container;
  static SwerveSubsystem drive;
  static XboxControllerSim driver;
  static XboxControllerSim operator;

  static void setUp() throws Exception {
    if (container != null) return;
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    container = new RobotContainer();
    var f = RobotContainer.class.getDeclaredField("drivebase");
    f.setAccessible(true);
    drive = (SwerveSubsystem) f.get(container);
    drive.getSwerveDrive().stopOdometryThread();
    driver = new XboxControllerSim(0);
    operator = new XboxControllerSim(1);
    // A simulated controller's D-pad starts pointing up, and the driver's D-pad up turns the
    // operator off. Release it, then make sure the operator is on.
    driver.setPOV(-1);
    operator.setPOV(-1);
    for (int i = 0; i < 10; i++) step();
    var f2 = RobotContainer.class.getDeclaredField("operatorEnabled");
    f2.setAccessible(true);
    f2.setBoolean(container, true);
  }

  @AfterEach
  void release() {
    if (container == null) return;
    for (var c : new XboxControllerSim[] {driver, operator}) {
      c.setLeftX(0); c.setLeftY(0); c.setRightX(0); c.setRightY(0);
      c.setLeftTriggerAxis(0); c.setRightTriggerAxis(0); c.setPOV(-1);
    }
    drive.setPoseOnly(false);
    drive.simFollowsRealPose = true;
    drive.simRampSeconds = 0;
    for (int i = 0; i < 40; i++) step();
  }

  static void step() {
    SimHooks.stepTiming(0.02);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
    CommandScheduler.getInstance().run();
    drive.getSwerveDrive().updateOdometry();
  }

  static double aimErrorDeg() {
    Pose2d p = drive.getPose();
    double bearing = Constants.Field.BLUE_HUB.minus(p.getTranslation()).getAngle().getDegrees();
    return Math.IEEEremainder(bearing - p.getRotation().getDegrees(), 360);
  }

  static boolean overridden() {
    return SmartDashboard.getBoolean("Operator/Overridden", false);
  }

  /** Driver holds auto aim while the operator pushes the turn stick all the way. */
  @Test
  void operatorCannotTurnTheRobotWhileTheDriverAims() throws Exception {
    setUp();
    drive.simFollowsRealPose = false;
    drive.resetOdometry(new Pose2d(2.0, 0.8, Rotation2d.fromDegrees(90))); // in the zone, not facing the hub
    for (int i = 0; i < 5; i++) step();
    driver.setRightTriggerAxis(1);
    for (int i = 0; i < 100; i++) step(); // aims at the hub
    assertTrue(Math.abs(aimErrorDeg()) < 2, "aimed: " + aimErrorDeg());
    assertFalse(overridden(), "nothing overridden yet");

    operator.setRightX(1.0); // operator tries to turn
    double worst = 0;
    boolean sawOverridden = false;
    for (int i = 0; i < 150; i++) {
      step();
      worst = Math.max(worst, Math.abs(aimErrorDeg()));
      sawOverridden |= overridden();
    }
    System.out.printf("OVERRIDE aim: worst aim error while the operator pushes the turn stick = %.2f deg%n", worst);
    assertTrue(worst < 2, "aim holds on the hub while the operator pushes the turn stick: " + worst);
    assertTrue(sawOverridden, "Operator/Overridden is true while the operator's turn is ignored");
    assertFalse(SmartDashboard.getBoolean("Drive/Turn Blocked", false), "the robot wasn't stopped as blocked");

    // The operator still drives: left stick moves the robot while aim keeps turning it.
    Pose2d before = drive.getPose();
    operator.setLeftY(-0.6);
    for (int i = 0; i < 50; i++) step();
    double moved = drive.getPose().getTranslation().getDistance(before.getTranslation());
    System.out.printf("OVERRIDE aim: operator drove %.2f m while the driver aimed, aim error %.2f deg%n", moved, aimErrorDeg());
    assertTrue(moved > 0.3, "the operator can still drive: " + moved);
    assertTrue(Math.abs(aimErrorDeg()) < 4, "aim still on the hub while driving: " + aimErrorDeg());

    // Aim ends: the trigger is released, and now the operator's turn stick turns the robot.
    operator.setLeftY(0);
    driver.setRightTriggerAxis(0);
    for (int i = 0; i < 10; i++) step();
    double headingAtRelease = drive.getPose().getRotation().getDegrees();
    for (int i = 0; i < 50; i++) step();
    double turned = Math.abs(Rotation2d.fromDegrees(drive.getPose().getRotation().getDegrees() - headingAtRelease).getDegrees());
    System.out.printf("OVERRIDE aim: after the trigger is released the operator turned the robot %.1f deg%n", turned);
    assertTrue(turned > 20, "operator turning works again once aim stopped: " + turned);
    assertTrue(overridden() == false, "not overridden once aim stopped");
  }

  /** Driver's quick turn while the operator pushes the turn stick: it finishes, then control returns. */
  @Test
  void quickTurnFinishesThenOperatorGetsTurningBack() throws Exception {
    setUp();
    drive.simFollowsRealPose = false;
    drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(0)));
    for (int i = 0; i < 10; i++) step();
    operator.setRightX(-1.0); // operator pushes the turn stick (clockwise) the whole time
    operator.setLeftY(-1.0);  // ... and drives forward
    Pose2d start = drive.getPose();
    driver.setPOV(180); step(); driver.setPOV(-1); // single press: 90 deg counterclockwise
    boolean sawOverridden = false;
    for (int i = 0; i < 40; i++) { step(); sawOverridden |= overridden(); }
    double mid = drive.getPose().getRotation().getDegrees();
    double drift = drive.getPose().getTranslation().getDistance(start.getTranslation());
    System.out.printf("OVERRIDE quick turn: moved %.2f m while the operator drove during the turn%n", drift);
    assertTrue(drift < 0.25, "the robot stops moving during the quick turn: " + drift);
    System.out.printf("OVERRIDE quick turn: 0.8 s in, heading %.1f (turning toward 90)%n", mid);
    assertTrue(mid > 10, "turning counterclockwise even though the operator pushes clockwise: " + mid);
    // Keep the operator's sticks held. The quick turn finishes at 90 degrees, and as soon as it
    // has, the operator gets control back: they turn it clockwise and drive.
    Pose2d atDone = null;
    for (int i = 0; i < 160; i++) {
      step();
      boolean now = overridden();
      sawOverridden |= now;
      if (atDone == null && sawOverridden && !now) {
        atDone = drive.getPose(); // control just came back to the operator
      }
    }
    assertTrue(atDone != null, "control came back to the operator");
    double handback = atDone.getRotation().getDegrees();
    System.out.printf("OVERRIDE quick turn: control came back at %.1f deg, ended at %.1f deg%n",
        handback, drive.getPose().getRotation().getDegrees());
    assertEquals(90, handback, 3, "the quick turn reached its heading before the operator got control back");
    assertTrue(sawOverridden, "Operator/Overridden shows the operator being ignored during the quick turn");
    double turnedAfter = Math.abs(Rotation2d.fromDegrees(drive.getPose().getRotation().getDegrees() - handback).getDegrees());
    assertTrue(turnedAfter > 20, "operator turned the robot after the quick turn: " + turnedAfter);
    double movedAfter = drive.getPose().getTranslation().getDistance(atDone.getTranslation());
    System.out.printf("OVERRIDE quick turn: the operator then drove %.2f m%n", movedAfter);
    assertTrue(movedAfter > 0.3, "operator drives again after the quick turn: " + movedAfter);
  }
}
