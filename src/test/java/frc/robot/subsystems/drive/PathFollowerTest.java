package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.pathing.PathLimits;
import frc.robot.pathing.RoutePath;
import java.io.File;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import swervelib.telemetry.SwerveDriveTelemetry;

/** What a path follower asks of the wheels as it ends, called directly as a pather trip and an auto do. */
class PathFollowerTest {
  private static SwerveSubsystem drive;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
    drive = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve/neo"));
  }

  @BeforeEach
  void place() {
    drive.drive(new edu.wpi.first.math.kinematics.ChassisSpeeds());
    drive.resetOdometry(new Pose2d(6, 1.5, Rotation2d.kZero));
    drive.zeroSimVelocity();
  }

  private static RoutePath route(double endX, double endSpeed) {
    return new RoutePath(RoutePath.waypointsFromPoses(List.of(new Pose2d(6, 1.5, Rotation2d.kZero),
        new Pose2d(endX, 1.5, Rotation2d.kZero))), List.of(), List.of(), new PathLimits(3, 3, 6, 12),
        new RoutePath.End(endSpeed, Rotation2d.kZero));
  }

  /** Updates it for at most this many loops; true if it is done. */
  private static boolean follow(DriveAction follower, int loops) {
    for (int i = 0; i < loops; i++) {
      SimHooks.stepTiming(0.02);
      drive.periodic();
      drive.simulationPeriodic();
      follower.update();
      if (follower.done()) return true;
    }
    return false;
  }

  /** The forward speed last asked of the wheels. */
  private static double asked() {
    return SwerveDriveTelemetry.desiredChassisSpeedsObj.vxMetersPerSecond;
  }

  @Test
  void aRouteSwappedForAnotherWithinALoopNeverAsksForAStop() {
    var first = drive.followPath(route(10, 0));
    first.start();
    assertFalse(follow(first, 40));
    double before = asked();
    assertTrue(before > 1, "driving at " + before);
    first.end(true);
    assertEquals(before, asked(), "the old one leaves the wheels alone");
    var second = drive.followPath(route(10.5, 0));
    second.start();
    assertEquals(before, asked(), "so does starting the new one");
    second.update();
    assertTrue(asked() > 0.8 * before, "slowed from " + before + " to " + asked());
    assertFalse(follow(second, 5));
    second.end(true);
  }

  @Test
  void aRouteThatEndsAtRestStopsTheWheelsAndOneThatEndsMovingDoesNot() {
    var stops = drive.followPath(route(8, 0));
    stops.start();
    assertTrue(follow(stops, 500));
    stops.end(false);
    assertEquals(0, asked());

    place();
    var rolls = drive.followPath(route(8, 1.5));
    rolls.start();
    assertTrue(follow(rolls, 500));
    double before = asked();
    assertTrue(before > 0.1, "still asking for " + before);
    rolls.end(false);
    assertEquals(before, asked());
  }

  @Test
  void aCancelledAutoPathStopsTheWheels() {
    var path = drive.followBLinePath(BLinePaths.load("New Path").orElseThrow());
    path.start();
    assertTrue(drive.isFollowingAutoPath());
    assertFalse(follow(path, 20));
    var sent = SwerveDriveTelemetry.desiredChassisSpeedsObj;
    assertTrue(Math.hypot(sent.vxMetersPerSecond, sent.vyMetersPerSecond) > 0.2);
    path.end(true);
    sent = SwerveDriveTelemetry.desiredChassisSpeedsObj;
    assertEquals(0, Math.hypot(sent.vxMetersPerSecond, sent.vyMetersPerSecond));
    assertFalse(drive.isFollowingAutoPath());
  }
}
