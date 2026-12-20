package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.drive.SwerveSubsystem;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import swervelib.telemetry.SwerveDriveTelemetry;

/** The D-pad corrects X/Y, even when the gyro's native zero differs from the field's zero. */
class ManualPoseFallbackTest {
  private static final List<Pose2d> resets = new ArrayList<>();
  private static SwerveSubsystem drive;
  private static XboxControllerSim pad;

  @BeforeAll
  static void init() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    drive = new RobotContainer().drivebase();
    drive.getSwerveDrive().stopOdometryThread();
    drive.onPoseReset(resets::add);
    pad = new XboxControllerSim(0);
    SmartDashboard.putBoolean(ManualPoseFallback.MODE_KEY, true);
  }

  private static void tick(int count) {
    for (int i = 0; i < count; i++) {
      SimHooks.stepTiming(0.02);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      CommandScheduler.getInstance().run();
      drive.getSwerveDrive().updateOdometry();
    }
  }

  @ParameterizedTest
  @CsvSource({"Blue1,37", "Blue1,90", "Blue1,-179", "Red1,-52", "Red1,-90", "Red1,179"})
  void presetKeepsYawAndForwardRemainsAwayFromTheAllianceWall(AllianceStationID station, double degrees) {
    pad.setPOV(-1);
    pad.setLeftY(0);
    DriverStationSim.setAllianceStationId(station);
    tick(30);
    drive.resetOdometry(new Pose2d(8, 4, Rotation2d.fromDegrees(degrees)));
    drive.zeroSimVelocity();
    tick(15);
    resets.clear();
    Rotation2d heading = drive.getHeading();
    Rotation2d gyro = drive.getSwerveDrive().getYaw();
    assertEquals(degrees, heading.getDegrees(), 0.3);

    // While the quick turn is still waiting for a second press, switch to the preset controls.
    SmartDashboard.putBoolean(ManualPoseFallback.MODE_KEY, false);
    tick(1);
    pad.setPOV(180);
    tick(1);
    pad.setPOV(-1);
    tick(1);
    assertEquals(SwerveSubsystem.DriveState.QUICK_TURN, drive.currentState());
    SmartDashboard.putBoolean(ManualPoseFallback.MODE_KEY, true);
    tick(1);
    pad.setPOV(90);
    tick(20);
    assertEquals(1, resets.size(), "one notification to pose listeners per press");
    var expected = ManualPoseFallback.Spot.RIGHT_LANE.position(DriverStation.getAlliance().orElseThrow());
    assertEquals(0, expected.getDistance(resets.get(0).getTranslation()), 1e-6);
    assertEquals(0, resets.get(0).getRotation().minus(heading).getDegrees(), 0.1);
    assertEquals(0, drive.getHeading().minus(heading).getDegrees(), 0.2);
    assertEquals(0, drive.getSwerveDrive().getYaw().minus(gyro).getDegrees(), 0.2);
    assertEquals(SwerveSubsystem.DriveState.DRIVING, drive.currentState());
    assertEquals(0, drive.control().requestedTurnRate(), 1e-6);

    // Check the simulated chassis, so a correct pose display with a wrong drive transform fails.
    var before = drive.getSwerveDrive().getSimulationDriveTrainPose().orElseThrow();
    assertEquals(0, before.getTranslation().getDistance(expected), 0.02);
    pad.setPOV(-1);
    pad.setLeftY(-0.5);
    double forward = station == AllianceStationID.Blue1 ? 1 : -1;
    tick(1);
    var command = ChassisSpeeds.fromRobotRelativeSpeeds(SwerveDriveTelemetry.desiredChassisSpeedsObj, heading);
    assertTrue(command.vxMetersPerSecond * forward > 0.5);
    assertEquals(0, command.vyMetersPerSecond, 0.01);
    tick(24); // allow half a second for the modules to rotate and the chassis to accelerate
    var after = drive.getSwerveDrive().getSimulationDriveTrainPose().orElseThrow();
    assertTrue((after.getX() - before.getX()) * forward > 0.3, () -> before + " to " + after);
    assertEquals(before.getY(), after.getY(), 0.09, "forward must stay field-relative");
    assertEquals(0, after.getRotation().minus(heading).getDegrees(), 2);

    pad.setLeftY(0);
    pad.setLeftX(-0.5);
    tick(1);
    var left = ChassisSpeeds.fromRobotRelativeSpeeds(SwerveDriveTelemetry.desiredChassisSpeedsObj, heading);
    assertEquals(0, left.vxMetersPerSecond, 0.02);
    assertTrue(left.vyMetersPerSecond * forward > 0.5);
    pad.setLeftX(0);
  }
}
