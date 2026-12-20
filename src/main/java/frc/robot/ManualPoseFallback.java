package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.field.FieldGame;
import frc.robot.subsystems.drive.SwerveSubsystem;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/** Allows a stopped driver to reseed odometry from a marked REBUILT field position. */
final class ManualPoseFallback {
  static final String MODE_KEY = "Drive/Manual Pose Fallback";
  static final String STATUS_KEY = "Drive/Manual Pose Status";

  enum Spot {
    ZONE_CENTER(0, "Zone center", Constants.Field.ALLIANCE_ZONE_DEPTH / 2, Constants.Field.WIDTH / 2),
    RIGHT_LANE(90, "Right lane", 2.011, 1.50),
    CENTER_NEAR_HUB(180, "Center near hub", 3.10, Constants.Field.WIDTH / 2),
    LEFT_LANE(270, "Left lane", 2.011, Constants.Field.WIDTH - 1.50);

    final int pov;
    final String label;
    final double blueX;
    final double blueY;

    Spot(int pov, String label, double blueX, double blueY) {
      this.pov = pov;
      this.label = label;
      this.blueX = blueX;
      this.blueY = blueY;
    }

    Pose2d pose(DriverStation.Alliance alliance) {
      return alliance == DriverStation.Alliance.Red
          ? new Pose2d(Constants.Field.LENGTH - blueX, Constants.Field.WIDTH - blueY, Rotation2d.k180deg)
          : new Pose2d(blueX, blueY, Rotation2d.kZero);
    }
  }

  private final LoggedNetworkBoolean modeInput = new LoggedNetworkBoolean("/SmartDashboard/" + MODE_KEY);
  private final SwerveSubsystem drive;
  private final BooleanSupplier questTrusted;
  private final BooleanSupplier sticksDeflected;
  private final Runnable clearHeadingRequests;
  private boolean enabled;
  private boolean waitingForNeutral;
  private int previousPov = -1;

  ManualPoseFallback(SwerveSubsystem drive, BooleanSupplier questTrusted,
      BooleanSupplier sticksDeflected, Runnable clearHeadingRequests) {
    this.drive = drive;
    this.questTrusted = questTrusted;
    this.sticksDeflected = sticksDeflected;
    this.clearHeadingRequests = clearHeadingRequests;
    SmartDashboard.putBoolean(MODE_KEY, false);
    status("Off");
  }

  boolean normalDpadAvailable() {
    return !enabled && !waitingForNeutral;
  }

  void poll(int pov) {
    boolean requested = Logger.hasReplaySource() ? modeInput.get() : SmartDashboard.getBoolean(MODE_KEY, false);
    if (requested != enabled) {
      enabled = requested;
      waitingForNeutral = pov != -1;
      status(enabled ? "Ready. Stop at a preset and press a D-pad direction." : "Off");
    }
    if (pov == -1) {
      waitingForNeutral = false;
    } else if (enabled && !waitingForNeutral && previousPov == -1) {
      for (Spot spot : Spot.values()) {
        if (spot.pov == pov) {
          apply(spot);
          break;
        }
      }
    }
    previousPov = pov;
  }

  private void apply(Spot spot) {
    if (!DriverStation.isTeleopEnabled()) {
      status("Use a preset in enabled teleop.");
      return;
    }
    if (questTrusted.getAsBoolean()) {
      status("QuestNav is tracking a trusted pose.");
      return;
    }
    var alliance = DriverStation.getAlliance();
    if (!FieldGame.rebuilt() || alliance.isEmpty()) {
      status("Select a REBUILT field and connect the Driver Station with an alliance.");
      return;
    }
    var speeds = drive.getRobotVelocity();
    if (sticksDeflected.getAsBoolean() || Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) > 0.15
        || Math.abs(speeds.omegaRadiansPerSecond) > Math.toRadians(10)) {
      status("Stop the robot and center the sticks before selecting a preset.");
      return;
    }
    Pose2d pose = spot.pose(alliance.get());
    drive.resetOdometry(pose);
    drive.zeroSimVelocity();
    clearHeadingRequests.run();
    Logger.recordOutput("Drive/ManualPosePreset", pose);
    status("Applied " + spot.label + ".");
  }

  private void status(String message) {
    SmartDashboard.putString(STATUS_KEY, message);
    Logger.recordOutput("Drive/ManualPoseStatus", message);
  }
}
