// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import java.util.Optional;

/** Driver resets, alliance changes and the two alliance-relative sim starting positions. */
public final class DriveAlignment {
  private final SwerveSubsystem drivebase;
  // Sim only: shown while fake vision readings (driver X) are in.
  private final Alert poseOnlyAlert = new Alert(
      "Pose-Only Driving: Sticks move only the position.",
      AlertType.kWarning);
  private final Alert fakeVisionAlert = new Alert(
      "Fake Vision (Sim): Fake readings are active.",
      AlertType.kWarning);

  DriveAlignment(SwerveSubsystem drivebase) {
    this.drivebase = drivebase;
  }

  private boolean isRedAlliance() {
    return DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
  }

  /**
   * Runs {@code reset} (something that redefines the heading), then headingWasReset.
   */
  public Command resettingHeading(Runnable reset) {
    return Commands.runOnce(() -> {
      reset.run();
      drivebase.control().headingWasReset();
    });
  }

  // The alliance last loop, empty until the driver station first says.
  private Optional<DriverStation.Alliance> lastAlliance = Optional.empty();

  public void forgetAllianceForTest() {
    lastAlliance = Optional.empty();
  }

  /**
   * Every loop: when the driver station first says which alliance the robot is on, and whenever that
   * changes, sets the robot up for that alliance.
   * <p>Sim: teleports to your alliance's origin corner, except while autonomous is enabled: the auto has
   * just put the robot at its path's start, and a teleport to the corner after that would undo it.
   * <p>Real robot: only while disabled, zeroes the heading for the alliance, the same as tapping A, so
   * field-oriented driving is right without tapping A first. Like A, it assumes the robot faces away
   * from your alliance wall at that moment; tapping A zeroes it again any time. Never while enabled: a
   * change seen while enabled is only noted, since by then the robot faces wherever it was driven.
   */
  public void followAllianceChange() {
    followAllianceChange(drivebase.isPhysicsSimulation());
  }

  /**
   * See followAllianceChange(). The simulation flag lets tests exercise the hardware behavior.
   */
  public void followAllianceChange(boolean simulation) {
    var alliance = DriverStation.getAlliance();
    if (alliance.isEmpty() || lastAlliance.equals(alliance)) {
      return;
    }
    if (simulation) {
      if (!DriverStation.isAutonomousEnabled()) {
        drivebase.resetOdometry(originCornerPose());
        drivebase.control().headingWasReset();
      }
    } else if (DriverStation.isDisabled()) {
      drivebase.zeroGyroWithAlliance();
      drivebase.control().headingWasReset();
    }
    lastAlliance = alliance;
  }

  /**
   * Tucked into your alliance's origin corner, facing away from your wall: blue's is the field's (0, 0),
   * red's is the diagonally opposite corner. The position is the robot's center, so it's half the
   * robot's size in from each wall.
   */
  public Pose2d originCornerPose() {
    double x = Constants.ROBOT_LENGTH_WITH_BUMPERS / 2;
    double y = Constants.ROBOT_WIDTH_WITH_BUMPERS / 2;
    return isRedAlliance()
        ? new Pose2d(Constants.Field.LENGTH - x, Constants.Field.WIDTH - y, Rotation2d.k180deg)
        : new Pose2d(x, y, Rotation2d.kZero);
  }

  /** Middle of your alliance zone, on the hub's line, facing the hub. */
  public Pose2d zoneCenterPose() {
    double fromWall = Constants.Field.ALLIANCE_ZONE_DEPTH / 2;
    return isRedAlliance()
        ? new Pose2d(Constants.Field.LENGTH - fromWall, Constants.Field.RED_HUB.getY(), Rotation2d.k180deg)
        : new Pose2d(fromWall, Constants.Field.BLUE_HUB.getY(), Rotation2d.kZero);
  }

  public void updateFakeVisionAlert() {
    fakeVisionAlert.set(drivebase.hasFakeVision());
  }

  public void togglePoseOnly() {
    drivebase.setPoseOnly(!drivebase.isPoseOnly());
    poseOnlyAlert.set(drivebase.isPoseOnly());
  }
}
