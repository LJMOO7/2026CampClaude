// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.drive.DriveAction;
import frc.robot.subsystems.drive.DriveControl;
import frc.robot.subsystems.drive.SwerveSubsystem;
import frc.robot.util.DashboardButton;

/**
 * Dashboard button for a tuning action: starts it only in Test mode (sim and real robot), since tuning
 * turns the robot on its own with the blocked-turn safety off. In any other mode, or while disabled, a
 * press only shows a message in {@code statusKey}, so it doesn't interrupt the driver. While the tuning
 * runs, the button shows as running; pressing it again (or disabling) stops it.
 */
final class TestModeOnly {
  private final String name;
  private final String statusKey;
  private final DriveControl control;
  private final DriveAction action;
  private final DashboardButton button;

  /** {@code statusKey}: the dashboard text that explains a refused press. */
  TestModeOnly(SwerveSubsystem drivebase, DriveAction action, String statusKey) {
    this.statusKey = statusKey;
    name = action.name();
    this.action = action;
    control = drivebase.control();
    button = new DashboardButton(name, true, this::isRunning, this::start, () -> control.cancel(action));
  }

  DashboardButton button() {
    return button;
  }

  boolean isRunning() {
    return control.isRunning(action);
  }

  private void start() {
    if (DriverStation.isTest() && DriverStation.isEnabled()) {
      control.request(action);
      return;
    }
    String text = DriverStation.isTest()
        ? "Tuning needs the robot enabled: enable it in Test mode, then press " + name + " again."
        : "Tuning only works in Test mode: select Test in the Driver Station, enable, then press "
            + name + " again.";
    SmartDashboard.putString(statusKey, text);
    System.out.println("[Tuning] " + text);
  }
}
