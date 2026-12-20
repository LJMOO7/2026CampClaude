// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * Dashboard button for a tuning command: starts it only in Test mode (sim and real robot), since tuning
 * turns the robot on its own with the blocked-turn safety off. In any other mode a press only shows a
 * message in Tuning/Status. The button itself needs no subsystem, so a refused press doesn't even
 * interrupt the drive command. While the tuning runs, the button shows as running; pressing it again (or
 * disabling) stops it.
 */
final class TestModeOnly extends Command {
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
