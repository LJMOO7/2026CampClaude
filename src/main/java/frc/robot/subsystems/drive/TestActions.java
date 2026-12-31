// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.function.BooleanSupplier;

/** The Test mode buttons that take the drive while held. They leave the wheels at their last request. */
public final class TestActions {
  public final DriveAction lockWheels;
  public final DriveAction driveOneMeter;
  public final DriveAction centerWheels;

  TestActions(SwerveSubsystem drive) {
    var swerveDrive = drive.getSwerveDrive();
    lockWheels = new Held("Lock wheels", drive::lock, () -> false);
    driveOneMeter = new Held("Drive 1 m", () -> drive.drive(new ChassisSpeeds(0.2, 0, 0)),
        () -> swerveDrive.getPose().getTranslation().getDistance(new Translation2d(0, 0)) > 1.0);
    centerWheels = new Held("Center wheels", () -> {
      for (var module : swerveDrive.getModules()) module.setAngle(0.0);
    }, () -> false);
  }

  private record Held(String name, Runnable everyLoop, BooleanSupplier finished) implements DriveAction {
    @Override
    public void start() {}

    @Override
    public void update() {
      everyLoop.run();
    }

    @Override
    public boolean done() {
      return finished.getAsBoolean();
    }

    @Override
    public void end(boolean interrupted) {}
  }
}
