// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DriverStation;
import swervelib.SwerveDrive;
import swervelib.SwerveModule;

/** Serializes SPARK MAX brake/coast writes outside the 20 ms scheduler loop. */
final class DriveBrake {
  private final SwerveDrive swerveDrive;

  DriveBrake(SwerveDrive swerveDrive) {
    this.swerveDrive = swerveDrive;
  }

  // Idle mode last asked of the SPARK MAXes (sent in the background): null until the first
  // setMotorBrake, or after a send failed so the next call tries again.
  private volatile Boolean appliedBrake = null;
  // One thread, so brake/coast requests reach the motors in the order they were made.
  private final java.util.concurrent.ExecutorService idleModeSender =
      java.util.concurrent.Executors.newSingleThreadExecutor(r -> {
        Thread t = new Thread(r, "idle-mode-sender");
        t.setDaemon(true);
        return t;
      });

  /**
   * Sets the drive and steering motors to brake/coast mode.
   *
   * <p>YAGSL's setMotorIdleMode only changes the config it keeps for each SPARK MAX
   * (SparkMaxSwerve.setMotorBrake) without sending it, so on its own the motors never
   * changed. This also sends the idle mode to every drive and steering SPARK MAX, without
   * saving it to their flash. Only when the mode changes: configuring takes CAN time (about
   * 2 ms per motor, 8 motors), so it is sent from a background thread; doing it in
   * teleopInit overran the 20 ms loop. (YAGSL starts the steering motors in coast; they
   * brake whenever brake is asked for here.)
   *
   * @param brake True to set motors to brake mode, false for coast.
   */
  public void setMotorBrake(boolean brake) {
    if (appliedBrake != null && appliedBrake == brake) {
      return;
    }
    appliedBrake = brake; // asked for; a failed send below clears it so the next call retries
    swerveDrive.setMotorIdleMode(brake); // keeps YAGSL's copy of the drive config in step
    for (SwerveModule module : swerveDrive.getModules()) {
      module.getAngleMotor().setMotorBrake(brake); // YAGSL's copy of the steering config
    }
    brakeMode = brake;
    idleModeSender.execute(() -> sendIdleMode(brake));
  }

  /** Blocks until every brake/coast request so far has reached the motors (for tests). */
  public void waitForIdleModeSends() throws InterruptedException, java.util.concurrent.ExecutionException {
    idleModeSender.submit(() -> { }).get();
  }

  private void sendIdleMode(boolean brake) {
    SparkMaxConfig idle = new SparkMaxConfig();
    idle.idleMode(brake ? IdleMode.kBrake : IdleMode.kCoast);
    boolean allOk = true;
    for (SwerveModule module : swerveDrive.getModules()) {
      for (Object motor : new Object[] {module.getDriveMotor().getMotor(), module.getAngleMotor().getMotor()}) {
        if (motor instanceof SparkMax spark) {
          try {
            REVLibError status = spark.configure(idle, ResetMode.kNoResetSafeParameters,
                PersistMode.kNoPersistParameters);
            if (status != REVLibError.kOk) {
              allOk = false;
              DriverStation.reportWarning("Couldn't set the idle mode of SPARK MAX " + spark.getDeviceId()
                  + ": " + status, false);
            }
          } catch (IllegalStateException e) {
            // REVLib throws on some CAN errors; a missed idle mode isn't worth stopping the robot code.
            allOk = false;
            DriverStation.reportWarning("Couldn't set the idle mode of SPARK MAX " + spark.getDeviceId()
                + ": " + e.getMessage(), false);
          }
        }
      }
    }
    // Forget it only if a motor missed it and nobody asked for something else meanwhile,
    // so the next call (for example from teleopInit) tries again.
    if (!allOk && appliedBrake != null && appliedBrake == brake) {
      appliedBrake = null;
    }
  }

  // For Elastic's Locked tile (Drive/Lock Mode): the idle mode last asked for, and whether
  // the B-button X lock is on.
  private boolean brakeMode = true;

  String lockMode(boolean locked) {
    return (brakeMode ? "Brake" : "Coast") + (locked ? " + Locked" : "");
  }
}
