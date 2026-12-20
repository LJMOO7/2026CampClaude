package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation3d;
import org.littletonrobotics.junction.AutoLog;
import swervelib.SwerveDrive;

/** Pigeon measurements through YAGSL, including its simulated gyro. */
interface GyroIO {
  @AutoLog
  class GyroIOInputs {
    public boolean connected;
    public Rotation3d rotation = Rotation3d.kZero;
    public double rawYawRadians;
    public double yawRateRadiansPerSecond;
  }

  void updateInputs(GyroIOInputs inputs);

  static GyroIO yagSl(SwerveDrive drive) {
    return inputs -> {
      var gyro = drive.getGyro();
      var sim = drive.getMapleSimDrive();
      inputs.connected = !(gyro.getIMU() instanceof Pigeon2 pigeon) || pigeon.isConnected();
      inputs.rotation = drive.getGyroRotation3d();
      inputs.rawYawRadians = sim.isPresent() ? inputs.rotation.getZ() : gyro.getRawRotation3d().getZ();
      inputs.yawRateRadiansPerSecond = sim.isPresent()
          ? sim.get().getGyroSimulation().getMeasuredAngularVelocity().in(RadiansPerSecond)
          : gyro.getYawAngularVelocity().in(RadiansPerSecond);
    };
  }
}
