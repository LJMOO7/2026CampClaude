package frc.robot.subsystems.trapdoor;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.spark.SparkMax;
import org.littletonrobotics.junction.AutoLog;

/** Trapdoor sensors, actuator output and diagnostics. Empty implementations replay logged inputs. */
interface TrapDoorIO {
  @AutoLog
  class TrapDoorIOInputs {
    public double position;
    public double velocity;
    public double currentAmps;
    public double temperatureCelsius;
    public boolean hasFault;
    public boolean isOpen;
    public boolean isAgitating;
    public double setpoint;
    public String wantedState = "CLOSED";
    public String currentState = "CLOSED";
  }

  void updateInputs(TrapDoorIOInputs inputs);
  void setPosition(double position);

  static TrapDoorIO sparkMax(SparkMax motor, AbsoluteEncoder encoder) {
    return new TrapDoorIO() {
      @Override
      public void updateInputs(TrapDoorIOInputs inputs) {
        inputs.position = encoder.getPosition();
        inputs.velocity = encoder.getVelocity();
        inputs.currentAmps = motor.getOutputCurrent();
        inputs.temperatureCelsius = motor.getMotorTemperature();
        inputs.hasFault = motor.hasActiveFault();
      }

      @Override
      public void setPosition(double position) {
        motor.getClosedLoopController().setSetpoint(position,
            com.revrobotics.spark.SparkBase.ControlType.kPosition);
      }
    };
  }
}
