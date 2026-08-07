// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkMax;

public class TurnWaterWheel extends SubsystemBase {
  private SparkMax spark1 = new SparkMax(Constants.Waterwheel.motorCanId, MotorType.kBrushless);
  private final RelativeEncoder m_encoder = spark1.getEncoder();

  SparkMaxConfig spark1Config = new SparkMaxConfig();
   private final SparkClosedLoopController m_controller = spark1.getClosedLoopController();

public double setPoint = 0.0;
  
  /** Creates a new TurnWaterWheel. */
  public TurnWaterWheel() {
    spark1Config.smartCurrentLimit(50).idleMode(IdleMode.kCoast).inverted(false);
    spark1Config.encoder
        .positionConversionFactor(1.0/Constants.Waterwheel.kArmEncoderGearing)
        .velocityConversionFactor(1.0/Constants.Waterwheel.kArmEncoderGearing);
    spark1Config.closedLoop
        .pid(Constants.Waterwheel.kArmKp, Constants.Waterwheel.kArmKi,
            Constants.Waterwheel.kArmKd, ClosedLoopSlot.kSlot0)
          .feedForward
            .scr(Constants.Waterwheel.kArmKs, Constants.Waterwheel.kArmCos, 1);
    spark1Config.softLimit
      .forwardSoftLimitEnabled(false)
      .reverseSoftLimitEnabled(false);
    spark1Config.closedLoop.maxMotion
        .maxAcceleration(Constants.Waterwheel.kArmMaxAcceleration)
        .cruiseVelocity(Constants.Waterwheel.kArmMaxSpeed)
        .allowedProfileError(Constants.Waterwheel.kArmMaxError);
    spark1.configure(spark1Config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    spark1.getEncoder().setPosition(0.0);
  }
  
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
  
   public void reachSetpoint() {
    // setPoint += armUpPositionLimit;
    // System.out.print("Setting arm position: ");
    setPoint += Constants.Waterwheel.kIncrement;  
   // System.out.println(setPoint);
    m_controller.setSetpoint(setPoint, ControlType.kPosition);
    // m_controller2.setReference(setPoint, ControlType.kPosition);
  }

  public Command incrementWaterWheel() {
    return runOnce(() -> reachSetpoint());
  }
}
