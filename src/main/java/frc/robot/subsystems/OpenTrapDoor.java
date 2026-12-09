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

import edu.wpi.first.wpilibj2.command.SubsystemBase;

import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;

import com.revrobotics.AbsoluteEncoder;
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

public class OpenTrapDoor extends SubsystemBase {
  private SparkMax spark2 = new SparkMax(Constants.TrapDoor.motorCanId, MotorType.kBrushless);
  SparkMaxConfig spark2Config = new SparkMaxConfig();
  private final SparkClosedLoopController m_controller = spark2.getClosedLoopController();

  public OpenTrapDoor() {
    spark2Config.smartCurrentLimit(50).idleMode(IdleMode.kCoast).inverted(true);
    spark2Config.absoluteEncoder.setSparkMaxDataPortConfig().zeroCentered(true);
    spark2Config.encoder
        .positionConversionFactor(1.0 / Constants.TrapDoor.kArmEncoderGearing)
        .velocityConversionFactor(1.0 / Constants.TrapDoor.kArmEncoderGearing);
    spark2Config.closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        .pid(Constants.TrapDoor.kArmKp, Constants.TrapDoor.kArmKi,
            Constants.TrapDoor.kArmKd, ClosedLoopSlot.kSlot0).feedForward
        .scr(Constants.TrapDoor.kArmKs, Constants.TrapDoor.kArmCos, 1);
    spark2Config.softLimit
        .forwardSoftLimitEnabled(true)
        .reverseSoftLimitEnabled(true)
        .reverseSoftLimit(-120)
        .forwardSoftLimit(5);

    spark2Config.closedLoop.maxMotion
        .maxAcceleration(Constants.TrapDoor.kArmMaxAcceleration)
        .cruiseVelocity(Constants.TrapDoor.kArmMaxSpeed)
        .allowedProfileError(Constants.TrapDoor.kArmMaxError);
    spark2.configure(spark2Config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    reachSetpoint(Constants.TrapDoor.kClosedPosition);
  }

  private final AbsoluteEncoder m_encoder = spark2.getAbsoluteEncoder();

  // Last position the trapdoor was told to go to, shown on the dashboard.
  private double m_setpoint = Constants.TrapDoor.kClosedPosition;

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    // Dashboard values for watching the trapdoor (AdvantageScope, Elastic, sim GUI).
    SmartDashboard.putBoolean("TrapDoor/Open", m_setpoint == Constants.TrapDoor.kOpenPosition);
    SmartDashboard.putNumber("TrapDoor/Setpoint", m_setpoint);
    SmartDashboard.putNumber("TrapDoor/Position", m_encoder.getPosition());
  }

  public void reachSetpoint(double setPoint) {
    m_setpoint = setPoint;
    // setPoint += armUpPositionLimit;
    // System.out.print("Setting arm position: ");
    // System.out.println(setPoint);
    m_controller.setSetpoint(setPoint, ControlType.kPosition);
    // m_controller2.setReference(setPoint, ControlType.kPosition);
  }

  public Command TrapDoor(double setPoint) {
    return runOnce(() -> reachSetpoint(setPoint));
  }

}
