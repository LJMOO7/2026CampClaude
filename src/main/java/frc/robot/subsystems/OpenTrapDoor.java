// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Timer;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.util.function.BooleanSupplier;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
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
  // True while agitate() is running, shown on the dashboard.
  private boolean m_agitating = false;

  // Alerts (Elastic "Alerts" tile).
  private final Alert m_faultAlert =
      new Alert("Trap Door Fault: The SPARK MAX reports a fault.", AlertType.kError);
  private final Alert m_hotAlert =
      new Alert("Trap Door Hot: Motor is over 70 °C.", AlertType.kWarning);
  private final Alert m_stallAlert =
      new Alert("Trap Door Stalled: The door may be jammed.", AlertType.kWarning);
  // Stalled = drawing over 35 A for half a second (the current limit is 50 A). The alert
  // stays up 5 s after the stall ends, so it can be read.
  private final Debouncer m_stallDebounce = new Debouncer(0.5);
  private double m_lastStallTime = Double.NEGATIVE_INFINITY;
  // Hot alert: on above HOT_ON_CELSIUS, off again only below HOT_OFF_CELSIUS, so a motor
  // sitting right at the limit doesn't flicker it on and off.
  private static final double HOT_ON_CELSIUS = 70;
  private static final double HOT_OFF_CELSIUS = 65;
  private boolean m_hot = false;

  /** Told to go anywhere but closed (also true while agitating). */
  public boolean isOpen() {
    return m_setpoint != Constants.TrapDoor.kClosedPosition;
  }

  public boolean isAgitating() {
    return m_agitating;
  }

  @Override
  public void periodic() {
    // Dashboard values for watching the trapdoor (AdvantageScope, Elastic, sim GUI).
    // Open = told to go anywhere but closed, so it stays true while agitating.
    SmartDashboard.putBoolean("TrapDoor/Open", m_setpoint != Constants.TrapDoor.kClosedPosition);
    SmartDashboard.putBoolean("TrapDoor/Agitating", m_agitating);
    SmartDashboard.putNumber("TrapDoor/Setpoint", m_setpoint);
    SmartDashboard.putNumber("TrapDoor/Position", m_encoder.getPosition());
    m_faultAlert.set(spark2.hasActiveFault());
    double temperature = spark2.getMotorTemperature();
    m_hot = temperature > HOT_ON_CELSIUS || (m_hot && temperature >= HOT_OFF_CELSIUS);
    m_hotAlert.set(m_hot);
    if (m_stallDebounce.calculate(spark2.getOutputCurrent() > 35)) {
      m_lastStallTime = Timer.getFPGATimestamp();
    }
    m_stallAlert.set(Timer.getFPGATimestamp() - m_lastStallTime < 5);
  }

  public void reachSetpoint(double setPoint) {
    m_setpoint = setPoint;
    // setPoint += armUpPositionLimit;
    // System.out.print("Setting arm position: ");
    // System.out.println(setPoint);
    m_controller.setSetpoint(setPoint, ControlType.kPosition);
    // m_controller2.setReference(setPoint, ControlType.kPosition);
  }

  /**
   * Opens part way: 0 = closed, 1 = fully open (kOpenPosition). Skips tiny changes (under
   * kTriggerSetpointStep) so a trigger held still doesn't resend the same setpoint.
   */
  public void openFraction(double fraction) {
    fraction = Math.max(0, Math.min(1, fraction));
    double setPoint = Constants.TrapDoor.kClosedPosition
        + (Constants.TrapDoor.kOpenPosition - Constants.TrapDoor.kClosedPosition) * fraction;
    if (Math.abs(setPoint - m_setpoint) > Constants.TrapDoor.kTriggerSetpointStep
        || (fraction == 1 && m_setpoint != Constants.TrapDoor.kOpenPosition)) {
      reachSetpoint(setPoint);
    }
  }

  public Command TrapDoor(double setPoint) {
    return runOnce(() -> reachSetpoint(setPoint));
  }

  /**
   * Shakes the trapdoor so a stuck item falls out: swings a little back
   * toward closed, then back to open, over and over until interrupted.
   * Opens the trapdoor first if it was closed.
   *
   * @param stayOpen checked when agitating stops: true leaves the trapdoor open,
   *                 false closes it.
   */
  public Command agitate(BooleanSupplier stayOpen) {
    return Commands.sequence(
        runOnce(() -> reachSetpoint(Constants.TrapDoor.kAgitatePosition)),
        Commands.waitSeconds(Constants.TrapDoor.kAgitateSeconds),
        runOnce(() -> reachSetpoint(Constants.TrapDoor.kOpenPosition)),
        Commands.waitSeconds(Constants.TrapDoor.kAgitateSeconds))
        .repeatedly()
        .beforeStarting(() -> m_agitating = true)
        .finallyDo(() -> {
          reachSetpoint(stayOpen.getAsBoolean()
              ? Constants.TrapDoor.kOpenPosition
              : Constants.TrapDoor.kClosedPosition);
          m_agitating = false;
        })
        .withName("Agitate trapdoor");
  }

}
