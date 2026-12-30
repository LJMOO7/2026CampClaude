// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.trapdoor;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.util.Dashboard;
import frc.robot.util.LoopTiming;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Timer;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.util.function.BooleanSupplier;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

public class OpenTrapDoor extends SubsystemBase {
  private final TrapDoorIO io;
  private final TrapDoorIOInputsAutoLogged inputs = new TrapDoorIOInputsAutoLogged();
  public OpenTrapDoor() {
    this(createIO());
  }

  OpenTrapDoor(TrapDoorIO io) {
    this.io = io;
    reachSetpoint(Constants.TrapDoor.kClosedPosition);
  }

  private static TrapDoorIO createIO() {
    if (Logger.hasReplaySource()) return new TrapDoorIO() {
      public void updateInputs(TrapDoorIO.TrapDoorIOInputs inputs) {}
      public void setPosition(double position) {}
    };
    SparkMax spark2 = new SparkMax(Constants.TrapDoor.motorCanId,
        com.revrobotics.spark.SparkLowLevel.MotorType.kBrushless);
    SparkMaxConfig spark2Config = new SparkMaxConfig();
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

    // The scheduler profiles in mechanism rotations and seconds; SPARK position control
    // tracks that reference. This avoids MAXMotion's RPM units changing our limits.
    spark2.configure(spark2Config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    return TrapDoorIO.sparkMax(spark2, spark2.getAbsoluteEncoder());
  }

  private final TrapezoidProfile profile = new TrapezoidProfile(new TrapezoidProfile.Constraints(
      Constants.TrapDoor.kArmMaxSpeed, Constants.TrapDoor.kArmMaxAcceleration));
  private TrapezoidProfile.State reference = new TrapezoidProfile.State();
  private boolean profileInitialized;

  // Last position the trapdoor was told to go to, shown on the dashboard.
  private double m_setpoint = Constants.TrapDoor.kClosedPosition;
  public enum WantedState { CLOSED, POSITION, AGITATE }
  public enum CurrentState { CLOSED, POSITIONING, AGITATING_IN, AGITATING_OUT }

  private WantedState wantedState = WantedState.CLOSED;
  private CurrentState currentState = CurrentState.CLOSED;
  private double nextSwing;

  public WantedState wantedState() {
    return wantedState;
  }

  public CurrentState currentState() {
    return currentState;
  }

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
    return currentState == CurrentState.AGITATING_IN || currentState == CurrentState.AGITATING_OUT;
  }

  @Override
  public void periodic() {
    if (wantedState == WantedState.AGITATE && Timer.getFPGATimestamp() >= nextSwing) {
      swing(currentState == CurrentState.AGITATING_OUT);
    }
    // Dashboard values for watching the trapdoor (AdvantageScope, Elastic, sim GUI).
    // Open = told to go anywhere but closed, so it stays true while agitating.
    io.updateInputs(inputs);
    Logger.processInputs("TrapDoor", inputs);
    if (!profileInitialized || DriverStation.isDisabled()) {
      reference = new TrapezoidProfile.State(inputs.position, 0);
      profileInitialized = true;
    }
    if (DriverStation.isEnabled()) {
      // Retain velocity when the trigger changes or agitation reverses the goal.
      reference = profile.calculate(0.02, reference, new TrapezoidProfile.State(m_setpoint, 0));
    }
    sendPosition(reference.position);
    Logger.recordOutput("TrapDoor/ProfilePosition", reference.position);
    Logger.recordOutput("TrapDoor/ProfileVelocity", reference.velocity);
    Logger.recordOutput("TrapDoor/Open", isOpen());
    Logger.recordOutput("TrapDoor/Agitating", isAgitating());
    Logger.recordOutput("TrapDoor/Setpoint", m_setpoint);
    Logger.recordOutput("TrapDoor/WantedState", wantedState.name());
    Logger.recordOutput("TrapDoor/CurrentState", currentState.name());
    Dashboard.putBoolean("TrapDoor/Open", isOpen());
    Dashboard.putBoolean("TrapDoor/Agitating", isAgitating());
    Dashboard.putNumber("TrapDoor/Setpoint", m_setpoint);
    Dashboard.putNumber("TrapDoor/Position", inputs.position);
    m_faultAlert.set(inputs.hasFault);
    double temperature = inputs.temperatureCelsius;
    m_hot = temperature > HOT_ON_CELSIUS || (m_hot && temperature >= HOT_OFF_CELSIUS);
    m_hotAlert.set(m_hot);
    if (m_stallDebounce.calculate(inputs.currentAmps > 35)) {
      m_lastStallTime = Timer.getFPGATimestamp();
    }
    m_stallAlert.set(Timer.getFPGATimestamp() - m_lastStallTime < 5);
    LoopTiming.mark("Trapdoor");
  }

  // The motor keeps its last target, so a door that is staying put only needs a reminder now and then, in
  // case the motor controller restarted. Sent while disabled too: the target follows the door by hand
  // then, so enabling never jumps to an old one.
  private static final double RESEND_SECONDS = 0.1;
  private double sentPosition = Double.NaN;
  private double sentTime = Double.NEGATIVE_INFINITY;

  private void sendPosition(double position) {
    double now = Timer.getFPGATimestamp();
    if (position == sentPosition && now - sentTime < RESEND_SECONDS) return;
    io.setPosition(position);
    sentPosition = position;
    sentTime = now;
  }

  public void reachSetpoint(double setPoint) {
    wantedState = setPoint == Constants.TrapDoor.kClosedPosition ? WantedState.CLOSED : WantedState.POSITION;
    currentState = wantedState == WantedState.CLOSED ? CurrentState.CLOSED : CurrentState.POSITIONING;
    applySetpoint(setPoint);
  }

  private void swing(boolean inward) {
    currentState = inward ? CurrentState.AGITATING_IN : CurrentState.AGITATING_OUT;
    nextSwing = Timer.getFPGATimestamp() + Constants.TrapDoor.kAgitateSeconds;
    applySetpoint(inward ? Constants.TrapDoor.kAgitatePosition : Constants.TrapDoor.kOpenPosition);
  }

  private void applySetpoint(double setPoint) {
    m_setpoint = setPoint;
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
    return startEnd(() -> {
      wantedState = WantedState.AGITATE;
      swing(true);
    }, () -> reachSetpoint(stayOpen.getAsBoolean()
        ? Constants.TrapDoor.kOpenPosition
        : Constants.TrapDoor.kClosedPosition)).withName("Agitate trapdoor");
  }
}
