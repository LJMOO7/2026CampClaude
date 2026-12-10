// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.hal.can.CANStatus;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to each mode, as
 * described in the TimedRobot documentation. If you change the name of this class or the package after creating this
 * project, you must also update the build.gradle file in the project.
 */
public class Robot extends TimedRobot
{

  private static Robot   instance;
  private        Command m_autonomousCommand;

  private RobotContainer m_robotContainer;

  private Timer disabledTimer;

  // Alerts (Elastic "Alerts" tile, /SmartDashboard/Alerts).
  private final Alert lowBatteryAlert =
      new Alert("Battery low (under 11.5 V): swap in a charged battery.", AlertType.kWarning);
  private final Alert brownoutAlert =
      new Alert("Brownout: the battery dropped so low that motors were cut. Swap the battery.", AlertType.kError);
  private final Alert canBusAlert =
      new Alert("CAN bus errors or overloaded: check the CAN wiring and connectors.", AlertType.kWarning);
  // Voltage sags while driving hard, so only warn when it stays low for 3 s.
  private final Debouncer lowBatteryDebounce = new Debouncer(3.0);
  // Brownout and CAN alerts stay up 10 s after the last problem, so they can be seen.
  private double lastBrownoutTime = Double.NEGATIVE_INFINITY;
  private double lastCanProblemTime = Double.NEGATIVE_INFINITY;
  private int lastCanErrorCount = -1;

  public Robot()
  {
    instance = this;
    // Serve the deploy folder so Elastic can load the team's dashboard layout
    // (src/main/deploy/elastic-layout.json): in Elastic, File > Download From Robot.
    WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
  }

  public static Robot getInstance()
  {
    return instance;
  }

  /**
   * This function is run when the robot is first started up and should be used for any initialization code.
   */
  @Override
  public void robotInit()
  {
    // Instantiate our RobotContainer.  This will perform all our button bindings, and put our
    // autonomous chooser on the dashboard.
    m_robotContainer = new RobotContainer();

    // Create a timer to disable motor brake a few seconds after disable.  This will let the robot stop
    // immediately when disabled, but then also let it be pushed more 
    disabledTimer = new Timer();

    if (isSimulation())
    {
      DriverStation.silenceJoystickConnectionWarning(true);
    }
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics that you want ran
   * during disabled, autonomous, teleoperated and test.
   *
   * <p>This runs after the mode specific periodic functions, but before LiveWindow and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic()
  {
    // Runs the Scheduler.  This is responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods.  This must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.
    CommandScheduler.getInstance().run();
    // Robot status: true (green) when enabled, false (red) when disabled.
    SmartDashboard.putBoolean("Robot/Status", DriverStation.isEnabled());
    // Battery voltage for the dashboard (Elastic "Battery" gauge), rounded to 0.01 V.
    SmartDashboard.putNumber("Robot/Battery Voltage", Math.round(RobotController.getBatteryVoltage() * 100) / 100.0);
    updateAlerts();
  }

  /** Battery, brownout and CAN bus alerts, every loop. */
  private void updateAlerts()
  {
    double now = Timer.getFPGATimestamp();
    lowBatteryAlert.set(lowBatteryDebounce.calculate(RobotController.getBatteryVoltage() < 11.5));
    if (RobotController.isBrownedOut())
    {
      lastBrownoutTime = now;
    }
    brownoutAlert.set(now - lastBrownoutTime < 10);
    CANStatus can = RobotController.getCANStatus();
    int canErrors = can.busOffCount + can.transmitErrorCount + can.receiveErrorCount + can.txFullCount;
    if ((lastCanErrorCount >= 0 && canErrors > lastCanErrorCount) || can.percentBusUtilization > 0.9)
    {
      lastCanProblemTime = now;
    }
    lastCanErrorCount = canErrors;
    canBusAlert.set(now - lastCanProblemTime < 10);
  }

  /**
   * This function is called once each time the robot enters Disabled mode.
   */
  @Override
  public void disabledInit()
  {
    m_robotContainer.setMotorBrake(true);
    disabledTimer.reset();
    disabledTimer.start();
  }

  @Override
  public void disabledPeriodic()
  {
    if (disabledTimer.hasElapsed(Constants.DrivebaseConstants.WHEEL_LOCK_TIME))
    {
      m_robotContainer.setMotorBrake(false);
      disabledTimer.stop();
      disabledTimer.reset();
    }
  }

  /**
   * This autonomous runs the autonomous command selected by your {@link RobotContainer} class.
   */
  @Override
  public void autonomousInit()
  {
    m_robotContainer.setMotorBrake(true);
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    // schedule the autonomous command (example)
    if (m_autonomousCommand != null)
    {
      m_autonomousCommand.schedule();
    }
  }

  /**
   * This function is called periodically during autonomous.
   */
  @Override
  public void autonomousPeriodic()
  {
  }

  @Override
  public void teleopInit()
  {
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (m_autonomousCommand != null)
    {
      m_autonomousCommand.cancel();
    } else
    {
      CommandScheduler.getInstance().cancelAll();
    }
  }

  /**
   * This function is called periodically during operator control.
   */
  @Override
  public void teleopPeriodic()
  {
  }

  @Override
  public void testInit()
  {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /**
   * This function is called periodically during test mode.
   */
  @Override
  public void testPeriodic()
  {
  }

  /**
   * This function is called once when the robot is first started up.
   */
  @Override
  public void simulationInit()
  {
  }

  /**
   * This function is called periodically whilst in simulation.
   */
  @Override
  public void simulationPeriodic()
  {
  }
}
