// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.hal.can.CANStatus;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.IterativeRobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Threads;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.Watchdog;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.simulation.PageKeyboard;
import frc.robot.util.Dashboard;
import frc.robot.util.LoopTiming;
import java.io.File;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

public class Robot extends LoggedRobot {
  private static Robot instance;
  private Command m_autonomousCommand;

  private RobotContainer m_robotContainer;
  private final PageKeyboard pageKeyboard;

  private Timer disabledTimer;
  private static final long LOOP_BUDGET_NS = 20_000_000;
  /** Real-time priority (1 to 99). WPILib's own timer thread is at 40 and must stay ahead of it. */
  private static final int LOOP_PRIORITY = 10;
  private static final int LOOPS_BEFORE_PRIORITY = 50;
  /**
   * Warn in the Driver Station about loops longer than this (seconds). Not at WPILib's 0.02: Java's
   * memory cleanup takes up to about 11 ms once a second, so now and then a loop ends a little late,
   * which does no harm, and WPILib then often lists the next loop's times instead of the late one's.
   * Loop/20ms Overruns on the dashboard still counts every loop over 20 ms.
   */
  static final double LOOP_WARNING_SECONDS = 0.04;
  private int loops;
  private long peakLoopNs;
  private long loopOverruns;
  private long nextTimingPublishNs;

  // Alerts (Elastic "Alerts" tile, /SmartDashboard/Alerts).
  private final Alert lowBatteryAlert =
      new Alert("Battery Low: Under 11.5 V.", AlertType.kWarning);
  private final Alert brownoutAlert =
      new Alert("Brownout: Voltage dropped and motors were cut.", AlertType.kError);
  private final Alert canBusAlert =
      new Alert("CAN Bus Problem: Errors or overload.", AlertType.kWarning);
  // Voltage sags while driving hard, so only warn when it stays low for 3 s.
  private final Debouncer lowBatteryDebounce = new Debouncer(3.0);
  // Brownout and CAN alerts stay up 5 s after the last problem, so they can be seen.
  private double lastBrownoutTime = Double.NEGATIVE_INFINITY;
  private double lastCanProblemTime = Double.NEGATIVE_INFINITY;
  private int lastCanErrorCount = -1;

  public Robot() {
    this(true);
  }

  /** @param services false in tests: no log and no web server */
  Robot(boolean services) {
    instance = this;
    // Before anything reads a button: the controllers aren't known until the Driver Station connects.
    DriverStation.silenceJoystickConnectionWarning(true);
    setLoopWarning(this, LOOP_WARNING_SECONDS);
    Logger.recordMetadata("ProjectName", "Team 1208 Demo Robot");
    String replayPath = isSimulation() ? System.getenv("AKIT_LOG_PATH") : null;
    if (!services) {
      pageKeyboard = null;
      return;
    }
    if (replayPath != null && !replayPath.isBlank()) {
      setUseTiming(false);
      Logger.setReplaySource(new WPILOGReader(replayPath));
      Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(replayPath, "_replay")));
    } else {
      // The roboRIO logs to a USB stick (/U). Without one there is nowhere to write.
      if (isSimulation() || new File("/U").exists()) {
        Logger.addDataReceiver(new WPILOGWriter());
      } else {
        System.out.println("[Log] No USB stick in the roboRIO, so this run isn't saved to a log file.");
      }
      Logger.addDataReceiver(new NT4Publisher());
    }
    Logger.start();
    pageKeyboard = isSimulation() && !Logger.hasReplaySource() ? new PageKeyboard() : null;
    // Serve the deploy folder so Elastic can load the team's dashboard layout
    // (src/main/deploy/elastic-layout.json): in Elastic, File > Download From Robot.
    if (!Logger.hasReplaySource()) {
      WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
    }
  }

  /** WPILib has no setting for its loop warning, so this changes the timer inside it. */
  static void setLoopWarning(IterativeRobotBase robot, double seconds) {
    CommandScheduler.getInstance().setPeriod(seconds);
    try {
      var watchdog = IterativeRobotBase.class.getDeclaredField("m_watchdog");
      watchdog.setAccessible(true);
      ((Watchdog) watchdog.get(robot)).setTimeout(seconds);
    } catch (ReflectiveOperationException | RuntimeException e) {
      DriverStation.reportWarning("Couldn't change when loop overruns are reported: " + e, false);
    }
  }

  /** For tests. */
  frc.robot.subsystems.drive.SwerveSubsystem drivebase() {
    return m_robotContainer.drivebase();
  }

  public static Robot getInstance() {
    return instance;
  }

  @Override
  public void robotInit() {
    m_robotContainer = new RobotContainer();

    // Create a timer to disable motor brake a few seconds after disable.  This will let the robot stop
    // immediately when disabled, but then also let it be pushed more.
    disabledTimer = new Timer();
  }

  /** In the sim, applies the keys pressed on the path picker page right before the Driver Station is read. */
  @Override
  protected void loopFunc() {
    long start = System.nanoTime();
    LoopTiming.start();
    if (loops < LOOPS_BEFORE_PRIORITY && ++loops == LOOPS_BEFORE_PRIORITY && isReal()) {
      raiseLoopPriority();
    }
    if (pageKeyboard != null) {
      pageKeyboard.apply();
    }
    super.loopFunc();
    if (pageKeyboard != null) {
      pageKeyboard.publishPad();
    }
    LoopTiming.end("Dashboard");
    long end = System.nanoTime();
    long elapsed = end - start;
    peakLoopNs = Math.max(peakLoopNs, elapsed);
    if (elapsed >= LOOP_BUDGET_NS) loopOverruns++;
    if (end >= nextTimingPublishNs) {
      SmartDashboard.putNumber("Loop/Work (ms)", elapsed / 1e6);
      SmartDashboard.putNumber("Loop/Peak Work (ms)", peakLoopNs / 1e6);
      SmartDashboard.putNumber("Loop/20ms Overruns", loopOverruns);
      nextTimingPublishNs = end + 250_000_000;
    }
  }

  /**
   * The roboRIO has two slow cores. Runs the robot loop before background work such as planning and
   * logging, which could otherwise hold a loop up. Threads made after this copy the priority, so it
   * waits a second for the libraries to start theirs (ours use BackgroundThread).
   */
  private static void raiseLoopPriority() {
    if (!Threads.setCurrentThreadPriority(true, LOOP_PRIORITY)) {
      DriverStation.reportWarning("Couldn't raise the robot loop's priority, so loops may run late", false);
    }
  }

  @Override
  public void robotPeriodic() {
    LoopTiming.mark("Driver Station");
    CommandScheduler.getInstance().run();
    LoopTiming.mark("Commands");
    // Robot status: true (green) when enabled, false (red) when disabled.
    Dashboard.putBoolean("Robot/Status", DriverStation.isEnabled());
    // Battery voltage for the dashboard (Elastic "Battery" gauge), rounded to 0.01 V.
    Dashboard.putNumber("Robot/Battery Voltage", Math.round(RobotController.getBatteryVoltage() * 100) / 100.0);
    updateAlerts();
    LoopTiming.mark("Alerts");
  }

  /** Battery, brownout and CAN bus alerts, every loop. */
  private void updateAlerts() {
    double now = Timer.getFPGATimestamp();
    lowBatteryAlert.set(lowBatteryDebounce.calculate(RobotController.getBatteryVoltage() < 11.5));
    if (RobotController.isBrownedOut()) {
      lastBrownoutTime = now;
    }
    brownoutAlert.set(now - lastBrownoutTime < 5);
    CANStatus can = RobotController.getCANStatus();
    int canErrors = can.busOffCount + can.transmitErrorCount + can.receiveErrorCount + can.txFullCount;
    if ((lastCanErrorCount >= 0 && canErrors > lastCanErrorCount) || can.percentBusUtilization > 0.9) {
      lastCanProblemTime = now;
    }
    lastCanErrorCount = canErrors;
    canBusAlert.set(now - lastCanProblemTime < 5);
  }

  @Override
  public void disabledInit() {
    m_robotContainer.setMotorBrake(true);
    m_robotContainer.stopPathAutoAim();
    disabledTimer.reset();
    disabledTimer.start();
  }

  @Override
  public void disabledPeriodic() {
    if (disabledTimer.hasElapsed(Constants.DrivebaseConstants.WHEEL_LOCK_TIME)) {
      m_robotContainer.setMotorBrake(false);
      disabledTimer.stop();
      disabledTimer.reset();
    }
  }

  @Override
  public void autonomousInit() {
    m_robotContainer.setMotorBrake(true);
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void teleopInit() {
    // Brake again: disabledPeriodic switches to coast after WHEEL_LOCK_TIME.
    m_robotContainer.setMotorBrake(true);
    m_robotContainer.stopPathAutoAim();
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    } else {
      CommandScheduler.getInstance().cancelAll();
    }
  }

  // Everything periodic runs in robotPeriodic. Empty, so WPILib doesn't print "Override me!".
  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopPeriodic() {}

  @Override
  public void testPeriodic() {}

  @Override
  public void testInit() {
    // Brake again: disabledPeriodic switches to coast after WHEEL_LOCK_TIME.
    m_robotContainer.setMotorBrake(true);
    CommandScheduler.getInstance().cancelAll();
  }
}
