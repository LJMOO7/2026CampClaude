package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * Runs the whole robot program in simulated time: Robot's own loop with the mode changes, controllers and
 * dashboard around it. It knows nothing about how the program is built inside, so tests written with it
 * keep working when that changes. One robot for each test class (build.gradle gives each its own program).
 */
public final class RobotHarness {
  public enum Mode { DISABLED, TELEOP, AUTO, TEST }

  /** Runs before each loop, before time moves on: for work a test has to wait for. */
  public static Runnable beforeEachLoop = () -> {};

  /** How long the robot's own work took in the last loop. */
  public static long lastLoopNanos;

  private static Robot robot;
  public static XboxControllerSim driver;
  public static XboxControllerSim operator;

  private RobotHarness() {}

  /** Starts the program once, disabled on the blue alliance, with nothing pressed. */
  public static void start() {
    if (robot != null) return;
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setDsAttached(true);
    driver = new XboxControllerSim(0);
    operator = new XboxControllerSim(1);
    release();
    DriverStationSim.notifyNewData();
    // WPILib's Robot starts a network server, which would share its ports and its saved settings
    // (networktables.json, such as the chosen auto) with other test runs and with the simulator. It
    // leaves a server that is already running alone, so give it one with no settings, then stop it.
    var network = NetworkTableInstance.getDefault();
    network.startServer("build/tmp/no-saved-settings-" + ProcessHandle.current().pid() + ".json", "127.0.0.1", 0, 0);
    robot = new Robot(false);
    network.stopServer();
    robot.close(); // only its loop timer, which simulated time would wait for: step() runs the loop instead
    robot.robotInit();
    mode(Mode.DISABLED);
    step(10);
  }

  public static frc.robot.subsystems.drive.SwerveSubsystem drive() {
    return robot.drivebase();
  }

  /** Lets go of everything on both controllers. */
  public static void release() {
    for (var pad : new XboxControllerSim[] {driver, operator}) {
      for (int axis = 0; axis < 6; axis++) pad.setRawAxis(axis, 0);
      for (int button = 1; button <= 10; button++) pad.setRawButton(button, false);
      pad.setPOV(-1); // a simulated D-pad starts at 0, which is up
    }
  }

  /** Runs this many 20 ms loops. */
  public static void step(int loops) {
    for (int i = 0; i < loops; i++) {
      beforeEachLoop.run();
      SimHooks.stepTiming(0.02);
      loop();
    }
  }

  /** One loop without moving time on. */
  public static void loop() {
    DriverStationSim.notifyNewData();
    long start = System.nanoTime();
    robot.loopFunc();
    lastLoopNanos = System.nanoTime() - start;
  }

  /** Lets go of everything, unlocks the wheels, leaves pose-only driving and disables, so nothing is left running. */
  public static void stopEverything() {
    release();
    mode(Mode.DISABLED);
    step(3);
    mode(Mode.TELEOP); // an X lock is remembered until it is unlocked here
    step(3);
    if (flag("Drive/Locked")) {
      driver.setBButton(true);
      step(2);
      driver.setBButton(false);
      step(2);
    }
    drive().setPoseOnly(false);
    mode(Mode.DISABLED);
    step(3);
  }

  /** Switches the Driver Station's mode. The program sees it in the next loop. */
  public static void mode(Mode mode) {
    DriverStationSim.setEnabled(mode != Mode.DISABLED);
    DriverStationSim.setAutonomous(mode == Mode.AUTO);
    DriverStationSim.setTest(mode == Mode.TEST);
  }

  /** Presses a button on the dashboard, or lets go of it to stop what it started. */
  public static void dashboardButton(String key, boolean running) {
    NetworkTableInstance.getDefault().getEntry("/SmartDashboard/" + key + "/running").setBoolean(running);
  }

  public static boolean buttonRunning(String key) {
    return NetworkTableInstance.getDefault().getEntry("/SmartDashboard/" + key + "/running").getBoolean(false);
  }

  public static String text(String key) {
    return SmartDashboard.getString(key, "");
  }

  public static boolean flag(String key) {
    return SmartDashboard.getBoolean(key, false);
  }
}
