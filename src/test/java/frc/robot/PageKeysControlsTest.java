package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.simulation.PageKeyboard;
import frc.robot.subsystems.drive.SwerveSubsystem;
import java.util.Set;
import java.util.TreeSet;
import java.util.stream.Collectors;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Every key of the documentation's keyboard table, sent the way the pather web page sends it (GLFW key
 * numbers on Pather/Keys, a numbered heartbeat each loop) and applied the way Robot.loopFunc applies it
 * (PageKeyboard.apply just before the robot reads the Driver Station). Each test checks that the
 * control's action really happens, not only that the joystick value arrives.
 */
class PageKeysControlsTest {
  // GLFW key numbers, as pather.js glfwKey() sends them.
  static final int W = 87, A = 65, S = 83, D = 68, Q = 81, E = 69, J = 74, L = 76, F = 70, G = 71;
  static final int Z = 90, X = 88, C = 67, V = 86, R = 82, T = 84;
  static final int RIGHT = 262, LEFT = 263, DOWN = 264, UP = 265, ENTER = 257;

  static RobotContainer container;
  static PageKeyboard pageKeyboard;
  static SwerveSubsystem drive;
  static StringPublisher keys;
  static DoubleArrayPublisher pickPoint;
  static final Set<Integer> held = new TreeSet<>();
  static int seq;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setTest(false);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    container = new RobotContainer();
    pageKeyboard = new PageKeyboard();
    drive = container.drivebase();
    var nt = NetworkTableInstance.getDefault();
    keys = nt.getStringTopic("/SmartDashboard/Pather/Keys").publish(PubSubOption.keepDuplicates(true));
    pickPoint = nt.getDoubleArrayTopic("/SmartDashboard/Pather/Request").publish(PubSubOption.keepDuplicates(true));
    // Nothing on joystick 0 before the page takes it, as when the simulator window's keyboard is on slot 1.
    DriverStationSim.setJoystickAxisCount(0, 0);
    DriverStationSim.setJoystickButtonCount(0, 0);
    DriverStationSim.setJoystickPOVCount(0, 0);
    loop(10);
  }

  @BeforeEach
  void startFresh() {
    held.clear();
    loop(5);
    place(2.5, 4.0, 0);
  }

  /** Release everything and let the page "lose focus", so its Return state can't leak into the next test. */
  @AfterEach
  void pageLosesFocus() {
    held.clear();
    loop(3);
    keys.set("blur|" + (++seq)); // what the page sends when it loses focus
    pageKeyboard.apply();
    DriverStationSim.setEnabled(true);
    step(3);
  }

  /**
   * One robot loop as the page and robot do it: the page sends its held keys (numbered, so no two are
   * the same), Robot.loopFunc applies them, then the loop runs.
   */
  static void loop(int loops) {
    for (int i = 0; i < loops; i++) {
      keys.set(held.stream().map(String::valueOf).collect(Collectors.joining(",")) + "|" + (++seq));
      pageKeyboard.apply();
      step(1);
    }
  }

  static void step(int loops) {
    for (int i = 0; i < loops; i++) {
      SimHooks.stepTiming(0.02);
      DriverStationSim.notifyNewData();
      DriverStation.refreshData();
      CommandScheduler.getInstance().run();
    }
  }

  static void hold(int key, int loops) {
    held.add(key);
    loop(loops);
  }

  static void release(int key, int loops) {
    held.remove(key);
    loop(loops);
  }

  static void tap(int key) {
    hold(key, 3);
    release(key, 3);
  }

  static void place(double x, double y, double degrees) {
    drive.resetOdometry(new Pose2d(x, y, Rotation2d.fromDegrees(degrees)));
    drive.zeroSimVelocity();
    loop(15);
  }

  static Pose2d pose() { return drive.getPose(); }
  static double heading() { return pose().getRotation().getDegrees(); }
  static double maxSpeed() { return SmartDashboard.getNumber("swerve/Max Speed (ft per s)", -1); }
  static double trapdoor() { return SmartDashboard.getNumber("TrapDoor/Setpoint", 99); }
  static boolean agitating() { return SmartDashboard.getBoolean("TrapDoor/Agitating", false); }


  @Test
  void wasdDrivesFieldRelative() {
    hold(W, 25); release(W, 25);
    assertTrue(pose().getX() > 2.5 + 0.3, "W drives away from the blue wall (+x): " + pose());
    place(2.5, 4.0, 0);
    hold(S, 25); release(S, 25);
    assertTrue(pose().getX() < 2.5 - 0.3, "S drives toward the blue wall (-x): " + pose());
    place(2.5, 4.0, 0);
    hold(A, 25); release(A, 25);
    assertTrue(pose().getY() > 4.0 + 0.3, "A drives left (+y on blue): " + pose());
    place(2.5, 4.0, 0);
    hold(D, 25); release(D, 25);
    assertTrue(pose().getY() < 4.0 - 0.3, "D drives right (-y on blue): " + pose());
  }

  @Test
  void qeAndJlTurn() {
    for (int[] pair : new int[][] {{Q, E}, {J, L}}) {
      place(2.5, 4.0, 0);
      hold(pair[0], 15); release(pair[0], 20);
      double left = heading();
      place(2.5, 4.0, 0);
      hold(pair[1], 15); release(pair[1], 20);
      double right = heading();
      System.out.println("turn keys " + pair[0] + "/" + pair[1] + ": " + left + " / " + right);
      assertTrue(left > 10, "key " + pair[0] + " turns left (counterclockwise): " + left);
      assertTrue(right < -10, "key " + pair[1] + " turns right (clockwise): " + right);
    }
  }

  @Test
  void fOpensTheTrapDoorWhileHeld() {
    hold(F, 5);
    assertEquals(Constants.TrapDoor.kOpenPosition, trapdoor(), 1e-9, "F held: fully open");
    release(F, 5);
    assertEquals(Constants.TrapDoor.kClosedPosition, trapdoor(), 1e-9, "F released: closed");
  }

  @Test
  void gAutoAimsInTheAllianceZone() {
    place(2, 2, 0);
    hold(G, 3);
    assertTrue(SmartDashboard.getBoolean("Aim/Trigger Held", false), "G is the right trigger");
    assertTrue(SmartDashboard.getBoolean("Aim/Aiming", false), "G aims while in the alliance zone");
    assertTrue(container.drivebase().control().requestedTurnRate() > 0.01, "and turns toward the hub");
    release(G, 3);
    assertFalse(SmartDashboard.getBoolean("Aim/Aiming", false), "releasing G stops aiming");
  }

  @Test
  void zResetsTheGyroAndHoldingMovesToTheCorner() {
    place(3, 3, 90);
    tap(Z);
    assertEquals(0, heading(), 2, "Z (A) zeroes the heading where the robot faces");
    place(3, 3, 0);
    hold(Z, (int) Math.ceil(Constants.RESET_POSE_HOLD_SECONDS / 0.02) + 5);
    release(Z, 3);
    Pose2d corner = container.drivebase().alignment().originCornerPose();
    assertEquals(corner.getX(), pose().getX(), 0.15, "holding Z moves to the origin corner: " + pose());
    assertEquals(corner.getY(), pose().getY(), 0.15, "holding Z moves to the origin corner: " + pose());
  }

  @Test
  void xTogglesSwerveLock() {
    tap(X);
    assertTrue(drive.isXLocked(), "X (B) locks the wheels");
    double x = pose().getX();
    hold(W, 20); release(W, 5);
    assertEquals(x, pose().getX(), 0.05, "sticks do nothing while locked");
    tap(X);
    assertFalse(drive.isXLocked(), "X again unlocks");
  }

  @Test
  void cAddsAFakeVisionReadingAndHoldingRemovesThem() {
    tap(C);
    assertTrue(drive.hasFakeVision(), "C (X button) adds a fake vision reading");
    hold(C, (int) Math.ceil(Constants.FAKE_VISION_CLEAR_HOLD_SECONDS / 0.02) + 5);
    release(C, 3);
    assertFalse(drive.hasFakeVision(), "holding C removes every fake reading");
  }

  @Test
  void vTogglesSlowMode() {
    double fast = maxSpeed();
    tap(V);
    assertFalse(SmartDashboard.getBoolean("Drive/Speed", true), "V (Y) turns slow mode on");
    assertEquals(Math.max(1, fast * 0.2), maxSpeed(), 0.05, "slow mode is 20% of the top speed");
    tap(V);
    assertTrue(SmartDashboard.getBoolean("Drive/Speed", false), "V again: fast");
    assertEquals(fast, maxSpeed(), 0.05, "back to the top speed");
  }

  @Test
  void rTogglesAgitating() {
    tap(R);
    assertTrue(agitating(), "R (left bumper) starts agitating");
    tap(R);
    assertFalse(agitating(), "R again stops it");
  }

  @Test
  void tDrivesToThePickedPoint() {
    place(2.0, 2.0, 0);
    pickPoint.set(new double[] {3.5, 2.0});
    loop(3);
    tap(T);
    assertTrue(SmartDashboard.getBoolean("Pather/Active", false), "a tap of T (right bumper) starts the trip");
    loop(200);
    System.out.println("after T: " + pose());
    assertEquals(3.5, pose().getX(), 0.15, "reaches the picked point");
    assertEquals(2.0, pose().getY(), 0.15, "reaches the picked point");
  }

  @Test
  void upArrowTogglesTheOperator() {
    boolean before = SmartDashboard.getBoolean("Operator/Enabled", true);
    tap(UP);
    assertEquals(!before, SmartDashboard.getBoolean("Operator/Enabled", before), "Up (D-pad up) toggles the operator");
    tap(UP);
    assertEquals(before, SmartDashboard.getBoolean("Operator/Enabled", !before), "Up again toggles back");
  }

  @Test
  void leftAndRightArrowsChangeTopSpeed() {
    SmartDashboard.putNumber("swerve/Max Speed (ft per s)", 10);
    loop(3);
    tap(LEFT);
    assertEquals(9, maxSpeed(), 0.01, "Left: 1 ft/s slower");
    tap(RIGHT);
    tap(RIGHT);
    assertEquals(11, maxSpeed(), 0.01, "Right: 1 ft/s faster each");
    SmartDashboard.putNumber("swerve/Max Speed (ft per s)", 15);
    loop(3);
  }

  @Test
  void downArrowQuickTurns() {
    place(2.5, 4.0, 0);
    tap(DOWN);
    loop(150);
    System.out.println("one Down: heading " + heading() + " blocked " + SmartDashboard.getBoolean("Drive/Turn Blocked", false));
    assertEquals(90, heading(), 3, "one Down press: quick turn counterclockwise to 90");
    tap(Z); // drop the held heading
    place(2.5, 4.0, 0);
    tap(DOWN);
    tap(DOWN);
    loop(150);
    assertEquals(-90, heading(), 3, "two quick Down presses: clockwise to -90");
    tap(Z); // drop the held heading
  }

  @Test
  void returnTogglesEnabled() {
    assertTrue(DriverStation.isEnabled(), "starts enabled");
    tap(ENTER);
    assertFalse(DriverStation.isEnabled(), "Return disables");
    tap(ENTER);
    assertTrue(DriverStation.isEnabled(), "Return enables again");
  }

  /**
   * The simulator window's keyboard joystick (simgui-ds.json Keyboard 0: 3 axes, 4 buttons) can already
   * be on joystick 0 when the page takes over. The page's R and T are buttons 5 and 6, which the Driver
   * Station ignores on a joystick that says it has only 4.
   */
  @Test
  void bumperKeysWorkWhenASmallerJoystickIsOnSlot0() {
    DriverStationSim.setJoystickAxisCount(0, 3);
    DriverStationSim.setJoystickButtonCount(0, 4);
    DriverStationSim.setJoystickPOVCount(0, 1);
    loop(3);
    tap(R);
    assertTrue(agitating(), "R (left bumper, button 5) starts agitating");
    tap(R);
    assertFalse(agitating(), "R again stops it");
    place(2.0, 2.0, 0);
    pickPoint.set(new double[] {3.0, 2.0});
    loop(3);
    tap(T);
    assertTrue(SmartDashboard.getBoolean("Pather/Active", false), "a tap of T (right bumper, button 6) starts the trip");
    hold(W, 3); release(W, 3); // WASD takes over
  }

  @Test
  void idleFocusedFieldPageDoesNotSwallowPhysicalRightBumperSkip() {
    place(14, 4, 180);
    var physical = new edu.wpi.first.wpilibj.simulation.XboxControllerSim(0);
    try {
      keys.set("blur|" + (++seq));
      pageKeyboard.apply();
      pickPoint.set(new double[] {11, 4});
      step(3);
      physical.setRightBumperButton(true);
      step(2);
      assertTrue(SmartDashboard.getBoolean("Pather/Active", false), "physical RB starts the trip");
      pickPoint.set(new double[] {9, 6});
      step(2);
      physical.setRightBumperButton(false);
      step(2);
      for (int i = 0; i < 3; i++) {
        keys.set("idle|" + (++seq));
        pageKeyboard.apply();
        step(1);
      }
      physical.setRightBumperButton(true);
      for (int i = 0; i < 2; i++) {
        keys.set("idle|" + (++seq));
        pageKeyboard.apply();
        step(1);
      }
      assertTrue(SmartDashboard.getBoolean("Pather/Active", false), "skipping keeps the trip active");
      double[] target = SmartDashboard.getNumberArray("Pather/Target", new double[0]);
      assertEquals(2, target.length);
      assertEquals(9, target[0], 0.1, "idle page must not swallow physical RB: skip to the queued point");
      assertEquals(6, target[1], 0.1);
    } finally {
      physical.setRightBumperButton(false);
      CommandScheduler.getInstance().cancelAll();
    }
  }


  @Test
  void explicitIdleHeartbeatKeepsReturnOverrideButLeavesPhysicalButtonsAlone() {
    var physical = new edu.wpi.first.wpilibj.simulation.XboxControllerSim(0);
    try {
      hold(ENTER, 3);
      assertFalse(DriverStation.isEnabled());
      held.clear();
      keys.set("idle|" + (++seq));
      pageKeyboard.apply();
      step(1); // release the keyboard key before the physical controller takes over
      // A bridge can keep publishing its previous enabled state at 50 Hz.
      DriverStationSim.setEnabled(true);
      physical.setRightBumperButton(true);
      keys.set("idle|" + (++seq));
      pageKeyboard.apply();
      step(1);
      assertFalse(DriverStation.isEnabled(), "idle is not blur: retain Return's disable override");
      assertTrue(container.coordinator.inputs.driverXbox.getHID().getRightBumperButton(),
          "retaining enable ownership must not overwrite the physical RB button");
    } finally {
      physical.setRightBumperButton(false);
    }
  }

}
