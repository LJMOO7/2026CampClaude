package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.subsystems.drive.SwerveSubsystem.DriveState;
import java.io.File;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Who gets the drive, and in which order things start, update and end. */
class DriveSlotTest {
  private static SwerveSubsystem drive;
  private static DriveControl control;
  private static final List<String> events = new ArrayList<>();

  /** Notes everything that happens to it. */
  private static final class Probe implements DriveAction {
    private final String name;
    boolean done;
    Runnable onUpdate = () -> {};

    Probe(String name) {
      this.name = name;
    }

    @Override
    public String name() {
      return name;
    }

    @Override
    public void start() {
      events.add(name + " start");
    }

    @Override
    public void update() {
      events.add(name + " update");
      onUpdate.run();
    }

    @Override
    public boolean done() {
      return done;
    }

    @Override
    public void end(boolean interrupted) {
      events.add(name + (interrupted ? " interrupted" : " finished") + (control.isRunning(this) ? "" : " too late"));
    }
  }

  private final Probe a = new Probe("a");
  private final Probe b = new Probe("b");

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    drive = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve/neo"));
    control = drive.control();
    control.setDriver(() -> {
      events.add("sticks");
      return new ChassisSpeeds();
    }, () -> Double.NaN, () -> true);
  }

  private static void enable(boolean on) {
    DriverStationSim.setEnabled(on);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
  }

  @BeforeEach
  void driverHasTheDrive() {
    enable(true);
    control.relock(); // forgets a lock an earlier test left behind
    control.cancelAll();
    drive.setPoseOnly(false);
    control.update();
    events.clear();
  }

  private static void expect(String... expected) {
    assertEquals(List.of(expected), events);
    events.clear();
  }

  @Test
  void anActionStartsAtOnceAndGivesTheDriveBackOneLoopAfterItIsDone() {
    control.update();
    expect("sticks");
    assertTrue(control.request(a));
    expect("a start");
    assertEquals("a", control.actionName());
    control.update();
    expect("a update");
    a.done = true;
    control.update();
    expect("a update", "a finished");
    assertNull(control.actionName());
    control.update();
    expect("sticks");
  }

  @Test
  void aNewActionReplacesTheOldOneButTheSameOneCarriesOn() {
    control.request(a);
    assertFalse(control.request(a));
    expect("a start");
    assertTrue(control.request(b));
    expect("a interrupted", "b start");
    control.cancel(a);
    assertTrue(control.isRunning(b), "only its own cancel ends it");
    control.cancel(b);
    expect("b interrupted");
    control.update();
    expect();
    control.update();
    expect("sticks");
  }

  @Test
  void disablingEndsTheActionWithoutUpdatingItAndRefusesNewOnes() {
    control.request(a);
    events.clear();
    enable(false);
    control.update();
    expect("a interrupted");
    assertFalse(control.request(b));
    control.update();
    expect();
    enable(true);
    control.update();
    expect();
    control.update();
    expect("sticks");
  }

  @Test
  void theXLockRefusesEverythingUntilItIsToggledOff() {
    control.toggleXLock();
    assertEquals(DriveState.X_LOCK, drive.currentState());
    assertFalse(control.request(a));
    assertFalse(control.requestTrip(a));
    control.toggleXLock();
    assertEquals(DriveState.DRIVING, drive.currentState());
    expect();
    assertTrue(control.request(a));
  }

  @Test
  void anXLockEndsAnActionAndComesBackAfterADisable() {
    control.request(a);
    control.toggleXLock();
    expect("a start", "a interrupted");
    enable(false);
    control.update();
    assertNull(control.actionName());
    assertTrue(drive.isXLocked());
    enable(true);
    control.relock();
    assertEquals("X lock", control.actionName());
  }

  @Test
  void aTripOwnsTheStateAndPoseOnlyEndsAndRefusesIt() {
    assertTrue(control.requestTrip(a));
    assertEquals(DriveState.PATHER_TRIP, drive.wantedState());
    control.beginSettling();
    assertEquals(DriveState.PATHER_TRIP, drive.wantedState());
    assertEquals(DriveState.DRIVE_TO_POINT, drive.currentState());
    control.endSettling();
    assertEquals(DriveState.PATHER_TRIP, drive.currentState());
    drive.setPoseOnly(true);
    expect("a start", "a interrupted");
    assertEquals(DriveState.POSE_ONLY, drive.currentState());
    assertFalse(control.requestTrip(b));
    expect();
  }

  @Test
  void aNewTripReplacesTheOldOne() {
    control.requestTrip(a);
    assertTrue(control.requestTrip(b));
    expect("a start", "a interrupted", "b start");
    assertEquals(DriveState.PATHER_TRIP, drive.currentState());
    b.done = true;
    control.update();
    expect("b update", "b finished");
    assertEquals(DriveState.DRIVING, drive.currentState());
  }

  @Test
  void anActionThatEndsItselfFromItsUpdateGivesTheDriveBack() {
    a.onUpdate = () -> control.cancel(a);
    control.request(a);
    control.update();
    expect("a start", "a update", "a interrupted");
    control.update();
    expect("sticks");
  }
}
