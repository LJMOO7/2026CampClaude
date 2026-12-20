package frc.robot.simulation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Exercise the page's wire format through the simulated Driver Station. */
class PageKeyboardTest {
  private static PageKeyboard keyboard;
  private static XboxController driver;
  private static StringPublisher keys;
  private static int sequence;

  @BeforeAll
  static void setup() {
    assertTrue(HAL.initialize(500, 0));
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    keyboard = new PageKeyboard();
    driver = new XboxController(0);
    keys = NetworkTableInstance.getDefault().getStringTopic("/SmartDashboard/Pather/Keys").publish();
  }

  private static void send(String codes) {
    keys.set(codes + "|" + ++sequence);
  }

  @BeforeEach
  void reset() {
    send("blur");
    keyboard.apply();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
  }

  @Test
  void driverAxesAndButtons() {
    send("65,87,70,71,81,90,88,67,86,82,84");
    keyboard.apply();
    assertEquals(-1, driver.getLeftX());
    assertEquals(-1, driver.getLeftY());
    assertEquals(-1, driver.getRightX());
    assertEquals(1, driver.getLeftTriggerAxis());
    assertEquals(1, driver.getRightTriggerAxis());
    assertEquals(63, DriverStation.getStickButtons(0));
    send("68,83,69");
    keyboard.apply();
    assertEquals(1, driver.getLeftX());
    assertEquals(1, driver.getLeftY());
    assertEquals(1, driver.getRightX());
    assertEquals(0, DriverStation.getStickButtons(0));
    send("74");
    keyboard.apply();
    assertEquals(-1, driver.getRightX());
    send("76");
    keyboard.apply();
    assertEquals(1, driver.getRightX());
    for (int i = 0; i < 6; i++) {
      send(Integer.toString("ZXCVRT".charAt(i)));
      keyboard.apply();
      assertEquals(1 << i, DriverStation.getStickButtons(0));
    }
  }

  @Test
  void onlyTheCurrentKeysAreApplied() {
    send("86");
    send("264");
    send("84");
    keyboard.apply();
    assertFalse(driver.getYButton());
    assertEquals(-1, driver.getPOV());
    assertTrue(driver.getRightBumperButton());
    send("");
    keyboard.apply();
    assertFalse(driver.getRightBumperButton());
    keyboard.apply();
    assertFalse(driver.getRightBumperButton());
  }

  @Test
  void returnTogglesOncePerPress() {
    send("257");
    keyboard.apply();
    assertTrue(DriverStation.isEnabled());
    send("257");
    keyboard.apply();
    assertTrue(DriverStation.isEnabled());
    send("");
    send("257");
    keyboard.apply();
    keyboard.apply();
    assertFalse(DriverStation.isEnabled());
  }

  @Test
  void blurReleasesKeysAndStaleMessagesCannotResumeDriving() {
    send("87");
    keyboard.apply();
    send("87,84");
    send("blur");
    keyboard.apply();
    assertEquals(0, driver.getLeftY());
    assertFalse(driver.getRightBumperButton());
    keys.set("87|old", NetworkTablesJNI.now() - 500_000);
    keyboard.apply();
    assertEquals(0, driver.getLeftY());
  }
}
