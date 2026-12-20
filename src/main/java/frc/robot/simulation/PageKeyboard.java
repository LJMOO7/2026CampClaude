package frc.robot.simulation;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.HashSet;
import java.util.Set;

/** Simulator only. Held page keys control joystick 0; idle focus leaves the physical pad usable. */
public final class PageKeyboard {
  // The keys of the documentation's keyboard table (GLFW key numbers), as the Sim Controller Bridge maps them
  // onto an Xbox controller: axis -> {negative keys, positive keys}. Axes: 0 left X, 1 left Y (down is +),
  // 2 left trigger, 3 right trigger, 4 right X.
  private static final int[][][] KEY_AXES = {
    {{65}, {68}},         // A / D   left stick X
    {{87}, {83}},         // W / S   left stick Y
    {{}, {70}},           // F       left trigger
    {{}, {71}},           // G       right trigger
    {{81, 74}, {69, 76}}, // Q J / E L right stick X
  };
  /** Z X C V R T are A B X Y left bumper right bumper (buttons 1-6). */
  private static final int[] KEY_BUTTONS = {90, 88, 67, 86, 82, 84};
  private static final int KEY_ENTER = 257;
  /** Arrow keys: up, right, down, left. */
  private static final int[] KEY_ARROWS = {265, 262, 264, 263};

  private static final long TIMEOUT_US = 400_000;
  private final StringSubscriber messages = NetworkTableInstance.getDefault()
      .getStringTopic("/SmartDashboard/Pather/Keys")
      .subscribe("", PubSubOption.keepDuplicates(true), PubSubOption.pollStorage(8));
  private Set<Integer> held = Set.of();
  private long lastUpdate;
  private boolean active;
  private Boolean enabled;

  private void release() {
    held = Set.of();
    enabled = null;
    active = false;
  }

  // The page sends "key,key,...|sequence" on each change and every 100 ms while focused.
  // Apply only the current state. Do not play earlier key states back on later loops.
  private void readKeys() {
    var updates = messages.readQueue();
    long now = NetworkTablesJNI.now();
    if (active && now - lastUpdate > TIMEOUT_US) release();
    for (var update : updates) {
      if (now - update.timestamp > TIMEOUT_US) continue;
      String text = update.value.split("[|]", 2)[0];
      if (text.equals("blur")) {
        release();
        continue;
      }
      // A focused but idle page yields its joystick, while retaining Return state.
      if (text.equals("idle")) text = "";
      Set<Integer> keys = new HashSet<>();
      for (String part : text.split(",")) {
        if (part.isEmpty()) continue;
        try {
          keys.add(Integer.parseInt(part));
        } catch (NumberFormatException ignored) {
          // Ignore unknown key codes.
        }
      }
      active = true;
      lastUpdate = Math.min(now, update.timestamp);
      if (keys.contains(KEY_ENTER) && !held.contains(KEY_ENTER)) enabled = !DriverStation.isEnabled();
      held = keys;
    }
  }

  /** Run immediately before the Driver Station read, since other simulator inputs also write slot 0. */
  public void apply() {
    boolean hadKeys = active && !held.isEmpty();
    readKeys();
    if ((!active || held.isEmpty()) && !hadKeys) {
      // A keyboard-only simulator still needs a connected, centered virtual pad
      // before its first key press can pass the driver's enable-time safety gate.
      if (active && DriverStation.getStickAxisCount(0) == 0
          && DriverStation.getStickButtonCount(0) == 0) {
        DriverStationSim.setJoystickAxisCount(0, 6);
        DriverStationSim.setJoystickButtonCount(0, 10);
        DriverStationSim.setJoystickPOVCount(0, 1);
        write(0, held);
        DriverStationSim.notifyNewData();
      }
      // The map sends heartbeats even while only the mouse is in use. Do not write
      // a neutral joystick over the physical controller (including its RB skip).
      // Keep Return's enable override separate so keyboard enable/disable still works.
      if (active && enabled != null) {
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
      }
      return;
    }
    int slot = 0;
    for (int tries = 0; tries < 4; tries++) {
      // Look like an Xbox controller every loop, even when something is already on the slot: the simulator
      // window's keyboard joystick says it has 4 buttons, and the Driver Station ignores buttons past that
      // count, so R and T (the bumpers, buttons 5 and 6) did nothing.
      if (active) {
        DriverStationSim.setJoystickAxisCount(slot, 6);
        DriverStationSim.setJoystickButtonCount(slot, 10);
        DriverStationSim.setJoystickPOVCount(slot, 1);
      }
      write(slot, held);
      if (enabled != null) DriverStationSim.setEnabled(enabled);
      if (stillThere(slot) && (enabled == null || DriverStation.isEnabled() == enabled)) break;
    }
    DriverStationSim.notifyNewData();
  }

  /** Sim only: shows what the robot read from joystick 0 after the page's keys were applied. */
  public void publishPad() {
    if (!active) return;
    SmartDashboard.putString("Pather/Pad", String.format("slot0 ax[%.0f %.0f %.0f %.0f %.0f] btn%d pov%d en%b",
        DriverStation.getStickAxis(0, 0), DriverStation.getStickAxis(0, 1), DriverStation.getStickAxis(0, 2),
        DriverStation.getStickAxis(0, 3), DriverStation.getStickAxis(0, 4), DriverStation.getStickButtons(0),
        DriverStation.getStickPOV(0, 0), DriverStation.isEnabled()));
  }

  private static boolean anyHeld(Set<Integer> held, int[] keys) {
    for (int k : keys) if (held.contains(k)) return true;
    return false;
  }

  private void write(int slot, Set<Integer> held) {
    float[] axes = new float[6];
    for (int i = 0; i < KEY_AXES.length; i++) {
      axes[i] = (anyHeld(held, KEY_AXES[i][1]) ? 1 : 0) - (anyHeld(held, KEY_AXES[i][0]) ? 1 : 0);
    }
    int buttons = 0;
    for (int i = 0; i < KEY_BUTTONS.length; i++) if (held.contains(KEY_BUTTONS[i])) buttons |= 1 << i;
    boolean up = held.contains(KEY_ARROWS[0]), right = held.contains(KEY_ARROWS[1]);
    boolean down = held.contains(KEY_ARROWS[2]), left = held.contains(KEY_ARROWS[3]);
    int x = (right ? 1 : 0) - (left ? 1 : 0), y = (up ? 1 : 0) - (down ? 1 : 0);
    short angle = -1;
    if (x != 0 || y != 0) angle = (short) Math.round((Math.toDegrees(Math.atan2(x, y)) + 360) % 360);
    // One call each (not one per axis and button) so the window other writers have is tiny.
    edu.wpi.first.hal.simulation.DriverStationDataJNI.setJoystickAxes((byte) slot, axes);
    edu.wpi.first.hal.simulation.DriverStationDataJNI.setJoystickPOVs((byte) slot, new short[] {angle});
    edu.wpi.first.hal.simulation.DriverStationDataJNI.setJoystickButtonsValue(slot, buttons);
    expectedAxes = axes;
    expectedPov = angle;
    expectedButtons = buttons;
  }

  private float[] expectedAxes;
  private int expectedPov;
  private int expectedButtons;

  /** True when the Driver Station still holds what write() put there (nothing wrote over it). */
  private boolean stillThere(int slot) {
    DriverStation.refreshData();
    for (int i = 0; i < 6; i++) if (DriverStation.getStickAxis(slot, i) != expectedAxes[i]) return false;
    if (active && DriverStation.getStickButtonCount(slot) < KEY_BUTTONS.length) return false;
    return DriverStation.getStickButtons(slot) == expectedButtons && DriverStation.getStickPOV(slot, 0) == expectedPov;
  }
}
