# Sim Controller Bridge for Windows

The Windows version of [`tools/sim-controller-bridge`](../sim-controller-bridge) (macOS). It feeds game controllers and the keyboard into the WPILib robot simulator over its WebSocket server, and acts as the simulator's Driver Station.

On Windows, the app lives in the system tray, like the menu bar on macOS: **click its icon by the clock** (or under the **^** arrow, where Windows puts new tray icons) to open the pop-up, and click anywhere else (or press Esc) to hide it. The tray icon shows the robot's state the same way the menu bar icon does: filled when enabled, outlined when disabled, slashed when no simulator is running.

## Install

1. Unzip `Sim Controller Bridge (Windows).zip` and keep `SimControllerBridge.exe` and `SDL2.dll` in the same folder.
2. Double-click `SimControllerBridge.exe`. If SmartScreen warns about an unknown app, click **More info → Run anyway**.
3. To keep the icon next to the clock instead of under the **^** arrow, drag it out of the arrow's panel onto the taskbar (Windows 11 also has this under Settings → Personalization → Taskbar → Other system tray icons).
4. To start it with Windows, press Win+R, type `shell:startup`, and put a shortcut to the exe in that folder.

It runs on Windows 10 and 11 with the built-in .NET Framework 4.8, and needs no admin rights or special permissions.

## Same as the macOS app

| Feature | Windows |
|---|---|
| Controllers: Xbox, PlayStation, Switch Pro, Joy-Con | Through SDL2. Nintendo face buttons by position (`nintendoButtonsByPosition`) |
| Keyboard joystick, only while `keyboardApps` is in front | Paused while a menu is open in that app |
| `catchKeys` (e.g. AdvantageScope's L) | Low-level keyboard hook; no permission needed |
| Joysticks window: drag inputs onto joystick 0/1, checkboxes to disable | Same (see below) |
| Controller battery in the Joysticks window and the status lines | Level from SDL (empty/low/medium/full, or wired); nothing when unknown |
| Enable/disable, mode, alliance station, Return toggles enable | Same; mode change disables, like the real DS |
| Window layouts: Choose Windows (numbered focus order), Snap, New, Rename, Delete, Open File | Same. Windows run as administrator can't be moved by a normal app |
| Reload Controllers, Open/Reload Settings, Quit (disables robot) | Same |
| Settings file format | Same `settings.json` fields and key names, in `%APPDATA%\Sim Controller Bridge` |

## Using the real Driver Station (virtual Xbox controller)

The real Driver Station reads controllers itself, and a generic gamepad shows up there with only 4 axes (no trigger axes, right stick on axes 2 and 3), which the robot code reads wrongly. Turn on **Settings → Virtual Xbox controller (real Driver Station)** (`"virtualXboxPad": true` in `settings.json`) and the bridge instead reads the controller and keyboard through SDL, which maps them to the Xbox layout, and plays joystick 0 back through a virtual Xbox 360 controller. The Driver Station then lists it as "Controller (XBOX 360 For Windows)" with 6 axes.

1. Run the ViGEmBus installer from the zip (`ViGEmBus driver (run once)`) once. It needs admin rights, may ask for a reboot, and has Windows 10/11 x64 and ARM64 builds. ([Source](https://github.com/nefarius/ViGEmBus), BSD-3-Clause.)
2. Keep `Nefarius.ViGEm.Client.dll` next to `SimControllerBridge.exe`.
3. Turn the setting on. The log says "Virtual Xbox controller created".
4. In the Driver Station's USB tab, drag the virtual controller to slot 0 and press **Rescan**. The physical pad is still listed there; leave it below.

Controller stick drift is ignored: sticks within `"stickDeadzone"` (default 0.10) of center read 0, and the rest of the travel is stretched so full deflection still reaches 1. Set it to 0 to turn this off, or raise it for a worse stick.

The keyboard works while the Driver Station is in front (add `"*"` to `keyboardApps` to make it drive whatever is in front). The bridge makes two virtual controllers, one per joystick slot (driver, operator), so the keyboard on joystick 1 works too. In the Driver Station put them in slots 0 and 1 and keep the physical pad below them: the robot reads slot 1 as an Xbox controller, and a raw gamepad there would read its right stick as the right trigger.

In this mode the bridge no longer sends joysticks or enable/disable to the simulator, so the Driver Station is the only source. The pop-up shows what the Driver Station is doing (enabled, mode, alliance station), read back from the simulator; its own Enable, mode and station controls say "change this in the Driver Station" instead of acting, since the Driver Station would override them within 20 ms. Only joystick 0 goes through the virtual controller. If the driver isn't installed the bridge logs it and keeps using the simulator link.

## Joysticks

Click **Joysticks…** in the pop-up to open a small window with three areas: **Joystick 0 (driver)**, **Joystick 1 (operator)** and **Unassigned**. Each input (the keyboard and every connected controller, by name) is a row:

- Drag a row onto a joystick to send it there. Dropping it on a joystick that's in use swaps the two; dropping on Unassigned stops sending it. One input per joystick.
- Uncheck a row to disable it: its joystick sends an empty joystick (no axes or buttons). An empty joystick does the same.
- Rows follow controllers connecting and disconnecting, and show each controller's battery: `battery: low`, `battery: full`, `wired`, etc. SDL2 only gives a level (it uses `XInputGetBatteryInformation` for Xbox controllers), so there's no percentage; nothing shows when the controller doesn't report it. The pop-up's status lines show the same, in amber when low.

The choices are saved in `settings.json` as two keys; the rest of the file is left as you wrote it:

```json
"joystickSlots": ["controller", "keyboard"],
"disabledInputs": []
```

`joystickSlots` lists joystick 0 then 1: `"keyboard"`, a controller's name (a second controller with the same name is `"Xbox Controller #2"`), `"controller"` (a placeholder for the first controller found), or `""` for empty. The default is the first controller on 0 and the keyboard on 1, everything enabled.

Empty joysticks fill themselves, at startup (after a second, so controllers already plugged in are found first) and whenever inputs change: a controller connects or disconnects, a box is checked or unchecked, or a row is dragged.

1. Joystick 0 (driver) first: if it's empty or its input is unplugged, it takes a connected, checked input that isn't on joystick 1, controllers first (in the order they connected), then the keyboard. If there's no spare, joystick 1's input moves to joystick 0. With Controller Priority on, a controller on joystick 1 moves to joystick 0 before the keyboard is put there.
2. Then joystick 1 (operator), the same way, from what's left.
3. An unchecked input is never moved: it stays where it is and still sends nothing.

**Controller Priority** (`"controllerPriority": true` by default; also a checkable item in the pop-up's Settings menu, saved when toggled): when a checked controller connects or reconnects while the keyboard holds joystick 0, the controller takes joystick 0 once the keyboard is idle, meaning no mapped key pressed for 2 seconds while a keyboard app is in front. If someone is still using the keyboard it keeps waiting and swaps as soon as they stop. The keyboard moves to joystick 1 if that's empty or held that same controller (a swap), otherwise to Unassigned, still checked. A waiting swap is cancelled by any drag or by unchecking that controller, so dragging the keyboard onto the driver joystick yourself isn't undone later. Turned off, controllers don't take over from the keyboard.

So with no controller the keyboard drives, and dragging the only controller to Unassigned puts it right back (uncheck it to keep it out). The result is saved like a manual change. A controller that was replaced while unplugged comes back as a spare in Unassigned, unless a joystick is free.

Older settings files without these keys keep working: the old Driver choice (from `state.json`) carries over, and `"keyboardSlot": -1` starts with the keyboard disabled. `firstControllerSlot` and `keyboardSlot` are otherwise no longer used. The keyboard only drives while a `keyboardApps` app is in front, as before; the enable key works whether or not the keyboard has a joystick.

There's no Permissions window, because Windows doesn't need any. `keyboardApps` and `catchKeys` match a program's process name (`java`, `AdvantageScope`, `elastic_dashboard`) or its product name (`Elastic`).

## Build and test (from macOS, with Mono)

```bash
tools/sim-controller-bridge-windows/build.sh        # -> build/Sim Controller Bridge (Windows).zip
tools/sim-controller-bridge-windows/test.sh         # shared logic tests
tools/sim-controller-bridge-windows/test.sh --sim   # also drives a running robot sim
```

`src/Core.cs` holds everything that doesn't depend on Windows (settings, messages, slots, keyboard mapping, window layouts and the simulator connection), so the tests can run on a Mac. The `--sim` tests use that connection to drive the real robot code and check its motor setpoints. Quit any other bridge first, and turn off the sim GUI's DS.
