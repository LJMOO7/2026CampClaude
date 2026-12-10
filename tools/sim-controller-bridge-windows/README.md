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
| Driver: controller/keyboard roles | Same four choices |
| Enable/disable, mode, alliance station, Return toggles enable | Same; mode change disables, like the real DS |
| Window layouts: Choose Windows (numbered focus order), Snap, New, Rename, Delete, Open File | Same. Windows run as administrator can't be moved by a normal app |
| Reload Controllers, Open/Reload Settings, Quit (disables robot) | Same |
| Settings file format | Same `settings.json` fields and key names, in `%APPDATA%\Sim Controller Bridge` |

There's no Permissions window, because Windows doesn't need any. `keyboardApps` and `catchKeys` match a program's process name (`java`, `AdvantageScope`, `elastic_dashboard`) or its product name (`Elastic`).

## Build and test (from macOS, with Mono)

```bash
tools/sim-controller-bridge-windows/build.sh        # -> build/Sim Controller Bridge (Windows).zip
tools/sim-controller-bridge-windows/test.sh         # shared logic tests
tools/sim-controller-bridge-windows/test.sh --sim   # also drives a running robot sim
```

`src/Core.cs` holds everything that doesn't depend on Windows (settings, messages, slots, keyboard mapping, window layouts and the simulator connection), so the tests can run on a Mac. The `--sim` tests use that connection to drive the real robot code and check its motor setpoints. Quit any other bridge first, and turn off the sim GUI's DS.
