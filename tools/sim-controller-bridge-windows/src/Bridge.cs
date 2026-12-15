// The bridge's state and its 50 Hz loop: read controllers and the keyboard,
// send them and the Driver Station state to the simulator.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Windows.Forms;

namespace SimControllerBridge
{
  class Bridge
  {
    public static readonly string AppName = "Sim Controller Bridge";
    public static readonly string Folder = Path.Combine(
      Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData), AppName);

    public readonly SettingsFile Settings = new SettingsFile(Path.Combine(Folder, "settings.json"));
    public readonly WindowLayoutStore Layouts = new WindowLayoutStore(Path.Combine(Folder, "window-layouts.json"));
    readonly string statePath = Path.Combine(Folder, "state.json");
    readonly string logPath = Path.Combine(Folder, "bridge.log");
    public readonly AppState State;
    public readonly SimConnection Sim;
    public readonly Controllers Pads;
    // One virtual Xbox controller per joystick slot (0 = driver, 1 = operator), so the
    // Driver Station sees both and the physical controller can be left out of its list.
    readonly VirtualPad[] virtualPads = new VirtualPad[2];
    bool virtualPadFailed;
    public readonly KeyboardInput Keyboard = new KeyboardInput();
    public readonly ForegroundApp Front = new ForegroundApp();
    readonly EnableKey enableKey = new EnableKey();
    HashSet<int> usedSlots = new HashSet<int>();
    readonly Timer timer = new Timer { Interval = 20 };

    public bool RobotEnabled = true;
    // With the real Driver Station in charge, its state comes back from the simulator
    // (on a background thread) and is applied on the next tick.
    volatile bool realDriverStation;
    readonly object dsLock = new object();
    bool? dsEnabled; Mode? dsMode; string dsStation;
    readonly HashSet<string> seenDs = new HashSet<string>();      // distinct messages logged so far
    readonly Queue<string> dsDebug = new Queue<string>();
    public string LastMessage = "";
    public bool KeysCaught;              // the keyboard hook is installed
    public event Action Changed;         // icon or status may need updating

    public Settings S { get { return Settings.Current; } }

    public Bridge(string[] args)
    {
      Directory.CreateDirectory(Folder);
      try { File.WriteAllText(logPath, ""); } catch (Exception) { }
      Settings.Load();
      if (Settings.Error.Length > 0) Log(Settings.Error);
      State = AppState.Load(statePath);
      LoadJoysticks();
      // Alliance station from the command line if given (like the macOS app).
      if (args.Length > 0 && DriverStation.Stations.Contains(args[0].ToLowerInvariant())) State.Station = args[0].ToLowerInvariant();
      Controller.StickDeadzone = S.StickDeadzone;
      Pads = new Controllers(Log);
      // The virtual pad shows up in SDL as another Xbox controller; ignore it.
      // The virtual pads show up in SDL as controllers (under their own names); never read them back.
      Pads.IsVirtualPad = (vid, pid) => VirtualPad.IsOurs(vid, pid);
      Sim = new SimConnection(() => S.SimulatorURL);
      Sim.OnConnected += () =>
      {
        // A newly started sim always begins enabled, so a disable from an
        // earlier sim doesn't carry over.
        RobotEnabled = true;
        Log("Connected to the simulator. Robot enabled (" + State.Mode + ", " + DriverStation.StationLabel(State.Station) + ").");
      };
      Sim.OnLost += () => Log("Lost connection to the simulator. Retrying...");
      Sim.OnReceived += text =>
      {
        if (text.IndexOf("DriverStation", StringComparison.Ordinal) >= 0 && seenDs.Count < 25 && seenDs.Add(text))
          lock (dsLock) dsDebug.Enqueue(text.Length > 220 ? text.Substring(0, 220) : text);
        if (!realDriverStation || text.IndexOf("DriverStation", StringComparison.Ordinal) < 0) return;
        bool? en; Mode? mode; string st;
        if (!DriverStation.TryParseState(text, out en, out mode, out st)) return;
        lock (dsLock) { if (en != null) dsEnabled = en; if (mode != null) dsMode = mode; if (st != null) dsStation = st; }
      };
    }

    public void Start()
    {
      Pads.Start(S.NintendoButtonsByPosition);
      KeysCaught = Keyboard.Install();
      if (!KeysCaught) Log("Couldn't watch the keyboard for catchKeys; driving keys still work.");
      Sim.Start();
      Log("Waiting for the simulator at " + S.SimulatorURL + " ...");
      timer.Tick += (s, e) => Tick();
      startedAt = DateTime.Now;
      timer.Start();
    }

    public void Log(string text)
    {
      LastMessage = text;
      try { File.AppendAllText(logPath, DateTime.Now.ToString("HH:mm:ss ") + text + Environment.NewLine); } catch (Exception) { }
      var h = Changed;
      if (h != null) h();
    }

    // --- Inputs

    // Which input sends on joystick 0 and 1, and which are unchecked.
    public JoystickAssignment Joysticks = new JoystickAssignment();

    void LoadJoysticks()
    {
      if (S.HasJoystickKeys) Joysticks = new JoystickAssignment(S.JoystickSlots, S.DisabledInputs);
      else
      {
        // A settings file from before the Joysticks window: carry over the old
        // Driver choice and keyboardSlot, then add the new keys to the file.
        Joysticks = JoystickAssignment.FromLegacy(State.LegacyInputs, S.KeyboardSlot);
        Settings.SaveJoysticks(Joysticks);
      }
    }

    // Connected controllers' ids, in the same order as Pads.Connected.
    public List<string> ControllerIds()
    {
      return JoystickAssignment.ControllerIds(Pads.Connected.Select(c => c.Name));
    }

    public Controller PadFor(string id)
    {
      int i = ControllerIds().IndexOf(id);
      return i < 0 ? null : Pads.Connected[i];
    }

    public static string InputName(string id) { return id == JoystickAssignment.KeyboardId ? "Keyboard" : ShortName(id); }

    // "Nintendo Switch Pro Controller" -> "Switch Pro", "Xbox Wireless Controller" -> "Xbox".
    // Display only; settings keep the full name.
    public static string ShortName(string name)
    {
      string n = name;
      foreach (var word in new[] { "Nintendo ", "Microsoft ", "Sony ", " Wireless", " Controller", " Gamepad" })
        n = n.Replace(word, "");
      n = n.Replace("(", "").Replace(")", "").Trim();
      return n.Length == 0 ? name : n;
    }

    public void DropInput(string id, int slot)
    {
      var ids = ControllerIds();
      // A manual drag wins over a controller waiting to take joystick 0.
      Joysticks.CancelPromotion();
      Joysticks.Drop(id, slot, ids);
      Joysticks.AutoFill(ids, S.ControllerPriority);
      SaveJoysticks();
      Log(slot < 0 ? InputName(id) + " unassigned." : InputName(id) + " is " + JoystickAssignment.SlotNames[slot] + ".");
    }

    public void SetInputEnabled(string id, bool on)
    {
      if (Joysticks.IsEnabled(id) == on) return;
      Joysticks.SetEnabled(id, on);
      Joysticks.AutoFill(ControllerIds(), S.ControllerPriority);
      SaveJoysticks();
      Log(InputName(id) + (on ? " enabled." : " disabled: it sends nothing."));
    }

    // Real Driver Station mode: joystick 0 goes through a virtual Xbox 360
    // controller instead of to the simulator.
    public void SetVirtualXboxPad(bool on)
    {
      virtualPadFailed = false;
      if (!Settings.SaveVirtualXboxPad(on))
      {
        S.VirtualXboxPad = on;
        Log("Couldn't save the virtual Xbox controller setting: the settings file has an error. It's used until you quit.");
      }
      if (!on) StopVirtualPad();
      Log(on ? "Virtual Xbox controller on: the real Driver Station gets joystick 0; the bridge no longer sends joysticks or enable to the simulator."
             : "Virtual Xbox controller off.");
    }

    void StopVirtualPad()
    {
      for (int i = 0; i < virtualPads.Length; i++)
      {
        if (virtualPads[i] == null) continue;
        virtualPads[i].Dispose();
        virtualPads[i] = null;
      }
    }

    // Creates the virtual pad when needed. Returns false (and says why, once) if it can't.
    bool EnsureVirtualPad()
    {
      if (virtualPads[0] != null && virtualPads[1] != null) return true;
      if (virtualPadFailed) return false;
      try
      {
        // One at a time, with a pause, so Windows (and the Driver Station) list Driver before Operator.
        for (int i = 0; i < virtualPads.Length; i++)
          if (virtualPads[i] == null)
          {
            if (i > 0) System.Threading.Thread.Sleep(1500);
            virtualPads[i] = new VirtualPad(i, i == 0 ? "Driver" : "Operator");
          }
        Log("Two virtual Xbox controllers created (driver, operator). In the Driver Station's USB tab, drag them to slots 0 and 1 (driver first), then press Rescan.");
        return true;
      }
      catch (Exception e)
      {
        virtualPadFailed = true;
        Log("Couldn't make the virtual Xbox controller (" + e.GetType().Name + "). Install the ViGEmBus driver, then turn it on again. Using the simulator link meanwhile.");
        return false;
      }
    }

    public void SetControllerPriority(bool on)
    {
      if (!on) Joysticks.CancelPromotion();
      if (!Settings.SaveControllerPriority(on))
      {
        S.ControllerPriority = on;
        Log("Couldn't save Controller Priority: the settings file has an error. It's used until you quit.");
        return;
      }
      Log("Controller Priority " + (on ? "on: a controller that connects takes joystick 0 once the keyboard is idle." : "off."));
    }

    void SaveJoysticks()
    {
      if (!Settings.SaveJoysticks(Joysticks))
        Log("Couldn't save joysticks: the settings file has an error. They're used until you quit.");
    }

    public bool TypingElsewhere { get { return Front.MenuOpen; } }

    // The real Driver Station, which has to be in front for the keyboard to work in
    // virtual-controller mode (its window is where you enable and watch the robot).
    static readonly string[] DriverStationApps = { "DriverStation", "FRC Driver Station" };

    public bool KeyboardAppInFront()
    {
      if (S.KeyboardApps.Contains("*")) return true;   // "*" = the keyboard drives whatever is in front
      return Front.Is(S.KeyboardApps) || (S.VirtualXboxPad && Front.Is(DriverStationApps));
    }

    // The keyboard drives only while a keyboard app is in front and no menu is open.
    public bool KeyboardDriving() { return !TypingElsewhere && KeyboardAppInFront(); }

    bool wasPaused;
    DateTime? startedAt;
    HashSet<string> lastIds = new HashSet<string>();
    readonly KeyboardIdle keyboardIdle = new KeyboardIdle();

    void LogJoysticks(List<string> ids)
    {
      Log("Joysticks: " + string.Join(", ", Joysticks.Resolve(ids).Select((x, i) => i + " " + (x.Length == 0 ? "empty" : InputName(x)))) + ".");
    }

    string lastConnectError = "";

    void Tick()
    {
      var ce = Sim.LastError;
      if (!Sim.Connected && ce.Length > 0 && ce != lastConnectError) { lastConnectError = ce; Log("Can't connect to the simulator: " + ce); }
      Front.Update();
      bool paused = TypingElsewhere && KeyboardAppInFront();
      if (paused != wasPaused) Log(paused ? "Keyboard paused: a menu is open." : "Keyboard driving again.");
      wasPaused = paused;
      List<string> catchNames = TypingElsewhere ? null : Front.Lookup(S.CatchKeys);
      Keyboard.CatchNow = catchNames == null ? new HashSet<int>()
        : new HashSet<int>(catchNames.Select(Keys.Code).Where(c => c != null).Select(c => c.Value));

      Pads.Poll();
      // Joystick 0 and 1 are sent every tick; an empty slot, or one whose input
      // is unchecked, gets zeros. Slots whose input went away get zeros too, so
      // the robot never keeps driving on stale input.
      var slotsNow = new HashSet<int>();
      var ids = ControllerIds();
      var now = DateTime.Now;
      var keyboardState = KeyboardDriving() ? KeyboardJoystick.State(S, Keyboard.IsDown) : new JoystickState();
      keyboardIdle.Update(!keyboardState.IsNeutral, now);
      foreach (var id in ids.Where(x => !lastIds.Contains(x))) Joysticks.ControllerConnected(id, S.ControllerPriority);
      lastIds = new HashSet<string>(ids);
      // Fill empty joysticks. Not in the first second: controllers that were
      // already plugged in are still being reported, and the keyboard would
      // take the driver's joystick ahead of them.
      bool moved = startedAt.HasValue && (now - startedAt.Value).TotalSeconds >= 1 && Joysticks.AutoFill(ids, S.ControllerPriority);
      // Controller Priority: a newly connected controller takes joystick 0 from
      // the keyboard once nobody has used the keyboard for 2 seconds.
      if (Joysticks.TryPromote(ids, keyboardIdle.IsIdle(now))) moved = true;
      if (moved) { SaveJoysticks(); LogJoysticks(ids); }
      bool useVirtual = S.VirtualXboxPad && EnsureVirtualPad();
      realDriverStation = useVirtual;
      if (useVirtual) ApplyRealDriverStation();
      if (!S.VirtualXboxPad) StopVirtualPad();
      var shown = Joysticks.Resolve(ids);
      for (int slot = 0; slot < shown.Length; slot++)
      {
        var id = shown[slot];
        var state = new JoystickState();
        if (id.Length > 0 && Joysticks.IsEnabled(id))
        {
          if (id == JoystickAssignment.KeyboardId) state = keyboardState;
          else state = Pads.Connected[ids.IndexOf(id)].Read();
        }
        if (useVirtual) { if (slot < virtualPads.Length) virtualPads[slot].Send(state); }
        else Sim.Send(state.Message(slot));
        slotsNow.Add(slot);
      }
      if (!useVirtual) foreach (var slot in usedSlots.Except(slotsNow)) Sim.Send(new JoystickState().Message(slot));
      usedSlots = slotsNow;

      // The enable key toggles on each new press, only while the keyboard drives.
      if (!string.IsNullOrEmpty(S.ToggleEnableKey) && enableKey.Pressed(Keyboard.IsDown(S.ToggleEnableKey), KeyboardDriving()))
        ToggleEnabled();
      // With the real Driver Station in charge, it enables and disables the robot.
      if (!useVirtual) Sim.Send(DriverStation.Message(RobotEnabled, State.Mode, State.Station));
      var h = Changed;
      if (h != null) h();
    }

    // Shows what the real Driver Station is doing (enabled, mode, alliance station).
    void ApplyRealDriverStation()
    {
      bool? en; Mode? mode; string st;
      lock (dsLock)
      {
        en = dsEnabled; mode = dsMode; st = dsStation; dsEnabled = null; dsMode = null; dsStation = null;
        while (dsDebug.Count > 0) Log("Simulator sent: " + dsDebug.Dequeue());
      }
      if (en != null && en.Value != RobotEnabled) { RobotEnabled = en.Value; Log("Driver Station: robot " + (RobotEnabled ? "ENABLED." : "DISABLED.")); }
      if (mode != null && mode.Value != State.Mode) { State.Mode = mode.Value; State.Save(statePath); Log("Driver Station: mode " + State.Mode + "."); }
      if (st != null && st != State.Station) { State.Station = st; State.Save(statePath); Log("Driver Station: alliance station " + DriverStation.StationLabel(st) + "."); }
    }

    // With the real Driver Station in charge, the bridge can't change these; say so.
    bool DriverStationOwns()
    {
      if (!realDriverStation) return false;
      Log("The real Driver Station is in charge: change this there (the bridge shows what it does).");
      return true;
    }

    // --- Driver Station

    public void ToggleEnabled()
    {
      if (DriverStationOwns()) return;
      RobotEnabled = !RobotEnabled;
      Log(RobotEnabled ? "Robot ENABLED." : "Robot DISABLED.");
    }

    public void SetMode(Mode m)
    {
      if (DriverStationOwns()) return;
      // Switching modes disables the robot, like the real Driver Station.
      State.Mode = m;
      RobotEnabled = false;
      State.Save(statePath);
      Log("Mode: " + m + ". Robot disabled; enable it to run.");
    }

    public void SetStation(string s)
    {
      if (DriverStationOwns()) return;
      State.Station = s;
      State.Save(statePath);
      Log("Alliance station: " + DriverStation.StationLabel(s) + ".");
    }

    // --- Settings and controllers

    public void ReloadSettings()
    {
      var oldUrl = S.SimulatorURL;
      bool oldByPosition = S.NintendoButtonsByPosition;
      Settings.Load();
      LoadJoysticks();
      Controller.StickDeadzone = S.StickDeadzone;
      if (S.SimulatorURL != oldUrl) Sim.Reconnect();
      virtualPadFailed = false;
      if (S.NintendoButtonsByPosition != oldByPosition) Pads.Reload(S.NintendoButtonsByPosition);
      Log(Settings.Error.Length == 0 ? "Settings reloaded." : Settings.Error);
    }

    public void ReloadControllers()
    {
      Log("Looking for controllers...");
      Pads.Reload(S.NintendoButtonsByPosition);
    }

    public static void OpenFile(string path)
    {
      try { Process.Start(new ProcessStartInfo(path) { UseShellExecute = true }); }
      catch (Exception) { Process.Start("notepad.exe", "\"" + path + "\""); }
    }

    // --- Window layouts

    public void SnapWindows()
    {
      var layout = Layouts.CurrentWindows();
      if (layout.Count == 0)
      {
        Log("No window layout saved yet: arrange your windows, then use Choose Windows...");
        return;
      }
      int notOpen;
      var matches = LayoutMatcher.Match(layout, WindowOps.OpenWindows().Cast<OpenWindow>().ToList(), out notOpen);
      int moved = 0, refused = 0;
      foreach (var m in matches)
      {
        if (WindowOps.Move(m.Value.Handle, m.Key)) moved++; else refused++;
      }
      WindowOps.FocusInOrder(matches.Select(m => m.Value.Handle).ToList());
      string text = "Snapped " + moved + " window" + (moved == 1 ? "" : "s");
      if (notOpen > 0) text += "; " + notOpen + " saved window" + (notOpen == 1 ? " isn't" : "s aren't") + " open";
      if (refused > 0) text += "; " + refused + " couldn't be moved (run as administrator?)";
      Log(text + ".");
    }

    // --- Quit

    // Disables the robot and zeroes every joystick before quitting.
    public void ShutDown()
    {
      timer.Stop();
      // Unhook the keyboard first: Windows drops a hook whose thread stops responding.
      Keyboard.Dispose();
      StopVirtualPad();
      var messages = Enumerable.Range(0, 6).Select(slot => new JoystickState().Message(slot)).ToList();
      messages.Add(DriverStation.Message(false, State.Mode, State.Station));
      Sim.SendNow(messages, 1000);
      Sim.Stop();
    }
  }
}
