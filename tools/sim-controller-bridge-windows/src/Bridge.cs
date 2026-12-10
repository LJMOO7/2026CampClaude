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
    public readonly KeyboardInput Keyboard = new KeyboardInput();
    public readonly ForegroundApp Front = new ForegroundApp();
    readonly EnableKey enableKey = new EnableKey();
    HashSet<int> usedSlots = new HashSet<int>();
    readonly Timer timer = new Timer { Interval = 20 };

    public bool RobotEnabled = true;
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
      // Alliance station from the command line if given (like the macOS app).
      if (args.Length > 0 && DriverStation.Stations.Contains(args[0].ToLowerInvariant())) State.Station = args[0].ToLowerInvariant();
      Pads = new Controllers(Log);
      Sim = new SimConnection(() => S.SimulatorURL);
      Sim.OnConnected += () =>
      {
        // A newly started sim always begins enabled, so a disable from an
        // earlier sim doesn't carry over.
        RobotEnabled = true;
        Log("Connected to the simulator. Robot enabled (" + State.Mode + ", " + DriverStation.StationLabel(State.Station) + ").");
      };
      Sim.OnLost += () => Log("Lost connection to the simulator. Retrying...");
    }

    public void Start()
    {
      Pads.Start(S.NintendoButtonsByPosition);
      KeysCaught = Keyboard.Install();
      if (!KeysCaught) Log("Couldn't watch the keyboard for catchKeys; driving keys still work.");
      Sim.Start();
      Log("Waiting for the simulator at " + S.SimulatorURL + " ...");
      timer.Tick += (s, e) => Tick();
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

    public List<Controller> ActiveControllers()
    {
      return State.Inputs == Inputs.KeyboardOnly ? new List<Controller>() : Pads.Connected.ToList();
    }

    public int KeyboardSlot() { return Slots.KeyboardSlot(S, State.Inputs, Pads.Connected.Count); }

    public List<int> ControllerSlots(int count) { return Slots.ControllerSlots(S, KeyboardSlot(), count); }

    public bool TypingElsewhere { get { return Front.MenuOpen; } }

    public bool KeyboardAppInFront() { return Front.Is(S.KeyboardApps); }

    // The keyboard drives only while a keyboard app is in front and no menu is open.
    public bool KeyboardDriving() { return !TypingElsewhere && KeyboardAppInFront(); }

    bool wasPaused;

    void Tick()
    {
      Front.Update();
      bool paused = TypingElsewhere && KeyboardAppInFront();
      if (paused != wasPaused) Log(paused ? "Keyboard paused: a menu is open." : "Keyboard driving again.");
      wasPaused = paused;
      List<string> catchNames = TypingElsewhere ? null : Front.Lookup(S.CatchKeys);
      Keyboard.CatchNow = catchNames == null ? new HashSet<int>()
        : new HashSet<int>(catchNames.Select(Keys.Code).Where(c => c != null).Select(c => c.Value));

      Pads.Poll();
      // Slots whose input went away get zeros, so the robot never keeps
      // driving on stale input.
      var slotsNow = new HashSet<int>();
      var pads = ActiveControllers();
      var slots = ControllerSlots(pads.Count);
      for (int i = 0; i < Math.Min(pads.Count, slots.Count); i++)
      {
        Sim.Send(pads[i].Read().Message(slots[i]));
        slotsNow.Add(slots[i]);
      }
      int keyboard = KeyboardSlot();
      if (keyboard >= 0 && keyboard <= 5)
      {
        var state = KeyboardDriving() ? KeyboardJoystick.State(S, Keyboard.IsDown) : new JoystickState();
        Sim.Send(state.Message(keyboard));
        slotsNow.Add(keyboard);
      }
      foreach (var slot in usedSlots.Except(slotsNow)) Sim.Send(new JoystickState().Message(slot));
      usedSlots = slotsNow;

      // The enable key toggles on each new press, only while the keyboard drives.
      if (!string.IsNullOrEmpty(S.ToggleEnableKey) && enableKey.Pressed(Keyboard.IsDown(S.ToggleEnableKey), KeyboardDriving()))
        ToggleEnabled();
      Sim.Send(DriverStation.Message(RobotEnabled, State.Mode, State.Station));
      var h = Changed;
      if (h != null) h();
    }

    // --- Driver Station

    public void ToggleEnabled()
    {
      RobotEnabled = !RobotEnabled;
      Log(RobotEnabled ? "Robot ENABLED." : "Robot DISABLED.");
    }

    public void SetMode(Mode m)
    {
      // Switching modes disables the robot, like the real Driver Station.
      State.Mode = m;
      RobotEnabled = false;
      State.Save(statePath);
      Log("Mode: " + m + ". Robot disabled; enable it to run.");
    }

    public void SetStation(string s)
    {
      State.Station = s;
      State.Save(statePath);
      Log("Alliance station: " + DriverStation.StationLabel(s) + ".");
    }

    public void SetInputs(Inputs i)
    {
      State.Inputs = i;
      State.Save(statePath);
      Log("Driver: " + Slots.Label(i) + ".");
    }

    // --- Settings and controllers

    public void ReloadSettings()
    {
      var oldUrl = S.SimulatorURL;
      bool oldByPosition = S.NintendoButtonsByPosition;
      Settings.Load();
      if (S.SimulatorURL != oldUrl) Sim.Reconnect();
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
      var messages = Enumerable.Range(0, 6).Select(slot => new JoystickState().Message(slot)).ToList();
      messages.Add(DriverStation.Message(false, State.Mode, State.Station));
      Sim.SendNow(messages, 1000);
      Sim.Stop();
    }
  }
}
