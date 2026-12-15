// Reading game controllers (through SDL2) and the keyboard on Windows.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;

namespace SimControllerBridge
{
  // One connected game controller.
  class Controller
  {
    public IntPtr Handle;
    public int InstanceId;
    public string Name = "game controller";
    public bool Nintendo;

    // SDL_JoystickPowerLevel: -1 unknown, 0 empty, 1 low, 2 medium, 3 full, 4 wired.
    // For Xbox controllers SDL gets it from XInputGetBatteryInformation.
    public int PowerLevel()
    {
      try { return Sdl.SDL_JoystickCurrentPowerLevel(Sdl.SDL_GameControllerGetJoystick(Handle)); }
      catch (EntryPointNotFoundException) { return -1; }
    }

    // Sticks closer to center than this read 0 (set from settings; fixes stick drift).
    public static double StickDeadzone = 0.10;
    public Action<string> Log;

    // A stick that rests off-center (drift) is learned when the controller connects: for
    // the first half second its sticks are sampled, and if they sit still within 0.25 of
    // center, that resting spot becomes zero. Until then the sticks read 0.
    const int CalibrationReads = 25;
    static readonly int[] StickAxes = { 0, 1, 4, 5 };
    readonly double[] center = new double[6];
    readonly double[] low = { 9, 9, 9, 9, 9, 9 };
    readonly double[] high = { -9, -9, -9, -9, -9, -9 };
    readonly double[] sum = new double[6];
    int reads;
    bool calibrated;

    void Calibrate(double[] raw)
    {
      foreach (int a in StickAxes) { sum[a] += raw[a]; if (raw[a] < low[a]) low[a] = raw[a]; if (raw[a] > high[a]) high[a] = raw[a]; }
      if (++reads < CalibrationReads) return;
      calibrated = true;
      var note = new List<string>();
      foreach (int a in StickAxes)
      {
        double mean = sum[a] / reads;
        if (high[a] - low[a] < 0.06 && Math.Abs(mean) <= 0.25) center[a] = mean;   // otherwise it was moving: leave it
        note.Add(string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:+0.00;-0.00;0.00}", center[a]));
      }
      if (Log != null) Log(Name + " stick rest offsets (LX, LY, RX, RY): " + string.Join(", ", note) + ".");
    }

    // Starts the resting-center measurement again (the controller must be untouched).
    public void Recalibrate()
    {
      reads = 0; calibrated = false;
      for (int i = 0; i < 6; i++) { sum[i] = 0; low[i] = 9; high[i] = -9; center[i] = 0; }
    }

    // Xbox layout. SDL's controller API already maps Xbox, PlayStation and
    // Nintendo controllers onto it; with SDL_GAMECONTROLLER_USE_BUTTON_LABELS
    // off, A/B/X/Y mean bottom/right/left/top on every controller.
    public JoystickState Read()
    {
      var s = new JoystickState();
      Func<int, double> axis = a => Math.Max(-1.0, Sdl.SDL_GameControllerGetAxis(Handle, a) / 32767.0);
      Func<int, bool> button = b => Sdl.SDL_GameControllerGetButton(Handle, b) != 0;
      // SDL's Y axes are already positive when pushed down, like WPILib's.
      s.Axes = new[]
      {
        axis(Sdl.AXIS_LEFTX), axis(Sdl.AXIS_LEFTY), axis(Sdl.AXIS_TRIGGERLEFT),
        axis(Sdl.AXIS_TRIGGERRIGHT), axis(Sdl.AXIS_RIGHTX), axis(Sdl.AXIS_RIGHTY),
      };
      if (!calibrated) Calibrate(s.Axes);
      foreach (int a in StickAxes) s.Axes[a] = calibrated ? Math.Max(-1.0, Math.Min(1.0, s.Axes[a] - center[a])) : 0.0;
      JoystickState.RadialDeadzone(ref s.Axes[0], ref s.Axes[1], StickDeadzone);
      JoystickState.RadialDeadzone(ref s.Axes[4], ref s.Axes[5], StickDeadzone);
      s.Buttons = new[]
      {
        button(Sdl.BUTTON_A), button(Sdl.BUTTON_B), button(Sdl.BUTTON_X), button(Sdl.BUTTON_Y),
        button(Sdl.BUTTON_LEFTSHOULDER), button(Sdl.BUTTON_RIGHTSHOULDER),
        button(Sdl.BUTTON_BACK), button(Sdl.BUTTON_START),
        button(Sdl.BUTTON_LEFTSTICK), button(Sdl.BUTTON_RIGHTSTICK),
      };
      s.Pov = JoystickState.PovAngle(button(Sdl.BUTTON_DPAD_UP), button(Sdl.BUTTON_DPAD_RIGHT),
                                     button(Sdl.BUTTON_DPAD_DOWN), button(Sdl.BUTTON_DPAD_LEFT));
      return s;
    }
  }

  class Controllers
  {
    readonly List<Controller> list = new List<Controller>();
    readonly Action<string> log;
    readonly byte[] ev = new byte[64];   // SDL_Event is 56 bytes
    bool started;
    bool byPosition = true;
    public string Error = "";
    // Set while the bridge's own virtual Xbox 360 pad is appearing, so it isn't read back.
    // Says whether a controller with these USB ids is one of the bridge's own virtual pads.
    public Func<ushort, ushort, bool> IsVirtualPad;

    public Controllers(Action<string> log) { this.log = log; }

    public IReadOnlyList<Controller> Connected { get { return list; } }

    public void Start(bool nintendoButtonsByPosition)
    {
      byPosition = nintendoButtonsByPosition;
      try
      {
        // Keep reading controllers while other apps are in front.
        Sdl.SDL_SetHint("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1");
        // "0": A/B/X/Y by position (bottom/right/left/top) on Nintendo controllers too.
        Sdl.SDL_SetHint("SDL_GAMECONTROLLER_USE_BUTTON_LABELS", byPosition ? "0" : "1");
        if (Sdl.SDL_Init(Sdl.INIT_GAMECONTROLLER) != 0)
        {
          Error = "Couldn't start controller support: " + Sdl.Error();
          log(Error);
          return;
        }
        started = true;
      }
      catch (DllNotFoundException)
      {
        Error = "SDL2.dll is missing; it must be next to the app. Controllers are off.";
        log(Error);
      }
    }

    // Closes and reopens every controller, for one that reconnected but wasn't
    // picked up, or after the Nintendo button setting changed.
    public void Reload(bool nintendoButtonsByPosition)
    {
      if (!started) { Start(nintendoButtonsByPosition); return; }
      foreach (var c in list) Sdl.SDL_GameControllerClose(c.Handle);
      list.Clear();
      Sdl.SDL_QuitSubSystem(Sdl.INIT_GAMECONTROLLER);
      started = false;
      Start(nintendoButtonsByPosition);
      Poll();
      log(list.Count == 0 ? "No controllers found." : "Found " + list.Count + " controller" + (list.Count == 1 ? "" : "s") + ".");
    }

    // Handles connect and disconnect events and refreshes controller state. Call on
    // the thread that started SDL, about 50 times a second.
    public void Poll()
    {
      if (!started) return;
      while (Sdl.SDL_PollEvent(ev) == 1)
      {
        uint type = BitConverter.ToUInt32(ev, 0);
        int which = BitConverter.ToInt32(ev, 8);
        if (type == Sdl.CONTROLLERDEVICEADDED) Open(which);
        else if (type == Sdl.CONTROLLERDEVICEREMOVED) Close(which);
      }
      // Belt and braces: drop any that went away without an event.
      foreach (var c in list.Where(c => Sdl.SDL_GameControllerGetAttached(c.Handle) == 0).ToList())
        Close(c.InstanceId);
    }

    void Open(int deviceIndex)
    {
      if (Sdl.SDL_IsGameController(deviceIndex) == 0) return;
      var h = Sdl.SDL_GameControllerOpen(deviceIndex);
      if (h == IntPtr.Zero) return;
      int id = Sdl.SDL_JoystickInstanceID(Sdl.SDL_GameControllerGetJoystick(h));
      if (list.Any(c => c.InstanceId == id)) return;   // already open
      int type = Sdl.SDL_GameControllerGetType(h);
      var name = Sdl.Utf8(Sdl.SDL_GameControllerName(h));
      ushort vid = 0, pid = 0;
      try { vid = Sdl.SDL_GameControllerGetVendor(h); pid = Sdl.SDL_GameControllerGetProduct(h); }
      catch (EntryPointNotFoundException) { }
      if (IsVirtualPad != null && IsVirtualPad(vid, pid))
      {
        Sdl.SDL_GameControllerClose(h);
        return;
      }
      var c2 = new Controller
      {
        Handle = h, InstanceId = id, Name = string.IsNullOrEmpty(name) ? "game controller" : name,
        Nintendo = type == Sdl.TYPE_SWITCH_PRO || type == Sdl.TYPE_JOYCON_LEFT || type == Sdl.TYPE_JOYCON_RIGHT || type == Sdl.TYPE_JOYCON_PAIR,
      };
      c2.Log = log;
      list.Add(c2);
      log("Controller connected: " + c2.Name + (c2.Nintendo && byPosition ? " (face buttons by position)" : ""));
    }

    void Close(int instanceId)
    {
      var c = list.FirstOrDefault(x => x.InstanceId == instanceId);
      if (c == null) return;
      Sdl.SDL_GameControllerClose(c.Handle);
      list.Remove(c);
      log("Controller disconnected: " + c.Name + ".");
    }
  }

  // The app in front, and whether the keyboard should drive the robot.
  class ForegroundApp
  {
    readonly Dictionary<uint, string[]> names = new Dictionary<uint, string[]>();
    public uint Pid;
    public string ProcessName = "";
    // Process name plus the program's own name (its file description), so
    // "Elastic" matches elastic_dashboard.exe.
    public string[] Names = new string[0];
    public bool MenuOpen;

    public void Update()
    {
      var h = Win32.GetForegroundWindow();
      uint pid;
      uint thread = Win32.GetWindowThreadProcessId(h, out pid);
      Pid = pid;
      if (!names.TryGetValue(pid, out Names))
      {
        Names = Lookup(pid);
        if (names.Count > 200) names.Clear();
        names[pid] = Names;
      }
      ProcessName = Names.Length > 0 ? Names[0] : "";
      // An open menu (e.g. the File menu, or a right-click menu) takes the keys,
      // like the macOS app's check for open menus.
      var info = new Win32.GUITHREADINFO { cbSize = Marshal.SizeOf(typeof(Win32.GUITHREADINFO)) };
      MenuOpen = thread != 0 && Win32.GetGUIThreadInfo(thread, ref info)
        && (info.flags & (Win32.GUI_INMENUMODE | Win32.GUI_POPUPMENUMODE)) != 0;
    }

    static string[] Lookup(uint pid)
    {
      var result = new List<string>();
      try
      {
        var path = Win32.ProcessPath(pid);
        if (path.Length > 0)
        {
          result.Add(Path.GetFileNameWithoutExtension(path));
          var info = FileVersionInfo.GetVersionInfo(path);
          if (!string.IsNullOrEmpty(info.FileDescription)) result.Add(info.FileDescription.Trim());
          if (!string.IsNullOrEmpty(info.ProductName)) result.Add(info.ProductName.Trim());
        }
        else
        {
          result.Add(Process.GetProcessById((int)pid).ProcessName);
        }
      }
      catch (Exception) { }
      return result.ToArray();
    }

    public bool Is(IEnumerable<string> apps)
    {
      return apps.Any(a => Names.Any(n => string.Equals(n, a, StringComparison.OrdinalIgnoreCase)));
    }

    // The settings key (an app name in catchKeys) that matches the front app, if any.
    public List<string> Lookup(Dictionary<string, List<string>> byApp)
    {
      foreach (var kv in byApp)
        if (Names.Any(n => string.Equals(n, kv.Key, StringComparison.OrdinalIgnoreCase))) return kv.Value;
      return null;
    }
  }

  // The keyboard joystick's key reading, plus "catchKeys": keys hidden from a
  // given app while it's in front (default: AdvantageScope's L, which pauses its
  // live view), so they only drive the robot. Uses a low-level keyboard hook;
  // Windows needs no permission for either.
  class KeyboardInput : IDisposable
  {
    readonly HashSet<int> caughtDown = new HashSet<int>();
    readonly Win32.LowLevelKeyboardProc proc;   // kept alive while hooked
    IntPtr hook;
    // Set every tick from the UI thread; read in the hook (same thread).
    public HashSet<int> CatchNow = new HashSet<int>();

    public KeyboardInput()
    {
      proc = HookProc;
    }

    public bool Install()
    {
      hook = Win32.SetWindowsHookEx(Win32.WH_KEYBOARD_LL, proc, Win32.GetModuleHandle(null), 0);
      return hook != IntPtr.Zero;
    }

    IntPtr HookProc(int nCode, IntPtr wParam, IntPtr lParam)
    {
      if (nCode >= 0)
      {
        var k = (Win32.KBDLLHOOKSTRUCT)Marshal.PtrToStructure(lParam, typeof(Win32.KBDLLHOOKSTRUCT));
        int vk = (int)k.vkCode;
        int msg = wParam.ToInt32();
        bool up = msg == Win32.WM_KEYUP || msg == Win32.WM_SYSKEYUP;
        // Always swallow the key-up of a key we caught, so none stay stuck down.
        if (up && caughtDown.Remove(vk)) return new IntPtr(1);
        if (!up && (caughtDown.Contains(vk) || (CatchNow.Contains(vk) && !ModifierDown())))
        {
          caughtDown.Add(vk);
          return new IntPtr(1);
        }
      }
      return Win32.CallNextHookEx(hook, nCode, wParam, lParam);
    }

    static bool ModifierDown()
    {
      return Win32.KeyDown(0x11) || Win32.KeyDown(0x12) || Win32.KeyDown(0x5B) || Win32.KeyDown(0x5C);
    }

    public bool IsDown(string name)
    {
      var code = Keys.Code(name);
      if (code == null) return false;
      // A caught key never reaches Windows' key state, so count it separately.
      return caughtDown.Contains(code.Value) || Win32.KeyDown(code.Value);
    }

    public void Dispose()
    {
      if (hook != IntPtr.Zero) Win32.UnhookWindowsHookEx(hook);
      hook = IntPtr.Zero;
    }
  }
}
