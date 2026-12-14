// Sim Controller Bridge for Windows: the parts that don't depend on Windows.
// Settings, joystick and Driver Station messages, joystick slots, the keyboard
// joystick, window layouts, and the simulator connection. The tests in
// ../tests run this file on any OS (with Mono), so keep Windows APIs out of it.

using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net.WebSockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Web.Script.Serialization;

namespace SimControllerBridge
{
  // ---------------------------------------------------------------- JSON

  public static class Json
  {
    // Objects come back as Dictionary<string, object>, arrays as object[].
    public static object Parse(string text)
    {
      return new JavaScriptSerializer { MaxJsonLength = int.MaxValue }.DeserializeObject(text);
    }

    public static string Write(object value, bool pretty = false)
    {
      var sb = new StringBuilder();
      WriteValue(sb, value, pretty, 0);
      return sb.ToString();
    }

    static void WriteValue(StringBuilder sb, object v, bool pretty, int depth)
    {
      if (v == null) { sb.Append("null"); return; }
      if (v is string s) { WriteString(sb, s); return; }
      if (v is bool b) { sb.Append(b ? "true" : "false"); return; }
      if (v is double d) { sb.Append(FormatNumber(d)); return; }
      if (v is float f) { sb.Append(FormatNumber(f)); return; }
      if (v is int || v is long || v is decimal || v is short)
      {
        sb.Append(Convert.ToString(v, CultureInfo.InvariantCulture));
        return;
      }
      string pad = pretty ? "\n" + new string(' ', 2 * (depth + 1)) : "";
      string end = pretty ? "\n" + new string(' ', 2 * depth) : "";
      if (v is System.Collections.IDictionary dict)
      {
        var keys = dict.Keys.Cast<object>().Select(k => k.ToString()).ToList();
        if (pretty) keys.Sort(StringComparer.Ordinal);
        if (keys.Count == 0) { sb.Append("{}"); return; }
        sb.Append('{');
        for (int i = 0; i < keys.Count; i++)
        {
          if (i > 0) sb.Append(',');
          sb.Append(pad);
          WriteString(sb, keys[i]);
          sb.Append(pretty ? ": " : ":");
          WriteValue(sb, dict[keys[i]], pretty, depth + 1);
        }
        sb.Append(end).Append('}');
        return;
      }
      if (v is System.Collections.IEnumerable list)
      {
        var items = list.Cast<object>().ToList();
        if (items.Count == 0) { sb.Append("[]"); return; }
        sb.Append('[');
        for (int i = 0; i < items.Count; i++)
        {
          if (i > 0) sb.Append(',');
          sb.Append(pad);
          WriteValue(sb, items[i], pretty, depth + 1);
        }
        sb.Append(end).Append(']');
        return;
      }
      WriteString(sb, v.ToString());
    }

    static string FormatNumber(double d)
    {
      if (double.IsNaN(d) || double.IsInfinity(d)) return "0";
      return d.ToString("R", CultureInfo.InvariantCulture);
    }

    static void WriteString(StringBuilder sb, string s)
    {
      sb.Append('"');
      foreach (char c in s)
      {
        switch (c)
        {
          case '"': sb.Append("\\\""); break;
          case '\\': sb.Append("\\\\"); break;
          case '\n': sb.Append("\\n"); break;
          case '\r': sb.Append("\\r"); break;
          case '\t': sb.Append("\\t"); break;
          default:
            if (c < 0x20) sb.Append("\\u").Append(((int)c).ToString("x4"));
            else sb.Append(c);
            break;
        }
      }
      sb.Append('"');
    }

    // Helpers for reading parsed JSON with a fallback when a field is missing.
    public static Dictionary<string, object> Obj(object o)
    {
      return o as Dictionary<string, object>;
    }

    public static List<string> Strings(object o)
    {
      var arr = o as object[];
      if (arr == null) throw new FormatException("expected a list of strings");
      return arr.Select(x => x as string ?? throw new FormatException("expected a string")).ToList();
    }

    public static int Int(object o)
    {
      if (o is int i) return i;
      if (o is long l) return (int)l;
      if (o is decimal m && m == Math.Floor(m)) return (int)m;
      if (o is double d && d == Math.Floor(d)) return (int)d;
      throw new FormatException("expected a whole number");
    }
  }

  // ---------------------------------------------------------------- Settings

  public class AxisKeys
  {
    public int Axis;                          // 0-based (Xbox: 0 LX, 1 LY, 2 LT, 3 RT, 4 RX, 5 RY)
    public List<string> Negative = new List<string>();
    public List<string> Positive = new List<string>();
  }

  public class PovKeys
  {
    public List<string> Up = new List<string> { "up" };
    public List<string> Right = new List<string> { "right" };
    public List<string> Down = new List<string> { "down" };
    public List<string> Left = new List<string> { "left" };
  }

  public class Settings
  {
    public string SimulatorURL = "ws://localhost:3300/wpilibws";
    // From before joystickSlots; still read and written so older files and the
    // macOS app keep working. keyboardSlot -1 starts the keyboard disabled.
    public int FirstControllerSlot = 0;
    public int KeyboardSlot = 1;
    public bool NintendoButtonsByPosition = true;
    // Process names (without .exe) or program names, matched without case.
    public List<string> KeyboardApps = new List<string> { "java", "javaw", "AdvantageScope", "elastic_dashboard", "Elastic" };
    public List<AxisKeys> KeyboardAxes = new List<AxisKeys>
    {
      new AxisKeys { Axis = 0, Negative = { "a" }, Positive = { "d" } },        // left stick X
      new AxisKeys { Axis = 1, Negative = { "w" }, Positive = { "s" } },        // left stick Y (down is +)
      new AxisKeys { Axis = 2, Positive = { "f" } },                            // left trigger
      new AxisKeys { Axis = 3, Positive = { "g" } },                            // right trigger
      new AxisKeys { Axis = 4, Negative = { "q", "j" }, Positive = { "e", "l" } }, // right stick X
    };
    public Dictionary<string, int> KeyboardButtons = new Dictionary<string, int>
    {
      { "z", 1 }, { "x", 2 }, { "c", 3 }, { "v", 4 }, { "r", 5 }, { "t", 6 },
    };
    public PovKeys KeyboardPov = new PovKeys();
    public string ToggleEnableKey = "return";  // "" turns it off
    public Dictionary<string, List<string>> CatchKeys = new Dictionary<string, List<string>>
    {
      { "AdvantageScope", new List<string> { "l" } },
    };
    // Set in the Joysticks window (see JoystickAssignment).
    public List<string> JoystickSlots = new List<string> { JoystickAssignment.AnyController, JoystickAssignment.KeyboardId };
    public List<string> DisabledInputs = new List<string>();
    // A controller that connects while the keyboard drives takes joystick 0 once
    // the keyboard is idle (see JoystickAssignment.TryPromote).
    public bool ControllerPriority = true;
    // Use the real Driver Station: the bridge stops sending joysticks and enable
    // to the simulator and instead plays joystick 0 through a virtual Xbox 360
    // controller (needs the ViGEmBus driver). See VirtualPad.cs.
    public bool VirtualXboxPad = false;
    // Controller sticks within this distance of center read 0 (cures stick drift);
    // the rest of the travel is stretched to still reach 1. 0 turns it off.
    public double StickDeadzone = 0.10;
    // False when the file predates these keys, so older choices can be carried over.
    public bool HasJoystickKeys = true;

    // Same field names as the macOS app's settings.json.
    public Dictionary<string, object> ToJsonObject()
    {
      return new Dictionary<string, object>
      {
        { "simulatorURL", SimulatorURL },
        { "firstControllerSlot", FirstControllerSlot },
        { "keyboardSlot", KeyboardSlot },
        { "nintendoButtonsByPosition", NintendoButtonsByPosition },
        { "keyboardApps", KeyboardApps },
        { "keyboardAxes", KeyboardAxes.Select(a => (object)new Dictionary<string, object>
            { { "axis", a.Axis }, { "negative", a.Negative }, { "positive", a.Positive } }).ToList() },
        { "keyboardButtons", KeyboardButtons.ToDictionary(kv => kv.Key, kv => (object)kv.Value) },
        { "keyboardPov", new Dictionary<string, object>
            { { "up", KeyboardPov.Up }, { "right", KeyboardPov.Right }, { "down", KeyboardPov.Down }, { "left", KeyboardPov.Left } } },
        { "toggleEnableKey", ToggleEnableKey },
        { "catchKeys", CatchKeys.ToDictionary(kv => kv.Key, kv => (object)kv.Value) },
        { "joystickSlots", JoystickSlots },
        { "disabledInputs", DisabledInputs },
        { "controllerPriority", ControllerPriority },
        { "virtualXboxPad", VirtualXboxPad },
        { "stickDeadzone", StickDeadzone },
      };
    }

    // Missing fields keep their defaults, so a settings file only needs the
    // values you want to change. Throws FormatException for a broken file.
    public static Settings FromJson(string text)
    {
      var root = Json.Obj(Json.Parse(text)) ?? throw new FormatException("the file must be a JSON object");
      var s = new Settings();
      object v;
      if (root.TryGetValue("simulatorURL", out v)) s.SimulatorURL = v as string ?? throw new FormatException("simulatorURL must be text");
      if (root.TryGetValue("firstControllerSlot", out v)) s.FirstControllerSlot = Json.Int(v);
      if (root.TryGetValue("keyboardSlot", out v)) s.KeyboardSlot = Json.Int(v);
      if (root.TryGetValue("nintendoButtonsByPosition", out v)) s.NintendoButtonsByPosition = v is bool b ? b : throw new FormatException("nintendoButtonsByPosition must be true or false");
      if (root.TryGetValue("keyboardApps", out v)) s.KeyboardApps = Json.Strings(v);
      if (root.TryGetValue("keyboardAxes", out v))
      {
        var arr = v as object[] ?? throw new FormatException("keyboardAxes must be a list");
        s.KeyboardAxes = arr.Select(o =>
        {
          var a = Json.Obj(o) ?? throw new FormatException("each keyboardAxes entry must be an object");
          return new AxisKeys
          {
            Axis = Json.Int(a["axis"]),
            Negative = a.ContainsKey("negative") ? Json.Strings(a["negative"]) : new List<string>(),
            Positive = a.ContainsKey("positive") ? Json.Strings(a["positive"]) : new List<string>(),
          };
        }).ToList();
      }
      if (root.TryGetValue("keyboardButtons", out v))
      {
        var o = Json.Obj(v) ?? throw new FormatException("keyboardButtons must be an object");
        s.KeyboardButtons = o.ToDictionary(kv => kv.Key, kv => Json.Int(kv.Value));
      }
      if (root.TryGetValue("keyboardPov", out v))
      {
        var o = Json.Obj(v) ?? throw new FormatException("keyboardPov must be an object");
        var p = new PovKeys();
        if (o.ContainsKey("up")) p.Up = Json.Strings(o["up"]);
        if (o.ContainsKey("right")) p.Right = Json.Strings(o["right"]);
        if (o.ContainsKey("down")) p.Down = Json.Strings(o["down"]);
        if (o.ContainsKey("left")) p.Left = Json.Strings(o["left"]);
        s.KeyboardPov = p;
      }
      if (root.TryGetValue("toggleEnableKey", out v)) s.ToggleEnableKey = v as string ?? throw new FormatException("toggleEnableKey must be text");
      if (root.TryGetValue("catchKeys", out v))
      {
        var o = Json.Obj(v) ?? throw new FormatException("catchKeys must be an object");
        s.CatchKeys = o.ToDictionary(kv => kv.Key, kv => Json.Strings(kv.Value));
      }
      s.HasJoystickKeys = root.ContainsKey("joystickSlots");
      if (root.TryGetValue("joystickSlots", out v)) s.JoystickSlots = Json.Strings(v);
      if (root.TryGetValue("disabledInputs", out v)) s.DisabledInputs = Json.Strings(v);
      if (root.TryGetValue("controllerPriority", out v)) s.ControllerPriority = v is bool cp ? cp : throw new FormatException("controllerPriority must be true or false");
      if (root.TryGetValue("stickDeadzone", out v))
      {
        double dz = (v is IConvertible && !(v is string) && !(v is bool)) ? Convert.ToDouble(v, CultureInfo.InvariantCulture) : double.NaN;
        if (double.IsNaN(dz) || dz < 0 || dz >= 1) throw new FormatException("stickDeadzone must be a number from 0 up to (not including) 1");
        s.StickDeadzone = dz;
      }
      if (root.TryGetValue("virtualXboxPad", out v)) s.VirtualXboxPad = v is bool vp ? vp : throw new FormatException("virtualXboxPad must be true or false");
      return s;
    }

    public IEnumerable<string> AllKeyNames()
    {
      var names = new List<string>();
      foreach (var a in KeyboardAxes) { names.AddRange(a.Negative); names.AddRange(a.Positive); }
      names.AddRange(KeyboardButtons.Keys);
      names.AddRange(KeyboardPov.Up); names.AddRange(KeyboardPov.Right);
      names.AddRange(KeyboardPov.Down); names.AddRange(KeyboardPov.Left);
      foreach (var list in CatchKeys.Values) names.AddRange(list);
      if (!string.IsNullOrEmpty(ToggleEnableKey)) names.Add(ToggleEnableKey);
      return names;
    }
  }

  // Loads settings.json, writing the defaults on first run.
  public class SettingsFile
  {
    public readonly string Path;
    public Settings Current = new Settings();
    public string Error = "";

    public SettingsFile(string path) { Path = path; }

    public void Load()
    {
      try
      {
        if (!File.Exists(Path))
        {
          Directory.CreateDirectory(System.IO.Path.GetDirectoryName(Path));
          File.WriteAllText(Path, Json.Write(new Settings().ToJsonObject(), pretty: true) + "\n");
        }
        Current = Settings.FromJson(File.ReadAllText(Path));
        Error = "";
      }
      catch (Exception e)
      {
        Error = "Settings file has an error; using defaults. (" + e.Message + ")";
        Current = new Settings();
      }
      var unknown = Current.AllKeyNames().Where(k => Keys.Code(k) == null).Distinct().OrderBy(k => k).ToList();
      if (unknown.Count > 0) Error = "Unknown key names in settings: " + string.Join(", ", unknown);
    }

    // Saves the joystick slots and disabled inputs into the file, keeping every
    // other key the user has. Returns false (and writes nothing) if the file
    // can't be read as JSON, so a file with a typo isn't overwritten.
    public bool SaveJoysticks(JoystickAssignment a)
    {
      var slots = a.Saved.ToList();
      var disabled = a.Disabled.OrderBy(x => x, StringComparer.Ordinal).ToList();
      if (!Merge(root => { root["joystickSlots"] = slots; root["disabledInputs"] = disabled; })) return false;
      Current.JoystickSlots = slots;
      Current.DisabledInputs = disabled;
      Current.HasJoystickKeys = true;
      return true;
    }

    public bool SaveVirtualXboxPad(bool on)
    {
      if (!Merge(root => root["virtualXboxPad"] = on)) return false;
      Current.VirtualXboxPad = on;
      return true;
    }

    public bool SaveControllerPriority(bool on)
    {
      if (!Merge(root => root["controllerPriority"] = on)) return false;
      Current.ControllerPriority = on;
      return true;
    }

    // Read-modify-write of the file, keeping every key it doesn't set.
    bool Merge(Action<Dictionary<string, object>> change)
    {
      try
      {
        var root = File.Exists(Path) ? Json.Obj(Json.Parse(File.ReadAllText(Path))) : new Dictionary<string, object>();
        if (root == null) return false;
        change(root);
        Directory.CreateDirectory(System.IO.Path.GetDirectoryName(Path));
        File.WriteAllText(Path, Json.Write(root, pretty: true) + "\n");
        return true;
      }
      catch (Exception) { return false; }
    }
  }

  // ---------------------------------------------------------------- Keys

  // Key names in settings -> Windows virtual-key codes (US layout positions).
  // The names match the macOS app's, so the same settings work on both.
  public static class Keys
  {
    static readonly Dictionary<string, int> codes = Build();

    static Dictionary<string, int> Build()
    {
      var d = new Dictionary<string, int>();
      for (char c = 'a'; c <= 'z'; c++) d[c.ToString()] = char.ToUpperInvariant(c);
      for (char c = '0'; c <= '9'; c++) d[c.ToString()] = c;
      d["up"] = 0x26; d["down"] = 0x28; d["left"] = 0x25; d["right"] = 0x27;
      d["space"] = 0x20; d["return"] = 0x0D; d["enter"] = 0x0D; d["tab"] = 0x09; d["escape"] = 0x1B;
      d["delete"] = 0x08; d["backspace"] = 0x08; d["forwarddelete"] = 0x2E;
      d["shift"] = 0x10; d["control"] = 0x11; d["option"] = 0x12; d["alt"] = 0x12;
      d["command"] = 0x5B; d["windows"] = 0x5B;
      d["-"] = 0xBD; d["="] = 0xBB; d["["] = 0xDB; d["]"] = 0xDD; d[";"] = 0xBA; d["'"] = 0xDE;
      d[","] = 0xBC; d["."] = 0xBE; d["/"] = 0xBF; d["`"] = 0xC0; d["\\"] = 0xDC;
      return d;
    }

    public static int? Code(string name)
    {
      int c;
      return name != null && codes.TryGetValue(name.ToLowerInvariant(), out c) ? c : (int?)null;
    }
  }

  // ---------------------------------------------------------------- Joysticks

  // A joystick in XboxController layout.
  // Axes: 0 left X, 1 left Y, 2 left trigger, 3 right trigger, 4 right X, 5 right Y.
  // Buttons: A, B, X, Y, left bumper, right bumper, Back, Start, left stick, right stick.
  // WPILib Y axes are positive when pushed down.
  public class JoystickState
  {
    public double[] Axes = new double[6];
    public bool[] Buttons = new bool[10];
    public int Pov = -1;

    // Nothing pushed or pressed.
    public bool IsNeutral { get { return Axes.All(a => a == 0) && Buttons.All(b => !b) && Pov == -1; } }

    public string Message(int slot)
    {
      return Json.Write(new Dictionary<string, object>
      {
        { "type", "Joystick" },
        { "device", slot.ToString(CultureInfo.InvariantCulture) },
        { "data", new Dictionary<string, object>
          { { ">axes", Axes }, { ">buttons", Buttons }, { ">povs", new[] { Pov } } } },
      });
    }

    // Ignores stick drift: inside a circle of radius dz around the center the stick reads
    // 0, and outside it the rest of the travel is stretched so full deflection is still 1.
    public static void RadialDeadzone(ref double x, ref double y, double dz)
    {
      if (dz <= 0) return;
      double m = Math.Sqrt(x * x + y * y);
      if (m <= dz) { x = 0; y = 0; return; }
      double scale = Math.Min(1.0, (m - dz) / (1.0 - dz)) / m;
      x *= scale; y *= scale;
    }

    // WPILib POV angle: 0 = up, clockwise in degrees, -1 = not pressed.
    public static int PovAngle(bool up, bool right, bool down, bool left)
    {
      if (up && right) return 45;
      if (right && down) return 135;
      if (down && left) return 225;
      if (left && up) return 315;
      if (up) return 0;
      if (right) return 90;
      if (down) return 180;
      if (left) return 270;
      return -1;
    }
  }

  // Which input sends on joystick 0 (driver) and joystick 1 (operator), set by
  // dragging rows in the Joysticks window and filled in automatically (see
  // AutoFill). Inputs are named by id: "keyboard", a controller's name ("Xbox
  // Controller", "Xbox Controller #2" for a second one with the same name), or
  // "controller", a placeholder that AutoFill replaces. Saved in settings.json
  // as "joystickSlots" (two ids, "" = empty) and "disabledInputs".
  public class JoystickAssignment
  {
    public const int SlotCount = 2;
    public const string KeyboardId = "keyboard";
    public const string AnyController = "controller";
    public static readonly string[] SlotNames = { "Joystick 0 (driver)", "Joystick 1 (operator)" };

    // What each slot holds ("" = empty). A controller that's unplugged stays
    // here until AutoFill finds something to replace it with.
    public string[] Saved = { AnyController, KeyboardId };
    public HashSet<string> Disabled = new HashSet<string>();

    public JoystickAssignment() { }

    public JoystickAssignment(IList<string> slots, IEnumerable<string> disabled)
    {
      for (int i = 0; i < SlotCount; i++) Saved[i] = slots != null && i < slots.Count ? (slots[i] ?? "") : "";
      // One input per slot.
      if (Saved[1].Length > 0 && Saved[1] == Saved[0]) Saved[1] = "";
      Disabled = new HashSet<string>(disabled ?? new string[0]);
    }

    // Ids for connected controllers, in connection order; repeated names get " #2", " #3".
    public static List<string> ControllerIds(IEnumerable<string> names)
    {
      var ids = new List<string>();
      var seen = new Dictionary<string, int>();
      foreach (var name in names)
      {
        int n;
        seen[name] = n = (seen.TryGetValue(name, out n) ? n : 0) + 1;
        ids.Add(n == 1 ? name : name + " #" + n);
      }
      return ids;
    }

    static bool Connected(string id, IList<string> controllers) { return id == KeyboardId || controllers.Contains(id); }

    // The input in each slot if it's connected, else "".
    public string[] Resolve(IList<string> controllers)
    {
      return Saved.Select(id => Connected(id, controllers) ? id : "").ToArray();
    }

    // Inputs in no slot: the keyboard first, then controllers in connection order.
    public List<string> Unassigned(IList<string> controllers)
    {
      var shown = Resolve(controllers);
      return new[] { KeyboardId }.Concat(controllers).Where(id => !shown.Contains(id)).ToList();
    }

    // The slot an input sends on, or -1.
    public int SlotOf(string id, IList<string> controllers) { return Array.IndexOf(Resolve(controllers), id); }

    public bool IsEnabled(string id) { return !Disabled.Contains(id); }

    public void SetEnabled(string id, bool on)
    {
      if (on) Disabled.Remove(id); else Disabled.Add(id);
      if (!on && id == PendingPromotion) PendingPromotion = null;
    }

    // Moves an input onto slot 0 or 1, or to Unassigned (-1). Dropping onto an
    // occupied slot swaps: the input that was there goes where the dragged one
    // came from. Run AutoFill afterwards.
    public void Drop(string id, int target, IList<string> controllers)
    {
      if (target >= SlotCount) return;
      int from = Array.IndexOf(Resolve(controllers), id);
      if (target < 0) { if (from >= 0) Saved[from] = ""; return; }
      if (target == from) return;
      string occupant = Resolve(controllers)[target];
      Saved[target] = id;
      if (from >= 0) Saved[from] = occupant;
      // An unplugged copy saved in the other slot loses it: one input per slot.
      for (int i = 0; i < SlotCount; i++) if (i != target && Saved[i] == id) Saved[i] = "";
    }

    // Fills empty joysticks, driver first. Run whenever inputs change (connect,
    // disconnect, check/uncheck, drag) and at startup. Returns true if it moved anything.
    //   1. Joystick 0, if empty or its input is unplugged, takes a connected,
    //      enabled input that isn't on joystick 1: controllers first (in
    //      connection order), then the keyboard. If there's none, joystick 1's
    //      input moves to joystick 0 (when it's connected and enabled). With
    //      controllerPriority on, joystick 1's controller moves to joystick 0
    //      before the keyboard is used there.
    //   2. Joystick 1 the same, from what's left.
    //   3. A disabled (unchecked) input is never moved, and a slot holding one is left alone.
    // A replaced input that reconnects later is a spare in Unassigned.
    public bool AutoFill(IList<string> controllers, bool controllerPriority = false)
    {
      var before = string.Join("\u0001", Saved);
      Func<string, bool> usable = id => id.Length > 0 && Connected(id, controllers) && IsEnabled(id);
      for (int i = 0; i < SlotCount; i++)
      {
        var cur = Saved[i];
        bool keep = cur.Length > 0 && (Connected(cur, controllers) || !IsEnabled(cur));
        if (keep) continue;
        int other = SlotCount - 1 - i;
        var pad = controllers.FirstOrDefault(c => usable(c) && c != Saved[other]);
        bool keyboardSpare = usable(KeyboardId) && Saved[other] != KeyboardId;
        bool promote = i == 0 && usable(Saved[other]);
        if (pad != null) Saved[i] = pad;
        else if (i == 0 && controllerPriority && promote && Saved[other] != KeyboardId) { Saved[0] = Saved[other]; Saved[other] = ""; }
        else if (keyboardSpare) Saved[i] = KeyboardId;
        else if (promote) { Saved[0] = Saved[other]; Saved[other] = ""; }
      }
      return string.Join("\u0001", Saved) != before;
    }

    // controllerPriority: a controller that connected while the keyboard held
    // joystick 0, waiting for the keyboard to go idle. Cancelled by any drag
    // (CancelPromotion) or by unchecking that controller.
    public string PendingPromotion;

    // Call for each controller that connects (or reconnects).
    public void ControllerConnected(string id, bool controllerPriority)
    {
      if (controllerPriority && IsEnabled(id) && Saved[0] == KeyboardId) PendingPromotion = id;
    }

    public void CancelPromotion() { PendingPromotion = null; }

    // Gives the waiting controller joystick 0 once the keyboard is idle. The
    // keyboard moves to joystick 1 if it's empty or holds that controller
    // (a swap), else to Unassigned (still checked). Returns true if it moved anything.
    public bool TryPromote(IList<string> controllers, bool keyboardIdle)
    {
      var id = PendingPromotion;
      if (id == null) return false;
      if (!controllers.Contains(id) || !IsEnabled(id) || Saved[0] != KeyboardId) { PendingPromotion = null; return false; }
      if (!keyboardIdle) return false;
      PendingPromotion = null;
      Saved[0] = id;
      if (Saved[1].Length == 0 || Saved[1] == id) Saved[1] = KeyboardId;
      return true;
    }

    // Settings from before the Joysticks window: the old "Driver" choice (in
    // state.json) and keyboardSlot -1 (keyboard off).
    public static JoystickAssignment FromLegacy(string inputs, int keyboardSlot)
    {
      var a = new JoystickAssignment();
      if (inputs == "KeyboardDrives") a.Saved = new[] { KeyboardId, AnyController };
      else if (inputs == "KeyboardOnly") a.Saved = new[] { KeyboardId, "" };
      if (inputs == "ControllerOnly" || keyboardSlot < 0) a.Disabled.Add(KeyboardId);
      return a;
    }
  }

  // Controller battery, from SDL_JoystickCurrentPowerLevel (which uses
  // XInputGetBatteryInformation for Xbox controllers). It gives a level, not a percentage.
  public static class Battery
  {
    public static string Label(int sdlPowerLevel)
    {
      switch (sdlPowerLevel)
      {
        case 0: return "battery: empty";
        case 1: return "battery: low";
        case 2: return "battery: medium";
        case 3: return "battery: full";
        case 4: return "wired";
        default: return "";   // unknown
      }
    }

    public static bool IsLow(int sdlPowerLevel) { return sdlPowerLevel == 0 || sdlPowerLevel == 1; }
  }

  public static class KeyboardJoystick
  {
    // The keyboard as a joystick, from whichever keys are down.
    public static JoystickState State(Settings s, Func<string, bool> isDown)
    {
      var state = new JoystickState();
      Func<List<string>, bool> any = names => names.Any(isDown);
      foreach (var a in s.KeyboardAxes)
      {
        if (a.Axis < 0 || a.Axis > 5) continue;
        double value = (any(a.Positive) ? 1.0 : 0.0) - (any(a.Negative) ? 1.0 : 0.0);
        state.Axes[a.Axis] = Math.Max(-1, Math.Min(1, state.Axes[a.Axis] + value));
      }
      foreach (var kv in s.KeyboardButtons)
        if (kv.Value >= 1 && kv.Value <= 10 && isDown(kv.Key)) state.Buttons[kv.Value - 1] = true;
      var p = s.KeyboardPov;
      state.Pov = JoystickState.PovAngle(any(p.Up), any(p.Right), any(p.Down), any(p.Left));
      return state;
    }
  }

  // Whether the keyboard joystick has been untouched (no mapped key down) for a while.
  public class KeyboardIdle
  {
    public static readonly TimeSpan Wait = TimeSpan.FromSeconds(2);
    DateTime lastActive = DateTime.MinValue;

    public void Update(bool active, DateTime now) { if (active) lastActive = now; }

    public bool IsIdle(DateTime now) { return now - lastActive >= Wait; }
  }

  // The enable key toggles on each new press. It's tracked everywhere but only
  // acts while the keyboard drives, so an Enter typed in another app never toggles.
  public class EnableKey
  {
    bool wasDown;

    public bool Pressed(bool down, bool keyboardDriving)
    {
      bool toggle = down && !wasDown && keyboardDriving;
      wasDown = down;
      return toggle;
    }
  }

  // ---------------------------------------------------------------- Driver Station

  public enum Mode { Teleop, Autonomous, Test }

  public static class DriverStation
  {
    public static readonly string[] Stations = { "red1", "red2", "red3", "blue1", "blue2", "blue3" };

    public static string StationLabel(string s)
    {
      return (s.StartsWith("red") ? "Red " : "Blue ") + s.Substring(s.Length - 1);
    }

    // Reads a "DriverStation" message from the simulator (the real Driver Station's
    // state, which the simulator reports). Keys may start with ">" or "<". A field that
    // isn't there stays null. False if it isn't a DriverStation message.
    public static bool TryParseState(string json, out bool? enabled, out Mode? mode, out string station)
    {
      enabled = null; mode = null; station = null;
      try
      {
        var root = Json.Obj(Json.Parse(json));
        object v;
        if (root == null || !root.TryGetValue("type", out v) || (v as string) != "DriverStation") return false;
        if (!root.TryGetValue("data", out v)) return false;
        var data = Json.Obj(v);
        if (data == null) return false;
        var flat = new Dictionary<string, object>();
        foreach (var kv in data) flat[kv.Key.TrimStart('<', '>')] = kv.Value;
        if (flat.TryGetValue("enabled", out v) && v is bool) enabled = (bool)v;
        bool auto = flat.TryGetValue("autonomous", out v) && v is bool && (bool)v;
        bool test = flat.TryGetValue("test", out v) && v is bool && (bool)v;
        if (flat.ContainsKey("autonomous") || flat.ContainsKey("test")) mode = test ? Mode.Test : auto ? Mode.Autonomous : Mode.Teleop;
        if (flat.TryGetValue("station", out v) && Stations.Contains(v as string)) station = (string)v;
        return enabled != null || mode != null || station != null;
      }
      catch (Exception) { return false; }
    }

    public static string Message(bool enabled, Mode mode, string station)
    {
      return Json.Write(new Dictionary<string, object>
      {
        { "type", "DriverStation" },
        { "device", "" },
        { "data", new Dictionary<string, object>
          {
            { ">enabled", enabled }, { ">autonomous", mode == Mode.Autonomous }, { ">test", mode == Mode.Test },
            { ">estop", false }, { ">ds", true }, { ">station", station }, { ">new_data", true },
          } },
      });
    }
  }

  // Remembers the Driver Station choices between launches (the macOS app uses
  // UserDefaults for these).
  public class AppState
  {
    public Mode Mode = Mode.Teleop;
    public string Station = "red1";
    // The old "Driver" menu choice, read only to carry it over to the joystick slots.
    public string LegacyInputs = "";

    public static AppState Load(string path)
    {
      var st = new AppState();
      try
      {
        var o = Json.Obj(Json.Parse(File.ReadAllText(path)));
        object v;
        Mode m;
        if (o.TryGetValue("mode", out v) && Enum.TryParse(v as string ?? "", out m)) st.Mode = m;
        if (o.TryGetValue("station", out v) && DriverStation.Stations.Contains(v as string)) st.Station = (string)v;
        if (o.TryGetValue("inputs", out v)) st.LegacyInputs = v as string ?? "";
      }
      catch (Exception) { }
      return st;
    }

    public void Save(string path)
    {
      try
      {
        File.WriteAllText(path, Json.Write(new Dictionary<string, object>
          { { "mode", Mode.ToString() }, { "station", Station } }, pretty: true));
      }
      catch (Exception) { }
    }
  }

  // ---------------------------------------------------------------- Window layouts

  public class SavedWindow
  {
    public string App = "";
    public string Title = "";
    public double X, Y, Width, Height;

    public string Key { get { return App + "\u0001" + Title; } }
  }

  public class WindowLayout
  {
    public string Name = "";
    public List<SavedWindow> Windows = new List<SavedWindow>();
  }

  // Several named layouts live in window-layouts.json; "current" is the one
  // Snap and Choose Windows use. Same format as the macOS app's file.
  public class WindowLayouts
  {
    public string Current = "Layout 1";
    public List<WindowLayout> Layouts = new List<WindowLayout>();

    public WindowLayout CurrentLayout { get { return Layouts.FirstOrDefault(l => l.Name == Current); } }
  }

  public class WindowLayoutStore
  {
    public readonly string Path;

    public WindowLayoutStore(string path) { Path = path; }

    public WindowLayouts Load()
    {
      try
      {
        var o = Json.Obj(Json.Parse(File.ReadAllText(Path)));
        var all = new WindowLayouts { Current = o["current"] as string ?? "" };
        foreach (var lo in (object[])o["layouts"])
        {
          var l = Json.Obj(lo);
          var layout = new WindowLayout { Name = (string)l["name"] };
          foreach (var wo in (object[])l["windows"])
          {
            var w = Json.Obj(wo);
            layout.Windows.Add(new SavedWindow
            {
              App = (string)w["app"], Title = (string)w["title"],
              X = Convert.ToDouble(w["x"], CultureInfo.InvariantCulture), Y = Convert.ToDouble(w["y"], CultureInfo.InvariantCulture),
              Width = Convert.ToDouble(w["width"], CultureInfo.InvariantCulture), Height = Convert.ToDouble(w["height"], CultureInfo.InvariantCulture),
            });
          }
          all.Layouts.Add(layout);
        }
        if (all.Layouts.Count > 0)
        {
          if (all.CurrentLayout == null) all.Current = all.Layouts[0].Name;
          return all;
        }
      }
      catch (Exception) { }
      var first = new WindowLayouts { Current = "Layout 1" };
      first.Layouts.Add(new WindowLayout { Name = "Layout 1" });
      return first;
    }

    public void Save(WindowLayouts all)
    {
      var obj = new Dictionary<string, object>
      {
        { "current", all.Current },
        { "layouts", all.Layouts.Select(l => (object)new Dictionary<string, object>
          {
            { "name", l.Name },
            { "windows", l.Windows.Select(w => (object)new Dictionary<string, object>
              { { "app", w.App }, { "title", w.Title }, { "x", w.X }, { "y", w.Y }, { "width", w.Width }, { "height", w.Height } }).ToList() },
          }).ToList() },
      };
      Directory.CreateDirectory(System.IO.Path.GetDirectoryName(Path));
      File.WriteAllText(Path, Json.Write(obj, pretty: true) + "\n");
    }

    public List<SavedWindow> CurrentWindows()
    {
      var l = Load().CurrentLayout;
      return l == null ? new List<SavedWindow>() : l.Windows;
    }

    public void SaveCurrentWindows(List<SavedWindow> windows)
    {
      var all = Load();
      all.CurrentLayout.Windows = windows;
      Save(all);
    }

    public void Pick(string name)
    {
      var all = Load();
      if (all.Layouts.Any(l => l.Name == name)) { all.Current = name; Save(all); }
    }

    // "Layout N" with the first unused N, counting up from the number of layouts + 1.
    public string NextDefaultName()
    {
      var all = Load();
      int n = all.Layouts.Count + 1;
      while (all.Layouts.Any(l => l.Name == "Layout " + n)) n++;
      return "Layout " + n;
    }

    // Why a name can't be used, or null if it can. "allowing" is the layout's own
    // name when renaming.
    public string NameProblem(string name, string allowing = null)
    {
      name = (name ?? "").Trim();
      if (name.Length == 0) return "A layout needs a name.";
      if (name != allowing && Load().Layouts.Any(l => l.Name == name)) return "There is already a layout called \"" + name + "\".";
      return null;
    }

    public void Add(string name)
    {
      var all = Load();
      all.Layouts.Add(new WindowLayout { Name = name.Trim() });
      all.Current = name.Trim();
      Save(all);
    }

    public void RenameCurrent(string name)
    {
      var all = Load();
      all.CurrentLayout.Name = name.Trim();
      all.Current = name.Trim();
      Save(all);
    }

    // Returns false if it's the only layout.
    public bool DeleteCurrent()
    {
      var all = Load();
      if (all.Layouts.Count <= 1) return false;
      var gone = all.Current;
      all.Layouts.RemoveAll(l => l.Name == gone);
      all.Current = all.Layouts[0].Name;
      Save(all);
      return true;
    }
  }

  // A window that's open now, for matching against a saved layout.
  public class OpenWindow
  {
    public string App = "";
    public string Title = "";
    public IntPtr Handle;
  }

  public static class LayoutMatcher
  {
    // A saved window is matched to an open window of the same app with the same
    // title, or else to that app's next unmatched window. Returns the matches
    // in saved order (the order to focus them in), and how many saved windows
    // have no open window.
    public static List<KeyValuePair<SavedWindow, OpenWindow>> Match(List<SavedWindow> layout, List<OpenWindow> open, out int notOpen)
    {
      var placed = new SortedDictionary<int, OpenWindow>();
      notOpen = 0;
      foreach (var app in layout.Select(w => w.App).Distinct())
      {
        var indices = Enumerable.Range(0, layout.Count).Where(i => layout[i].App == app).ToList();
        var candidates = open.Where(o => string.Equals(o.App, app, StringComparison.OrdinalIgnoreCase)).ToList();
        var unmatched = new List<int>();
        foreach (int i in indices)
        {
          int j = candidates.FindIndex(o => o.Title == layout[i].Title);
          if (j >= 0) { placed[i] = candidates[j]; candidates.RemoveAt(j); }
          else unmatched.Add(i);
        }
        foreach (int i in unmatched)
        {
          if (candidates.Count == 0) { notOpen++; continue; }
          placed[i] = candidates[0];
          candidates.RemoveAt(0);
        }
      }
      return placed.Select(kv => new KeyValuePair<SavedWindow, OpenWindow>(layout[kv.Key], kv.Value)).ToList();
    }
  }

  // Checked rows in the order they were checked: the saved order, and the order
  // Snap focuses them in (the last one ends up in front).
  public class ChooserOrder
  {
    public readonly List<int> Order = new List<int>();

    // Already-saved windows start checked, in their saved order.
    public ChooserOrder(List<SavedWindow> rows, List<SavedWindow> saved)
    {
      var savedKeys = saved.Select(w => w.Key).ToList();
      Order.AddRange(Enumerable.Range(0, rows.Count).Where(i => savedKeys.Contains(rows[i].Key))
        .OrderBy(i => savedKeys.IndexOf(rows[i].Key)));
    }

    public bool IsChecked(int row) { return Order.Contains(row); }

    public void Set(int row, bool on)
    {
      Order.Remove(row);
      if (on) Order.Add(row);
    }

    public void SelectAll(int rowCount)
    {
      for (int i = 0; i < rowCount; i++) if (!Order.Contains(i)) Order.Add(i);
    }

    public void SelectNone() { Order.Clear(); }

    // "1.  " for the first checked row, "" for an unchecked one.
    public string Prefix(int row)
    {
      int n = Order.IndexOf(row);
      return n < 0 ? "" : (n + 1) + ".  ";
    }
  }

  // ---------------------------------------------------------------- Simulator connection

  // Talks to the WPILib sim's WebSocket server (halsim_ws_server). Reconnects
  // every second while the sim isn't running. Sends from any thread; only the
  // newest message per device is kept, so a slow socket never builds a backlog.
  public class SimConnection
  {
    readonly Func<string> url;
    readonly object gate = new object();
    readonly Dictionary<string, string> pending = new Dictionary<string, string>();
    readonly List<string> order = new List<string>();
    readonly SemaphoreSlim wake = new SemaphoreSlim(0);
    readonly SynchronizationContext ui;
    ClientWebSocket socket;
    CancellationTokenSource stop = new CancellationTokenSource();
    CancellationTokenSource current;
    volatile bool connected;
    bool sending;

    public bool Connected { get { return connected; } }
    // Why the last attempt to connect failed ("" when none has).
    public volatile string LastError = "";
    public event Action OnConnected;           // on the UI thread when there is one
    public event Action OnLost;
    public event Action<string> OnReceived;    // on a background thread (tests use it)

    public SimConnection(Func<string> url)
    {
      this.url = url;
      ui = SynchronizationContext.Current;
    }

    public void Start()
    {
      Task.Run(() => RunAsync(stop.Token));
    }

    // After the URL setting changes.
    public void Reconnect()
    {
      var c = current;
      if (c != null) c.Cancel();
    }

    void Post(Action a)
    {
      if (a == null) return;
      if (ui != null) ui.Post(_ => a(), null); else a();
    }

    async Task RunAsync(CancellationToken token)
    {
      while (!token.IsCancellationRequested)
      {
        current = CancellationTokenSource.CreateLinkedTokenSource(token);
        var ws = new ClientWebSocket();
        try
        {
          using (var timeout = CancellationTokenSource.CreateLinkedTokenSource(current.Token))
          {
            timeout.CancelAfter(10000);   // a busy machine can take several seconds to answer
            await ws.ConnectAsync(new Uri(url()), timeout.Token).ConfigureAwait(false);
          }
          socket = ws;
          lock (gate) { pending.Clear(); order.Clear(); }
          connected = true;
          Post(OnConnected);
          var receive = ReceiveAsync(ws, current.Token);
          var send = SendAsync(ws, current.Token);
          await Task.WhenAny(receive, send).ConfigureAwait(false);
        }
        catch (Exception ex) { if (!connected) LastError = ex.GetBaseException().GetType().Name + ": " + ex.GetBaseException().Message; }
        // Stop this connection's loops, so the old sender can't take messages
        // meant for the next connection.
        current.Cancel();
        bool was = connected;
        connected = false;
        socket = null;
        try { ws.Abort(); ws.Dispose(); } catch (Exception) { }
        if (was) Post(OnLost);
        try { await Task.Delay(1000, token).ConfigureAwait(false); } catch (Exception) { }
      }
    }

    // The sim streams its own state to every client. Read it (and pass it on to
    // OnReceived); a receive failure is how we notice the sim went away.
    async Task ReceiveAsync(ClientWebSocket ws, CancellationToken token)
    {
      var buffer = new byte[64 * 1024];
      var text = new StringBuilder();
      while (!token.IsCancellationRequested)
      {
        var r = await ws.ReceiveAsync(new ArraySegment<byte>(buffer), token).ConfigureAwait(false);
        if (r.MessageType == WebSocketMessageType.Close) return;
        text.Append(Encoding.UTF8.GetString(buffer, 0, r.Count));
        if (r.EndOfMessage)
        {
          var h = OnReceived;
          if (h != null) h(text.ToString());
          text.Clear();
        }
      }
    }

    async Task SendAsync(ClientWebSocket ws, CancellationToken token)
    {
      while (!token.IsCancellationRequested)
      {
        await wake.WaitAsync(token).ConfigureAwait(false);
        while (true)
        {
          string msg = null;
          lock (gate)
          {
            if (order.Count > 0)
            {
              msg = pending[order[0]];
              pending.Remove(order[0]);
              order.RemoveAt(0);
              sending = true;
            }
          }
          if (msg == null) break;
          try
          {
            var bytes = Encoding.UTF8.GetBytes(msg);
            await ws.SendAsync(new ArraySegment<byte>(bytes), WebSocketMessageType.Text, true, token).ConfigureAwait(false);
          }
          finally { lock (gate) sending = false; }
        }
      }
    }

    // Queues a message; dropped while not connected.
    public void Send(string message)
    {
      if (!connected) return;
      string key = DeviceKey(message);
      lock (gate)
      {
        if (!pending.ContainsKey(key)) order.Add(key);
        pending[key] = message;
      }
      wake.Release();
    }

    // Queues the messages and waits (up to the timeout) until they've gone out.
    public bool SendNow(IEnumerable<string> messages, int timeoutMs)
    {
      if (!connected) return false;
      foreach (var m in messages) Send(m);
      var until = DateTime.UtcNow.AddMilliseconds(timeoutMs);
      while (DateTime.UtcNow < until)
      {
        lock (gate) { if (order.Count == 0 && !sending) return true; }
        if (!connected) return false;
        Thread.Sleep(10);
      }
      return false;
    }

    public void Stop()
    {
      stop.Cancel();
    }

    static string DeviceKey(string message)
    {
      // "type" and "device" come first in every message this app writes.
      int data = message.IndexOf("\"data\"", StringComparison.Ordinal);
      return data > 0 ? message.Substring(0, data) : message;
    }
  }
}
