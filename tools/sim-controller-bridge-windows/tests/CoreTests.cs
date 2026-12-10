// Tests for Core.cs. Runs on any OS with Mono:  tools/sim-controller-bridge-windows/test.sh
// Pass --sim to also drive a running robot simulator (see SimTests).

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Threading;
using SimControllerBridge;

static class Check
{
  public static void True(bool c, string what) { if (!c) throw new Exception("expected: " + what); }
  public static void Equal<T>(T expected, T actual, string what)
  {
    if (!EqualityComparer<T>.Default.Equals(expected, actual))
      throw new Exception(what + ": expected <" + expected + "> but got <" + actual + ">");
  }
}

static class CoreTests
{
  static string TempDir()
  {
    var d = Path.Combine(Path.GetTempPath(), "scb-test-" + Guid.NewGuid().ToString("N"));
    Directory.CreateDirectory(d);
    return d;
  }

  // --- Settings

  public static void DefaultsMatchTheMacApp()
  {
    var s = new Settings();
    Check.Equal("ws://localhost:3300/wpilibws", s.SimulatorURL, "url");
    Check.Equal(0, s.FirstControllerSlot, "first slot");
    Check.Equal(1, s.KeyboardSlot, "keyboard slot");
    Check.Equal("return", s.ToggleEnableKey, "enable key");
    Check.True(s.KeyboardApps.Contains("java") && s.KeyboardApps.Contains("AdvantageScope"), "keyboard apps");
    Check.Equal(1, s.KeyboardButtons["z"], "z is A");
    Check.Equal("l", s.CatchKeys["AdvantageScope"][0], "catch l");
  }

  public static void SettingsRoundTripAndPartialFiles()
  {
    var s = new Settings { KeyboardSlot = 3, SimulatorURL = "ws://x:1/y" };
    var back = Settings.FromJson(Json.Write(s.ToJsonObject(), pretty: true));
    Check.Equal(3, back.KeyboardSlot, "slot round trip");
    Check.Equal("ws://x:1/y", back.SimulatorURL, "url round trip");
    Check.Equal(5, back.KeyboardAxes.Count, "axes round trip");
    var partial = Settings.FromJson("{\"keyboardSlot\": -1}");
    Check.Equal(-1, partial.KeyboardSlot, "partial value");
    Check.Equal("return", partial.ToggleEnableKey, "missing field keeps default");
  }

  public static void ReadsTheMacSettingsFile()
  {
    // The user's macOS settings.json, as written by the Swift app.
    var mac = @"{
  ""catchKeys"" : { ""AdvantageScope"" : [ ""l"" ] },
  ""firstControllerSlot"" : 0,
  ""keyboardApps"" : [ ""java"", ""AdvantageScope"", ""Elastic"" ],
  ""keyboardAxes"" : [ { ""axis"" : 0, ""negative"" : [ ""a"" ], ""positive"" : [ ""d"" ] },
                     { ""axis"" : 3, ""negative"" : [ ], ""positive"" : [ ""g"" ] } ],
  ""keyboardButtons"" : { ""c"" : 3, ""z"" : 1 },
  ""keyboardPov"" : { ""down"" : [ ""down"" ], ""left"" : [ ""left"" ], ""right"" : [ ""right"" ], ""up"" : [ ""up"" ] },
  ""keyboardSlot"" : 1,
  ""nintendoButtonsByPosition"" : true,
  ""simulatorURL"" : ""ws:\/\/localhost:3300\/wpilibws"",
  ""toggleEnableKey"" : ""return""
}";
    var s = Settings.FromJson(mac);
    Check.Equal(2, s.KeyboardAxes.Count, "axes");
    Check.Equal("g", s.KeyboardAxes[1].Positive[0], "g");
    Check.Equal(3, s.KeyboardButtons["c"], "c");
    Check.Equal("ws://localhost:3300/wpilibws", s.SimulatorURL, "escaped slashes");
  }

  public static void SettingsFileWritesDefaultsAndReportsErrors()
  {
    var dir = TempDir();
    var f = new SettingsFile(Path.Combine(dir, "sub", "settings.json"));
    f.Load();
    Check.True(File.Exists(f.Path), "file created on first run");
    Check.Equal("", f.Error, "no error");
    File.WriteAllText(f.Path, "{ not json");
    f.Load();
    Check.True(f.Error.StartsWith("Settings file has an error"), "broken file reported: " + f.Error);
    Check.Equal(1, f.Current.KeyboardSlot, "falls back to defaults");
    File.WriteAllText(f.Path, "{\"keyboardButtons\": {\"zz\": 1}}");
    f.Load();
    Check.Equal("Unknown key names in settings: zz", f.Error, "unknown key");
  }

  public static void KeyNamesMapToWindowsKeys()
  {
    Check.Equal(0x41, Keys.Code("a").Value, "a");
    Check.Equal(0x41, Keys.Code("A").Value, "case");
    Check.Equal(0x0D, Keys.Code("return").Value, "return");
    Check.Equal(0x28, Keys.Code("down").Value, "down");
    Check.Equal(0xBF, Keys.Code("/").Value, "slash");
    Check.Equal(0x12, Keys.Code("option").Value, "option is Alt");
    Check.True(Keys.Code("nope") == null, "unknown");
    // Every key name the macOS app knows works here too.
    var mac = "a b c d e f g h i j k l m n o p q r s t u v w x y z 0 1 2 3 4 5 6 7 8 9 up down left right space return tab escape delete shift control option command - = [ ] ; ' , . / ` \\";
    foreach (var k in mac.Split(' ')) Check.True(Keys.Code(k) != null, "mac key " + k);
  }

  // --- Messages

  public static void JoystickMessageFormat()
  {
    var j = new JoystickState();
    j.Axes[1] = -1; j.Axes[2] = 0.5; j.Buttons[0] = true; j.Pov = 90;
    var msg = j.Message(2);
    Check.Equal("{\"type\":\"Joystick\",\"device\":\"2\",\"data\":{\">axes\":[0,-1,0.5,0,0,0],\">buttons\":[true,false,false,false,false,false,false,false,false,false],\">povs\":[90]}}", msg, "message");
    var parsed = Json.Obj(Json.Parse(msg));
    Check.Equal("Joystick", (string)parsed["type"], "parses");
  }

  public static void DriverStationMessageFormat()
  {
    var m = Json.Obj(Json.Obj(Json.Parse(DriverStation.Message(true, Mode.Autonomous, "blue2")))["data"]);
    Check.Equal(true, (bool)m[">enabled"], "enabled");
    Check.Equal(true, (bool)m[">autonomous"], "auto");
    Check.Equal(false, (bool)m[">test"], "test");
    Check.Equal("blue2", (string)m[">station"], "station");
    Check.Equal(true, (bool)m[">ds"], "ds");
    Check.Equal("Blue 2", DriverStation.StationLabel("blue2"), "label");
    Check.Equal("Red 1", DriverStation.StationLabel("red1"), "label");
  }

  public static void NumbersUseInvariantCulture()
  {
    var old = Thread.CurrentThread.CurrentCulture;
    try
    {
      Thread.CurrentThread.CurrentCulture = new System.Globalization.CultureInfo("de-DE");
      var j = new JoystickState();
      j.Axes[0] = 0.25;
      Check.True(j.Message(0).Contains("[0.25,"), "decimal point, not comma: " + j.Message(0));
    }
    finally { Thread.CurrentThread.CurrentCulture = old; }
  }

  public static void PovAngles()
  {
    Check.Equal(-1, JoystickState.PovAngle(false, false, false, false), "none");
    Check.Equal(0, JoystickState.PovAngle(true, false, false, false), "up");
    Check.Equal(45, JoystickState.PovAngle(true, true, false, false), "up right");
    Check.Equal(180, JoystickState.PovAngle(false, false, true, false), "down");
    Check.Equal(225, JoystickState.PovAngle(false, false, true, true), "down left");
    Check.Equal(270, JoystickState.PovAngle(false, false, false, true), "left");
  }

  // --- Slots

  public static void KeyboardSlotRules()
  {
    var s = new Settings();
    Check.Equal(1, Slots.KeyboardSlot(s, Inputs.ControllerDrives, 1), "operator with a controller");
    Check.Equal(0, Slots.KeyboardSlot(s, Inputs.ControllerDrives, 0), "drives with no controller");
    Check.Equal(0, Slots.KeyboardSlot(s, Inputs.KeyboardDrives, 1), "keyboard drives");
    Check.Equal(-1, Slots.KeyboardSlot(s, Inputs.ControllerOnly, 1), "off");
    Check.Equal(0, Slots.KeyboardSlot(s, Inputs.KeyboardOnly, 2), "keyboard only");
    s.KeyboardSlot = -1;
    Check.Equal(-1, Slots.KeyboardSlot(s, Inputs.ControllerDrives, 0), "turned off in settings");
  }

  public static void ControllerSlotsSkipTheKeyboard()
  {
    var s = new Settings();
    Check.Equal("0", string.Join(",", Slots.ControllerSlots(s, 1, 1)), "one controller");
    Check.Equal("0,2,3", string.Join(",", Slots.ControllerSlots(s, 1, 3)), "three controllers");
    Check.Equal("1,2", string.Join(",", Slots.ControllerSlots(s, 0, 2)), "keyboard drives");
    Check.Equal("0,2,3,4,5", string.Join(",", Slots.ControllerSlots(s, 1, 9)), "at most slot 5");
    Check.Equal(0, Slots.ActiveControllers(Inputs.KeyboardOnly, 2), "keyboard only sends no controllers");
    Check.Equal(2, Slots.ActiveControllers(Inputs.ControllerOnly, 2), "controllers sent");
  }

  public static void InputsLabelsAndParsing()
  {
    foreach (var i in Slots.All)
    {
      Check.Equal(i, Slots.Parse(i.ToString()), "by name");
      Check.Equal(i, Slots.Parse(Slots.Label(i)), "by label");
    }
    Check.Equal(Inputs.ControllerDrives, Slots.Parse("junk"), "default");
  }

  // --- Keyboard joystick

  public static void KeyboardJoystickFromKeys()
  {
    var s = new Settings();
    var down = new HashSet<string> { "w", "d", "f", "z", "up", "right", "q", "e" };
    var j = KeyboardJoystick.State(s, k => down.Contains(k));
    Check.Equal(1.0, j.Axes[0], "d pushes right");
    Check.Equal(-1.0, j.Axes[1], "w pushes forward (negative)");
    Check.Equal(1.0, j.Axes[2], "f is left trigger");
    Check.Equal(0.0, j.Axes[3], "g not down");
    Check.Equal(0.0, j.Axes[4], "q and e cancel");
    Check.True(j.Buttons[0] && !j.Buttons[1], "z is A only");
    Check.Equal(45, j.Pov, "up+right");
    var none = KeyboardJoystick.State(s, k => false);
    Check.True(none.Axes.All(a => a == 0) && none.Buttons.All(b => !b) && none.Pov == -1, "nothing down");
  }

  public static void KeyboardIgnoresBadAxesAndButtons()
  {
    var s = new Settings();
    s.KeyboardAxes.Add(new AxisKeys { Axis = 9, Positive = { "a" } });
    s.KeyboardButtons["b"] = 11;
    var j = KeyboardJoystick.State(s, k => true);
    Check.Equal(10, j.Buttons.Length, "still 10 buttons");
    Check.Equal(6, j.Axes.Length, "still 6 axes");
  }

  public static void EnableKeyTogglesOncePerPressAndOnlyWhileDriving()
  {
    var e = new EnableKey();
    Check.True(!e.Pressed(false, true), "up");
    Check.True(e.Pressed(true, true), "press toggles");
    Check.True(!e.Pressed(true, true), "held doesn't repeat");
    Check.True(!e.Pressed(false, true), "release");
    Check.True(!e.Pressed(true, false), "press in another app doesn't toggle");
    Check.True(!e.Pressed(true, true), "still the same press when coming back");
    e.Pressed(false, true);
    Check.True(e.Pressed(true, true), "next press toggles");
  }

  // --- App state

  public static void AppStateRemembersChoices()
  {
    var path = Path.Combine(TempDir(), "state.json");
    Check.Equal(Mode.Teleop, AppState.Load(path).Mode, "defaults with no file");
    new AppState { Mode = Mode.Test, Station = "blue3", Inputs = Inputs.KeyboardOnly }.Save(path);
    var st = AppState.Load(path);
    Check.Equal(Mode.Test, st.Mode, "mode");
    Check.Equal("blue3", st.Station, "station");
    Check.Equal(Inputs.KeyboardOnly, st.Inputs, "inputs");
    File.WriteAllText(path, "{\"station\":\"purple9\"}");
    Check.Equal("red1", AppState.Load(path).Station, "bad station ignored");
  }

  // --- Window layouts

  static SavedWindow W(string app, string title, double x = 0)
  {
    return new SavedWindow { App = app, Title = title, X = x, Y = 1, Width = 500, Height = 400 };
  }

  public static void LayoutStoreStartsWithLayout1()
  {
    var store = new WindowLayoutStore(Path.Combine(TempDir(), "window-layouts.json"));
    var all = store.Load();
    Check.Equal("Layout 1", all.Current, "current");
    Check.Equal(1, all.Layouts.Count, "one layout");
    Check.Equal(0, store.CurrentWindows().Count, "empty");
  }

  public static void LayoutStoreNewRenameDeletePick()
  {
    var store = new WindowLayoutStore(Path.Combine(TempDir(), "window-layouts.json"));
    store.SaveCurrentWindows(new List<SavedWindow> { W("elastic_dashboard", "Elastic", 646) });
    Check.Equal("Layout 2", store.NextDefaultName(), "next name");
    Check.Equal("A layout needs a name.", store.NameProblem("  "), "blank");
    Check.True(store.NameProblem("Layout 1") != null, "duplicate");
    Check.True(store.NameProblem("Layout 1", allowing: "Layout 1") == null, "own name is fine when renaming");
    store.Add("Practice");
    Check.Equal("Practice", store.Load().Current, "new layout is current");
    Check.Equal(0, store.CurrentWindows().Count, "new layout is empty");
    store.RenameCurrent("Demo");
    Check.Equal("Demo", store.Load().Current, "renamed");
    store.Pick("Layout 1");
    Check.Equal(646.0, store.CurrentWindows()[0].X, "Layout 1 kept its windows");
    store.Pick("nope");
    Check.Equal("Layout 1", store.Load().Current, "unknown pick ignored");
    store.Pick("Demo");
    Check.True(store.DeleteCurrent(), "deleted");
    Check.Equal("Layout 1", store.Load().Current, "falls back to first");
    Check.True(!store.DeleteCurrent(), "can't delete the last one");
  }

  public static void LayoutFileMatchesTheMacFormat()
  {
    var store = new WindowLayoutStore(Path.Combine(TempDir(), "window-layouts.json"));
    // Written by the macOS app (JSONEncoder, escaped slashes off).
    File.WriteAllText(store.Path, "{\n  \"current\" : \"Layout 1\",\n  \"layouts\" : [\n    {\n      \"name\" : \"Layout 1\",\n      \"windows\" : [\n        {\n          \"app\" : \"Elastic\",\n          \"height\" : 870,\n          \"title\" : \"Elastic\",\n          \"width\" : 1154,\n          \"x\" : 646,\n          \"y\" : 39\n        }\n      ]\n    }\n  ]\n}");
    var w = store.CurrentWindows()[0];
    Check.Equal(1154.0, w.Width, "width");
    Check.Equal(39.0, w.Y, "y");
    store.SaveCurrentWindows(store.CurrentWindows());
    Check.Equal(870.0, store.CurrentWindows()[0].Height, "round trip");
  }

  public static void BrokenLayoutFileFallsBack()
  {
    var store = new WindowLayoutStore(Path.Combine(TempDir(), "window-layouts.json"));
    File.WriteAllText(store.Path, "garbage");
    Check.Equal("Layout 1", store.Load().Current, "fallback");
    File.WriteAllText(store.Path, "{\"current\":\"gone\",\"layouts\":[{\"name\":\"A\",\"windows\":[]}]}");
    Check.Equal("A", store.Load().Current, "missing current falls back to first");
  }

  static OpenWindow O(string app, string title, int h)
  {
    return new OpenWindow { App = app, Title = title, Handle = new IntPtr(h) };
  }

  public static void MatcherPrefersSameTitleThenNextWindow()
  {
    var layout = new List<SavedWindow> { W("java", "Robot Simulation"), W("elastic_dashboard", "Elastic"), W("java", "Other") };
    var open = new List<OpenWindow> { O("java", "Something", 1), O("java", "Robot Simulation", 2), O("Elastic_Dashboard", "Elastic", 3) };
    int notOpen;
    var m = LayoutMatcher.Match(layout, open, out notOpen);
    Check.Equal(0, notOpen, "all open");
    Check.Equal(3, m.Count, "three placed");
    Check.Equal(2, m[0].Value.Handle.ToInt32(), "same title wins");
    Check.Equal(3, m[1].Value.Handle.ToInt32(), "app names match without case");
    Check.Equal(1, m[2].Value.Handle.ToInt32(), "leftover window of the same app");
    Check.Equal("Other", m[2].Key.Title, "saved order kept");
  }

  public static void MatcherCountsWindowsThatArentOpen()
  {
    var layout = new List<SavedWindow> { W("AdvantageScope", "A"), W("java", "B"), W("java", "C") };
    int notOpen;
    var m = LayoutMatcher.Match(layout, new List<OpenWindow> { O("java", "C", 7) }, out notOpen);
    Check.Equal(2, notOpen, "two missing");
    Check.Equal(1, m.Count, "one placed");
    Check.Equal("C", m[0].Key.Title, "title match even when listed later");
  }

  public static void ChooserNumbersInCheckOrder()
  {
    var rows = new List<SavedWindow> { W("a", "1"), W("b", "2"), W("c", "3") };
    var saved = new List<SavedWindow> { W("c", "3"), W("a", "1") };
    var o = new ChooserOrder(rows, saved);
    Check.Equal("2,0", string.Join(",", o.Order), "saved order");
    Check.Equal("2.  ", o.Prefix(0), "a is second");
    Check.Equal("", o.Prefix(1), "b unchecked");
    o.Set(1, true);
    Check.Equal("3.  ", o.Prefix(1), "b added last");
    o.Set(2, false);
    Check.Equal("1.  ", o.Prefix(0), "renumbered");
    o.SelectNone();
    Check.Equal(0, o.Order.Count, "none");
    o.SelectAll(3);
    Check.Equal("0,1,2", string.Join(",", o.Order), "all in row order");
  }

  // --- Simulator connection, against a fake server

  public static void ConnectionSendsReconnectsAndCoalesces()
  {
    using (var server = new FakeSimServer())
    {
      var sim = new SimConnection(() => server.Url);
      int connects = 0, losses = 0;
      sim.OnConnected += () => Interlocked.Increment(ref connects);
      sim.OnLost += () => Interlocked.Increment(ref losses);
      sim.Start();
      Wait(() => sim.Connected && connects == 1, "connects and reports it once");
      sim.Send(DriverStation.Message(true, Mode.Teleop, "red1"));
      for (int i = 0; i < 200; i++) { var j = new JoystickState(); j.Axes[0] = i / 200.0; sim.Send(j.Message(0)); }
      Wait(() => server.Received.Any(m => m.Contains("\"Joystick\"") && m.Contains("0.995")), "newest joystick arrives");
      Wait(() => server.Received.Any(m => m.Contains("DriverStation")), "driver station arrives");
      Check.True(server.Received.Count(m => m.Contains("Joystick")) < 200, "older joystick messages were coalesced");

      server.DropClients();
      Wait(() => losses == 1, "notices the sim going away");
      Wait(() => connects == 2 && sim.Connected, "reconnects");
      Check.True(sim.SendNow(new[] { new JoystickState().Message(4), DriverStation.Message(false, Mode.Teleop, "red1") }, 2000), "flushes on shutdown");
      Wait(() => server.Received.Any(m => m.Contains("\"device\":\"4\"")), "flushed message arrives");
      sim.Stop();
    }
  }

  public static void ConnectionRetriesUntilTheSimStarts()
  {
    int port = FakeSimServer.FreePort();
    var sim = new SimConnection(() => "ws://127.0.0.1:" + port + "/wpilibws");
    sim.Start();
    Thread.Sleep(1500);
    Check.True(!sim.Connected, "no sim yet");
    sim.Send("dropped while disconnected");
    using (var server = new FakeSimServer(port))
    {
      Wait(() => sim.Connected, "connects once the sim starts", 8000);
      sim.Stop();
    }
  }

  public static void Wait(Func<bool> condition, string what, int ms = 5000)
  {
    var until = DateTime.UtcNow.AddMilliseconds(ms);
    while (DateTime.UtcNow < until) { if (condition()) return; Thread.Sleep(20); }
    throw new Exception("timed out waiting: " + what);
  }

  // --- Runner

  static int Main(string[] args)
  {
    var tests = typeof(CoreTests).GetMethods(BindingFlags.Public | BindingFlags.Static)
      .Where(m => m.ReturnType == typeof(void) && m.GetParameters().Length == 0).Select(m => Tuple.Create("CoreTests." + m.Name, m)).ToList();
    if (args.Contains("--sim"))
      tests.AddRange(typeof(SimTests).GetMethods(BindingFlags.Public | BindingFlags.Static)
        .Where(m => m.GetParameters().Length == 0).Select(m => Tuple.Create("SimTests." + m.Name, m)));
    int failed = 0;
    foreach (var t in tests)
    {
      try { t.Item2.Invoke(null, null); Console.WriteLine("PASS " + t.Item1); }
      catch (TargetInvocationException e) { failed++; Console.WriteLine("FAIL " + t.Item1 + ": " + e.InnerException.Message); }
    }
    Console.WriteLine((tests.Count - failed) + "/" + tests.Count + " passed");
    return failed == 0 ? 0 : 1;
  }
}
