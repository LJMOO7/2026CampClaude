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

  static List<string> L(params string[] ids) { return ids.ToList(); }
  static string Slots(JoystickAssignment a, List<string> pads) { return string.Join("|", a.Resolve(pads)); }
  // What the app does: fill in, then show.
  static string Filled(JoystickAssignment a, List<string> pads) { a.AutoFill(pads); return Slots(a, pads); }

  public static void JoystickDefaultsFirstControllerThenKeyboard()
  {
    var s = new Settings();
    var a = new JoystickAssignment(s.JoystickSlots, s.DisabledInputs);
    Check.Equal("Xbox|keyboard", Filled(a, L("Xbox", "PS5")), "first controller on 0, keyboard on 1");
    Check.Equal("PS5", string.Join(",", a.Unassigned(L("Xbox", "PS5"))), "second controller unassigned");
    Check.True(a.IsEnabled("keyboard") && a.IsEnabled("Xbox"), "all enabled");
    Check.True(!a.AutoFill(L("Xbox", "PS5")), "nothing more to do");
  }

  public static void EmptyDriverIsFilledControllersFirst()
  {
    var a = new JoystickAssignment(L("", ""), null);
    Check.Equal("PS5|Xbox", Filled(a, L("PS5", "Xbox")), "controllers in connection order");
    var b = new JoystickAssignment(L("", "Xbox"), null);
    Check.Equal("PS5|Xbox", Filled(b, L("Xbox", "PS5")), "not the operator's input while a spare exists");
  }

  public static void KeyboardUsedWhenNoController()
  {
    var a = new JoystickAssignment(L("controller", "keyboard"), null);
    Check.Equal("keyboard|", Filled(a, L()), "keyboard moves up to drive");
    Check.Equal("keyboard|Xbox", Filled(a, L("Xbox")), "a controller that connects takes the free operator joystick");
    var b = new JoystickAssignment(L("", ""), null);
    Check.Equal("keyboard|", Filled(b, L()), "keyboard fills an empty driver");
  }

  public static void DisconnectRefillsAndReconnectIsASpare()
  {
    var a = new JoystickAssignment(L("Xbox", "keyboard"), null);
    Check.Equal("Xbox|keyboard", Filled(a, L("Xbox", "PS5")), "start");
    Check.Equal("PS5|keyboard", Filled(a, L("PS5")), "unplugged driver replaced by the spare");
    Check.Equal("PS5|keyboard", Filled(a, L("PS5", "Xbox")), "reconnected one is a spare");
    Check.Equal("Xbox", string.Join(",", a.Unassigned(L("PS5", "Xbox"))), "listed as unassigned");
    var b = new JoystickAssignment(L("Xbox", "keyboard"), null);
    Check.Equal("keyboard|", Filled(b, L()), "no spare: operator promoted to driver");
    var c = new JoystickAssignment(L("Xbox", ""), new[] { "keyboard" });
    Check.Equal("|", Filled(c, L()), "nothing to fill with");
    Check.Equal("Xbox", c.Saved[0], "unplugged input kept until replaced");
    Check.Equal("Xbox|", Filled(c, L("Xbox")), "comes back when not replaced");
  }

  public static void OperatorPromotedToDriver()
  {
    var a = new JoystickAssignment(L("", "PS5"), new[] { "keyboard" });
    Check.Equal("PS5|", Filled(a, L("PS5")), "no spare: operator moves to driver");
    var b = new JoystickAssignment(L("", "PS5"), null);
    Check.Equal("keyboard|PS5", Filled(b, L("PS5")), "a spare (even the keyboard) is used before moving the operator");
    var c = new JoystickAssignment(L("", "PS5"), null);
    Check.Equal("Xbox|PS5", Filled(c, L("PS5", "Xbox")), "spare controller preferred over the keyboard");
  }

  public static void DisabledInputIsNeverMoved()
  {
    var a = new JoystickAssignment(L("", "keyboard"), new[] { "keyboard" });
    Check.Equal("|keyboard", Filled(a, L()), "disabled operator not promoted");
    var b = new JoystickAssignment(L("Xbox", "keyboard"), new[] { "Xbox" });
    Check.Equal("|keyboard", Filled(b, L("PS5")), "slot of an unplugged disabled input is left alone");
    Check.Equal("Xbox", b.Saved[0], "still there");
    var c = new JoystickAssignment(L("", ""), new[] { "Xbox" });
    Check.Equal("keyboard|", Filled(c, L("Xbox")), "disabled controller not picked");
  }

  public static void DropSwapsThenAutoFills()
  {
    var pads = L("Xbox", "PS5");
    var a = new JoystickAssignment(L("Xbox", "keyboard"), null);
    a.Drop("keyboard", 0, pads); a.AutoFill(pads);
    Check.Equal("keyboard|Xbox", Slots(a, pads), "dropping on an occupied slot swaps");
    a.Drop("PS5", 1, pads); a.AutoFill(pads);
    Check.Equal("keyboard|PS5", Slots(a, pads), "from unassigned replaces");
    Check.Equal("Xbox", string.Join(",", a.Unassigned(pads)), "replaced one goes to unassigned");
    a.Drop("keyboard", -1, pads);
    Check.Equal("Xbox|PS5", Filled(a, pads), "dragged out: refilled from spares");
    var one = L("Xbox");
    var b = new JoystickAssignment(L("Xbox", "keyboard"), null);
    b.Drop("Xbox", -1, one);
    Check.Equal("Xbox|keyboard", Filled(b, one), "the only controller dragged out is refilled");
    b.SetEnabled("Xbox", false);
    b.Drop("Xbox", -1, one);
    Check.Equal("keyboard|", Filled(b, one), "an unchecked one stays out");
    Check.Equal(0, b.SlotOf("keyboard", one), "slot of");
    Check.Equal(-1, b.SlotOf("Xbox", one), "unassigned slot");
    Check.Equal("keyboard|", Slots(new JoystickAssignment(L("keyboard", "keyboard"), null), L()), "one input per slot");
  }

  // --- Controller Priority

  public static void PriorityPrefersControllerOverKeyboardForDriver()
  {
    var on = new JoystickAssignment(L("", "PS5"), null);
    on.AutoFill(L("PS5"), controllerPriority: true);
    Check.Equal("PS5|keyboard", Slots(on, L("PS5")), "operator's controller moves to driver, keyboard to operator");
    var off = new JoystickAssignment(L("", "PS5"), null);
    off.AutoFill(L("PS5"), controllerPriority: false);
    Check.Equal("keyboard|PS5", Slots(off, L("PS5")), "off: spare keyboard drives");
    Check.True(new Settings().ControllerPriority, "on by default");
    Check.True(!Settings.FromJson("{\"controllerPriority\": false}").ControllerPriority, "read from settings");
  }

  public static void ConnectingControllerWaitsForIdleKeyboard()
  {
    var pads = L("Xbox");
    var a = new JoystickAssignment(L("keyboard", ""), null);
    a.ControllerConnected("Xbox", true);
    a.AutoFill(pads, true);
    Check.Equal("keyboard|Xbox", Slots(a, pads), "goes to operator first");
    Check.True(!a.TryPromote(pads, keyboardIdle: false), "keyboard in use: waits");
    Check.Equal("keyboard|Xbox", Slots(a, pads), "unchanged while waiting");
    Check.True(a.TryPromote(pads, keyboardIdle: true), "idle: promoted");
    Check.Equal("Xbox|keyboard", Slots(a, pads), "swapped with the keyboard");
    Check.True(!a.TryPromote(pads, true), "only once per connect");
  }

  public static void PromotionSendsKeyboardToUnassignedWhenOperatorIsTaken()
  {
    var pads = L("PS5", "Xbox");
    var a = new JoystickAssignment(L("keyboard", "PS5"), null);
    a.ControllerConnected("Xbox", true);
    Check.True(a.TryPromote(pads, true), "promoted");
    Check.Equal("Xbox|PS5", Slots(a, pads), "operator kept");
    Check.True(a.IsEnabled("keyboard") && a.Unassigned(pads).Contains("keyboard"), "keyboard unassigned but still checked");
  }

  public static void PromotionCancelledByDragUncheckOrSettingOff()
  {
    var pads = L("Xbox");
    var a = new JoystickAssignment(L("keyboard", ""), null);
    a.ControllerConnected("Xbox", true);          // waiting while the keyboard is in use
    a.AutoFill(pads, true);
    a.CancelPromotion();                          // the app does this on every drag
    a.Drop("Xbox", 1, pads);
    a.AutoFill(pads, true);
    Check.True(!a.TryPromote(pads, true), "drag cancels");
    Check.Equal("keyboard|Xbox", Slots(a, pads), "manual choice kept");

    a.ControllerConnected("Xbox", true);
    a.SetEnabled("Xbox", false);
    Check.True(!a.TryPromote(pads, true), "unchecking cancels");

    var off = new JoystickAssignment(L("keyboard", ""), null);
    off.ControllerConnected("Xbox", false);
    Check.True(!off.TryPromote(pads, true), "setting off: no promotion");
    var dis = new JoystickAssignment(L("keyboard", ""), new[] { "Xbox" });
    dis.ControllerConnected("Xbox", true);
    Check.True(!dis.TryPromote(pads, true), "an unchecked controller isn't promoted");
    var notKb = new JoystickAssignment(L("PS5", ""), null);
    notKb.ControllerConnected("Xbox", true);
    Check.True(!notKb.TryPromote(L("PS5", "Xbox"), true), "only replaces the keyboard");
  }

  public static void KeyboardIdleAfterTwoSeconds()
  {
    var k = new KeyboardIdle();
    var t = new DateTime(2026, 1, 1, 12, 0, 0);
    Check.True(k.IsIdle(t), "never used");
    k.Update(true, t);
    Check.True(!k.IsIdle(t.AddSeconds(1.9)), "used 1.9 s ago");
    k.Update(false, t.AddSeconds(1));
    Check.True(k.IsIdle(t.AddSeconds(2)), "idle after 2 s");
    Check.True(new JoystickState().IsNeutral, "neutral");
    var j = new JoystickState(); j.Buttons[3] = true;
    Check.True(!j.IsNeutral, "button down");
  }

  public static void SavingControllerPriorityKeepsTheUsersKeys()
  {
    var f = new SettingsFile(Path.Combine(TempDir(), "settings.json"));
    File.WriteAllText(f.Path, "{\"myOwnKey\": 5}");
    f.Load();
    Check.True(f.SaveControllerPriority(false), "saved");
    f.Load();
    Check.True(!f.Current.ControllerPriority, "round trip");
    Check.True(File.ReadAllText(f.Path).Contains("myOwnKey"), "kept");
  }

  public static void DisabledInputsAndDuplicateNames()
  {
    var a = new JoystickAssignment(null, new[] { "keyboard" });
    Check.True(!a.IsEnabled("keyboard"), "disabled");
    a.SetEnabled("keyboard", true);
    a.SetEnabled("Xbox", false);
    Check.True(a.IsEnabled("keyboard") && !a.IsEnabled("Xbox"), "toggled");
    Check.Equal("Xbox,PS5,Xbox #2,Xbox #3", string.Join(",", JoystickAssignment.ControllerIds(L("Xbox", "PS5", "Xbox", "Xbox"))), "ids");
  }

  public static void OldDriverChoicesCarryOver()
  {
    var pads = L("Xbox");
    Check.Equal("Xbox|keyboard", Filled(JoystickAssignment.FromLegacy("ControllerDrives", 1), pads), "controller drives");
    Check.Equal("keyboard|Xbox", Filled(JoystickAssignment.FromLegacy("KeyboardDrives", 1), pads), "keyboard drives");
    Check.Equal("keyboard|", Slots(JoystickAssignment.FromLegacy("KeyboardOnly", 1), pads), "keyboard only");
    Check.True(!JoystickAssignment.FromLegacy("ControllerOnly", 1).IsEnabled("keyboard"), "controller only disables the keyboard");
    Check.True(!JoystickAssignment.FromLegacy("", -1).IsEnabled("keyboard"), "keyboardSlot -1 disables the keyboard");
    Check.True(JoystickAssignment.FromLegacy("", 1).IsEnabled("keyboard"), "default enabled");
    Check.True(!Settings.FromJson("{\"keyboardSlot\": 1}").HasJoystickKeys, "old file has no joystick keys");
    var s = Settings.FromJson("{\"joystickSlots\": [\"keyboard\", \"\"], \"disabledInputs\": [\"Xbox\"]}");
    Check.True(s.HasJoystickKeys, "new keys read");
    Check.Equal("keyboard|", string.Join("|", s.JoystickSlots), "slots read");
    Check.Equal("Xbox", s.DisabledInputs[0], "disabled read");
  }

  public static void SavingJoysticksKeepsTheUsersKeys()
  {
    var dir = TempDir();
    var f = new SettingsFile(Path.Combine(dir, "settings.json"));
    File.WriteAllText(f.Path, "{\"keyboardSlot\": 1, \"myOwnKey\": {\"a\": [1, 2.5]}, \"keyboardApps\": [\"java\"]}");
    f.Load();
    var a = new JoystickAssignment(L("keyboard", "Xbox"), new[] { "PS5" });
    Check.True(f.SaveJoysticks(a), "saved");
    var root = Json.Obj(Json.Parse(File.ReadAllText(f.Path)));
    Check.True(root.ContainsKey("myOwnKey"), "unknown key kept");
    Check.Equal("java", Json.Strings(root["keyboardApps"])[0], "user value kept");
    Check.True(!root.ContainsKey("simulatorURL"), "defaults not added");
    f.Load();
    Check.Equal("keyboard|Xbox", string.Join("|", f.Current.JoystickSlots), "slots round trip");
    Check.Equal("PS5", f.Current.DisabledInputs[0], "disabled round trip");
    File.WriteAllText(f.Path, "{ broken");
    Check.True(!f.SaveJoysticks(a), "a broken file isn't overwritten");
    Check.Equal("{ broken", File.ReadAllText(f.Path), "untouched");
    // First run writes the new keys with the defaults.
    var g = new SettingsFile(Path.Combine(dir, "new", "settings.json"));
    g.Load();
    Check.True(g.Current.HasJoystickKeys, "first-run file has the keys");
    Check.Equal("controller|keyboard", string.Join("|", g.Current.JoystickSlots), "default slots");
  }

  public static void BatteryLabels()
  {
    Check.Equal("", Battery.Label(-1), "unknown shows nothing");
    Check.Equal("battery: low", Battery.Label(1), "low");
    Check.Equal("battery: full", Battery.Label(3), "full");
    Check.Equal("wired", Battery.Label(4), "wired");
    Check.Equal("", Battery.Label(5), "max isn't a level");
    Check.True(Battery.IsLow(0) && !Battery.IsLow(2), "low");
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
    new AppState { Mode = Mode.Test, Station = "blue3" }.Save(path);
    var st = AppState.Load(path);
    Check.Equal(Mode.Test, st.Mode, "mode");
    Check.Equal("blue3", st.Station, "station");
    File.WriteAllText(path, "{\"mode\":\"Teleop\",\"inputs\":\"KeyboardDrives\"}");
    Check.Equal("KeyboardDrives", AppState.Load(path).LegacyInputs, "old driver choice read");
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

  public static void StickDriftIsIgnoredAndFullDeflectionStillReachesOne()
  {
    double x = 0.07, y = -0.05;
    JoystickState.RadialDeadzone(ref x, ref y, 0.10);
    Check.True(x == 0 && y == 0, "drift inside the deadzone reads 0");
    x = 1; y = 0;
    JoystickState.RadialDeadzone(ref x, ref y, 0.10);
    Check.True(Math.Abs(x - 1) < 1e-9 && y == 0, "full right is still 1");
    x = 0.55; y = 0;
    JoystickState.RadialDeadzone(ref x, ref y, 0.10);
    Check.True(Math.Abs(x - 0.5) < 1e-9, "outside the deadzone is rescaled: " + x);
    x = 0.3; y = 0.4;
    JoystickState.RadialDeadzone(ref x, ref y, 0);
    Check.True(x == 0.3 && y == 0.4, "0 turns it off");
    var s = Settings.FromJson("{\"stickDeadzone\": 0.15}");
    Check.Equal(0.15, s.StickDeadzone, "setting read");
    Check.Equal(0.10, new Settings().StickDeadzone, "default");
  }

  // --- Driver Station state read back from the simulator

  public static void ReadsTheRealDriverStationState()
  {
    bool? en; Mode? mode; string st;
    Check.True(DriverStation.TryParseState(
      "{\"type\":\"DriverStation\",\"device\":\"\",\"data\":{\">enabled\":true,\">autonomous\":true,\">test\":false,\">station\":\"blue2\"}}",
      out en, out mode, out st), "parsed");
    Check.Equal(true, en.Value, "enabled");
    Check.Equal(Mode.Autonomous, mode.Value, "mode");
    Check.Equal("blue2", st, "station");
    Check.True(DriverStation.TryParseState("{\"type\":\"DriverStation\",\"data\":{\"<enabled\":false}}", out en, out mode, out st), "output prefix");
    Check.Equal(false, en.Value, "disabled");
    Check.True(mode == null && st == null, "other fields untouched");
    Check.True(!DriverStation.TryParseState("{\"type\":\"Joystick\",\"data\":{\">enabled\":true}}", out en, out mode, out st), "other types ignored");
    Check.True(!DriverStation.TryParseState("not json", out en, out mode, out st), "garbage ignored");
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
