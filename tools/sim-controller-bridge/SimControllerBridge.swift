// Sim Controller Bridge: feeds game controllers and the Mac keyboard into a
// WPILib robot simulator (macOS only), as a menu bar app.
//
// Why: the WPILib sim GUI can't read some controllers on macOS (a Nintendo
// Switch Pro Controller reads garbage over USB and nothing over Bluetooth).
// This app reads controllers through Apple's GameController framework, which
// supports Xbox, PlayStation and Nintendo controllers, and sends them to the
// sim over its WebSocket extension (halsim_ws_server). It also acts as the
// Driver Station: robot enable, mode (Teleop/Autonomous/Test) and alliance.
//
// The robot project must enable the WebSocket server, e.g. in build.gradle:
//   wpi.sim.addWebsocketsServer().defaultEnabled = true
// In the sim GUI, click DS > "Turn off DS": the GUI's own Driver Station
// rewrites every joystick on every frame, which would erase this app's input.
//
// What it sends:
//   Inputs (submenu): each input (the keyboard and every connected
//     controller) is a row, dragged onto joystick 0 (driver), joystick 1
//     (operator) or Unassigned. One input per joystick; dropping onto a taken
//     joystick swaps the two. Clicking a row turns that input off (no
//     checkmark), and its joystick then sends nothing pressed. Inputs also
//     move by themselves to fill an empty or disconnected joystick, driver
//     first (see autoAssign). Saved in the settings as "joystickSlots" and
//     "disabledInputs", with the same IDs and rules as the Windows bridge.
//   Controllers: sent in Xbox layout. Nintendo face buttons can be mapped by
//     position like Xbox ("nintendoButtonsByPosition"): bottom = A, right = B,
//     left = X, top = Y. Battery charge shows in the menu when macOS reports
//     it.
//   Keyboard: the Mac keyboard as a joystick, using the key mapping in the
//     settings. Keys only count while one of "keyboardApps" is in front, and
//     not while a menu or another app's pop-up (e.g. Spotlight) is open, so
//     typing elsewhere never drives the robot.
//   Driver Station: enabled/disabled, mode, and alliance station, set from the
//     menu bar. "toggleEnableKey" (default Return) toggles enable, like the
//     real Driver Station's Enter-to-disable.
//   "catchKeys": keys hidden from a given app while it is in front, for when an
//     app's shortcut collides with a driving key (default: AdvantageScope's
//     L shortcut, which pauses its live view).
//
// Settings: ~/Library/Application Support/Sim Controller Bridge/settings.json,
// created with defaults on first run. Use the menu's "Open Settings File" and
// "Reload Settings". Key names: a-z, 0-9, up, down, left, right, space, return,
// tab, escape, delete, shift, control, option, command, and - = [ ] ; ' , . / ` \
// Joystick button numbers are 1-based, like WPILib.
//
// Permissions (System Settings > Privacy & Security): Input Monitoring (read
// the keyboard) and Accessibility (catch keys). The menu shows what's missing.
//
// Build the app: tools/sim-controller-bridge/build-app.sh (installs into /Applications).
// Or run from Terminal: swift tools/sim-controller-bridge/SimControllerBridge.swift

import AppKit
import Foundation
import GameController
import IOKit.hid

// Print status lines right away, even when output goes to a file or pipe.
setvbuf(stdout, nil, _IOLBF, 0)

let appName = "Sim Controller Bridge"

// MARK: - Settings

struct AxisKeys: Codable {
  var axis: Int             // 0-based axis index (Xbox: 0 LX, 1 LY, 2 LT, 3 RT, 4 RX, 5 RY)
  var negative: [String]    // keys that push the axis to -1
  var positive: [String]    // keys that push the axis to +1
}

struct PovKeys: Codable {
  var up: [String] = ["up"]
  var right: [String] = ["right"]
  var down: [String] = ["down"]
  var left: [String] = ["left"]
}

struct Settings: Codable {
  var simulatorURL = "ws://localhost:3300/wpilibws"
  // Input IDs on joystick 0 and 1 (see "Joystick slots" below), or nil until
  // the menu's Inputs submenu changes them (then ["controller", "keyboard"]).
  // Old files may still have "firstControllerSlot" and "keyboardSlot"; those
  // are no longer used, except "keyboardSlot": -1 still turns the keyboard off
  // until "disabledInputs" is saved.
  var joystickSlots: [String]? = nil
  var disabledInputs: [String]? = nil  // input IDs turned off in the Inputs submenu
  // A controller that connects while the keyboard drives takes over joystick 0
  // once the keyboard has been idle for 2 seconds (see promoteController()).
  var controllerPriority = true
  var nintendoButtonsByPosition = true
  var keyboardApps = ["java", "AdvantageScope", "Elastic"]
  var keyboardAxes: [AxisKeys] = [
    AxisKeys(axis: 0, negative: ["a"], positive: ["d"]),       // left stick X
    AxisKeys(axis: 1, negative: ["w"], positive: ["s"]),       // left stick Y (down is +)
    AxisKeys(axis: 2, negative: [], positive: ["f"]),          // left trigger
    AxisKeys(axis: 4, negative: ["q", "j"], positive: ["e", "l"]), // right stick X
  ]
  var keyboardButtons: [String: Int] = [:]  // key name -> button number (1-based)
  var keyboardPov = PovKeys()
  var toggleEnableKey = "return"            // "" turns it off
  var catchKeys: [String: [String]] = ["AdvantageScope": ["l"]]

  init() {}

  // Missing fields fall back to the defaults, so a settings file only needs
  // the values you want to change.
  init(from decoder: Decoder) throws {
    let c = try decoder.container(keyedBy: CodingKeys.self)
    let d = Settings()
    simulatorURL = try c.decodeIfPresent(String.self, forKey: .simulatorURL) ?? d.simulatorURL
    joystickSlots = try c.decodeIfPresent([String].self, forKey: .joystickSlots)
    disabledInputs = try c.decodeIfPresent([String].self, forKey: .disabledInputs)
    nintendoButtonsByPosition = try c.decodeIfPresent(Bool.self, forKey: .nintendoButtonsByPosition) ?? d.nintendoButtonsByPosition
    controllerPriority = try c.decodeIfPresent(Bool.self, forKey: .controllerPriority) ?? d.controllerPriority
    keyboardApps = try c.decodeIfPresent([String].self, forKey: .keyboardApps) ?? d.keyboardApps
    keyboardAxes = try c.decodeIfPresent([AxisKeys].self, forKey: .keyboardAxes) ?? d.keyboardAxes
    keyboardButtons = try c.decodeIfPresent([String: Int].self, forKey: .keyboardButtons) ?? d.keyboardButtons
    keyboardPov = try c.decodeIfPresent(PovKeys.self, forKey: .keyboardPov) ?? d.keyboardPov
    toggleEnableKey = try c.decodeIfPresent(String.self, forKey: .toggleEnableKey) ?? d.toggleEnableKey
    catchKeys = try c.decodeIfPresent([String: [String]].self, forKey: .catchKeys) ?? d.catchKeys
  }
}

let settingsURL: URL = {
  let dir = FileManager.default.urls(for: .applicationSupportDirectory, in: .userDomainMask)[0]
    .appendingPathComponent(appName, isDirectory: true)
  try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
  return dir.appendingPathComponent("settings.json")
}()

var settings = Settings()
var settingsError = ""

func loadSettings() {
  if !FileManager.default.fileExists(atPath: settingsURL.path) {
    let encoder = JSONEncoder()
    encoder.outputFormatting = [.prettyPrinted, .sortedKeys, .withoutEscapingSlashes]
    try? encoder.encode(Settings()).write(to: settingsURL)
  }
  do {
    settings = try JSONDecoder().decode(Settings.self, from: Data(contentsOf: settingsURL))
    settingsError = ""
  } catch {
    settingsError = "Settings file has an error; using defaults. (\(error.localizedDescription))"
    settings = Settings()
  }
  let unknown = allKeyNamesInSettings().filter { keyCode($0) == nil }
  if !unknown.isEmpty { settingsError = "Unknown key names in settings: " + unknown.sorted().joined(separator: ", ") }
  let raw = (try? Data(contentsOf: settingsURL))
    .flatMap { try? JSONSerialization.jsonObject(with: $0) as? [String: Any] } ?? [:]
  oldKeyboardOff = (raw["keyboardSlot"] as? Int ?? 1) < 0
  migrateOldDriverChoice()
}

// Before the Inputs submenu, the menu had a "Driver" choice (kept in
// UserDefaults as "inputs"). Carries it over once, then forgets it.
func migrateOldDriverChoice() {
  guard let old = UserDefaults.standard.string(forKey: "inputs") else { return }
  UserDefaults.standard.removeObject(forKey: "inputs")
  guard settings.joystickSlots == nil && settings.disabledInputs == nil else { return }
  var changed = false
  if old.hasPrefix("Keyboard (") {  // "Keyboard (controller is operator)"
    settings.joystickSlots = [keyboardInputID, anyControllerID]
    changed = true
  } else if old.hasPrefix("Keyboard only") {
    settings.joystickSlots = [keyboardInputID, ""]
    changed = true
  }
  if old.hasPrefix("Controller only") {
    settings.disabledInputs = [keyboardInputID]
    changed = true
  }
  if changed { saveJoystickSettings() }
}

// Writes only "joystickSlots" and "disabledInputs" into the settings file.
func saveJoystickSettings() {
  saveSettingsValues(["joystickSlots": settings.joystickSlots, "disabledInputs": settings.disabledInputs])
}

// Writes just these keys into the settings file (nil removes one), keeping
// every other key in it as it is (including ones this app doesn't know).
// Skipped while the file can't be read, so a typo isn't overwritten.
func saveSettingsValues(_ values: [String: Any?]) {
  var root: [String: Any] = [:]
  if let data = try? Data(contentsOf: settingsURL) {
    guard let parsed = try? JSONSerialization.jsonObject(with: data) as? [String: Any] else {
      log("Couldn't save to the settings file: it has an error.")
      return
    }
    root = parsed
  }
  for (key, value) in values { root[key] = value ?? nil }
  guard let data = try? JSONSerialization.data(withJSONObject: root,
                                                options: [.prettyPrinted, .sortedKeys, .withoutEscapingSlashes]),
        let text = String(data: data, encoding: .utf8)
  else { return }
  // Same look as a file written on first run: "key": value, not "key" : value.
  let tidy = text.replacingOccurrences(of: #"(?<!\\)" : "#, with: "\": ", options: .regularExpression)
    .replacingOccurrences(of: #"\[\s*\n\s*\]"#, with: "[]", options: .regularExpression)
  do { try tidy.write(to: settingsURL, atomically: true, encoding: .utf8) }
  catch { log("Couldn't save to the settings file: \(error.localizedDescription)") }
}

// MARK: - Keys

// macOS virtual key codes (US layout positions).
let keyCodes: [String: CGKeyCode] = [
  "a": 0, "s": 1, "d": 2, "f": 3, "h": 4, "g": 5, "z": 6, "x": 7, "c": 8, "v": 9, "b": 11,
  "q": 12, "w": 13, "e": 14, "r": 15, "y": 16, "t": 17, "1": 18, "2": 19, "3": 20, "4": 21,
  "6": 22, "5": 23, "=": 24, "9": 25, "7": 26, "-": 27, "8": 28, "0": 29, "]": 30, "o": 31,
  "u": 32, "[": 33, "i": 34, "p": 35, "return": 36, "l": 37, "j": 38, "'": 39, "k": 40,
  ";": 41, "\\": 42, ",": 43, "/": 44, "n": 45, "m": 46, ".": 47, "tab": 48, "space": 49,
  "`": 50, "delete": 51, "escape": 53, "command": 55, "shift": 56, "option": 58, "control": 59,
  "left": 123, "right": 124, "down": 125, "up": 126,
]
func keyCode(_ name: String) -> CGKeyCode? { keyCodes[name.lowercased()] }

func allKeyNamesInSettings() -> [String] {
  var names = settings.keyboardAxes.flatMap { $0.negative + $0.positive }
  names += settings.keyboardButtons.keys
  names += settings.keyboardPov.up + settings.keyboardPov.right + settings.keyboardPov.down + settings.keyboardPov.left
  names += settings.catchKeys.values.flatMap { $0 }
  if !settings.toggleEnableKey.isEmpty { names.append(settings.toggleEnableKey) }
  return names
}

// MARK: - Simulator connection

final class SimConnection {
  private let session = URLSession(configuration: .default)
  private var task: URLSessionWebSocketTask?
  private(set) var connected = false

  func connect() {
    guard let url = URL(string: settings.simulatorURL) else { return }
    task = session.webSocketTask(with: url)
    task?.resume()
    receiveLoop()
  }

  func reconnect() {
    task?.cancel(with: .goingAway, reason: nil)
    connected = false
    connect()
  }

  // The simulator streams its own state to every client. Read and discard it;
  // a receive failure is how we notice the simulator went away.
  private func receiveLoop() {
    let current = task
    current?.receive { [weak self] result in
      guard let self, current === self.task else { return }
      switch result {
      case .success:
        self.receiveLoop()
      case .failure:
        if self.connected { log("Lost connection to the simulator. Retrying...") }
        self.connected = false
        DispatchQueue.main.asyncAfter(deadline: .now() + 1) { self.connect() }
      }
    }
  }

  func send(_ message: [String: Any], completion: (() -> Void)? = nil) {
    guard let task,
          let data = try? JSONSerialization.data(withJSONObject: message),
          let text = String(data: data, encoding: .utf8) else { completion?(); return }
    task.send(.string(text)) { [weak self] error in
      if let self, error == nil, !self.connected {
        self.connected = true
        // A newly started sim always begins enabled, so a disable from an
        // earlier sim doesn't carry over.
        robotEnabled = true
        log("Connected to the simulator. Robot enabled (\(mode.rawValue), \(stationLabel(station))).")
      }
      completion?()
    }
  }
}

// MARK: - Joysticks

// WPILib POV angle: 0 = up, clockwise in degrees, -1 = not pressed.
func povAngle(up: Bool, right: Bool, down: Bool, left: Bool) -> Int {
  if up && right { return 45 }
  if right && down { return 135 }
  if down && left { return 225 }
  if left && up { return 315 }
  if up { return 0 }
  if right { return 90 }
  if down { return 180 }
  if left { return 270 }
  return -1
}

// A joystick in XboxController layout.
// Axes: 0 left X, 1 left Y, 2 left trigger, 3 right trigger, 4 right X, 5 right Y.
// Buttons: A, B, X, Y, left bumper, right bumper, Back, Start, left stick, right stick.
// WPILib Y axes are positive when pushed down.
struct JoystickState {
  var axes = [Double](repeating: 0, count: 6)
  var buttons = [Bool](repeating: false, count: 10)
  var pov = -1

  func message(slot: Int) -> [String: Any] {
    ["type": "Joystick", "device": String(slot),
     "data": [">axes": axes, ">buttons": buttons, ">povs": [pov]]]
  }
}

// Nintendo controllers (Switch Pro, Joy-Con) have A/B and X/Y mirrored from Xbox.
func isNintendo(_ controller: GCController) -> Bool {
  let name = controller.productCategory + " " + (controller.vendorName ?? "")
  return ["Switch", "Joy-Con", "Nintendo"].contains { name.contains($0) }
}

func gamepadState(_ controller: GCController) -> JoystickState {
  var state = JoystickState()
  guard let pad = controller.extendedGamepad else { return state }
  // Xbox face buttons by position: bottom, right, left, top.
  let (bottom, right, left, top) = (settings.nintendoButtonsByPosition && isNintendo(controller))
    ? (pad.buttonB, pad.buttonA, pad.buttonY, pad.buttonX)
    : (pad.buttonA, pad.buttonB, pad.buttonX, pad.buttonY)
  // GameController's Y axes are positive when pushed up, so flip them.
  state.axes = [
    Double(pad.leftThumbstick.xAxis.value), Double(-pad.leftThumbstick.yAxis.value),
    Double(pad.leftTrigger.value), Double(pad.rightTrigger.value),
    Double(pad.rightThumbstick.xAxis.value), Double(-pad.rightThumbstick.yAxis.value),
  ]
  state.buttons = [
    bottom.isPressed, right.isPressed, left.isPressed, top.isPressed,
    pad.leftShoulder.isPressed, pad.rightShoulder.isPressed,
    pad.buttonOptions?.isPressed ?? false, pad.buttonMenu.isPressed,
    pad.leftThumbstickButton?.isPressed ?? false, pad.rightThumbstickButton?.isPressed ?? false,
  ]
  let dpad = pad.dpad
  state.pov = povAngle(up: dpad.up.isPressed, right: dpad.right.isPressed,
                       down: dpad.down.isPressed, left: dpad.left.isPressed)
  return state
}

func connectedControllers() -> [GCController] {
  GCController.controllers().filter { $0.extendedGamepad != nil }
}

// MARK: - Joystick slots

// Input IDs, used in the settings (the same in the Windows bridge):
//   "keyboard"    the keyboard
//   "controller"  whichever controller is connected first
//   a name        that controller, by name ("Pro Controller"); a second one
//                 with the same name is "Pro Controller #2", and so on
//   ""            nothing
let keyboardInputID = "keyboard"
let anyControllerID = "controller"
let slotNames = ["Joystick 0 (driver)", "Joystick 1 (operator)"]

// Connected controllers with their IDs, in connection order.
func controllersByID() -> [(id: String, pad: GCController)] {
  var seen: [String: Int] = [:]
  return connectedControllers().map { pad in
    let base = pad.vendorName ?? (pad.productCategory.isEmpty ? "Game controller" : pad.productCategory)
    let n = (seen[base] ?? 0) + 1
    seen[base] = n
    return (n == 1 ? base : base + " #\(n)", pad)
  }
}

// Every input there is now: the keyboard first, then each connected controller.
func allInputIDs() -> [String] { [keyboardInputID] + controllersByID().map { $0.id } }

func inputName(_ id: String) -> String {
  id == keyboardInputID ? "Keyboard" : id == anyControllerID ? "First controller" : id
}

// Old settings files had "keyboardSlot": -1 for "keyboard off". Until
// "disabledInputs" is saved, that still turns the keyboard off.
var oldKeyboardOff = false

func isDisabled(_ id: String) -> Bool {
  guard let off = settings.disabledInputs else { return id == keyboardInputID && oldKeyboardOff }
  return off.contains(id)
}

// What's saved for joystick 0 and 1. Until the menu changes it, the first
// controller drives and the keyboard is the operator.
func savedSlots() -> [String] {
  var slots = settings.joystickSlots ?? [anyControllerID, keyboardInputID]
  while slots.count < 2 { slots.append("") }
  return Array(slots.prefix(2))
}

// Moves inputs onto the joysticks when needed (the same rules as the Windows
// bridge). Runs whenever inputs change (a controller connects or disconnects,
// an input is turned on or off, a drag) and at startup:
//   1. Joystick 0 (driver) first: if it's empty or its input isn't connected,
//      it takes a connected, turned-on input that isn't on joystick 1,
//      controllers before the keyboard, in the order they're listed. If there's
//      none to spare but joystick 1 has a connected, turned-on input, that one
//      moves to joystick 0 (the driver comes first).
//   2. Then joystick 1 (operator) fills the same way from what's left.
// A turned-off input is never moved; it stays where it is and sends nothing.
// "controller" (from the defaults or the Windows bridge) counts as empty.
// The result is saved like a drag. A controller that comes back after being
// replaced just waits in Unassigned, unless a joystick is free.
var autoAssignReady = false  // set shortly after launch, once macOS has listed the controllers

func autoAssign() {
  guard autoAssignReady else { return }
  let connected = Set(allInputIDs())
  // Controllers first, then the keyboard.
  let order = controllersByID().map { $0.id } + [keyboardInputID]
  var slots = savedSlots()
  func usable(_ id: String) -> Bool { connected.contains(id) && !isDisabled(id) }
  for i in 0..<2 where slots[i].isEmpty || !connected.contains(slots[i]) {
    let other = 1 - i
    if let spare = order.first(where: { usable($0) && !slots.contains($0) }) {
      slots[i] = spare
    } else if i == 0 && usable(slots[other]) {
      slots[0] = slots[other]
      slots[other] = ""
    }
  }
  // A placeholder with nothing to fill it is just empty.
  slots = slots.map { $0 == anyControllerID ? "" : $0 }
  guard slots != settings.joystickSlots else { return }
  let before = savedSlots()
  settings.joystickSlots = slots
  saveJoystickSettings()
  for i in 0..<2 where slots[i] != before[i] && !slots[i].isEmpty {
    log("\(inputName(slots[i])) moved to joystick \(i).")
  }
}

// The input on each joystick ("" = none), or "" while it isn't connected.
func resolvedSlots() -> [String] {
  let connected = Set(allInputIDs())
  return savedSlots().map { connected.contains($0) ? $0 : "" }
}

// What joystick 0 and 1 actually read from right now ("" = nothing pressed).
// A turned-off input sends nothing.
func liveSlots() -> [String] { resolvedSlots().map { isDisabled($0) ? "" : $0 } }

// Puts an input on joystick 0 or 1 (or takes it off with slot -1). Dropping
// onto a taken joystick swaps: the input that was there goes where the dragged
// one came from. Then the automatic rules run (autoAssign), and it's saved.
func assign(_ id: String, toSlot slot: Int) {
  // Any drag cancels a waiting promotion, so it never undoes a manual choice.
  pendingPromotion = nil
  var saved = savedSlots()
  let from = saved.firstIndex(of: id)
  if slot < 0 {
    guard let from else { return }
    saved[from] = ""
  } else {
    guard from != slot else { return }
    let occupant = saved[slot]
    saved[slot] = id
    if let from { saved[from] = occupant }
  }
  settings.joystickSlots = saved
  saveJoystickSettings()
  log(slot < 0 ? "\(inputName(id)): unassigned." : "\(inputName(id)) is now joystick \(slot).")
  autoAssign()
}

func setInputEnabled(_ id: String, _ on: Bool) {
  var off = settings.disabledInputs ?? []
  off.removeAll { $0 == id }
  if !on { off.append(id) }
  settings.disabledInputs = off
  if !on && id == pendingPromotion { pendingPromotion = nil }
  saveJoystickSettings()
  log("\(inputName(id)) turned \(on ? "on" : "off").")
  autoAssign()
}

// Controller Priority (setting "controllerPriority", also in the menu): when
// a turned-on controller connects while the keyboard is on joystick 0, the
// controller takes joystick 0 once the keyboard has had no mapped key down for
// 2 seconds (it keeps waiting while the keyboard is in use). The keyboard
// moves to joystick 1 if that's free or holds this controller (a swap), else
// to Unassigned, still turned on. A drag, or turning that controller off,
// cancels the wait, so a manual choice isn't undone later. Off: the
// controller just fills a free joystick (see autoAssign).
var pendingPromotion: String?  // the controller waiting to take joystick 0
var lastKeyboardUse = Date.distantPast

// Called after a controller connects (and autoAssign has run).
func controllerConnected(_ pad: GCController) {
  guard settings.controllerPriority,
        let id = controllersByID().first(where: { $0.pad === pad })?.id,
        !isDisabled(id), savedSlots()[0] == keyboardInputID else { return }
  pendingPromotion = id
  log("\(id) will take joystick 0 once the keyboard is idle for 2 s.")
}

// The keys mapped to joystick inputs (axes, buttons and POV).
func mappedKeyNames() -> [String] {
  let p = settings.keyboardPov
  return settings.keyboardAxes.flatMap { $0.negative + $0.positive } + Array(settings.keyboardButtons.keys)
    + p.up + p.right + p.down + p.left
}

// Runs every tick: notes keyboard use, and promotes the waiting controller
// once the keyboard has been idle long enough.
func promoteController() {
  if anyDown(mappedKeyNames()) { lastKeyboardUse = Date() }
  guard let id = pendingPromotion else { return }
  // Give up if the situation changed: priority turned off, controller gone or
  // off, or the keyboard no longer on joystick 0.
  var slots = savedSlots()
  guard settings.controllerPriority, controllersByID().contains(where: { $0.id == id }), !isDisabled(id),
        slots[0] == keyboardInputID else { pendingPromotion = nil; return }
  guard Date().timeIntervalSince(lastKeyboardUse) >= 2 else { return }
  pendingPromotion = nil
  let keyboardTo = slots[1].isEmpty || slots[1] == id ? 1 : -1
  slots[0] = id
  if keyboardTo == 1 { slots[1] = keyboardInputID }
  settings.joystickSlots = slots
  saveJoystickSettings()
  log("\(id) took joystick 0; keyboard moved to " + (keyboardTo == 1 ? "joystick 1." : "Unassigned."))
  autoAssign()
  openJoysticksView?.refresh()
}

// The menu's status line for a joystick, e.g. "Joystick 0: Pro Controller  85%".
func slotStatus(_ slot: Int) -> String {
  let saved = savedSlots()[slot]
  let live = liveSlots()[slot]
  let text = "Joystick \(slot): "
  if live.isEmpty {
    if saved.isEmpty || saved == anyControllerID { return text + "empty" }
    return text + inputName(saved) + (allInputIDs().contains(saved) ? " (off)" : " (not connected)")
  }
  if live == keyboardInputID {
    let reason: String
    if !keyboardReadAllowed { reason = "Input Monitoring not allowed" }
    else if !keyboardAppIsFrontmostIgnoringOverlays() { reason = "focus \(frontmostAppName())" }
    else if typingElsewhere { reason = typingElsewhereReason }
    else { reason = "" }
    return text + "keyboard" + (reason.isEmpty ? "" : " (paused: \(reason))")
  }
  let battery = batteryText(id: live)
  return text + live + (battery.isEmpty ? "" : "  " + battery)
}

// Battery charge as macOS reports it, e.g. "85%", "charging" or "full", or ""
// when macOS gives nothing (many controllers, and all wired ones).
func batteryText(_ pad: GCController) -> String {
  guard let battery = pad.battery else { return "" }
  let level = battery.batteryLevel
  switch battery.batteryState {
  case .charging: return level > 0 ? "\(Int((level * 100).rounded()))% charging" : "charging"
  case .full: return "full"
  case .discharging: return "\(Int((level * 100).rounded()))%"
  default: return level > 0 ? "\(Int((level * 100).rounded()))%" : ""
  }
}

func batteryText(id: String) -> String {
  controllersByID().first { $0.id == id }.map { batteryText($0.pad) } ?? ""
}

// MARK: - Keyboard focus

func frontmostAppName() -> String { NSWorkspace.shared.frontmostApplication?.localizedName ?? "" }

// True while the keyboard is typing into something on top of the front app:
// an open menu (e.g. a Help menu search box) or another app's pop-up search
// (Spotlight, Raycast, the emoji picker...). Those don't change the frontmost
// app, so without this, typing there would drive the robot. No app names:
// it uses macOS window levels and process IDs.
var typingElsewhere = false
var typingElsewhereReason = ""

let menuLevel = Int(CGWindowLevelForKey(.popUpMenuWindow))
let floatingLevel = Int(CGWindowLevelForKey(.floatingWindow))
let menuBarLevel = Int(CGWindowLevelForKey(.mainMenuWindow))
let dockLevel = Int(CGWindowLevelForKey(.dockWindow))

func updateTypingElsewhere() {
  guard let windows = CGWindowListCopyWindowInfo([.optionOnScreenOnly, .excludeDesktopElements],
                                                 kCGNullWindowID) as? [[String: Any]] else { return }
  let frontPid = NSWorkspace.shared.frontmostApplication?.processIdentifier ?? -1
  let ownPid = ProcessInfo.processInfo.processIdentifier
  var reason = ""
  for w in windows {
    let layer = w[kCGWindowLayer as String] as? Int ?? 0
    let pid = w[kCGWindowOwnerPID as String] as? pid_t ?? -1
    let owner = w[kCGWindowOwnerName as String] as? String ?? "another app"
    // An open menu, except this app's own menu bar menu.
    if layer == menuLevel && pid != ownPid { reason = "a menu is open"; break }
    // Another process's window floating above normal windows (but below the
    // menu bar), e.g. Spotlight. The Dock always floats there, so skip its level.
    if layer >= floatingLevel && layer < menuBarLevel && layer != dockLevel && pid != frontPid && pid != ownPid {
      reason = "typing in \(owner)"; break
    }
  }
  let now = !reason.isEmpty
  if now != typingElsewhere || reason != typingElsewhereReason {
    if keyboardAppIsFrontmostIgnoringOverlays() {
      log(now ? "Keyboard paused: \(reason)." : "Keyboard driving again.")
    }
    typingElsewhere = now
    typingElsewhereReason = reason
  }
}

func keyboardAppIsFrontmostIgnoringOverlays() -> Bool {
  settings.keyboardApps.contains(frontmostAppName())
}

// The keyboard drives only while a keyboard app is in front and nothing is on top of it.
func keyboardIsDriving() -> Bool { !typingElsewhere && keyboardAppIsFrontmostIgnoringOverlays() }

// MARK: - Catching keys

// Keys caught and being held down, since a caught key never reaches the
// system's key state.
var caughtKeysDown = Set<CGKeyCode>()

func keysToCatchNow() -> Set<CGKeyCode> {
  guard !typingElsewhere, let names = settings.catchKeys[frontmostAppName()] else { return [] }
  return Set(names.compactMap(keyCode))
}

var keyTap: CFMachPort?

// Hides "catchKeys" from their app (so they only drive the robot).
// Needs Accessibility permission.
func installKeyTap() {
  // Creating the tap without Accessibility can make macOS show its own prompt;
  // the Permissions panel handles asking instead.
  guard hasAccessibility() else { return }
  let mask = (1 << CGEventType.keyDown.rawValue) | (1 << CGEventType.keyUp.rawValue)
  keyTap = CGEvent.tapCreate(
    tap: .cgSessionEventTap, place: .headInsertEventTap, options: .defaultTap,
    eventsOfInterest: CGEventMask(mask),
    callback: { _, type, event, _ in
      // macOS turns off a tap that responds too slowly; turn it back on.
      if type == .tapDisabledByTimeout || type == .tapDisabledByUserInput {
        if let keyTap { CGEvent.tapEnable(tap: keyTap, enable: true) }
        return Unmanaged.passUnretained(event)
      }
      let code = CGKeyCode(event.getIntegerValueField(.keyboardEventKeycode))
      // Always swallow the key-up of a key we caught, so none stay stuck down.
      if type == .keyUp && caughtKeysDown.remove(code) != nil { return nil }
      guard keysToCatchNow().contains(code),
            event.flags.intersection([.maskCommand, .maskControl, .maskAlternate]).isEmpty
      else { return Unmanaged.passUnretained(event) }
      if type == .keyDown { caughtKeysDown.insert(code) }
      return nil
    },
    userInfo: nil)
  guard let keyTap else { return }  // No Accessibility yet; retried every 2 s.
  CFRunLoopAddSource(CFRunLoopGetMain(), CFMachPortCreateRunLoopSource(nil, keyTap, 0), .commonModes)
  CGEvent.tapEnable(tap: keyTap, enable: true)
}

// MARK: - Keyboard joystick

// Reading keys before Input Monitoring is granted makes macOS show its own
// "receive keystrokes" prompt, so skip reads until it's granted (the
// Permissions panel asks instead). Rechecked every second below.
var keyboardReadAllowed = hasInputMonitoring()

func keyIsDown(_ name: String) -> Bool {
  guard let code = keyCode(name) else { return false }
  return caughtKeysDown.contains(code)
    || (keyboardReadAllowed && CGEventSource.keyState(.combinedSessionState, key: code))
}
func anyDown(_ names: [String]) -> Bool { names.contains(where: keyIsDown) }

// Reads the keyboard with CGEventSource (needs Input Monitoring), because
// GameController's keyboard support only works for the front app.
func keyboardState() -> JoystickState {
  var state = JoystickState()
  guard keyboardIsDriving() else { return state }
  for a in settings.keyboardAxes where (0..<6).contains(a.axis) {
    let value = (anyDown(a.positive) ? 1.0 : 0.0) - (anyDown(a.negative) ? 1.0 : 0.0)
    state.axes[a.axis] = max(-1, min(1, state.axes[a.axis] + value))
  }
  for (key, button) in settings.keyboardButtons where (1...10).contains(button) && keyIsDown(key) {
    state.buttons[button - 1] = true
  }
  let p = settings.keyboardPov
  state.pov = povAngle(up: anyDown(p.up), right: anyDown(p.right), down: anyDown(p.down), left: anyDown(p.left))
  return state
}

// MARK: - Driver Station

enum Mode: String, CaseIterable { case teleop = "Teleop", autonomous = "Autonomous", test = "Test" }

let stations = ["red1", "red2", "red3", "blue1", "blue2", "blue3"]
func stationLabel(_ s: String) -> String { (s.hasPrefix("red") ? "Red " : "Blue ") + String(s.suffix(1)) }

// Alliance station: from the command line if given, else the last one picked
// in the menu, else red1.
var station: String = {
  if CommandLine.arguments.count > 1, stations.contains(CommandLine.arguments[1].lowercased()) {
    return CommandLine.arguments[1].lowercased()
  }
  let saved = UserDefaults.standard.string(forKey: "station") ?? ""
  return stations.contains(saved) ? saved : "red1"
}()
var mode = Mode(rawValue: UserDefaults.standard.string(forKey: "mode") ?? "") ?? .teleop
var robotEnabled = true
var enableKeyWasDown = false

func driverStationMessage(enabled: Bool) -> [String: Any] {
  ["type": "DriverStation", "device": "",
   "data": [">enabled": enabled, ">autonomous": mode == .autonomous, ">test": mode == .test,
            ">estop": false, ">ds": true, ">station": station, ">new_data": true]]
}

// MARK: - Status and permissions

var lastMessage = ""
func log(_ text: String) {
  print(text)
  lastMessage = text
}

func hasAccessibility() -> Bool { AXIsProcessTrusted() }
func hasInputMonitoring() -> Bool {
  CGPreflightListenEventAccess() || IOHIDCheckAccess(kIOHIDRequestTypeListenEvent) == kIOHIDAccessTypeGranted
}

// The panel's Allow buttons open System Settings straight to the right page.
// Accessibility skips macOS's own request (AXIsProcessTrustedWithOptions with
// prompt), since that only shows an extra pop-up pointing to the same page.
func requestAccessibility() {
  NSWorkspace.shared.open(URL(string: "x-apple.systempreferences:com.apple.preference.security?Privacy_Accessibility")!)
}
func requestInputMonitoring() {
  IOHIDRequestAccess(kIOHIDRequestTypeListenEvent)
  NSWorkspace.shared.open(URL(string: "x-apple.systempreferences:com.apple.preference.security?Privacy_ListenEvent")!)
}

let sim = SimConnection()

// Disable the robot and zero every joystick before quitting.
func shutDown() {
  for slot in 0...5 { sim.send(JoystickState().message(slot: slot)) }
  sim.send(driverStationMessage(enabled: false)) {
    print("\nRobot disabled. Bridge stopped.")
    exit(0)
  }
  DispatchQueue.main.asyncAfter(deadline: .now() + 1) { exit(0) }
}

// Quits and opens this app again. The robot is disabled for the moment it's
// gone, and enabled again when the new copy connects to the simulator.
func relaunch() {
  let reopen = Process()
  reopen.executableURL = URL(fileURLWithPath: "/bin/sh")
  // Waits for this copy to exit first; `open` would just focus a running copy.
  reopen.arguments = ["-c", "sleep 1.5; /usr/bin/open \"$0\"", Bundle.main.bundlePath]
  try? reopen.run()
  shutDown()
}

// MARK: - Window layout

// "Choose Windows..." records where the chosen windows are (app, title, position, size)
// in the current layout of window-layouts.json next to the settings file. "Snap Windows to Layout" puts those
// windows back there. Moving other apps' windows needs the Accessibility permission.

struct SavedWindow: Codable {
  var app: String
  var title: String
  var x: Double
  var y: Double
  var width: Double
  var height: Double
}

// Several named layouts live in window-layouts.json; "current" is the one Snap and
// Choose Windows use.
struct WindowLayout: Codable {
  var name: String
  var windows: [SavedWindow]
}
struct WindowLayouts: Codable {
  var current: String
  var layouts: [WindowLayout]
}

let windowLayoutsURL = settingsURL.deletingLastPathComponent().appendingPathComponent("window-layouts.json")
// The single layout from before there were several; moved in as "Layout 1".
let oldWindowLayoutURL = settingsURL.deletingLastPathComponent().appendingPathComponent("window-layout.json")

func loadWindowLayouts() -> WindowLayouts {
  if let data = try? Data(contentsOf: windowLayoutsURL),
     var all = try? JSONDecoder().decode(WindowLayouts.self, from: data), !all.layouts.isEmpty {
    if !all.layouts.contains(where: { $0.name == all.current }) { all.current = all.layouts[0].name }
    return all
  }
  var first = WindowLayout(name: "Layout 1", windows: [])
  if let data = try? Data(contentsOf: oldWindowLayoutURL),
     let old = try? JSONDecoder().decode([SavedWindow].self, from: data) {
    first.windows = old
  }
  return WindowLayouts(current: first.name, layouts: [first])
}

func saveWindowLayouts(_ all: WindowLayouts) {
  let encoder = JSONEncoder()
  encoder.outputFormatting = [.prettyPrinted, .withoutEscapingSlashes]
  try? encoder.encode(all).write(to: windowLayoutsURL)
}

/// Windows of the current layout.
func loadWindowLayout() -> [SavedWindow] {
  let all = loadWindowLayouts()
  return all.layouts.first { $0.name == all.current }?.windows ?? []
}

/// Replaces the windows of the current layout.
func saveCurrentLayoutWindows(_ windows: [SavedWindow]) {
  var all = loadWindowLayouts()
  if let i = all.layouts.firstIndex(where: { $0.name == all.current }) { all.layouts[i].windows = windows }
  saveWindowLayouts(all)
}

/// Asks for a layout name. Returns nil on Cancel, or for a blank or already-used name.
func askLayoutName(title: String, message: String, initial: String, allowing existing: String? = nil) -> String? {
  if #available(macOS 14, *) { NSApp.activate() } else { NSApp.activate(ignoringOtherApps: true) }
  let alert = NSAlert()
  alert.messageText = title
  alert.informativeText = message
  alert.addButton(withTitle: "OK")
  alert.addButton(withTitle: "Cancel")
  let field = NSTextField(frame: NSRect(x: 0, y: 0, width: 260, height: 24))
  field.stringValue = initial
  alert.accessoryView = field
  alert.window.initialFirstResponder = field
  guard alert.runModal() == .alertFirstButtonReturn else { return nil }
  let name = field.stringValue.trimmingCharacters(in: .whitespacesAndNewlines)
  if name.isEmpty { log("A layout needs a name."); return nil }
  if name != existing && loadWindowLayouts().layouts.contains(where: { $0.name == name }) {
    log("There is already a layout called \"\(name)\".")
    return nil
  }
  return name
}

func axAttribute(_ element: AXUIElement, _ name: String) -> CFTypeRef? {
  var value: CFTypeRef?
  return AXUIElementCopyAttributeValue(element, name as CFString, &value) == .success ? value : nil
}

func axFrame(_ window: AXUIElement) -> CGRect? {
  guard let p = axAttribute(window, kAXPositionAttribute), let s = axAttribute(window, kAXSizeAttribute) else { return nil }
  var point = CGPoint.zero, size = CGSize.zero
  guard AXValueGetValue(p as! AXValue, .cgPoint, &point), AXValueGetValue(s as! AXValue, .cgSize, &size) else { return nil }
  return CGRect(origin: point, size: size)
}

func setAxFrame(_ window: AXUIElement, _ frame: CGRect) {
  var point = frame.origin, size = frame.size
  guard let p = AXValueCreate(.cgPoint, &point), let s = AXValueCreate(.cgSize, &size) else { return }
  // Position, size, then position again: a window moving to another screen can be
  // squeezed by the old screen's edge on the first move.
  AXUIElementSetAttributeValue(window, kAXPositionAttribute as CFString, p)
  AXUIElementSetAttributeValue(window, kAXSizeAttribute as CFString, s)
  AXUIElementSetAttributeValue(window, kAXPositionAttribute as CFString, p)
}

// Ordinary apps (with a Dock icon), not this one.
func layoutApps() -> [NSRunningApplication] {
  NSWorkspace.shared.runningApplications.filter {
    $0.activationPolicy == .regular && $0.processIdentifier != ProcessInfo.processInfo.processIdentifier
  }
}

// An app's real windows: not minimized, not tiny (skips tooltips, popovers and such).
func appWindows(_ app: NSRunningApplication) -> [AXUIElement] {
  let element = AXUIElementCreateApplication(app.processIdentifier)
  guard let windows = axAttribute(element, kAXWindowsAttribute) as? [AXUIElement] else { return [] }
  return windows.filter { window in
    if (axAttribute(window, kAXMinimizedAttribute) as? Bool) == true { return false }
    guard let frame = axFrame(window) else { return false }
    return frame.width >= 100 && frame.height >= 100
  }
}

func appLabel(_ app: NSRunningApplication) -> String { app.localizedName ?? app.bundleIdentifier ?? "?" }

/// Moves windows to the saved layout. A saved window is matched to an open window of the
/// same app with the same title, or else to that app's next unmatched window.
/// Returns (moved, saved windows with no open window to move).
/// Then focuses the moved windows one at a time in saved order, so the last saved
/// window ends up in front.
func snapWindows() -> (moved: Int, notOpen: Int) {
  let layout = loadWindowLayout()
  var moved = 0, notOpen = 0
  let apps = layoutApps()
  // Saved-layout index -> (app, window) it was moved onto.
  var placed: [Int: (NSRunningApplication, AXUIElement)] = [:]
  for appName in Set(layout.map { $0.app }) {
    let indices = layout.indices.filter { layout[$0].app == appName }
    var open = apps.filter { appLabel($0) == appName }.flatMap { app in appWindows(app).map { (app, $0) } }
    var unmatched: [Int] = []
    for i in indices {
      let entry = layout[i]
      if let j = open.firstIndex(where: { (axAttribute($0.1, kAXTitleAttribute) as? String ?? "") == entry.title }) {
        let target = open.remove(at: j)
        setAxFrame(target.1, CGRect(x: entry.x, y: entry.y, width: entry.width, height: entry.height))
        placed[i] = target
        moved += 1
      } else {
        unmatched.append(i)
      }
    }
    for i in unmatched {
      if open.isEmpty { notOpen += 1; continue }
      let entry = layout[i]
      let target = open.removeFirst()
      setAxFrame(target.1, CGRect(x: entry.x, y: entry.y, width: entry.width, height: entry.height))
      placed[i] = target
      moved += 1
    }
  }
  focusInOrder(placed.keys.sorted().compactMap { placed[$0] })
  return (moved, notOpen)
}

/// Brings each window to the front in turn, a moment apart so each app has time to
/// come forward before the next one.
func focusInOrder(_ windows: [(NSRunningApplication, AXUIElement)]) {
  for (n, (app, window)) in windows.enumerated() {
    DispatchQueue.main.asyncAfter(deadline: .now() + 0.15 * Double(n)) {
      app.activate(options: [])
      AXUIElementSetAttributeValue(AXUIElementCreateApplication(app.processIdentifier),
                                   kAXFrontmostAttribute as CFString, kCFBooleanTrue)
      AXUIElementSetAttributeValue(window, kAXMainAttribute as CFString, kCFBooleanTrue)
      AXUIElementSetAttributeValue(window, kAXFocusedAttribute as CFString, kCFBooleanTrue)
      AXUIElementPerformAction(window, kAXRaiseAction as CFString)
    }
  }
}

// MARK: - Choose windows

// "Choose Windows..." lists every open window with a checkbox (plus saved windows that
// aren't open now). Save Selected saves only the checked ones as the layout, at their
// current position and size (saved-but-not-open ones keep their saved position).
final class WindowChooser: NSObject, NSWindowDelegate {
  private struct Row {
    let saved: SavedWindow      // what gets saved if checked
    let open: Bool
    let text: String
    let checkbox: NSButton
  }
  private var window: NSWindow?
  private var rows: [Row] = []
  // Checked rows in the order they were checked: the saved order, and the order Snap
  // focuses them in (last one ends up in front).
  private var order: [Int] = []
  private let contentWidth: CGFloat = 520

  func show() {
    window?.close()
    build()
    if #available(macOS 14, *) { NSApp.activate() } else { NSApp.activate(ignoringOtherApps: true) }
    window?.makeKeyAndOrderFront(nil)
  }

  private func key(_ w: SavedWindow) -> String { w.app + "\u{1}" + w.title }

  private func build() {
    let layout = loadWindowLayout()
    let savedKeys = Set(layout.map(key))
    var entries: [(SavedWindow, Bool)] = []
    for app in layoutApps().sorted(by: { appLabel($0).lowercased() < appLabel($1).lowercased() }) {
      for w in appWindows(app) {
        guard let f = axFrame(w) else { continue }
        entries.append((SavedWindow(app: appLabel(app), title: axAttribute(w, kAXTitleAttribute) as? String ?? "",
                                    x: f.origin.x, y: f.origin.y, width: f.width, height: f.height), true))
      }
    }
    let openKeys = Set(entries.map { key($0.0) })
    for w in layout where !openKeys.contains(key(w)) { entries.append((w, false)) }

    let list = NSStackView()
    list.orientation = .vertical
    list.alignment = .leading
    list.spacing = 6
    rows = []
    for (saved, open) in entries {
      var text = saved.app + (saved.title.isEmpty ? "" : " \u{2014} " + saved.title)
      if !open { text += "   (not open; keeps its saved spot)" }
      let box = NSButton(checkboxWithTitle: text, target: self, action: #selector(toggled(_:)))
      box.tag = rows.count
      box.state = savedKeys.contains(key(saved)) ? .on : .off
      box.lineBreakMode = .byTruncatingTail
      box.widthAnchor.constraint(lessThanOrEqualToConstant: contentWidth - 20).isActive = true
      if !open { box.contentTintColor = .secondaryLabelColor }
      list.addArrangedSubview(box)
      rows.append(Row(saved: saved, open: open, text: text, checkbox: box))
    }
    // Already-saved windows start in their saved order.
    let savedOrder = layout.map(key)
    order = rows.indices.filter { rows[$0].checkbox.state == .on }
      .sorted { (savedOrder.firstIndex(of: key(rows[$0].saved)) ?? 0) < (savedOrder.firstIndex(of: key(rows[$1].saved)) ?? 0) }
    renumber()
    if entries.isEmpty {
      list.addArrangedSubview(NSTextField(labelWithString: "No open windows found."))
    }

    // Scrolling list, so lots of windows still fit on screen.
    let document = FlippedView()
    list.translatesAutoresizingMaskIntoConstraints = false
    document.addSubview(list)
    NSLayoutConstraint.activate([
      list.topAnchor.constraint(equalTo: document.topAnchor, constant: 4),
      list.leadingAnchor.constraint(equalTo: document.leadingAnchor, constant: 4),
      list.trailingAnchor.constraint(lessThanOrEqualTo: document.trailingAnchor),
      list.bottomAnchor.constraint(equalTo: document.bottomAnchor, constant: -4),
    ])
    document.frame = NSRect(x: 0, y: 0, width: contentWidth, height: list.fittingSize.height + 8)
    let scroll = NSScrollView()
    scroll.documentView = document
    scroll.hasVerticalScroller = true
    scroll.borderType = .bezelBorder
    scroll.drawsBackground = false
    scroll.translatesAutoresizingMaskIntoConstraints = false
    let listHeight = min(max(list.fittingSize.height + 12, 60), 380)
    NSLayoutConstraint.activate([
      scroll.widthAnchor.constraint(equalToConstant: contentWidth),
      scroll.heightAnchor.constraint(equalToConstant: listHeight),
    ])

    let title = NSTextField(labelWithString: "Choose Windows for \u{201C}\(loadWindowLayouts().current)\u{201D}")
    title.font = .boldSystemFont(ofSize: 16)
    let intro = NSTextField(wrappingLabelWithString:
      "Check the windows to save in this layout, in the order you want them focused (the number shows the order; the last one ends up in front). Snap Windows to Layout moves only these, back to where they are now.")
    intro.font = .systemFont(ofSize: 11)
    intro.textColor = .secondaryLabelColor
    intro.preferredMaxLayoutWidth = contentWidth

    func button(_ t: String, _ sel: Selector) -> NSButton {
      let b = NSButton(title: t, target: self, action: sel)
      b.bezelStyle = .rounded
      return b
    }
    let save = button("Save Selected", #selector(saveSelected))
    save.keyEquivalent = "\r"
    let cancel = button("Cancel", #selector(cancel))
    cancel.keyEquivalent = "\u{1b}"
    let buttons = NSStackView(views: [button("Select All", #selector(selectAll)), button("Select None", #selector(selectNone)),
                                      NSView(), cancel, save])
    buttons.widthAnchor.constraint(equalToConstant: contentWidth).isActive = true

    let stack = NSStackView(views: [title, intro, scroll, buttons])
    stack.orientation = .vertical
    stack.alignment = .leading
    stack.spacing = 12

    let w = NSWindow(contentRect: .zero, styleMask: [.titled, .closable], backing: .buffered, defer: false)
    w.title = "Sim Controller Bridge"
    w.isReleasedWhenClosed = false
    w.level = .floating
    w.delegate = self
    let container = NSView()
    stack.translatesAutoresizingMaskIntoConstraints = false
    container.addSubview(stack)
    NSLayoutConstraint.activate([
      stack.topAnchor.constraint(equalTo: container.topAnchor, constant: 20),
      stack.bottomAnchor.constraint(equalTo: container.bottomAnchor, constant: -20),
      stack.leadingAnchor.constraint(equalTo: container.leadingAnchor, constant: 24),
      stack.trailingAnchor.constraint(equalTo: container.trailingAnchor, constant: -24),
    ])
    w.contentView = container
    w.setContentSize(container.fittingSize)
    w.center()
    window = w
  }

  @objc private func toggled(_ sender: NSButton) {
    order.removeAll { $0 == sender.tag }
    if sender.state == .on { order.append(sender.tag) }
    renumber()
  }
  private func renumber() {
    for (i, row) in rows.enumerated() {
      let n = order.firstIndex(of: i).map { "\($0 + 1).  " } ?? ""
      row.checkbox.title = n + row.text
    }
  }
  @objc private func selectAll() {
    for i in rows.indices where rows[i].checkbox.state == .off {
      rows[i].checkbox.state = .on
      order.append(i)
    }
    renumber()
  }
  @objc private func selectNone() {
    rows.forEach { $0.checkbox.state = .off }
    order = []
    renumber()
  }
  @objc private func cancel() { window?.close() }
  @objc private func saveSelected() {
    let chosen = order.map { rows[$0].saved }
    saveCurrentLayoutWindows(chosen)
    log("Saved \(chosen.count) window\(chosen.count == 1 ? "" : "s") in \"\(loadWindowLayouts().current)\".")
    window?.close()
  }
}

// Top-down coordinates, so the window list starts at the top of the scroll view.
final class FlippedView: NSView {
  override var isFlipped: Bool { true }
}

let windowChooser = WindowChooser()

// MARK: - Menu bar

final class MenuBar: NSObject, NSMenuDelegate {
  private let item = NSStatusBar.system.statusItem(withLength: NSStatusItem.variableLength)
  private var shownSymbol = ""

  override init() {
    super.init()
    let menu = NSMenu()
    menu.delegate = self
    item.menu = menu
    refreshIcon()
  }

  // Filled = robot enabled; outline with buttons = disabled; bare outline (no buttons) = no simulator.
  func refreshIcon() {
    let symbol = !sim.connected ? "outline" : robotEnabled ? "gamecontroller.fill" : "gamecontroller"
    guard symbol != shownSymbol else { return }
    shownSymbol = symbol
    let image = symbol == "outline" ? MenuBar.bareOutline() : NSImage(systemSymbolName: symbol, accessibilityDescription: appName)
    image?.isTemplate = true
    item.button?.image = image
  }

  // The same controller outline as the "gamecontroller" symbol (disabled), with the D-pad and
  // buttons erased: only the pixels within a few points of the outside edge are kept.
  private static func bareOutline() -> NSImage? {
    let scale = 4, reach = 7  // render at 4x; keep pixels within 7 px (1.75 pt) of the outside
    guard let symbol = NSImage(systemSymbolName: "gamecontroller", accessibilityDescription: appName)?
      .withSymbolConfiguration(.init(pointSize: 13, weight: .regular)) else { return nil }
    let w = Int(ceil(symbol.size.width)) * scale, h = Int(ceil(symbol.size.height)) * scale
    guard let rep = NSBitmapImageRep(bitmapDataPlanes: nil, pixelsWide: w, pixelsHigh: h, bitsPerSample: 8,
                                     samplesPerPixel: 4, hasAlpha: true, isPlanar: false,
                                     colorSpaceName: .deviceRGB, bytesPerRow: w * 4, bitsPerPixel: 32),
          let context = NSGraphicsContext(bitmapImageRep: rep) else { return nil }
    NSGraphicsContext.saveGraphicsState()
    NSGraphicsContext.current = context
    NSColor.black.set()
    symbol.draw(in: NSRect(x: 0, y: 0, width: w, height: h), from: .zero, operation: .sourceOver, fraction: 1)
    NSGraphicsContext.restoreGraphicsState()
    guard let data = rep.bitmapData else { return nil }
    let stride = rep.bytesPerRow
    func alpha(_ x: Int, _ y: Int) -> UInt8 { data[y * stride + x * 4 + 3] }
    // Outside = transparent pixels reachable from the border (the controller's inside is not).
    var outside = [Bool](repeating: false, count: w * h)
    var stack: [Int] = []
    func visit(_ x: Int, _ y: Int) {
      let i = y * w + x
      if !outside[i] && alpha(x, y) < 128 { outside[i] = true; stack.append(i) }
    }
    for x in 0..<w { visit(x, 0); visit(x, h - 1) }
    for y in 0..<h { visit(0, y); visit(w - 1, y) }
    while let i = stack.popLast() {
      let x = i % w, y = i / w
      if x > 0 { visit(x - 1, y) }
      if x < w - 1 { visit(x + 1, y) }
      if y > 0 { visit(x, y - 1) }
      if y < h - 1 { visit(x, y + 1) }
    }
    var keep = [Bool](repeating: false, count: w * h)
    for y in 0..<h {
      for x in 0..<w where alpha(x, y) > 0 {
        search: for dy in -reach...reach {
          for dx in -reach...reach where dx * dx + dy * dy <= reach * reach {
            let xx = x + dx, yy = y + dy
            if xx < 0 || yy < 0 || xx >= w || yy >= h || outside[yy * w + xx] { keep[y * w + x] = true; break search }
          }
        }
      }
    }
    for y in 0..<h {
      for x in 0..<w where !keep[y * w + x] {
        for c in 0..<4 { data[y * stride + x * 4 + c] = 0 }
      }
    }
    let image = NSImage(size: symbol.size)
    image.addRepresentation(rep)
    rep.size = symbol.size
    image.accessibilityDescription = appName
    return image
  }

  // Rebuild the menu each time it opens, so it always shows the current state.
  func menuNeedsUpdate(_ menu: NSMenu) {
    menu.removeAllItems()
    func info(_ text: String, into m: NSMenu? = nil) { (m ?? menu).addItem(withTitle: text, action: nil, keyEquivalent: "") }
    @discardableResult
    func action(_ title: String, _ selector: Selector, checked: Bool = false, object: Any? = nil, into m: NSMenu? = nil) -> NSMenuItem {
      let entry = (m ?? menu).addItem(withTitle: title, action: selector, keyEquivalent: "")
      entry.target = self
      entry.state = checked ? .on : .off
      entry.representedObject = object
      return entry
    }
    func submenu(_ title: String, _ sub: NSMenu) {
      let entry = menu.addItem(withTitle: title, action: nil, keyEquivalent: "")
      menu.setSubmenu(sub, for: entry)
    }

    info(sim.connected ? "Simulator: connected" : "Simulator: waiting for it to start...")
    for slot in 0..<slotNames.count { info(slotStatus(slot)) }
    if !lastMessage.isEmpty { info("Last: " + lastMessage) }
    if !settingsError.isEmpty { info("⚠️ " + settingsError) }
    menu.addItem(.separator())

    let enableHint = settings.toggleEnableKey.isEmpty ? "" : " (\(settings.toggleEnableKey.capitalized) toggles)"
    action("Robot Enabled" + enableHint, #selector(toggleEnabled), checked: robotEnabled)
    let modes = NSMenu()
    for m in Mode.allCases { action(m.rawValue, #selector(pickMode(_:)), checked: m == mode, object: m.rawValue, into: modes) }
    submenu("Mode: \(mode.rawValue)", modes)
    let stationMenu = NSMenu()
    for s in stations { action(stationLabel(s), #selector(pickStation(_:)), checked: s == station, object: s, into: stationMenu) }
    submenu("Alliance Station: \(stationLabel(station))", stationMenu)
    menu.addItem(.separator())
    // Inputs: opens on hover like any submenu; its content is the joysticks view.
    let inputsMenu = NSMenu()
    let joysticks = JoysticksView()
    let joysticksItem = NSMenuItem()
    joysticksItem.view = joysticks
    inputsMenu.addItem(joysticksItem)
    openJoysticksView = joysticks
    submenu("Inputs", inputsMenu)
    action("Controller Priority", #selector(toggleControllerPriority), checked: settings.controllerPriority)
    menu.addItem(.separator())

    let layouts = loadWindowLayouts()
    let layout = loadWindowLayout()
    let layoutMenu = NSMenu()
    if layout.isEmpty {
      info("\(layouts.current): no windows chosen yet", into: layoutMenu)
    } else {
      let apps = Array(Set(layout.map { $0.app })).sorted()
      info("\(layouts.current): \(layout.count) window\(layout.count == 1 ? "" : "s") (\(apps.joined(separator: ", ")))", into: layoutMenu)
    }
    action("Snap Windows to Layout", #selector(snapWindowsToLayout), into: layoutMenu)
    action("Choose Windows...", #selector(chooseWindows), into: layoutMenu)
    layoutMenu.addItem(.separator())
    info("Layouts:", into: layoutMenu)
    for l in layouts.layouts {
      action(l.name, #selector(pickWindowLayout(_:)), checked: l.name == layouts.current, object: l.name, into: layoutMenu)
    }
    layoutMenu.addItem(.separator())
    action("New Layout...", #selector(newWindowLayout), into: layoutMenu)
    action("Rename Layout...", #selector(renameWindowLayout), into: layoutMenu)
    if layouts.layouts.count > 1 { action("Delete Layout...", #selector(deleteWindowLayout), into: layoutMenu) }
    layoutMenu.addItem(.separator())
    action("Open Layouts File...", #selector(openWindowLayoutFile), into: layoutMenu)
    submenu("Window Layout: \(layouts.current)", layoutMenu)
    menu.addItem(.separator())

    action("Reload Controllers", #selector(reloadControllers))
    menu.addItem(.separator())
    action("Open Settings File...", #selector(openSettings))
    action("Reload Settings", #selector(reloadSettings))
    let missing = permissionsWindow.missingCount()
    action("Permissions..." + (missing > 0 ? "  ⚠️ \(missing) not granted" : ""), #selector(showPermissions))
    menu.addItem(.separator())
    action("Quit (disables robot)", #selector(quit))
  }

  @objc func toggleEnabled() {
    robotEnabled.toggle()
    log(robotEnabled ? "Robot ENABLED." : "Robot DISABLED.")
    refreshIcon()
  }
  @objc func pickMode(_ sender: NSMenuItem) {
    guard let raw = sender.representedObject as? String, let m = Mode(rawValue: raw) else { return }
    // Switching modes disables the robot, like the real Driver Station.
    mode = m
    robotEnabled = false
    UserDefaults.standard.set(raw, forKey: "mode")
    log("Mode: \(raw). Robot disabled; enable it to run.")
    refreshIcon()
  }
  @objc func pickStation(_ sender: NSMenuItem) {
    guard let s = sender.representedObject as? String else { return }
    station = s
    UserDefaults.standard.set(s, forKey: "station")
    log("Alliance station: \(stationLabel(s)).")
  }
  @objc func openSettings() { NSWorkspace.shared.open(settingsURL) }
  @objc func toggleControllerPriority() {
    settings.controllerPriority.toggle()
    if !settings.controllerPriority { pendingPromotion = nil }
    saveSettingsValues(["controllerPriority": settings.controllerPriority])
    log("Controller Priority " + (settings.controllerPriority ? "on: a connecting controller takes joystick 0 once the keyboard is idle." : "off."))
  }
  @objc func reloadSettings() {
    let oldURL = settings.simulatorURL
    loadSettings()
    if settings.simulatorURL != oldURL { sim.reconnect() }
    autoAssign()
    log(settingsError.isEmpty ? "Settings reloaded." : settingsError)
  }
  @objc func showPermissions() { permissionsWindow.show() }
  @objc func snapWindowsToLayout() {
    guard hasAccessibility() else {
      log("Snapping windows needs the Accessibility permission.")
      permissionsWindow.show()
      return
    }
    if loadWindowLayout().isEmpty {
      log("No window layout saved yet: arrange your windows, then use Choose Windows...")
      return
    }
    let result = snapWindows()
    log("Snapped \(result.moved) window\(result.moved == 1 ? "" : "s")" +
        (result.notOpen > 0 ? "; \(result.notOpen) saved window\(result.notOpen == 1 ? " isn't" : "s aren't") open." : "."))
  }
  @objc func chooseWindows() {
    guard hasAccessibility() else {
      log("Choosing windows needs the Accessibility permission.")
      permissionsWindow.show()
      return
    }
    windowChooser.show()
  }
  @objc func pickWindowLayout(_ sender: NSMenuItem) {
    guard let name = sender.representedObject as? String else { return }
    var all = loadWindowLayouts()
    all.current = name
    saveWindowLayouts(all)
    log("Window layout: \(name).")
  }
  // Makes an empty layout, switches to it, and opens Choose Windows for it.
  @objc func newWindowLayout() {
    var all = loadWindowLayouts()
    var n = all.layouts.count + 1
    while all.layouts.contains(where: { $0.name == "Layout \(n)" }) { n += 1 }
    guard let name = askLayoutName(title: "New Layout", message: "Name the new window layout.",
                                   initial: "Layout \(n)") else { return }
    all.layouts.append(WindowLayout(name: name, windows: []))
    all.current = name
    saveWindowLayouts(all)
    log("Made layout \"\(name)\".")
    chooseWindows()
  }
  @objc func renameWindowLayout() {
    var all = loadWindowLayouts()
    let old = all.current
    guard let name = askLayoutName(title: "Rename Layout", message: "New name for \"\(old)\":",
                                   initial: old, allowing: old), name != old else { return }
    if let i = all.layouts.firstIndex(where: { $0.name == old }) { all.layouts[i].name = name }
    all.current = name
    saveWindowLayouts(all)
    log("Renamed \"\(old)\" to \"\(name)\".")
  }
  @objc func deleteWindowLayout() {
    var all = loadWindowLayouts()
    guard all.layouts.count > 1 else { return }
    if #available(macOS 14, *) { NSApp.activate() } else { NSApp.activate(ignoringOtherApps: true) }
    let alert = NSAlert()
    alert.messageText = "Delete \"\(all.current)\"?"
    alert.informativeText = "Its saved window positions are removed."
    alert.addButton(withTitle: "Delete")
    alert.addButton(withTitle: "Cancel")
    guard alert.runModal() == .alertFirstButtonReturn else { return }
    let gone = all.current
    all.layouts.removeAll { $0.name == gone }
    all.current = all.layouts[0].name
    saveWindowLayouts(all)
    log("Deleted \"\(gone)\"; now using \"\(all.current)\".")
  }
  @objc func openWindowLayoutFile() {
    if !FileManager.default.fileExists(atPath: windowLayoutsURL.path) { saveWindowLayouts(loadWindowLayouts()) }
    NSWorkspace.shared.open(windowLayoutsURL)
  }
  @objc func quit() { shutDown() }

  // For a controller that reconnected (e.g. over Bluetooth) but wasn't picked up.
  // First asks macOS to look for controllers; if none shows up, restarts the app,
  // since a fresh start always reads the current controller list.
  @objc func reloadControllers() {
    let before = Set(connectedControllers().map { ObjectIdentifier($0) })
    log("Looking for controllers...")
    GCController.startWirelessControllerDiscovery {}
    DispatchQueue.main.asyncAfter(deadline: .now() + 3) {
      GCController.stopWirelessControllerDiscovery()
      let now = Set(connectedControllers().map { ObjectIdentifier($0) })
      if !now.subtracting(before).isEmpty {
        log("Found \(now.count) controller\(now.count == 1 ? "" : "s").")
        return
      }
      log("No new controller found. Restarting to reload controllers...")
      relaunch()
    }
  }
}

// MARK: - Permissions window

// Lists every permission the app needs, shows which are granted, and has a
// button on each missing one. Updates itself every second while open.
final class PermissionsWindow: NSObject, NSWindowDelegate {
  struct Permission {
    let name: String
    let purpose: String
    let addHint: String?  // Shown under the row once Allow is clicked, while still missing.
    let isGranted: () -> Bool
    let request: () -> Void
  }
  let permissions = [
    Permission(name: "Input Monitoring",
               purpose: "Lets the app receive keystrokes from any app, so keys can drive the robot while the sim or AdvantageScope is in front.",
               addHint: nil,
               isGranted: hasInputMonitoring, request: { requestInputMonitoring() }),
    Permission(name: "System & App Protection Override",
               purpose: "Lets the app control your Mac\u{2019}s keyboard input, so it can hide driving keys from apps that also use them (like L pausing AdvantageScope), and move windows for Window Layout.",
               addHint: "Not in the list? Click + under the list and choose Sim Controller Bridge in Applications.",
               isGranted: hasAccessibility, request: { requestAccessibility() }),
  ]

  private var window: NSWindow?
  private var rows: [(icon: NSImageView, status: NSTextField, button: NSButton, hint: NSTextField?)] = []
  private let summary = NSTextField(wrappingLabelWithString: "")
  private var timer: Timer?
  private var clickedAllow = Set<Int>()  // rows whose Allow button was clicked
  private var lastMissing: Int?  // missing permissions at the previous refresh
  private let contentWidth: CGFloat = 560

  func missingCount() -> Int { permissions.filter { !$0.isGranted() }.count }

  func show() {
    if window == nil { build() }
    window?.level = .floating
    refresh()
    if #available(macOS 14, *) { NSApp.activate() } else { NSApp.activate(ignoringOtherApps: true) }
    window?.makeKeyAndOrderFront(nil)
    timer?.invalidate()
    timer = Timer.scheduledTimer(withTimeInterval: 1, repeats: true) { [weak self] _ in self?.refresh() }
  }

  func windowWillClose(_ notification: Notification) {
    timer?.invalidate()
    timer = nil
  }

  private func label(_ text: String, bold: Bool = false, secondary: Bool = false) -> NSTextField {
    let l = NSTextField(wrappingLabelWithString: text)
    l.font = bold ? .boldSystemFont(ofSize: NSFont.systemFontSize) : .systemFont(ofSize: secondary ? 11 : NSFont.systemFontSize)
    if secondary { l.textColor = .secondaryLabelColor }
    l.preferredMaxLayoutWidth = 300
    return l
  }

  private func build() {
    let stack = NSStackView()
    stack.orientation = .vertical
    stack.alignment = .leading
    stack.spacing = 18

    let title = NSTextField(labelWithString: "Permissions")
    title.font = .boldSystemFont(ofSize: 16)
    stack.addArrangedSubview(title)
    let intro = label("Sim Controller Bridge needs these macOS permissions. Game controllers, Bluetooth ones included, need none.", secondary: true)
    intro.preferredMaxLayoutWidth = contentWidth
    stack.addArrangedSubview(intro)

    for (i, p) in permissions.enumerated() {
      let icon = NSImageView()
      icon.symbolConfiguration = .init(pointSize: 20, weight: .regular)
      icon.setContentHuggingPriority(.required, for: .horizontal)

      var textViews = [label(p.name, bold: true), label(p.purpose, secondary: true)]
      var hint: NSTextField?
      if let h = p.addHint {
        let l = label(h, secondary: true)
        l.textColor = .systemOrange
        textViews.append(l)
        hint = l
      }
      let text = NSStackView(views: textViews)
      text.orientation = .vertical
      text.alignment = .leading
      text.spacing = 2

      // Right-hand column: the button while missing, "Granted" once granted.
      let status = NSTextField(labelWithString: "Granted")
      status.font = .systemFont(ofSize: NSFont.systemFontSize, weight: .semibold)
      status.textColor = .systemGreen
      status.alignment = .right
      let button = NSButton(title: "Allow…", target: self, action: #selector(grant(_:)))
      button.bezelStyle = .rounded
      button.tag = i
      // Horizontal with a flexible spacer first, so whichever is showing sits
      // at the right and centered vertically.
      let push = NSView()
      push.setContentHuggingPriority(.init(1), for: .horizontal)
      let trailing = NSStackView(views: [push, status, button])
      trailing.orientation = .horizontal
      trailing.alignment = .centerY
      trailing.widthAnchor.constraint(equalToConstant: 190).isActive = true

      let spacer = NSView()
      spacer.setContentHuggingPriority(.defaultLow, for: .horizontal)
      let row = NSStackView(views: [icon, text, spacer, trailing])
      row.orientation = .horizontal
      row.alignment = .centerY
      row.spacing = 14
      row.widthAnchor.constraint(equalToConstant: contentWidth).isActive = true
      stack.addArrangedSubview(row)
      rows.append((icon, status, button, hint))
    }

    summary.preferredMaxLayoutWidth = contentWidth
    summary.font = .systemFont(ofSize: 11)
    summary.textColor = .secondaryLabelColor
    stack.addArrangedSubview(summary)

    let done = NSButton(title: "Done", target: self, action: #selector(close))
    done.bezelStyle = .rounded
    done.keyEquivalent = "\r"
    let buttons = NSStackView(views: [NSView(), done])
    buttons.widthAnchor.constraint(equalToConstant: contentWidth).isActive = true
    stack.addArrangedSubview(buttons)

    let w = NSWindow(contentRect: .zero, styleMask: [.titled, .closable], backing: .buffered, defer: false)
    w.title = "Sim Controller Bridge"
    w.isReleasedWhenClosed = false
    w.level = .floating
    // Shows on whichever desktop (Space) is current, so it follows System Settings there.
    w.collectionBehavior = [.moveToActiveSpace]
    w.delegate = self
    // Fixed margins around everything (a stack view's own insets get ignored
    // when the window sizes itself to fit).
    let container = NSView()
    stack.translatesAutoresizingMaskIntoConstraints = false
    container.addSubview(stack)
    NSLayoutConstraint.activate([
      stack.topAnchor.constraint(equalTo: container.topAnchor, constant: 22),
      stack.bottomAnchor.constraint(equalTo: container.bottomAnchor, constant: -22),
      stack.leadingAnchor.constraint(equalTo: container.leadingAnchor, constant: 28),
      stack.trailingAnchor.constraint(equalTo: container.trailingAnchor, constant: -28),
    ])
    w.contentView = container
    w.setContentSize(container.fittingSize)
    w.center()
    window = w
  }

  private func refresh() {
    // SCB_PREVIEW_GRANTED=1 draws every row as granted (for checking the layout).
    let preview = ProcessInfo.processInfo.environment["SCB_PREVIEW_GRANTED"] != nil
    for (i, (p, row)) in zip(permissions, rows).enumerated() {
      let granted = preview || p.isGranted()
      row.icon.image = NSImage(systemSymbolName: granted ? "checkmark.circle.fill" : "exclamationmark.circle.fill",
                               accessibilityDescription: granted ? "Granted" : "Not granted")
      row.icon.contentTintColor = granted ? .systemGreen : .systemOrange
      row.status.isHidden = !granted
      row.hint?.isHidden = granted || !clickedAllow.contains(i)
      row.button.isHidden = granted
    }
    let missing = missingCount()
    // The last missing permission just got granted: bring this window back in front of System Settings.
    if let before = lastMissing, before > 0, missing == 0, !preview, let w = window, w.isVisible {
      w.level = .floating
      if #available(macOS 14, *) { NSApp.activate() } else { NSApp.activate(ignoringOtherApps: true) }
      w.makeKeyAndOrderFront(nil)
    }
    lastMissing = missing
    summary.stringValue = missing == 0
      ? "All set. Everything the app needs is granted."
      : "Click Allow, then switch Sim Controller Bridge on in System Settings. This window updates by itself. "
        + "If it already looks switched on but shows as missing here, select it, remove it with the – button, then click Allow again."
    window?.setContentSize(window?.contentView?.fittingSize ?? .zero)
  }

  @objc private func grant(_ sender: NSButton) {
    let row = sender.tag
    permissions[row].request()
    // Let System Settings come to the front and stay there: this window stops
    // floating above other apps (show() makes it float again).
    window?.level = .normal
    // Show the hint after a moment, once System Settings is open, without
    // bringing this window forward.
    DispatchQueue.main.asyncAfter(deadline: .now() + 0.375) { [weak self] in
      self?.clickedAllow.insert(row)
      self?.refresh()
    }
    // System Settings may open on another desktop and switch to it. Once that has happened,
    // bring this window onto the desktop that is now showing, behind Settings (no activation).
    for delay in [0.8, 1.6] {
      DispatchQueue.main.asyncAfter(deadline: .now() + delay) { [weak self] in
        guard let w = self?.window, w.isVisible else { return }
        w.orderFront(nil)
      }
    }
  }

  @objc private func close() { window?.close() }
}

let permissionsWindow = PermissionsWindow()

// MARK: - Inputs submenu

// The menu's Inputs submenu has three areas: joystick 0 (driver),
// joystick 1 (operator) and Unassigned. Each input is a row: drag it onto an
// area to move it there (onto a taken joystick swaps the two), and click it
// to turn it off. Controllers show their battery when macOS reports it.
// It updates itself every second while the menu is open.

// One input's row, drawn like a menu item: a checkmark when the input is on,
// its name, and its battery or state on the right. It highlights under the
// pointer like a menu item. Click it to turn the input on or off; drag it to
// move it.
final class InputRowView: NSView, NSDraggingSource {
  let inputID: String
  private let enabled: Bool
  private let connected: Bool
  private let check = NSImageView()
  private let icon = NSImageView()
  private let label: NSTextField
  private let info: NSTextField
  private var mouseDownEvent: NSEvent?
  private var hovered = false { didSet { if hovered != oldValue { restyle() } } }
  var onToggle: ((String, Bool) -> Void)?
  var onDragStarted: (() -> Void)?
  var onDragEnded: (() -> Void)?

  init(id: String, name: String, detail: String, connected: Bool, enabled: Bool) {
    inputID = id
    self.enabled = enabled
    self.connected = connected
    label = NSTextField(labelWithString: name)
    info = NSTextField(labelWithString: detail)
    super.init(frame: .zero)
    let font = NSFont.menuFont(ofSize: 0)
    check.image = NSImage(systemSymbolName: "checkmark", accessibilityDescription: "On")
    check.symbolConfiguration = .init(pointSize: font.pointSize - 1, weight: .semibold)
    check.isHidden = !enabled
    check.setAccessibilityElement(false)
    icon.image = NSImage(systemSymbolName: id == keyboardInputID ? "keyboard" : "gamecontroller", accessibilityDescription: nil)
    icon.symbolConfiguration = .init(pointSize: font.pointSize - 1, weight: .regular)
    label.font = font
    label.lineBreakMode = .byTruncatingTail
    label.setContentCompressionResistancePriority(.defaultLow, for: .horizontal)
    info.font = .monospacedDigitSystemFont(ofSize: font.pointSize, weight: .regular)
    info.setContentHuggingPriority(.required, for: .horizontal)
    let push = NSView()
    push.setContentHuggingPriority(.init(1), for: .horizontal)

    // A fixed-width checkmark column, like a menu's.
    let checkColumn = NSView()
    check.translatesAutoresizingMaskIntoConstraints = false
    checkColumn.addSubview(check)
    NSLayoutConstraint.activate([
      checkColumn.widthAnchor.constraint(equalToConstant: 12),
      check.centerXAnchor.constraint(equalTo: checkColumn.centerXAnchor),
      check.centerYAnchor.constraint(equalTo: checkColumn.centerYAnchor),
    ])
    let row = NSStackView(views: [checkColumn, icon, label, push, info])
    row.orientation = .horizontal
    row.alignment = .centerY
    row.spacing = 5
    row.edgeInsets = NSEdgeInsets(top: 0, left: 9, bottom: 0, right: 14)
    row.translatesAutoresizingMaskIntoConstraints = false
    addSubview(row)
    NSLayoutConstraint.activate([
      heightAnchor.constraint(equalToConstant: 22),
      row.topAnchor.constraint(equalTo: topAnchor), row.bottomAnchor.constraint(equalTo: bottomAnchor),
      row.leadingAnchor.constraint(equalTo: leadingAnchor), row.trailingAnchor.constraint(equalTo: trailingAnchor),
    ])
    restyle()
    setAccessibilityElement(true)
    setAccessibilityRole(.checkBox)
    setAccessibilityLabel(name + (detail.isEmpty ? "" : ", " + detail))
    setAccessibilityValue(enabled ? 1 : 0)
    toolTip = "Click to turn \(enabled ? "off" : "on"). Drag onto a joystick to use it there."
  }

  required init?(coder: NSCoder) { fatalError("not used") }

  private func restyle() {
    let dim = !enabled || !connected
    let text: NSColor = hovered ? .selectedMenuItemTextColor : dim ? .disabledControlTextColor : .labelColor
    label.textColor = text
    check.contentTintColor = text
    icon.contentTintColor = hovered ? .selectedMenuItemTextColor : .secondaryLabelColor
    info.textColor = hovered ? .selectedMenuItemTextColor : .secondaryLabelColor
    needsDisplay = true
  }

  // The menu's selection: a rounded accent bar, inset from the menu's edges.
  override func draw(_ dirtyRect: NSRect) {
    guard hovered else { return }
    NSColor.selectedContentBackgroundColor.setFill()
    NSBezierPath(roundedRect: bounds.insetBy(dx: 5, dy: 0), xRadius: 4, yRadius: 4).fill()
  }

  override func updateTrackingAreas() {
    super.updateTrackingAreas()
    trackingAreas.forEach(removeTrackingArea)
    addTrackingArea(NSTrackingArea(rect: .zero, options: [.mouseEnteredAndExited, .activeAlways, .inVisibleRect],
                                   owner: self, userInfo: nil))
    // A row rebuilt under the pointer (after a click) gets no mouseEntered.
    if let window { hovered = bounds.contains(convert(window.mouseLocationOutsideOfEventStream, from: nil)) }
  }
  override func mouseEntered(with event: NSEvent) { hovered = true }
  override func mouseExited(with event: NSEvent) { hovered = false }
  override func hitTest(_ point: NSPoint) -> NSView? { super.hitTest(point) == nil ? nil : self }
  override func accessibilityPerformPress() -> Bool { onToggle?(inputID, !enabled); return true }

  override func mouseDown(with event: NSEvent) { mouseDownEvent = event }
  override func mouseUp(with event: NSEvent) {
    // A click without a drag turns the input on or off; the menu stays open.
    if mouseDownEvent != nil { onToggle?(inputID, !enabled) }
    mouseDownEvent = nil
  }
  override func mouseDragged(with event: NSEvent) {
    guard let start = mouseDownEvent else { return }
    mouseDownEvent = nil
    hovered = false
    let item = NSPasteboardItem()
    item.setString(inputID, forType: .string)
    let dragItem = NSDraggingItem(pasteboardWriter: item)
    let image = NSImage(size: bounds.size)
    if let rep = bitmapImageRepForCachingDisplay(in: bounds) {
      cacheDisplay(in: bounds, to: rep)
      image.addRepresentation(rep)
    }
    dragItem.setDraggingFrame(bounds, contents: image)
    onDragStarted?()
    beginDraggingSession(with: [dragItem], event: start, source: self)
  }

  func draggingSession(_ session: NSDraggingSession,
                       sourceOperationMaskFor context: NSDraggingContext) -> NSDragOperation {
    context == .withinApplication ? .move : []
  }
  func draggingSession(_ session: NSDraggingSession, endedAt screenPoint: NSPoint, operation: NSDragOperation) {
    onDragEnded?()
  }
}

// A drop area: joystick 0, joystick 1, or Unassigned (slot -1). It looks like
// a menu section (a small header and its rows on the menu's own background)
// and shows an accent outline only while something is dragged over it.
final class DropZoneView: NSView {
  let slot: Int
  private let list = NSStackView()
  private var highlighted = false { didSet { needsDisplay = true } }
  var onDrop: ((String, Int) -> Void)?

  init(slot: Int, title: String) {
    self.slot = slot
    super.init(frame: .zero)
    registerForDraggedTypes([.string])
    let header = NSTextField(labelWithString: title)
    header.font = .systemFont(ofSize: NSFont.smallSystemFontSize, weight: .semibold)
    header.textColor = .secondaryLabelColor
    list.orientation = .vertical
    list.alignment = .leading
    list.spacing = 0
    let headerRow = NSStackView(views: [header])
    headerRow.edgeInsets = NSEdgeInsets(top: 0, left: 14, bottom: 0, right: 14)
    let stack = NSStackView(views: [headerRow, list])
    stack.orientation = .vertical
    stack.alignment = .leading
    stack.spacing = 2
    stack.translatesAutoresizingMaskIntoConstraints = false
    addSubview(stack)
    NSLayoutConstraint.activate([
      list.widthAnchor.constraint(equalTo: stack.widthAnchor),
      stack.topAnchor.constraint(equalTo: topAnchor, constant: 4),
      stack.bottomAnchor.constraint(equalTo: bottomAnchor, constant: -3),
      stack.leadingAnchor.constraint(equalTo: leadingAnchor),
      stack.trailingAnchor.constraint(equalTo: trailingAnchor),
    ])
  }

  required init?(coder: NSCoder) { fatalError("not used") }

  func setRows(_ rows: [NSView], emptyText: String) {
    list.arrangedSubviews.forEach { $0.removeFromSuperview() }
    if rows.isEmpty {
      let hint = NSTextField(labelWithString: emptyText)
      hint.font = .menuFont(ofSize: 0)
      hint.textColor = .disabledControlTextColor
      let row = NSStackView(views: [hint])
      row.edgeInsets = NSEdgeInsets(top: 0, left: 50, bottom: 0, right: 14)  // lines up with the names
      row.heightAnchor.constraint(equalToConstant: 22).isActive = true
      list.addArrangedSubview(row)
    }
    for row in rows {
      list.addArrangedSubview(row)
      row.widthAnchor.constraint(equalTo: list.widthAnchor).isActive = true
    }
  }

  override func draw(_ dirtyRect: NSRect) {
    guard highlighted else { return }
    let path = NSBezierPath(roundedRect: bounds.insetBy(dx: 5, dy: 1), xRadius: 6, yRadius: 6)
    NSColor.controlAccentColor.withAlphaComponent(0.12).setFill()
    path.fill()
    path.lineWidth = 1.5
    NSColor.controlAccentColor.setStroke()
    path.stroke()
  }

  private func draggedID(_ info: NSDraggingInfo) -> String? {
    guard let id = info.draggingPasteboard.string(forType: .string),
          info.draggingSource is InputRowView else { return nil }
    return id
  }
  override func draggingEntered(_ sender: NSDraggingInfo) -> NSDragOperation {
    guard draggedID(sender) != nil else { return [] }
    highlighted = true
    return .move
  }
  override func draggingExited(_ sender: NSDraggingInfo?) { highlighted = false }
  override func performDragOperation(_ sender: NSDraggingInfo) -> Bool {
    highlighted = false
    guard let id = draggedID(sender) else { return false }
    onDrop?(id, slot)
    return true
  }
}

// The content of the menu's Inputs submenu: the three drop areas and a hint.
final class JoysticksView: NSView {
  private var zones: [DropZoneView] = []
  private var timer: Timer?
  private var shown = ""          // what the rows show now, to skip rebuilding when nothing changed
  private var dragging = false    // don't rebuild the row being dragged
  private let contentWidth: CGFloat = 300

  init() {
    super.init(frame: .zero)
    zones = [DropZoneView(slot: 0, title: slotNames[0]), DropZoneView(slot: 1, title: slotNames[1]),
             DropZoneView(slot: -1, title: "Unassigned")]
    // The rows are rebuilt once the drag has ended (onDragEnded), not here,
    // so the dragged row stays alive until AppKit is done with it.
    zones.forEach { $0.onDrop = { id, slot in assign(id, toSlot: slot) } }
    let hint = NSTextField(wrappingLabelWithString: "Drag an input onto a joystick (onto a taken one swaps them). Empty joysticks fill by themselves, driver first. Click an input to turn it off: it sends nothing and stays put.")
    hint.font = .systemFont(ofSize: NSFont.smallSystemFontSize)
    hint.textColor = .secondaryLabelColor
    hint.preferredMaxLayoutWidth = contentWidth - 28
    let hintRow = NSStackView(views: [hint])
    hintRow.edgeInsets = NSEdgeInsets(top: 2, left: 14, bottom: 0, right: 14)

    let stack = NSStackView(views: zones + [hintRow])
    stack.orientation = .vertical
    stack.alignment = .leading
    stack.spacing = 2
    zones.forEach { $0.widthAnchor.constraint(equalToConstant: contentWidth).isActive = true }
    stack.translatesAutoresizingMaskIntoConstraints = false
    addSubview(stack)
    NSLayoutConstraint.activate([
      stack.topAnchor.constraint(equalTo: topAnchor),
      stack.bottomAnchor.constraint(equalTo: bottomAnchor, constant: -4),
      stack.leadingAnchor.constraint(equalTo: leadingAnchor),
      stack.trailingAnchor.constraint(equalTo: trailingAnchor),
    ])
    refresh()
  }

  required init?(coder: NSCoder) { fatalError("not used") }

  // Updates every second while the menu is open (battery, controllers coming
  // and going). Common run loop modes, so it also runs while the menu tracks the mouse.
  override func viewDidMoveToWindow() {
    super.viewDidMoveToWindow()
    timer?.invalidate()
    timer = nil
    guard window != nil else { return }
    let t = Timer(timeInterval: 1, repeats: true) { [weak self] _ in self?.refresh() }
    RunLoop.main.add(t, forMode: .common)
    timer = t
  }

  // Rebuilds the rows when an input, its place, its on/off state or its battery changed.
  func refresh() {
    guard !dragging else { return }
    let saved = savedSlots()
    let resolved = resolvedSlots()
    let connected = allInputIDs()
    func row(_ id: String) -> (key: String, make: () -> NSView) {
      let isConnected = connected.contains(id)
      var detail = ""
      if !isConnected { detail = "not connected" }
      else if id != keyboardInputID { detail = batteryText(id: id) }
      let enabled = !isDisabled(id)
      let key = [id, detail, String(isConnected), String(enabled)].joined(separator: "|")
      return (key, { [weak self] in
        let view = InputRowView(id: id, name: inputName(id), detail: detail, connected: isConnected, enabled: enabled)
        view.onToggle = { id, on in setInputEnabled(id, on); self?.refresh() }
        view.onDragStarted = { self?.dragging = true }
        view.onDragEnded = {
          self?.dragging = false
          DispatchQueue.main.async { self?.refresh() }
        }
        return view
      })
    }
    // A joystick shows the input it uses, or else its saved controller (dimmed,
    // "not connected"), so it's clear what comes back when that reconnects.
    var contents: [[(key: String, make: () -> NSView)]] = (0..<2).map { slot in
      let id = resolved[slot].isEmpty && saved[slot] != anyControllerID ? saved[slot] : resolved[slot]
      return id.isEmpty ? [] : [row(id)]
    }
    contents.append(connected.filter { !resolved.contains($0) }.map { row($0) })
    let signature = contents.map { $0.map(\.key).joined(separator: ",") }.joined(separator: ";")
    guard signature != shown else { return }
    shown = signature
    for (zone, rows) in zip(zones, contents) {
      zone.setRows(rows.map { $0.make() }, emptyText: zone.slot < 0 ? "Nothing here" : "Drop an input here")
    }
    // A menu item's view sets its own size; the menu follows it.
    setFrameSize(fittingSize)
  }
}

// The Joysticks view in the open menu, so controllers connecting update it.
weak var openJoysticksView: JoysticksView?

// MARK: - Start

loadSettings()
if !settingsError.isEmpty { print(settingsError) }

// Menu bar app: no Dock icon, just the status item.
let app = NSApplication.shared
app.setActivationPolicy(.accessory)
let menuBar = MenuBar()

// Keep reading controllers while other apps are in front.
// Background monitoring also watches keyboards, which makes macOS show its
// "receive keystrokes" prompt, so it's only turned on once Input Monitoring
// is granted (see the timer below). Until then, controllers are read only
// while this app is active.
GCController.shouldMonitorBackgroundEvents = hasInputMonitoring()
NotificationCenter.default.addObserver(forName: .GCControllerDidConnect, object: nil, queue: .main) { note in
  if let c = note.object as? GCController, c.extendedGamepad != nil {
    let layout = settings.nintendoButtonsByPosition && isNintendo(c) ? " (face buttons by position)" : ""
    log("Controller connected: \(c.vendorName ?? "game controller")\(layout)")
  }
  // After this turn of the run loop, so the controller list is up to date.
  DispatchQueue.main.async {
    autoAssign()
    if let c = note.object as? GCController, c.extendedGamepad != nil { controllerConnected(c) }
    openJoysticksView?.refresh()
  }
}
NotificationCenter.default.addObserver(forName: .GCControllerDidDisconnect, object: nil, queue: .main) { note in
  if let c = note.object as? GCController { log("Controller disconnected: \(c.vendorName ?? "game controller").") }
  DispatchQueue.main.async { autoAssign(); openJoysticksView?.refresh() }
}

// On launch, open the Permissions window, but only if something isn't granted.
// (After a rebuild macOS treats the app as new, so it needs them again.)
// macOS's own requests only run from the panel's buttons, so nothing else pops up.
if permissionsWindow.missingCount() > 0 {
  log("Some permissions are missing. See Permissions... in this menu.")
  permissionsWindow.show()
}

// Log when the permissions get granted, so the menu shows it without a restart.
Timer.scheduledTimer(withTimeInterval: 1, repeats: true) { timer in
  if hasInputMonitoring() && !keyboardReadAllowed {
    keyboardReadAllowed = true
    GCController.shouldMonitorBackgroundEvents = true
    log("Input Monitoring allowed: reading the keyboard.")
  }
  if keyboardReadAllowed { timer.invalidate() }
}

installKeyTap()
// Until Accessibility is allowed, keep trying, so no restart is needed after allowing it.
Timer.scheduledTimer(withTimeInterval: 2, repeats: true) { timer in
  if keyTap != nil { timer.invalidate(); return }
  installKeyTap()
  if keyTap != nil { log("Accessibility allowed: catching keys.") }
}

// macOS lists the already-connected controllers a moment after launch; wait
// for that before moving inputs, so the keyboard doesn't grab the driver's
// joystick first. Then check once a second too, in case a change slipped by.
DispatchQueue.main.asyncAfter(deadline: .now() + 1.5) {
  autoAssignReady = true
  autoAssign()
  Timer.scheduledTimer(withTimeInterval: 1, repeats: true) { _ in autoAssign() }
}

sim.connect()
print("Waiting for the simulator at \(settings.simulatorURL) ...")
print("Settings: \(settingsURL.path)")

// Ctrl+C (when run from Terminal): disable the robot before quitting.
signal(SIGINT, SIG_IGN)
let interrupt = DispatchSource.makeSignalSource(signal: SIGINT, queue: .main)
interrupt.setEventHandler { shutDown() }
interrupt.resume()

// Send at 50 Hz, the same rate as the robot loop. Slots whose controller went
// away get zeros, so the robot never keeps driving on stale input.
Timer.scheduledTimer(withTimeInterval: 0.02, repeats: true) { _ in
  updateTypingElsewhere()
  // Joystick 0 and 1 always send: their input's state, or nothing pressed when
  // they're empty, turned off, or their controller isn't connected.
  let pads = controllersByID()
  for (slot, id) in liveSlots().enumerated() {
    var state = JoystickState()
    if id == keyboardInputID { state = keyboardState() }
    else if let pad = pads.first(where: { $0.id == id })?.pad { state = gamepadState(pad) }
    sim.send(state.message(slot: slot))
  }

  // The enable key toggles on each new press. It's tracked everywhere but only
  // acts in a keyboard app, so the Return that closes Spotlight never toggles.
  if !settings.toggleEnableKey.isEmpty {
    let down = keyIsDown(settings.toggleEnableKey)
    if down && !enableKeyWasDown && keyboardIsDriving() {
      robotEnabled.toggle()
      log(robotEnabled ? "Robot ENABLED." : "Robot DISABLED.")
    }
    enableKeyWasDown = down
  }
  sim.send(driverStationMessage(enabled: robotEnabled))
  promoteController()
  menuBar.refreshIcon()
}

app.run()
