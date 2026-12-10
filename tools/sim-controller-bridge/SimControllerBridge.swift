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
//   Controllers: every connected game controller, in Xbox layout, in the
//     joystick slots starting at "firstControllerSlot" (skipping the keyboard's).
//     Nintendo face buttons can be mapped by position like Xbox
//     ("nintendoButtonsByPosition"): bottom = A, right = B, left = X, top = Y.
//   Keyboard: the Mac keyboard as a joystick in "keyboardSlot", using the key
//     mapping in the settings. Keys only count while one of "keyboardApps" is
//     in front, and not while a menu or another app's pop-up (e.g. Spotlight)
//     is open, so typing elsewhere never drives the robot.
//   Driver (menu): which input is the driver (joystick 0) and which is the
//     operator (joystick 1), or only one of them. With no controller
//     connected, the keyboard always takes the driver's slot.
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
  var firstControllerSlot = 0
  var keyboardSlot = 1      // -1 turns the keyboard joystick off
  var nintendoButtonsByPosition = true
  var keyboardApps = ["java", "AdvantageScope"]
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
    firstControllerSlot = try c.decodeIfPresent(Int.self, forKey: .firstControllerSlot) ?? d.firstControllerSlot
    keyboardSlot = try c.decodeIfPresent(Int.self, forKey: .keyboardSlot) ?? d.keyboardSlot
    nintendoButtonsByPosition = try c.decodeIfPresent(Bool.self, forKey: .nintendoButtonsByPosition) ?? d.nintendoButtonsByPosition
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

// Which input drives (the first slot, firstControllerSlot, normally joystick 0)
// and which is the operator (keyboardSlot, normally joystick 1). Picked in the
// menu's "Driver" submenu and remembered between launches.
enum Inputs: String, CaseIterable {
  case controllerDrives = "Controller (keyboard is operator)"
  case keyboardDrives = "Keyboard (controller is operator)"
  case controllerOnly = "Controller only (keyboard off)"
  case keyboardOnly = "Keyboard only (controllers off)"
}
var inputs = Inputs(rawValue: UserDefaults.standard.string(forKey: "inputs") ?? "") ?? .controllerDrives

// The keyboard's joystick slot right now, or -1 when it's off. The keyboard
// takes the driver's slot when it's picked as driver, and also when no
// controller is connected, so a keyboard alone always drives.
func keyboardSlotNow() -> Int {
  if settings.keyboardSlot < 0 || inputs == .controllerOnly { return -1 }
  if inputs == .keyboardDrives || inputs == .keyboardOnly || connectedControllers().isEmpty {
    return settings.firstControllerSlot
  }
  return settings.keyboardSlot
}

// The controllers that are sent to the sim (none in "Keyboard only").
func activeControllers() -> [GCController] {
  inputs == .keyboardOnly ? [] : connectedControllers()
}

// Joystick slots for the connected controllers: consecutive from
// firstControllerSlot, skipping the keyboard's slot, up to slot 5.
func controllerSlots(count: Int) -> [Int] {
  var slots: [Int] = []
  var slot = settings.firstControllerSlot
  let keyboard = keyboardSlotNow()
  while slots.count < count && slot <= 5 {
    if slot != keyboard { slots.append(slot) }
    slot += 1
  }
  return slots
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
var usedSlots = Set<Int>()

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

  // Filled = robot enabled; outline = disabled; slashed = no simulator.
  func refreshIcon() {
    let symbol = !sim.connected ? "gamecontroller.slash" : robotEnabled ? "gamecontroller.fill" : "gamecontroller"
    guard symbol != shownSymbol else { return }
    shownSymbol = symbol
    let image = NSImage(systemSymbolName: symbol, accessibilityDescription: appName)
    image?.isTemplate = true
    item.button?.image = image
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
    let pads = activeControllers()
    if connectedControllers().isEmpty { info("Controllers: none") }
    else if pads.isEmpty { info("Controllers: off") }
    for (pad, slot) in zip(pads, controllerSlots(count: pads.count)) {
      info("Joystick \(slot): \(pad.vendorName ?? "game controller")")
    }
    let keyboard = keyboardSlotNow()
    if keyboard >= 0 {
      info("Joystick \(keyboard): keyboard" + (typingElsewhere ? " (paused: \(typingElsewhereReason))" : ""))
    } else {
      info("Keyboard: off")
    }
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
    let inputsMenu = NSMenu()
    for i in Inputs.allCases { action(i.rawValue, #selector(pickInputs(_:)), checked: i == inputs, object: i.rawValue, into: inputsMenu) }
    let driverName = inputs == .controllerDrives || inputs == .controllerOnly ? "Controller" : "Keyboard"
    submenu("Driver: \(driverName)", inputsMenu)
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
  @objc func pickInputs(_ sender: NSMenuItem) {
    guard let raw = sender.representedObject as? String, let i = Inputs(rawValue: raw) else { return }
    setInputs(i)
  }
  private func setInputs(_ i: Inputs) {
    inputs = i
    UserDefaults.standard.set(i.rawValue, forKey: "inputs")
    log("Driver: \(i.rawValue).")
  }
  @objc func openSettings() { NSWorkspace.shared.open(settingsURL) }
  @objc func reloadSettings() {
    let oldURL = settings.simulatorURL
    loadSettings()
    if settings.simulatorURL != oldURL { sim.reconnect() }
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
               addHint: "Not in the list? Click + under the list and choose Sim Controller Bridge in Applications.",
               isGranted: hasInputMonitoring, request: { requestInputMonitoring() }),
    Permission(name: "Accessibility",
               purpose: "Lets the app control your Mac\u{2019}s keyboard input, so it can hide driving keys from apps that also use them (like L pausing AdvantageScope), and move windows for Window Layout.",
               addHint: nil,
               isGranted: hasAccessibility, request: { requestAccessibility() }),
  ]

  private var window: NSWindow?
  private var rows: [(icon: NSImageView, status: NSTextField, button: NSButton, hint: NSTextField?)] = []
  private let summary = NSTextField(wrappingLabelWithString: "")
  private var timer: Timer?
  private var clickedAllow = Set<Int>()  // rows whose Allow button was clicked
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
  }

  @objc private func close() { window?.close() }
}

let permissionsWindow = PermissionsWindow()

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
}
NotificationCenter.default.addObserver(forName: .GCControllerDidDisconnect, object: nil, queue: .main) { note in
  if let c = note.object as? GCController { log("Controller disconnected: \(c.vendorName ?? "game controller").") }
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
  var slotsNow = Set<Int>()
  let pads = activeControllers()
  for (pad, slot) in zip(pads, controllerSlots(count: pads.count)) {
    sim.send(gamepadState(pad).message(slot: slot))
    slotsNow.insert(slot)
  }
  let keyboard = keyboardSlotNow()
  if (0...5).contains(keyboard) {
    sim.send(keyboardState().message(slot: keyboard))
    slotsNow.insert(keyboard)
  }
  for slot in usedSlots.subtracting(slotsNow) { sim.send(JoystickState().message(slot: slot)) }
  usedSlots = slotsNow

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
  menuBar.refreshIcon()
}

app.run()
