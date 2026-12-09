// Draws the app icon: the same SF Symbol as the menu bar icon (gamecontroller.fill),
// white on a rounded blue square. Writes an .iconset folder for iconutil.
// Usage: swift make-icon.swift <output.iconset>
import AppKit

let out = URL(fileURLWithPath: CommandLine.arguments[1], isDirectory: true)
try? FileManager.default.createDirectory(at: out, withIntermediateDirectories: true)

func render(_ pixels: Int) -> Data {
  let rep = NSBitmapImageRep(bitmapDataPlanes: nil, pixelsWide: pixels, pixelsHigh: pixels,
                             bitsPerSample: 8, samplesPerPixel: 4, hasAlpha: true, isPlanar: false,
                             colorSpaceName: .deviceRGB, bytesPerRow: 0, bitsPerPixel: 0)!
  NSGraphicsContext.saveGraphicsState()
  NSGraphicsContext.current = NSGraphicsContext(bitmapImageRep: rep)
  let size = CGFloat(pixels)
  // macOS icon grid: the rounded square fills about 80% of the canvas.
  let inset = size * 0.1
  let rect = NSRect(x: inset, y: inset, width: size - 2 * inset, height: size - 2 * inset)
  let shape = NSBezierPath(roundedRect: rect, xRadius: rect.width * 0.225, yRadius: rect.width * 0.225)
  NSGradient(starting: NSColor(calibratedRed: 0.22, green: 0.47, blue: 0.98, alpha: 1),
             ending: NSColor(calibratedRed: 0.10, green: 0.23, blue: 0.62, alpha: 1))!
    .draw(in: shape, angle: -90)

  let config = NSImage.SymbolConfiguration(pointSize: rect.width * 0.5, weight: .regular)
    .applying(.init(paletteColors: [.white]))
  if let symbol = NSImage(systemSymbolName: "gamecontroller.fill", accessibilityDescription: nil)?
    .withSymbolConfiguration(config) {
    let s = symbol.size
    symbol.draw(in: NSRect(x: rect.midX - s.width / 2, y: rect.midY - s.height / 2, width: s.width, height: s.height))
  }
  NSGraphicsContext.restoreGraphicsState()
  return rep.representation(using: .png, properties: [:])!
}

for base in [16, 32, 128, 256, 512] {
  try! render(base).write(to: out.appendingPathComponent("icon_\(base)x\(base).png"))
  try! render(base * 2).write(to: out.appendingPathComponent("icon_\(base)x\(base)@2x.png"))
}
