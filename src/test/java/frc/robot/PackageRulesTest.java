package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;

/**
 * Which package may use which. Dependencies go one way: robot wiring, pather, drive, pathing, field. If this
 * fails, move the code to the package that owns it, or pass the value in from Superstructure, before
 * adding to a list here. See "Adding a feature" in the README.
 */
class PackageRulesTest {
  private static final Path SOURCE = Path.of("src/main/java/frc/robot");

  /** The packages each one may use, besides itself, util and Constants. frc.robot may use all of them. */
  private static final Map<String, Set<String>> MAY_USE = Map.of(
      "util", Set.of(),
      "field", Set.of(),
      "pathing", Set.of("field"),
      "simulation", Set.of(),
      "subsystems.vision", Set.of(),
      "subsystems.leds", Set.of(),
      "subsystems.trapdoor", Set.of(),
      "subsystems.drive", Set.of("pathing", "field", "subsystems.vision"),
      "subsystems.questnav", Set.of("subsystems.drive", "subsystems.vision"),
      "pather", Set.of("subsystems.drive", "pathing", "field"));

  /** A class of ours by its full name, imported or written out: package, then class or *. (lib is BLine's.) */
  private static final Pattern OURS = Pattern.compile("\\bfrc\\.robot\\.((?:[a-z]\\w*\\.)*)([A-Z]\\w*|\\*)");

  @Test
  void packagesOnlyUseTheOnesBelowThem() throws IOException {
    var problems = new TreeSet<String>();
    var seen = new TreeSet<String>();
    try (var files = Files.walk(SOURCE)) {
      for (Path file : files.filter(f -> f.toString().endsWith(".java")).toList()) {
        Path folder = SOURCE.relativize(file).getParent();
        if (folder == null) continue; // robot wiring, and Constants
        String from = folder.toString().replace('\\', '/').replace('/', '.');
        seen.add(from);
        var allowed = MAY_USE.get(from);
        if (allowed == null) {
          problems.add(from + " is a new package: say what it may use");
          continue;
        }
        String code = Files.readString(file).replaceAll("(?s)/\\*.*?\\*/", "").replaceAll("//[^\n]*", "");
        var uses = OURS.matcher(code);
        while (uses.find()) {
          String to = uses.group(1).replaceAll("\\.$", "");
          boolean fine = to.isEmpty() ? uses.group(2).equals("Constants")
              : to.equals(from) || to.equals("util") || to.equals("lib") || allowed.contains(to);
          if (!fine) problems.add(from + "." + file.getFileName().toString().replace(".java", "") + " uses "
              + (to.isEmpty() ? "" : to + ".") + uses.group(2));
        }
      }
    }
    assertTrue(seen.contains("subsystems.drive"), "the source was read");
    assertEquals(Set.of(), problems);
  }

  /** The robot runs on plain state machines: see DriveAction, and RobotContainer.periodic() for the loop. */
  @Test
  void nothingUsesTheCommandFramework() throws IOException {
    var problems = new TreeSet<String>();
    try (var files = Files.walk(Path.of("src"))) {
      for (Path file : files.filter(f -> f.toString().endsWith(".java")).toList()) {
        String name = file.getFileName().toString();
        // This file names it, and DashboardButtonTest compares our button with WPILib's.
        if (name.equals("PackageRulesTest.java") || name.equals("DashboardButtonTest.java")) continue;
        String code = Files.readString(file).replaceAll("(?s)/\\*.*?\\*/", "").replaceAll("//[^\n]*", "");
        // BLine's builder, a library, insists on a Subsystem. Nothing is ever scheduled with it.
        if (name.equals("BLinePaths.java")) {
          code = code.replace("import edu.wpi.first.wpilibj2.command.Subsystem;", "");
        }
        if (code.contains("wpilibj2")) problems.add(name);
      }
    }
    assertEquals(Set.of(), problems, "use a DriveAction or an enum of steps instead of a command");
  }
}
