package frc.robot.field;

import edu.wpi.first.wpilibj.Filesystem;
import java.io.File;

/**
 * Which field the robot is on: the field game on the Field widget in the Elastic layout, or the
 * {@code field.game} system property (tests). Obstacles, the route grid, the sim arena and the
 * web page's hitboxes all follow it.
 */
public final class FieldGame {
  private static volatile String name = read();

  private FieldGame() {}

  /** The game name as Elastic spells it, e.g. "Rebuilt (No Fuel)" or "Crescendo". */
  public static String name() {
    return name;
  }

  /** Switch fields while running (the web page's field choice, in the sim). */
  public static void set(String game) {
    name = game;
  }

  public static boolean crescendo() {
    return name.toLowerCase().contains("crescendo");
  }

  public static boolean reefscape() {
    return name.toLowerCase().contains("reefscape");
  }

  /** The field the route grid and fixed obstacles are drawn for. Any other game starts open. */
  public static boolean rebuilt() {
    return name.toLowerCase().contains("rebuilt");
  }

  private static String read() {
    String override = System.getProperty("field.game");
    if (override != null && !override.isBlank()) {
      return override;
    }
    try {
      var root = new com.fasterxml.jackson.databind.ObjectMapper()
          .readTree(new File(Filesystem.getDeployDirectory(), "elastic-layout.json"));
      for (var node : root.findParents("field_game")) {
        return node.get("field_game").asText();
      }
    } catch (java.io.IOException | RuntimeException e) {
      // no layout to read: the default below
    }
    return "Rebuilt (No Fuel)";
  }
}
