package frc.robot.subsystems.leds;

/**
 * Patterns built into the REV Blinkin LED driver. The Blinkin can only show its own patterns:
 * it measures the width of the servo-style PWM pulse it's sent (1000-2000 microseconds) and
 * shows the pattern in that 10 microsecond band. It can't show any other color or effect.
 *
 * <p>The number here is the pattern's place in REV's LED pattern table, counted from 0
 * (-0.99 "Rainbow, Rainbow Palette") to 99 (0.99 "Black"). To add one: look it up in REV's
 * table, take its value, and use (value + 0.99) / 0.02 as the number.
 */
public enum BlinkinPattern {
  // Moving patterns.
  RAINBOW(0, "Rainbow"),
  CONFETTI(6, "Confetti"),
  BPM_FOREST(19, "Green pulses (BPM, forest)"),
  FIRE_MEDIUM(20, "Fire, medium"),
  FIRE_LARGE(21, "Fire, large"),
  COLOR_WAVES_PARTY(28, "Color waves, party"),
  LARSON_SCANNER_RED(32, "Scanner, red"),
  LIGHT_CHASE_RED(34, "Light chase, red"),
  LIGHT_CHASE_BLUE(35, "Light chase, blue"),
  HEARTBEAT_RED(37, "Heartbeat, red"),
  HEARTBEAT_BLUE(38, "Heartbeat, blue"),
  HEARTBEAT_WHITE(39, "Heartbeat, white"),
  BREATH_RED(41, "Breath, red"),
  BREATH_BLUE(42, "Breath, blue"),
  BREATH_GRAY(43, "Breath, gray"),
  STROBE_RED(44, "Strobe, red"),
  STROBE_BLUE(45, "Strobe, blue"),
  STROBE_GOLD(46, "Strobe, gold"),
  STROBE_WHITE(47, "Strobe, white"),

  // Solid colors.
  HOT_PINK(78, "Solid hot pink"),
  RED(80, "Solid red"),
  ORANGE(82, "Solid orange"),
  GOLD(83, "Solid gold"),
  YELLOW(84, "Solid yellow"),
  LIME(86, "Solid green (lime)"),
  GREEN(88, "Solid dark green"),
  AQUA(90, "Solid aqua"),
  BLUE(93, "Solid blue"),
  VIOLET(95, "Solid violet"),
  WHITE(96, "Solid white"),
  /** Strip dark. */
  BLACK(99, "Black (strip dark)");

  /** Place in REV's pattern table, 0 to 99. */
  final int index;
  /** Name in the dashboard dropdown. */
  final String label;

  BlinkinPattern(int index, String label) {
    this.index = index;
    this.label = label;
  }

  /** The value in REV's table (what a Spark motor controller would be set to), -0.99 to 0.99. */
  public double value() {
    return (2 * index - 99) / 100.0;
  }

  /** Pulse width to send, in microseconds: the middle of this pattern's band (1005 to 1995). */
  public int pulseMicroseconds() {
    return 1005 + 10 * index;
  }
}
