package frc.robot.subsystems.leds;

/**
 * Every pattern a REV Blinkin can show (REV Blinkin user manual REV-11-1105-UM, section 5
 * pattern table). The Blinkin measures the PWM pulse width: pattern n (1-100) is
 * 1005 + 10*(n-1) microseconds, which is 1500 + 500 * value for the manual's "SPARK value".
 * COLOR_1 and COLOR_2 patterns use the colors set with the Blinkin's knobs on the device
 * itself, so the code can't choose those colors.
 */
public enum BlinkinPattern {
  // Fixed palette patterns.
  RAINBOW_RAINBOW_PALETTE(-0.99),
  RAINBOW_PARTY_PALETTE(-0.97),
  RAINBOW_OCEAN_PALETTE(-0.95),
  RAINBOW_LAVA_PALETTE(-0.93),
  RAINBOW_FOREST_PALETTE(-0.91),
  RAINBOW_WITH_GLITTER(-0.89),
  CONFETTI(-0.87),
  SHOT_RED(-0.85),
  SHOT_BLUE(-0.83),
  SHOT_WHITE(-0.81),
  SINELON_RAINBOW_PALETTE(-0.79),
  SINELON_PARTY_PALETTE(-0.77),
  SINELON_OCEAN_PALETTE(-0.75),
  SINELON_LAVA_PALETTE(-0.73),
  SINELON_FOREST_PALETTE(-0.71),
  BPM_RAINBOW_PALETTE(-0.69),
  BPM_PARTY_PALETTE(-0.67),
  BPM_OCEAN_PALETTE(-0.65),
  BPM_LAVA_PALETTE(-0.63),
  BPM_FOREST_PALETTE(-0.61),
  FIRE_MEDIUM(-0.59),
  FIRE_LARGE(-0.57),
  TWINKLES_RAINBOW_PALETTE(-0.55),
  TWINKLES_PARTY_PALETTE(-0.53),
  TWINKLES_OCEAN_PALETTE(-0.51),
  TWINKLES_LAVA_PALETTE(-0.49),
  TWINKLES_FOREST_PALETTE(-0.47),
  COLOR_WAVES_RAINBOW_PALETTE(-0.45),
  COLOR_WAVES_PARTY_PALETTE(-0.43),
  COLOR_WAVES_OCEAN_PALETTE(-0.41),
  COLOR_WAVES_LAVA_PALETTE(-0.39),
  COLOR_WAVES_FOREST_PALETTE(-0.37),
  LARSON_SCANNER_RED(-0.35),
  LARSON_SCANNER_GRAY(-0.33),
  LIGHT_CHASE_RED(-0.31),
  LIGHT_CHASE_BLUE(-0.29),
  LIGHT_CHASE_GRAY(-0.27),
  HEARTBEAT_RED(-0.25),
  HEARTBEAT_BLUE(-0.23),
  HEARTBEAT_WHITE(-0.21),
  HEARTBEAT_GRAY(-0.19),
  BREATH_RED(-0.17),
  BREATH_BLUE(-0.15),
  BREATH_GRAY(-0.13),
  STROBE_RED(-0.11),
  STROBE_BLUE(-0.09),
  STROBE_GOLD(-0.07),
  STROBE_WHITE(-0.05),
  // Color 1 patterns (color set on the Blinkin).
  COLOR_1_END_TO_END_BLEND_TO_BLACK(-0.03),
  COLOR_1_LARSON_SCANNER(-0.01),
  COLOR_1_LIGHT_CHASE(0.01),
  COLOR_1_HEARTBEAT_SLOW(0.03),
  COLOR_1_HEARTBEAT_MEDIUM(0.05),
  COLOR_1_HEARTBEAT_FAST(0.07),
  COLOR_1_BREATH_SLOW(0.09),
  COLOR_1_BREATH_FAST(0.11),
  COLOR_1_SHOT(0.13),
  COLOR_1_STROBE(0.15),
  // Color 2 patterns (color set on the Blinkin).
  COLOR_2_END_TO_END_BLEND_TO_BLACK(0.17),
  COLOR_2_LARSON_SCANNER(0.19),
  COLOR_2_LIGHT_CHASE(0.21),
  COLOR_2_HEARTBEAT_SLOW(0.23),
  COLOR_2_HEARTBEAT_MEDIUM(0.25),
  COLOR_2_HEARTBEAT_FAST(0.27),
  COLOR_2_BREATH_SLOW(0.29),
  COLOR_2_BREATH_FAST(0.31),
  COLOR_2_SHOT(0.33),
  COLOR_2_STROBE(0.35),
  // Color 1 and 2 patterns.
  SPARKLE_COLOR_1_ON_COLOR_2(0.37),
  SPARKLE_COLOR_2_ON_COLOR_1(0.39),
  COLOR_GRADIENT_1_AND_2(0.41),
  BPM_COLOR_1_AND_2(0.43),
  END_TO_END_BLEND_COLOR_1_TO_2(0.45),
  END_TO_END_BLEND(0.47),
  COLOR_1_AND_2_NO_BLENDING(0.49),
  TWINKLES_COLOR_1_AND_2(0.51),
  COLOR_WAVES_COLOR_1_AND_2(0.53),
  SINELON_COLOR_1_AND_2(0.55),
  // Solid colors.
  HOT_PINK(0.57),
  DARK_RED(0.59),
  RED(0.61),
  RED_ORANGE(0.63),
  ORANGE(0.65),
  GOLD(0.67),
  YELLOW(0.69),
  LAWN_GREEN(0.71),
  LIME(0.73),
  DARK_GREEN(0.75),
  GREEN(0.77),
  BLUE_GREEN(0.79),
  AQUA(0.81),
  SKY_BLUE(0.83),
  DARK_BLUE(0.85),
  BLUE(0.87),
  BLUE_VIOLET(0.89),
  VIOLET(0.91),
  WHITE(0.93),
  GRAY(0.95),
  DARK_GRAY(0.97),
  BLACK(0.99);

  /** The manual's "SPARK value" for the pattern, -0.99 to 0.99. */
  public final double value;
  /** The pulse width that selects the pattern (manual's "Pulse Width (us)"), 1005 to 1995. */
  public final int pulseMicros;

  BlinkinPattern(double value) {
    this.value = value;
    this.pulseMicros = (int) Math.round(1500 + 500 * value);
  }

  /** The pattern the Blinkin picks for a pulse width (the closest one in the table). */
  public static BlinkinPattern nearest(int pulseMicros) {
    BlinkinPattern[] all = values();
    int i = (int) Math.round((pulseMicros - all[0].pulseMicros) / 10.0);
    return all[Math.max(0, Math.min(all.length - 1, i))];
  }

  /** "STROBE_RED" -> "Strobe red", for the dashboard dropdown. */
  public String label() {
    String words = name().replace('_', ' ').toLowerCase();
    return Character.toUpperCase(words.charAt(0)) + words.substring(1);
  }
}
