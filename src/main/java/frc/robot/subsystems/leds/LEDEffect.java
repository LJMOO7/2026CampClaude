package frc.robot.subsystems.leds;

import static edu.wpi.first.units.Units.Percent;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.util.Color;

/**
 * Everything the LED strip can show: solid colors and a few animations, drawn by the roboRIO
 * itself with WPILib's {@link LEDPattern}. Each one is a single color (for solids, strobes
 * and breathing) or an animation with its own colors.
 */
public enum LEDEffect {
  OFF("Off (black)", Color.kBlack, Kind.SOLID),
  RED("Red", new Color(255, 0, 0), Kind.SOLID),
  ORANGE("Orange", new Color(255, 80, 0), Kind.SOLID),
  GOLD("Gold", new Color(255, 150, 0), Kind.SOLID),
  YELLOW("Yellow", new Color(255, 220, 0), Kind.SOLID),
  GREEN("Green", new Color(0, 255, 0), Kind.SOLID),
  BLUE("Blue", new Color(0, 0, 255), Kind.SOLID),
  VIOLET("Violet", new Color(140, 0, 255), Kind.SOLID),
  HOT_PINK("Hot pink", new Color(255, 20, 120), Kind.SOLID),
  WHITE("White", new Color(255, 255, 255), Kind.SOLID),

  STROBE_RED("Strobe red", new Color(255, 0, 0), Kind.STROBE),
  STROBE_GOLD("Strobe gold", new Color(255, 150, 0), Kind.STROBE),
  STROBE_BLUE("Strobe blue", new Color(0, 0, 255), Kind.STROBE),
  STROBE_WHITE("Strobe white", new Color(255, 255, 255), Kind.STROBE),

  BREATHE_BLUE("Breathe blue", new Color(0, 0, 255), Kind.BREATHE),
  LARSON_SCANNER_RED("Larson scanner red", new Color(255, 0, 0), Kind.SCANNER),
  FIRE("Fire", new Color(255, 40, 0), Kind.FIRE),
  RAINBOW("Rainbow", Color.kWhite, Kind.RAINBOW);

  enum Kind { SOLID, STROBE, BREATHE, SCANNER, FIRE, RAINBOW }

  /** Half a strobe cycle (seconds on, then the same off). */
  static final double STROBE_SECONDS = 0.08;
  /** One full breath (seconds). */
  static final double BREATHE_SECONDS = 2.0;
  /** Scanner: seconds for one pass end to end, and the lit eye's width in LEDs. */
  static final double SCANNER_PASS_SECONDS = 1.0;
  static final int SCANNER_EYE = 3;

  private final String label;
  /** The main color: what a solid shows, and what strobes and breathing flash. */
  public final Color color;
  final Kind kind;
  private final LEDPattern pattern;

  LEDEffect(String label, Color color, Kind kind) {
    this.label = label;
    this.color = color;
    this.kind = kind;
    this.pattern = switch (kind) {
      case SOLID -> LEDPattern.solid(color);
      case STROBE -> LEDPattern.solid(color).blink(Seconds.of(STROBE_SECONDS));
      case BREATHE -> LEDPattern.solid(color).breathe(Seconds.of(BREATHE_SECONDS));
      case SCANNER -> scanner(color);
      case FIRE -> LEDPattern.gradient(LEDPattern.GradientType.kContinuous,
          new Color(255, 0, 0), new Color(255, 90, 0), new Color(255, 160, 0))
          .scrollAtRelativeSpeed(Percent.per(Seconds).of(60));
      case RAINBOW -> LEDPattern.rainbow(255, 255)
          .scrollAtRelativeSpeed(Percent.per(Seconds).of(25));
    };
  }

  /** Name shown in the dashboard's LEDs/Test Effect dropdown. */
  public String label() {
    return label;
  }

  /** The WPILib pattern that draws this effect on the strip. */
  public LEDPattern pattern() {
    return pattern;
  }

  /** A short lit "eye" that sweeps back and forth along the strip (like a Cylon scanner). */
  private static LEDPattern scanner(Color color) {
    return (reader, writer) -> {
      int n = reader.getLength();
      if (n == 0) {
        return;
      }
      // 0 -> 1 -> 0 over two passes.
      double phase = (Timer.getFPGATimestamp() / SCANNER_PASS_SECONDS) % 2.0;
      double t = phase < 1 ? phase : 2 - phase;
      double center = t * (n - 1);
      for (int i = 0; i < n; i++) {
        double d = Math.abs(i - center);
        double level = Math.max(0, 1 - d / SCANNER_EYE);
        writer.setRGB(i, (int) (color.red * 255 * level), (int) (color.green * 255 * level),
            (int) (color.blue * 255 * level));
      }
    };
  }
}
