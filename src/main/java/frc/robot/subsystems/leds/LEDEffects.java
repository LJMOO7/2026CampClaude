package frc.robot.subsystems.leds;

import static edu.wpi.first.units.Units.Percent;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.LEDPattern.GradientType;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.util.Color;
import frc.robot.Constants;
import java.util.function.DoubleSupplier;

/**
 * Reusable LED effects, built on WPILib's LEDPattern. Each method makes a pattern once; the
 * LED subsystem then applies it every update. Animations are timed from the FPGA clock
 * (inside LEDPattern, and in chase/sweep here), so their speed doesn't depend on how often
 * they're applied. Nothing here touches the hardware.
 *
 * <p>To add an effect: write a method returning an LEDPattern (combine WPILib's patterns, or
 * write a lambda (reader, writer) -> {...} that sets every LED from 0 to reader.getLength() - 1),
 * then use it in {@link LEDState} or {@link LEDSubsystem#TEST_EFFECTS}.
 */
public final class LEDEffects {
  private LEDEffects() {}

  public static LEDPattern solid(Color color) {
    return LEDPattern.solid(color);
  }

  /** Solid from 0-255 RGB values. */
  public static LEDPattern solid(int red, int green, int blue) {
    return LEDPattern.solid(new Color(red, green, blue));
  }

  /** Moving rainbow. */
  public static LEDPattern rainbow() {
    return LEDPattern.rainbow(255, 255).scrollAtRelativeSpeed(scrollSpeed());
  }

  /** Two colors blending into each other, moving along the strip (wraps smoothly). */
  public static LEDPattern wave(Color a, Color b) {
    return LEDPattern.gradient(GradientType.kContinuous, a, b).scrollAtRelativeSpeed(scrollSpeed());
  }

  /** Still gradient from the first color at LED 0 to the last at the end. */
  public static LEDPattern gradient(Color... colors) {
    return LEDPattern.gradient(GradientType.kDiscontinuous, colors);
  }

  /** On for onSeconds, off for onSeconds. */
  public static LEDPattern blink(Color color, double onSeconds) {
    return LEDPattern.solid(color).blink(Seconds.of(onSeconds));
  }

  /** Fades smoothly up and down once per periodSeconds. */
  public static LEDPattern breathe(Color color, double periodSeconds) {
    return LEDPattern.solid(color).breathe(Seconds.of(periodSeconds));
  }

  /** Lights the first (progress * length) LEDs, progress 0 to 1 (clamped). */
  public static LEDPattern progress(Color color, DoubleSupplier progress) {
    // Written directly (not solid + progressMaskLayer): a mask applies brightness twice.
    return (reader, writer) -> {
      int n = reader.getLength();
      int lit = (int) Math.round(Math.max(0, Math.min(1, progress.getAsDouble())) * n);
      for (int i = 0; i < n; i++) {
        writer.setLED(i, i < lit ? color : Color.kBlack);
      }
    };
  }

  /** A progress bar that fills over periodSeconds, then starts again. */
  public static LEDPattern sweep(Color color, double periodSeconds) {
    return progress(color, () -> (seconds() % periodSeconds) / periodSeconds);
  }

  /** Alternating blocks of segmentLength LEDs, moving along the strip. */
  public static LEDPattern segments(Color on, Color off, int segmentLength) {
    LEDPattern stripes = (reader, writer) -> {
      for (int i = 0; i < reader.getLength(); i++) {
        writer.setLED(i, (i / segmentLength) % 2 == 0 ? on : off);
      }
    };
    return stripes.scrollAtRelativeSpeed(scrollSpeed());
  }

  /** A block of chaseLength lit LEDs running along a dark strip, wrapping at the end. */
  public static LEDPattern chase(Color color, int chaseLength, double ledsPerSecond) {
    return (reader, writer) -> {
      int n = reader.getLength();
      if (n == 0) {
        return;
      }
      int head = (int) (seconds() * ledsPerSecond % n);
      for (int i = 0; i < n; i++) {
        int behind = Math.floorMod(head - i, n); // 0 at the head, counting back along the strip
        writer.setLED(i, behind < chaseLength ? color : Color.kBlack);
      }
    };
  }

  /** Your alliance's color (red or blue; the default color before the alliance is known). */
  public static LEDPattern allianceColor() {
    LEDPattern red = LEDPattern.solid(Color.kRed);
    LEDPattern blue = LEDPattern.solid(Color.kBlue);
    LEDPattern unknown = LEDPattern.solid(Constants.LEDs.DEFAULT_COLOR);
    return (reader, writer) -> {
      var alliance = DriverStation.getAlliance();
      (alliance.isEmpty() ? unknown : alliance.get() == DriverStation.Alliance.Red ? red : blue)
          .applyTo(reader, writer);
    };
  }

  /** The alliance color fading up and down. */
  public static LEDPattern allianceBreathe() {
    return allianceColor().breathe(Seconds.of(Constants.LEDs.BREATHE_SECONDS));
  }

  private static edu.wpi.first.units.measure.Frequency scrollSpeed() {
    return Percent.per(Second).of(Constants.LEDs.SCROLL_PERCENT_PER_SECOND);
  }

  private static double seconds() {
    return RobotController.getTime() / 1e6;
  }
}
