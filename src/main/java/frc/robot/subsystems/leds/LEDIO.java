package frc.robot.subsystems.leds;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import org.littletonrobotics.junction.AutoLog;

/** Strip output. Replays use logged state without opening PWM hardware. */
interface LEDIO {
  @AutoLog
  class LEDIOInputs {
    public String wantedState = "IDLE";
    public String currentState = "IDLE";
    public String effect = "GREEN";
    public String priority = "DEFAULT";
    public boolean off;
    public int[] rgb = new int[0];
  }

  void update(LEDState state, LEDEffect effect, boolean off, int[] rgb);

  static LEDIO addressable(int port, int length) {
    AddressableLED strip = new AddressableLED(port);
    AddressableLEDBuffer buffer = new AddressableLEDBuffer(length);
    strip.setColorOrder(frc.robot.Constants.LEDs.COLOR_ORDER);
    strip.setLength(length);
    strip.setData(buffer);
    strip.start();
    return (state, effect, off, rgb) -> {
      for (int i = 0; i < buffer.getLength(); i++) {
        int base = i * 3;
        buffer.setRGB(i, rgb[base], rgb[base + 1], rgb[base + 2]);
      }
      strip.setData(buffer);
    };
  }

  static LEDIO replay() {
    return (state, effect, off, rgb) -> {};
  }
}
