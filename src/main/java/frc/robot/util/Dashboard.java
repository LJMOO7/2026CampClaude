package frc.robot.util;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.HashMap;
import java.util.Map;

/**
 * Sends a status value to SmartDashboard only when it changes, so publishing it every loop costs almost
 * nothing. Only for values the robot alone writes: if the dashboard or other code can also set the key,
 * use SmartDashboard, or a change made there would never be written over. Robot loop thread only.
 */
public final class Dashboard {
  private static final Map<String, Object> others = new HashMap<>();
  // Reused arrays, so a number that changes every loop doesn't make garbage.
  private static final Map<String, double[]> numbers = new HashMap<>();

  private Dashboard() {}

  public static double round(double value, int decimals) {
    double scale = Math.pow(10, decimals);
    return Math.round(value * scale) / scale;
  }

  public static void putNumber(String key, double value) {
    double[] last = numbers.get(key);
    if (last == null) {
      numbers.put(key, new double[] {value});
    } else if (Double.compare(last[0], value) == 0) {
      return;
    } else {
      last[0] = value;
    }
    SmartDashboard.putNumber(key, value);
  }

  public static void putBoolean(String key, boolean value) {
    if (!Boolean.valueOf(value).equals(others.put(key, value))) SmartDashboard.putBoolean(key, value);
  }

  public static void putString(String key, String value) {
    if (!value.equals(others.put(key, value))) SmartDashboard.putString(key, value);
  }
}
