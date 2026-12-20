// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

/** The active gains shared by steering, the tuning commands and the dashboard. */
public final class TurnSettings {
  final double maxAimTurnRate;

  TurnSettings(double maximumRate) {
    maxAimTurnRate = maximumRate;
    aimMaxTurnRate = maximumRate;
    aimMaxTurnBox = new DashboardNumber("Tuning/Aim Max Turn (deg per s)", 5, round(Math.toDegrees(maximumRate), 1));
  }

  public double aimLookaheadSeconds = Constants.Aim.LOOKAHEAD_SECONDS;
  public double aimKp = Constants.Aim.KP;
  public double aimSpeedChangeSeconds = Constants.Aim.SPEED_CHANGE_SECONDS;
  public double aimKd = Constants.Aim.KD;
  // Fastest auto aim may turn (rad/s). Starts at the robot's full turn speed.
  public double aimMaxTurnRate;
  public double quickTurnKp = Constants.QUICK_TURN_KP;
  public double quickTurnKd = Constants.QUICK_TURN_KD;
  public double quickTurnDecel = Constants.QUICK_TURN_DECEL;
  public double quickTurnMinDegreesPerSecond = Constants.QUICK_TURN_MIN_DEGREES_PER_SECOND;
  public double quickTurnSettleDegrees = Constants.QUICK_TURN_SETTLE_DEGREES;
  public double quickTurnCoastSeconds = Constants.QUICK_TURN_COAST_SECONDS;
  public double blockedMinDegPerSecond = Constants.Blocked.MIN_TURN_DEG_PER_S;
  public double blockedFraction = Constants.Blocked.FRACTION;
  public double blockedSeconds = Constants.Blocked.SECONDS;
  public double blockedResponseSeconds = Constants.Blocked.RESPONSE_SECONDS;
  public double blockedSpeedChangeGap = Constants.Blocked.SPEED_CHANGE_GAP;
  public double blockedSpeedChangeAccel = Constants.Blocked.SPEED_CHANGE_ACCEL;

  /**
   * A number that can be typed in on the dashboard (Elastic: type, then submit). Each loop,
   * update(current) returns the typed value if it changed and is within min..max, otherwise current, and
   * shows the result. Values out of range are refused and the box goes back to the value in use. Typed
   * values last until the robot code restarts.
   */
  private static final class DashboardNumber {
    private final String key;
    private final double min, max;
    private double shown = Double.NaN;

    DashboardNumber(String key, double min, double max) {
      this.key = key;
      this.min = min;
      this.max = max;
    }

    double update(double current) {
      double typed = SmartDashboard.getNumber(key, shown);
      if (typed != shown && typed >= min && typed <= max) {
        current = typed;
      }
      shown = current;
      SmartDashboard.putNumber(key, current);
      return current;
    }
  }

  // Elastic "Tuning" tab. Copy values you like into Constants.
  private final DashboardNumber aimKpBox = new DashboardNumber("Tuning/Aim KP", 0, 100);
  private final DashboardNumber aimKdBox = new DashboardNumber("Tuning/Aim KD", 0, 20);
  private final DashboardNumber aimMaxTurnBox;
  private final DashboardNumber quickTurnKpBox = new DashboardNumber("Tuning/Quick Turn KP", 0, 100);
  private final DashboardNumber quickTurnKdBox = new DashboardNumber("Tuning/Quick Turn KD", 0, 20);

  /**
   * Every loop, even disabled: gains typed in on the Tuning tab, and the ones in use.
   */
  void updateDashboard() {
    aimKp = aimKpBox.update(aimKp);
    aimKd = aimKdBox.update(aimKd);
    double shownMaxTurn = round(Math.toDegrees(aimMaxTurnRate), 1);
    double maxTurn = aimMaxTurnBox.update(shownMaxTurn);
    if (maxTurn != shownMaxTurn) {
      aimMaxTurnRate = Math.min(Math.toRadians(maxTurn), maxAimTurnRate);
    }
    quickTurnKp = quickTurnKpBox.update(quickTurnKp);
    quickTurnKd = quickTurnKdBox.update(quickTurnKd);
  }

  private static double round(double value, int decimals) {
    double scale = Math.pow(10, decimals);
    return Math.round(value * scale) / scale;
  }
}
