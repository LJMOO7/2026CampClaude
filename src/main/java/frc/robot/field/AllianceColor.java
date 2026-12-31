package frc.robot.field;

import edu.wpi.first.wpilibj.DriverStation;

/** The one rule for which alliance the robot is on. */
public final class AllianceColor {
  private AllianceColor() {}

  /** True on the red alliance. Blue until the Driver Station has said which one it is. */
  public static boolean isRed() {
    return DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
  }
}
