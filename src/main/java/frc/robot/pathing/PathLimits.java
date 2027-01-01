package frc.robot.pathing;

/** The most a path may ask of the robot: metres and radians, per second and per second squared. */
public record PathLimits(double maxVelocityMPS, double maxAccelerationMPSSq, double maxAngularVelocityRadPerSec,
    double maxAngularAccelerationRadPerSecSq) {
  PathLimits withSpeed(double metersPerSecond) {
    return new PathLimits(metersPerSecond, maxAccelerationMPSSq, maxAngularVelocityRadPerSec,
        maxAngularAccelerationRadPerSecSq);
  }
}
