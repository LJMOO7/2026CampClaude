package frc.robot.subsystems.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;
import frc.robot.pathing.RoutePath;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/** Follows every path with BLine: the ones drawn in BLine Web (deploy/autos) and the routes planned on the robot. */
public final class BLinePaths {
  private final SwerveSubsystem drive;
  private final DrivePaths wheels;
  private final FollowPath.Builder builder;
  private boolean flip;
  private boolean followingAuto;
  /** A path that is handed over to the next one on the move may not brake as it ends. */
  private boolean keepRolling;

  BLinePaths(SwerveSubsystem drive, DrivePaths wheels) {
    this.drive = drive;
    this.wheels = wheels;
    // No withPoseReset: Autonomous decides when the pose may be reset (see Test Start Anywhere).
    builder = new FollowPath.Builder(drive, drive::getPose, drive::getRobotVelocity, this::send,
        new PIDController(Constants.BLine.TRANSLATION_KP, 0, 0),
        new PIDController(Constants.BLine.ROTATION_KP, 0, 0),
        new PIDController(Constants.BLine.CROSS_TRACK_KP, 0, 0))
        .withShouldFlip(() -> flip)
        // Also move on once level with a point, so a robot knocked aside doesn't go back for it.
        .withTRatioBasedTranslationHandoffs(true);
    FollowPath.registerEventTrigger("Auto Aim", () -> drive.control().aimDuringPath());
    FollowPath.registerEventTrigger("Stop Auto Aim", () -> drive.control().stopPathAutoAim());
    FollowPath.setDoubleLoggingConsumer(value -> {
      // BLine offers about 30 numbers every loop. Only these are worth the roboRIO's time.
      if (value.getFirst().equals("FollowPath/crossTrackError")) {
        Logger.recordOutput("BLine/CrossTrackErrorMeters", value.getSecond());
      } else if (value.getFirst().equals("FollowPath/remainingPathDistanceMeters")) {
        Logger.recordOutput("BLine/RemainingMeters", value.getSecond());
      }
    });
  }

  private static boolean isRed() {
    return DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red;
  }

  /** Reads deploy/autos/paths/{@code name}.json. Empty, with a warning, if it is missing or broken. */
  public static Optional<Path> load(String name) {
    try {
      Path path = new Path(name);
      if (path.isValid()) return Optional.of(path);
      DriverStation.reportWarning("BLine path " + name + " is not valid", false);
    } catch (RuntimeException e) {
      DriverStation.reportWarning("Couldn't load BLine path " + name + ": " + e, false);
    }
    return Optional.empty();
  }

  /** The path as this alliance drives it, in field coordinates. */
  private static Path onField(Path path) {
    Path copy = path.copy();
    if (isRed()) copy.flip();
    return copy;
  }

  public static Pose2d startPose(Path path) {
    return onField(path).getStartPose();
  }

  public static List<Translation2d> points(Path path) {
    return onField(path).getTranslations();
  }

  /** The way the path leaves its start, in field coordinates. */
  public static Rotation2d startTravel(Path path) {
    var points = points(path);
    return points.get(1).minus(points.get(0)).getAngle();
  }

  /** True while an auto's path is driving the wheels. */
  boolean isFollowingAuto() {
    return followingAuto;
  }

  /** Drives a path drawn for the blue alliance from wherever the robot is. Stops at the end or when cancelled. */
  Command followAuto(Path path) {
    return new Follower(() -> path, true, true);
  }

  /**
   * Drives a planned route, which is already in field coordinates. If it is cancelled or ends on the move the
   * wheels keep their last speed, so whatever comes next can take over without a jolt.
   */
  Command followRoute(RoutePath route) {
    return new Follower(() -> route.toBLine(drive.getPose().getTranslation()), false,
        route.getEnd().velocityMPS() < 0.1);
  }

  private final class Follower extends Command {
    private final Supplier<Path> source;
    private final boolean auto;
    private final boolean stopsAtEnd;
    private final Timer total = new Timer();
    private final Timer nearEnd = new Timer();
    private FollowPath follower;

    Follower(Supplier<Path> source, boolean auto, boolean stopsAtEnd) {
      this.source = source;
      this.auto = auto;
      this.stopsAtEnd = stopsAtEnd;
      addRequirements(drive);
    }

    @Override
    public void initialize() {
      flip = auto && isRed();
      followingAuto = auto;
      wheels.start(!auto);
      follower = builder.build(source.get());
      follower.initialize();
      total.restart();
      nearEnd.stop();
      nearEnd.reset();
    }

    @Override
    public void execute() {
      follower.execute();
      if (follower.getRemainingPathDistanceMeters() < Constants.BLine.NEAR_END_METERS) {
        nearEnd.start();
      } else {
        nearEnd.stop();
        nearEnd.reset();
      }
    }

    @Override
    public boolean isFinished() {
      // BLine itself never gives up. Wheel friction can hold the robot just outside the end tolerance.
      return follower.isFinished() || nearEnd.hasElapsed(Constants.BLine.END_TIMEOUT_SECONDS)
          || total.hasElapsed(Constants.BLine.TIMEOUT_SECONDS);
    }

    @Override
    public void end(boolean interrupted) {
      keepRolling = !stopsAtEnd || (interrupted && !auto);
      follower.end(interrupted); // always asks for zero speed
      if (!keepRolling) wheels.stop();
      keepRolling = false;
      if (auto) followingAuto = false;
    }
  }

  private void send(ChassisSpeeds speeds) {
    if (keepRolling) return;
    var heading = followingAuto ? wheels.pathHeadingTarget() : Optional.<Rotation2d>empty();
    if (heading.isPresent()) {
      // Auto Aim turns the robot; BLine keeps the translation. Done here and not with BLine's own
      // rotation override, which is one global switch that would outlive a cancelled auto.
      double error = heading.get().minus(drive.getHeading()).getRadians();
      double limit = Constants.BLine.MAX_AIM_TURN_RATE;
      speeds = new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond,
          MathUtil.clamp(Constants.BLine.ROTATION_KP * error, -limit, limit));
    }
    wheels.output(speeds);
  }
}
