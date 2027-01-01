package frc.robot.subsystems.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.Constants;
import frc.robot.field.AllianceColor;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;
import frc.robot.pathing.AvoidObstacles;
import frc.robot.pathing.RoutePath;
import frc.robot.pathing.Traffic;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import swervelib.SwerveDrive;

/** Follows every path with BLine: the ones drawn in BLine Web (deploy/autos) and the routes planned on the robot. */
public final class BLinePaths {
  private final SwerveSubsystem drive;
  private final SwerveDrive swerveDrive;
  private final FollowPath.Builder builder;
  private boolean flip;
  private boolean followingAuto;
  /** A path that is handed over to the next one on the move may not brake as it ends. */
  private boolean keepRolling;
  private double lastRequest; // m/s

  BLinePaths(SwerveSubsystem drive) {
    this.drive = drive;
    swerveDrive = drive.getSwerveDrive();
    // No withPoseReset: Autonomous decides when the pose may be reset (see Test Start Anywhere).
    // BLine's follower is a WPILib command, so it asks for a subsystem. Nothing schedules it: we call it directly.
    builder = new FollowPath.Builder(new Subsystem() {}, drive::getPose, drive::getRobotVelocity, this::send,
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
    if (AllianceColor.isRed()) copy.flip();
    return copy;
  }

  public static Pose2d startPose(Path path) {
    return onField(path).getStartPose();
  }

  public static List<Translation2d> points(Path path) {
    return onField(path).getTranslations();
  }

  /** True while an auto's path is driving the wheels. */
  boolean isFollowingAuto() {
    return followingAuto;
  }

  /** Drives a path drawn for the blue alliance from wherever the robot is. Stops at the end or when cancelled. */
  DriveAction followAuto(Path path) {
    return new Follower("Auto path", () -> path, true, true);
  }

  /**
   * Drives a planned route, which is already in field coordinates. If it is cancelled or ends on the move the
   * wheels keep their last speed, so whatever comes next can take over without a jolt.
   */
  DriveAction followRoute(RoutePath route) {
    return new Follower("Route", () -> route.toBLine(drive.getPose().getTranslation()), false,
        route.getEnd().velocityMPS() < 0.1);
  }

  private final class Follower implements DriveAction {
    private final String name;
    private final Supplier<Path> source;
    private final boolean auto;
    private final boolean stopsAtEnd;
    private final Timer total = new Timer();
    private final Timer nearEnd = new Timer();
    private FollowPath follower;

    Follower(String name, Supplier<Path> source, boolean auto, boolean stopsAtEnd) {
      this.name = name;
      this.source = source;
      this.auto = auto;
      this.stopsAtEnd = stopsAtEnd;
    }

    @Override
    public String name() {
      return name;
    }

    @Override
    public void start() {
      flip = auto && AllianceColor.isRed();
      followingAuto = auto;
      var speed = drive.getRobotVelocity();
      if (Math.hypot(speed.vxMetersPerSecond, speed.vyMetersPerSecond) < 0.3) lastRequest = 0;
      follower = builder.build(source.get());
      follower.initialize();
      total.restart();
      nearEnd.stop();
      nearEnd.reset();
    }

    @Override
    public void update() {
      follower.execute();
      if (follower.getRemainingPathDistanceMeters() < Constants.BLine.NEAR_END_METERS) {
        nearEnd.start();
      } else {
        nearEnd.stop();
        nearEnd.reset();
      }
    }

    @Override
    public boolean done() {
      // BLine itself never gives up. Wheel friction can hold the robot just outside the end tolerance.
      return follower.isFinished() || nearEnd.hasElapsed(Constants.BLine.END_TIMEOUT_SECONDS)
          || total.hasElapsed(Constants.BLine.TIMEOUT_SECONDS);
    }

    @Override
    public void end(boolean interrupted) {
      keepRolling = !stopsAtEnd || (interrupted && !auto);
      follower.end(interrupted); // always asks for zero speed
      if (!keepRolling) {
        lastRequest = 0;
        swerveDrive.setChassisSpeeds(new ChassisSpeeds());
      }
      keepRolling = false;
      if (auto) followingAuto = false;
    }
  }

  private void send(ChassisSpeeds speeds) {
    if (keepRolling) return;
    var heading = followingAuto ? drive.control().pathAimHeading() : Optional.<Rotation2d>empty();
    if (heading.isPresent()) {
      // Auto Aim turns the robot; BLine keeps the translation. Done here and not with BLine's own
      // rotation override, which is one global switch that would outlive a cancelled auto.
      double error = heading.get().minus(drive.getHeading()).getRadians();
      double limit = Constants.BLine.MAX_AIM_TURN_RATE;
      speeds = new ChassisSpeeds(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond,
          MathUtil.clamp(Constants.BLine.ROTATION_KP * error, -limit, limit));
    }
    output(speeds);
  }

  /** Drives at these robot relative speeds. A planned route also steers clear of obstacles, as a safety net. */
  private void output(ChassisSpeeds speeds) {
    speeds = speedUpGently(speeds);
    speeds = Traffic.giveWay(speeds, drive.getPose());
    if (!followingAuto) {
      speeds = avoid(speeds);
    }
    Logger.recordOutput("Drive/RobotRelativeRequest", speeds);
    swerveDrive.setChassisSpeeds(speeds);
  }

  /**
   * BLine's acceleration limit also has to cover steering, so it is set higher than the wheels can grip when
   * launching. This limits only how fast the speed rises; turning and braking are left alone.
   */
  private ChassisSpeeds speedUpGently(ChassisSpeeds speeds) {
    double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    double allowed = lastRequest + Constants.BLine.SPEED_UP_MPS2 * 0.02;
    lastRequest = Math.min(speed, allowed);
    if (speed <= allowed) return speeds;
    double scale = allowed / speed;
    return new ChassisSpeeds(speeds.vxMetersPerSecond * scale, speeds.vyMetersPerSecond * scale,
        speeds.omegaRadiansPerSecond);
  }

  private ChassisSpeeds avoid(ChassisSpeeds robotRelative) {
    Pose2d pose = drive.getPose();
    ChassisSpeeds field = ChassisSpeeds.fromRobotRelativeSpeeds(robotRelative, pose.getRotation());
    // Judge the obstacles by what the robot will actually do.
    Translation2d wanted = new Translation2d(field.vxMetersPerSecond, field.vyMetersPerSecond);
    double top = swerveDrive.getMaximumChassisVelocity();
    if (wanted.getNorm() > top) {
      wanted = wanted.times(top / wanted.getNorm());
    }
    var safe = AvoidObstacles.adjust(pose,
        new ChassisSpeeds(wanted.getX(), wanted.getY(), field.omegaRadiansPerSecond),
        drive.getFieldVelocity());
    return ChassisSpeeds.fromFieldRelativeSpeeds(safe, pose.getRotation());
  }
}
