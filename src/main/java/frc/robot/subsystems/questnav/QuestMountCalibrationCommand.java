package frc.robot.subsystems.questnav;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import java.util.ArrayList;
import java.util.List;

/**
 * Measures where the headset sits on the robot (the X and Y of Constants.QuestNav.ROBOT_TO_QUEST):
 * spins the robot in place for a bit over one turn, records the headset's own poses, and fits the
 * circle they trace (see {@link QuestMountCalibration}). The answer goes to the dashboard's
 * QuestNav tab; copy it into Constants by hand. The robot turns on its own, so the dashboard
 * button runs this in Test mode only (see RobotContainer).
 */
public class QuestMountCalibrationCommand extends Command {
  public static final String STATUS_KEY = "QuestNav/Calibration Status";
  static final String SPIN_KEY = "QuestNav/Mount Spin (deg)";

  private final QuestNavSubsystem questNav;
  private final SwerveSubsystem drivebase;

  private final List<Pose2d> samples = new ArrayList<>();
  private final List<Rotation3d> tilts = new ArrayList<>();
  private double lastSampleTime;
  private Pose2d previous;
  private double spunRadians;
  private double startTime;
  private String failure; // why the spin can't be used, or null

  public QuestMountCalibrationCommand(QuestNavSubsystem questNav, SwerveSubsystem drivebase) {
    this.questNav = questNav;
    this.drivebase = drivebase;
    addRequirements(drivebase);
    setName("Calibrate Mount");
    SmartDashboard.putString(STATUS_KEY,
        "In Test mode (enabled, 1 m clear all around), press Calibrate Mount. The robot spins in place.");
    publishResult(null);
    SmartDashboard.putNumber(SPIN_KEY, 0);
  }

  @Override
  public void initialize() {
    samples.clear();
    tilts.clear();
    previous = null;
    spunRadians = 0;
    SmartDashboard.putNumber(SPIN_KEY, 0);
    failure = null;
    lastSampleTime = Double.NEGATIVE_INFINITY;
    startTime = Timer.getFPGATimestamp();
    if (!questNav.isConnected() || !questNav.isTracking()) {
      failure = "the headset isn't connected and tracking";
    } else {
      SmartDashboard.putString(STATUS_KEY, "Spinning... keep clear of the robot.");
    }
  }

  @Override
  public void execute() {
    if (failure != null) {
      return;
    }
    drivebase.drive(new ChassisSpeeds(0, 0,
        Units.degreesToRadians(Constants.QuestNav.CALIBRATION_SPIN_DEG_PER_SEC)));

    Pose2d pose = questNav.getLastQuestPose();
    double time = questNav.getLastQuestPoseTime();
    if (pose == null || time <= lastSampleTime) {
      return; // no new reading yet
    }
    lastSampleTime = time;
    if (previous != null) {
      double step = pose.getTranslation().getDistance(previous.getTranslation());
      if (step > Constants.QuestNav.CALIBRATION_MAX_STEP_METERS) {
        failure = String.format("the headset's position jumped %.2f m (AprilTags re-aligned it?)", step);
        return;
      }
      spunRadians += MathUtil.angleModulus(pose.getRotation().minus(previous.getRotation()).getRadians());
    }
    previous = pose;
    samples.add(pose);
    if (questNav.getLastQuestRotation() != null) {
      tilts.add(questNav.getLastQuestRotation());
    }
    SmartDashboard.putNumber(SPIN_KEY, Math.round(Math.abs(Units.radiansToDegrees(spunRadians))));
  }

  @Override
  public boolean isFinished() {
    return failure != null
        || Math.abs(spunRadians) >= Constants.QuestNav.CALIBRATION_TURNS * 2 * Math.PI
        || Timer.getFPGATimestamp() - startTime > Constants.QuestNav.CALIBRATION_TIMEOUT_SECONDS;
  }

  @Override
  public void end(boolean interrupted) {
    drivebase.drive(new ChassisSpeeds());
    if (interrupted) {
      report("Calibration stopped before it finished.", null, null);
      return;
    }
    if (failure != null) {
      report("Calibration failed: " + failure + ". Try again.", null, null);
      return;
    }
    QuestMountCalibration.Result result = QuestMountCalibration.fit(samples);
    if (result == null || Math.abs(spunRadians) < Constants.QuestNav.CALIBRATION_TURNS * 2 * Math.PI) {
      report("Calibration failed: the robot didn't turn enough or the headset sent too few readings. Try again.",
          null, null);
    } else if (result.maxGapDegrees() > Constants.QuestNav.CALIBRATION_MAX_GAP_DEGREES) {
      report(String.format("Calibration failed: the headset's heading skipped a %.0f deg stretch. Try again.",
          result.maxGapDegrees()), null, null);
    } else {
      report(summary(result), result, tilts.isEmpty() ? null : QuestMountCalibration.meanTilt(tilts));
    }
  }

  static String summary(QuestMountCalibration.Result r) {
    String advice = r.rmsMeters() > Constants.QuestNav.CALIBRATION_MAX_RMS_METERS
        ? " POOR FIT (the readings don't make a clean circle): re-run before using this."
        : " Copy X, Y, roll and pitch into Constants.QuestNav.ROBOT_TO_QUEST (the headset is assumed to face straight forward).";
    return String.format("Headset is %.3f m (%.1f in) forward and %.3f m (%.1f in) left of the robot's center;"
        + " fit error %.1f mm over %d readings.%s",
        r.xMeters(), Units.metersToInches(r.xMeters()), r.yMeters(), Units.metersToInches(r.yMeters()),
        r.rmsMeters() * 1000, r.samples(), advice);
  }

  private void report(String text, QuestMountCalibration.Result result, QuestMountCalibration.Tilt tilt) {
    SmartDashboard.putString(STATUS_KEY, text);
    if (tilt != null) {
      System.out.printf("[QuestNav] Mount tilt: roll %.2f deg, pitch %.2f deg%n",
          Units.radiansToDegrees(tilt.rollRadians()), Units.radiansToDegrees(tilt.pitchRadians()));
    }
    System.out.println("[QuestNav] " + text);
    publishResult(result);
    SmartDashboard.putNumber("QuestNav/Mount Roll (deg)", tilt == null ? 0 : Units.radiansToDegrees(tilt.rollRadians()));
    SmartDashboard.putNumber("QuestNav/Mount Pitch (deg)", tilt == null ? 0 : Units.radiansToDegrees(tilt.pitchRadians()));
  }

  private static void publishResult(QuestMountCalibration.Result r) {
    SmartDashboard.putNumber("QuestNav/Mount X (m)", r == null ? 0 : r.xMeters());
    SmartDashboard.putNumber("QuestNav/Mount Y (m)", r == null ? 0 : r.yMeters());
    SmartDashboard.putNumber("QuestNav/Mount X (in)", r == null ? 0 : Units.metersToInches(r.xMeters()));
    SmartDashboard.putNumber("QuestNav/Mount Y (in)", r == null ? 0 : Units.metersToInches(r.yMeters()));
    SmartDashboard.putNumber("QuestNav/Mount Fit Error (mm)", r == null ? 0 : r.rmsMeters() * 1000);
  }
}
