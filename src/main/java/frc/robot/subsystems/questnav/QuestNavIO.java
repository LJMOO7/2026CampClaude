package frc.robot.subsystems.questnav;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation2d;
import org.littletonrobotics.junction.AutoLog;

/** Raw headset frames and status used to make pose-fusion decisions. */
interface QuestNavIO {
  @AutoLog
  class QuestNavIOInputs {
    public boolean connected;
    public boolean tracking;
    public boolean useForPose;
    public int batteryPercent = -1;
    public int alignment;
    public boolean seeingTag;
    /** Whether the headset sees a tag isn't known yet: its log hasn't been read once since the code started. */
    public boolean tagStatusPending;
    public double tagDistanceMeters;
    /** How many times a tag has been read, and where on the field the newest one put the headset itself. */
    public int tagReadings;
    public Translation2d tagPosition = QuestNavWebStatus.NO_POSITION;
    public double latencyMilliseconds;
    /** Added to the headset's times, which are off when its first message after connecting was slow. */
    public double clockCorrectionMilliseconds;
    public Pose3d[] poses = new Pose3d[0];
    public double[] timestamps = new double[0];
    public boolean[] trackingFrames = new boolean[0];
  }

  default void updateInputs(QuestNavIOInputs inputs) {}

  default void setPose(Pose3d pose) {}
}
