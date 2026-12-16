// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import swervelib.math.Matter;

public final class Constants {

  /** 2026 REBUILT field (WPILib field coordinates: blue alliance wall at x = 0). */
  public static final class Field {
    public static final double LENGTH = 16.541; // meters, wall to wall
    public static final double WIDTH = 8.069; // meters, wall to wall
    // Hub centers: the middle of each hub's 8 AprilTags (blue tags 18-21 and 24-27,
    // red tags 2-5 and 8-11) in WPILib's 2026-rebuilt-welded field layout.
    public static final Translation2d BLUE_HUB = new Translation2d(4.6255, 4.0345);
    public static final Translation2d RED_HUB = new Translation2d(11.9155, 4.0345);
    // Alliance zone depth from your own alliance wall, in meters. Set to the hub's near
    // face (blue tags 25/26 at x = 4.022). CHECK against the game manual's ALLIANCE ZONE.
    public static final double ALLIANCE_ZONE_DEPTH = 4.022;
  }

  // Robot size with bumpers, in meters (front to back, side to side). Used to tell when
  // any part of the robot is still in the alliance zone. 0.85 m matches the Elastic field
  // widget; MEASURE the real robot and update these.
  public static final double ROBOT_LENGTH_WITH_BUMPERS = 0.85;
  public static final double ROBOT_WIDTH_WITH_BUMPERS = 0.85;

  /** Auto aim at the hub (hold right trigger in your alliance zone). */
  /**
   * Stopping the robot from turning itself (auto aim, D-pad down quick turn) into
   * something in the way: if it asks to turn at least MIN_TURN_DEG_PER_S but the gyro
   * shows it turning less than FRACTION of that for SECONDS, it stops turning.
   */
  public static final class Blocked {
    // Tuned in sim (AimTuningTest.blockedWhileDrivingFullSpeed and the other blocked tests):
    // no false alarms in quick turns or aiming, standing still or driving at full speed
    // (keyboard WASD always is), and a pinned turn is stopped within about 0.28 s.
    // Raising MIN_TURN_DEG_PER_S or SECONDS, or lowering FRACTION, makes it slower to react.
    public static final double MIN_TURN_DEG_PER_S = 30;
    public static final double FRACTION = 0.25;
    public static final double SECONDS = 0.2;
    // How quickly the robot normally follows a turn command (seconds): the turn rate it
    // should reach is the command smoothed over this long. Driving fast leaves less of the
    // wheels' speed for turning, and the check expects that slower turn (see
    // RobotContainer.possibleTurnRate), so it keeps working at any driving speed.
    public static final double RESPONSE_SECONDS = 0.15;
    // While the robot's speed is more than SPEED_CHANGE_GAP (m/s) from the speed the driver
    // asks for and changing faster than SPEED_CHANGE_ACCEL (m/s^2), it's busy speeding up,
    // braking or reversing and can barely turn, so the check waits. Driving side to side
    // across the zone with auto aim set it off without this. Pinned, the speed doesn't
    // change, so it's still caught.
    public static final double SPEED_CHANGE_GAP = 1.0;
    public static final double SPEED_CHANGE_ACCEL = 3.0;
  }

  public static final class Aim {
    // Aim from where the robot will be this far in the future (seconds), based on its
    // current velocity. Just covers the delay in turning; the robot also turns at the rate
    // the hub's direction is changing, so it doesn't need more. Bigger values point it
    // ahead of the hub on purpose (0.3 was ~10-20 deg off while driving). Tuned in sim
    // (AimTuningTest): 0.05 stays within ~1 deg of the hub while driving.
    public static final double LOOKAHEAD_SECONDS = 0.05;
    // Tuned in the physics sim (AimTuningTest): settles 0.4 s after stopping, no swing past.
    // Turn rate (rad/s) per radian of aim error. Higher turns harder; too high swings past.
    public static final double KP = 8.3;
    // About how long (seconds) the robot takes to reach a new requested speed. Used to
    // predict stopping and starting.
    public static final double SPEED_CHANGE_SECONDS = 0.1;
    // Damping: slows the turn as it closes in on the target so it doesn't swing past.
    // Raise it if the robot swings past the hub; too high makes aiming sluggish. Uses the
    // gyro's turn rate (0.7 re-tuned in sim for that; it was 1.0 on the wheel encoders).
    public static final double KD = 0.6;
    // Near the target, turn at least this fast (deg/s) until it will stop within
    // SETTLE_DEGREES: slower turns are ignored by the swerve modules, which left aim up to
    // about 1 degree off. Same minimum as the quick turn (QUICK_TURN_MIN_DEGREES_PER_SECOND).
    public static final double MIN_TURN_DEG_PER_S = 15;
    public static final double SETTLE_DEGREES = 1.7;
  }

  public static final double ROBOT_MASS = (148 - 20.3) * 0.453592; // 32lbs * kg per pound
  public static final Matter CHASSIS = new Matter(new Translation3d(0, 0, Units.inchesToMeters(8)), ROBOT_MASS);
  public static final double LOOP_TIME = 0.13; // s, 20ms + 110ms sprk max velocity lag
  public static final double MAX_SPEED = Units.feetToMeters(15);
  // D-pad down: a second press within this many seconds of the first is a double press
  // (turn clockwise). A single press waits this long before turning counterclockwise.
  // Longer than the left trigger's double-tap: D-pad presses are slower.
  public static final double QUICK_TURN_DOUBLE_PRESS_SECONDS = 0.3;
  // D-pad down quick turn: turns until within QUICK_TURN_SETTLE_DEGREES of its target,
  // then holds still, and only corrects again if pushed more than QUICK_TURN_HOLD_DEGREES off.
  public static final double QUICK_TURN_SETTLE_DEGREES = 1;
  public static final double QUICK_TURN_HOLD_DEGREES = 0.5;
  // After the quick turn stops asking to turn, the robot keeps turning for about this many
  // seconds' worth of its current rate (motor lag). It stops asking this early, so it ends
  // on the target instead of coasting past it.
  public static final double QUICK_TURN_COAST_SECONDS = 0.07;
  // Slowest the quick turn corrects near its target; slower than about 8 deg/s the swerve
  // modules don't move at all (YAGSL ignores module speeds under 1% of max).
  public static final double QUICK_TURN_MIN_DEGREES_PER_SECOND = 15;
  // Quick turn: turn rate (rad/s) = the smaller of sqrt(2 * DECEL * error) and
  // KP * error (error in rad), minus KD * measured turn rate. Tuned in sim
  // (AimTuningTest.quickTurnSweep): no swinging past, and it ends within
  // QUICK_TURN_SETTLE_DEGREES of the target.
  // DECEL is high enough that it doesn't limit anything; lower it if the real robot
  // swings past.
  public static final double QUICK_TURN_KP = 5.56;
  public static final double QUICK_TURN_KD = 0.45;
  public static final double QUICK_TURN_DECEL = 900.0; // rad/s^2
  // Hold driver A (reset gyro) this long (seconds) to also move to your alliance's origin
  // corner.
  public static final double RESET_POSE_HOLD_SECONDS = 0.6;
  // Sim only: hold driver X this long (seconds) to remove all fake vision readings.
  public static final double FAKE_VISION_CLEAR_HOLD_SECONDS = 0.6;
  // Driver D-pad left/right lowers/raises the current mode's top speed by this much
  // (ft/s). Fast mode: MIN_TOP_SPEED to MAX_SPEED. Slow mode: MIN_SLOW_SPEED to the
  // fast speed.
  public static final double TOP_SPEED_STEP_FEET = 1;
  public static final double MIN_TOP_SPEED = Units.feetToMeters(3);
  public static final double MIN_SLOW_SPEED = Units.feetToMeters(1);
  // Holding D-pad left/right: wait this long (seconds), then step every
  // TOP_SPEED_REPEAT_SECONDS until released.
  public static final double TOP_SPEED_REPEAT_DELAY = 0.4;
  public static final double TOP_SPEED_REPEAT_SECONDS = 0.1;
  // Maximum speed of the robot in meters per second, used to limit acceleration.

  // public static final class AutonConstants
  // {
  //
  // public static final PIDConstants TRANSLATION_PID = new PIDConstants(0.7, 0,
  // 0);
  // public static final PIDConstants ANGLE_PID = new PIDConstants(0.4, 0, 0.01);
  // }

  public static final class DrivebaseConstants {

    // Hold time on motor brakes when disabled
    public static final double WHEEL_LOCK_TIME = 10; // seconds
  }

  public static class OperatorConstants {

    public static final double DEADBAND = 0.1;
    public static final double LEFT_Y_DEADBAND = 0.1;
    public static final double RIGHT_X_DEADBAND = 0.1;
    public static final double TURN_CONSTANT = 6;
  }

  public class TrapDoor {
    public static final int motorCanId = 6;
    public static final double kArmKp = 1.0;
    public static final double kArmKi = 0;
    public static final double kArmKd = 0.3;
    public static final double kArmEncoderGearing = 1.0;
    public static final double kArmKs = 0;
    public static final double kArmCos = 0;
    public static final double kArmKv = 0.0;
    public static final double kArmMaxSpeed = 10;
    public static final double kArmMaxAcceleration = 15;
    public static final double kArmMaxError = Units.degreesToRotations(180);
    public static final double kDefaultArmKp = 50.0;
    public static final double kArmMass = 8.0; // Kilograms
    public static final double kArmLength = Units.inchesToMeters(30);
    public static final double kMinAngleRads = Units.degreesToRadians(-15);
    public static final double kMaxAngleRads = Units.degreesToRadians(100);
    public static final double kArmReduction = 64.0;
    public static final double kArmEncoderDistPerPulse = 2.0 * Math.PI / 4096;
    public static final String kArmPKey = "ArmP";
    public static final double kClosedPosition = 0.0;
    public static final double kOpenPosition = -0.167; // rotations, about -60 degrees
    // Agitate (driver left bumper): swing between open and this
    // position, about 46 degrees back toward closed, to shake loose a stuck item. Was
    // -0.125 (-45 degrees), a 15 degree swing, which barely moved it.
    public static final double kAgitatePosition = -0.04; // rotations, about -14 degrees
    // Time at each end of the swing, in seconds, including the trip there: a 46 degree
    // swing takes about 0.18 s at kArmMaxAcceleration, so this leaves a short pause.
    public static final double kAgitateSeconds = 0.25;
    // Left trigger opens the trapdoor as far as it's pressed: pressed past
    // kTriggerDeadband counts as pressed (barely open), fully pressed = kOpenPosition.
    // Below kTriggerDeadband counts as released (closed), so a resting trigger that
    // reads a little above 0 doesn't open it.
    public static final double kTriggerDeadband = 0.1;
    // A new trigger position is sent to the motor only once the setpoint would move
    // more than this (rotations, about 0.7 degrees), so trigger noise doesn't flood CAN.
    public static final double kTriggerSetpointStep = 0.002;
  }

  /**
   * 12V addressable LED strip (WS2815 / WS2811 style) driven straight from the roboRIO:
   * 12V and ground from the REV PDH, data wire into a roboRIO PWM port.
   */
  public static final class LEDs {
    // CHANGE ME if needed: the roboRIO PWM port the strip's data wire is plugged into (0-9).
    // Nothing else in this code uses PWM.
    public static final int PWM_PORT = 1;
    // CHANGE ME: how many pixels are on the strip. On many 12V WS2811 strips one chip lights
    // a group of 3 LEDs, so count the chips (or groups), not single LEDs.
    public static final int LENGTH = 60;
    // CHANGE ME if colors look wrong (red shows as green, etc.): most WS2811/WS2815 strips
    // are GRB, some are RGB.
    public static final edu.wpi.first.wpilibj.AddressableLED.ColorOrder COLOR_ORDER =
        edu.wpi.first.wpilibj.AddressableLED.ColorOrder.kGRB;
    // 0.0-1.0. Full brightness on a long 12V strip draws a lot of current and is blinding.
    public static final double BRIGHTNESS = 0.5;
    // Shown when nothing else asks for the LEDs.
    public static final frc.robot.subsystems.leds.LEDEffect DEFAULT_EFFECT =
        frc.robot.subsystems.leds.LEDEffect.ORANGE;
    // How long the blocked-turn strobe shows, in seconds (the dashboard flag and alert last 5 s).
    public static final double TURN_BLOCKED_SECONDS = 2.0;
  }

  /**
   * QuestNav: a Meta Quest headset on the robot that tracks the robot's position on the
   * field. See https://questnav.gg/docs/getting-started/quick-start.
   */
  public static final class QuestNav {
    // CHANGE ME: where the headset sits on the robot, measured from the robot's center at
    // floor level. X forward, Y left, Z up, in meters. The rotation is which way the
    // headset faces (yaw 0 = facing the robot's front). These numbers are the quick start
    // guide's example, not this robot's: measure the real mount before turning on
    // USE_FOR_POSE.
    public static final Transform3d ROBOT_TO_QUEST =
        new Transform3d(0.3, 0.0, 0.5, new Rotation3d(0, 0, Units.degreesToRadians(0)));
    // How much the pose estimate trusts the headset (smaller = trusted more): x and y in
    // meters, heading in radians. The wheel + Pigeon odometry is about 0.1 for each, so:
    // - while AprilTags are holding the headset to the field it is trusted more than the
    //   wheels for position (the QuestNav docs' 2 cm), but never for heading (the Pigeon's is);
    // - the rest of the time (its own tracking after the tags initialized it) it is trusted
    //   less than the wheels and the Pigeon, so it only nudges the pose.
    public static final double STD_DEV_XY_TAG = 0.02;
    public static final double STD_DEV_XY_TRACKING = 0.5;
    public static final double STD_DEV_HEADING_TAG = Units.degreesToRadians(20);
    public static final double STD_DEV_HEADING_TRACKING = Units.degreesToRadians(60);
    // The headset's own MJPEG video (its QuestNav web page is http://10.12.8.200:5801). Shown as
    // the "QuestNav" camera on the dashboard. Change the IP if the headset's address changes;
    // empty = no camera.
    public static final String CAMERA_STREAM_URL = "http://10.12.8.200:5801/video";
    // Whether headset readings correct the robot's pose. Starts off so a wrong mount
    // measurement can't throw off driving; it can also be turned on from the dashboard
    // (QuestNav/Use For Pose) without redeploying.
    public static final boolean USE_FOR_POSE = false;
    // After the code tells the headset where it is, readings sent before the headset
    // caught up are ignored for this long (seconds).
    // If the headset is gone this long (seconds) it has probably rebooted and lost the field,
    // so it must be aligned by AprilTags again before its pose is used.
    public static final double REINITIALIZE_AFTER_SECONDS = 3.0;
    public static final double RESET_SETTLE_SECONDS = 0.25;
    // A reading this far (meters) outside the field walls is ignored as bad.
    public static final double FIELD_MARGIN = 0.25;
    // A warning is shown at or below this headset battery level (percent).
    public static final int LOW_BATTERY_PERCENT = 20;
  }
}
