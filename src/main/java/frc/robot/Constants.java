// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import frc.robot.field.FieldGame;
import swervelib.math.Matter;

public final class Constants {

  /** 2026 REBUILT field (WPILib field coordinates: blue alliance wall at x = 0). */
  public static final class Field {
    public static final double LENGTH = 16.541; // meters, wall to wall
    public static final double WIDTH = 8.069; // meters, wall to wall
    /**
     * The Crescendo stage's three steel legs on each side, as maple-sim places them: {x, y,
     * degrees}, each a square of STAGE_LEG_SIZE metres. Crescendo only: the sim, the route grid and
     * obstacle avoidance treat them as solid.
     */
    public static final double[][] STAGE_LEGS = {
        {3.4, 4.1, 0}, {5.62, 2.82, 30}, {5.62, 5.38, 60},
        {13.14, 4.1, 0}, {10.92, 2.82, 60}, {10.92, 5.38, 30}};
    public static final double STAGE_LEG_SIZE = 0.55; // the grey square pad at the end of each beam
    // Hub centers: the middle of each hub's 8 AprilTags (blue tags 18-21 and 24-27,
    // red tags 2-5 and 8-11) in WPILib's 2026-rebuilt-welded field layout.
    public static final Translation2d BLUE_HUB = new Translation2d(4.6255, 4.0345);
    public static final Translation2d RED_HUB = new Translation2d(11.9155, 4.0345);
    // Alliance zone depth from your own alliance wall, in meters. Set to the hub's near
    // face (blue tags 25/26 at x = 4.022). CHECK against the game manual's ALLIANCE ZONE.
    public static final double ALLIANCE_ZONE_DEPTH = 4.022;
  }

  /**
   * How far off the path's first point an auto may start and still just run (it then pulls
   * itself back onto the path as it goes). Farther off, it drives to the start first.
   */
  /** Active obstacle avoidance while driving to an auto's start (see AvoidObstacles). */
  public static final class Avoid {
    /** Bumpered robot is 0.85 m square: half a side plus a little room. */
    public static final double ROBOT_RADIUS_METERS = 0.46;
    /** How hard the robot can brake, m/s^2 (less than it can do, to leave margin). */
    public static final double BRAKE_DECEL = 5.0;
    /** Ignore obstacles farther than this beyond the robot's radius. */
    public static final double LOOK_RANGE_METERS = 3.0;
    public static final double MAX_PUSH_OUT_MPS = 1.0;
  }

  /** The last stretch onto a picked point or an auto path's start (see subsystems/drive/FinalApproach). */
  public static final class FinalApproach {
    /** Speed asked for per metre from the target (1/s). Lower it first if the robot swings past the point. */
    public static final double DRIVE_KP = 4.625;
    /**
     * How long the robot keeps rolling at its present speed after being asked to stop. Too low and it swings past
     * the point; too high and it creeps up to it.
     */
    public static final double COAST_SECONDS = 0.18;
    /** Takes over from the path this close to the point, once only a straight line is left. */
    public static final double TAKEOVER_METERS = 0.6;
    /** Never faster than it can stop from at this deceleration (m/s^2). */
    public static final double BRAKE_ACCEL = 2.2;
    /** 1987's gain. At 8.5, 0.3 V of wheel friction left the robot 2 degrees off (FinalApproachTest). */
    public static final double TURN_KP = 12;
    public static final double MAX_TURN_RATE = Units.degreesToRadians(360); // rad/s
    public static final double MAX_TURN_ACCEL = 8.0; // rad/s^2
    /** Arrived: this close, this square and this still, for this long. */
    public static final double POSITION_TOLERANCE_METERS = 0.036;
    public static final double HEADING_TOLERANCE_DEGREES = 1.5;
    public static final double STILL_MPS = 0.12;
    public static final double HOLD_SECONDS = 0.06;
    /** After this long, take the older, looser arrival check: wheel friction can stop the robot just short. */
    public static final double TIMEOUT_SECONDS = 1.5;
  }

  public static final class AutoStart {
    /**
     * Extra room beyond the (heading-rotated) bumpers that a driver's point trip plans with. The
     * route grid is already padded round every wall and field element, so this stays zero:
     * more would shut the trench lanes and tower pockets, which a driver must be able to pick.
     */
    /** Speed and acceleration limits for a driver's trip to a picked point (see RouteDrive.plan). */
    public static final double POINT_MAX_SPEED = 4.3;
    public static final double POINT_MAX_ACCEL = 2.2;
    public static final double POINT_MARGIN_METERS = 0.0;
    /** Match the path planner's minimum clearance at a picked destination. */
    public static final double POINT_MIN_GAP_METERS = 0.0;
    public static final double MARGIN_METERS = 0.5;
    public static final double MARGIN_DEGREES = 20;
    /**
     * Farther off than this is treated as a wrong pose (not a wrongly placed robot): the pose
     * is reset to the start instead of driving across the field. Ignored in test mode.
     */
    public static final double MAX_CORRECTION_METERS = 3.0;
    /**
     * The correction drives to a point this far before the start, along the path's first
     * heading, and goes through the start at JOIN_SPEED, so the auto carries on without a stop.
     */
    /** How far before and after a corner the route starts to curve. */
    public static final double CORNER_METERS = 1.0;
    /**
     * The tower's uprights as thin walls (x1, y1, x2, y2), as the sim has them. The grid draws
     * the whole tower as one block, but a robot beside an upright can only leave along it.
     */
    public static final double[][] TOWER_UPRIGHTS = new double[][] {
      {1.05, 3.306, 1.05, 4.206},
      {15.48, 3.882, 15.48, 4.782}
    };

    /** Leaving an obstacle, stay at least this far from an upright. */
    public static final double UPRIGHT_CLEARANCE_METERS = 0.2;

    /** Gives up on the drive to the start after this long. */
    public static final double MAX_DRIVE_SECONDS = 12;
    public static final double LEAD_IN_METERS = 2.0;
    /** Sideways acceleration the robot may use going round a turn, and the slowest it goes. */
    public static final double TURN_ACCEL = 6.0;
    public static final double MIN_TURN_SPEED_MPS = 1.5;
    /**
     * The bumps (ramps) either side of each hub, {x min, y min, x max, y max}. A route is free to
     * cross one when that is the shortest way; BUMP_COST is extra cost per metre on one (0: the first search ignores bumps; a second search with BOTH_BUMPS_COST then goes round them when that is under BUMP_DETOUR_RATIO times longer).
     */
    public static final double[][] BUMPS = new double[][] {
        {4.03, 1.6, 5.22, 3.4}, {4.03, 4.65, 5.22, 6.45},
        {11.32, 1.6, 12.51, 3.4}, {11.32, 4.65, 12.51, 6.45}};
    /** The bumps on the current field (none off Rebuilt). */
    public static double[][] bumps() {
      return FieldGame.rebuilt() ? BUMPS : new double[0][];
    }

    /** The tower uprights on the current field (none off Rebuilt). */
    public static double[][] towerUprights() {
      return FieldGame.rebuilt() ? TOWER_UPRIGHTS : new double[0][];
    }

    public static final double BUMP_COST = 0.0;
    /** A route round the bumps wins over one across them unless it is this many times longer. */
    public static double BUMP_DETOUR_RATIO = 1.0;
    /** Same, when the start and the target are both in a trench lane (y under the low bumps or over the high ones). */
    public static double BUMP_DETOUR_RATIO_LANE = 1.0;
    /** Extra cost per metre in a trench when the start and the target do not both line up with it (fitted to driver answers: about +3 m). */
    public static double TRENCH_COST = 2.5;
    /** Extra cost per metre on a bump on the far side of the field's middle from the straight line (fitted to driver answers). */
    public static double WRONG_SIDE_BUMP_COST = 6.0;
    public static final double FIELD_MID_Y = 4.03;
    /** The yellow squaring zone: the bot must be square to the field inside it. Trench: this far past each bump's x range. */
    public static final double TRENCH_ZONE_MARGIN_METERS = 0.4;
    /** The yellow squaring zone at a tower: a rectangle from the wall to the upright (plus this much past it), this much wider than the hitbox at each end. */
    public static final double TOWER_ZONE_METERS = 1.2, TOWER_ZONE_PAST_METERS = 0.0;
    /** Top edge of the field, for drawing the zone. */
    public static final double FIELD_MAX_Y = 8.07;
    public static final double FIELD_MAX_X = 16.541;
    public static final double TRENCH_LANE_MAX_Y = 1.6;
    public static final double TRENCH_LANE_MIN_Y_HIGH = 6.45;
    /** Extra cost per metre on a bump when the cheapest route would cross two bumps: it goes round one. */
    public static final double BOTH_BUMPS_COST = 4.0;
    /** A route that goes round a bump to use another must be this much shorter to be taken. */
    public static final double BUMP_SWITCH_MARGIN_METERS = 0.5;
    /** The middle of the field, side to side: which half of the field a robot or a bump is in. */
    public static final double FIELD_MIDDLE_Y = 4.03;
    /** Using a bump on the far side of the field from the robot costs this much extra (m). */
    public static final double FAR_SIDE_BUMP_PENALTY_METERS = 1.5;
    /** The last stretch before the start that stays dead straight (the start's lane). */
    public static final double STRAIGHT_IN_METERS = 1.0;
    /** The path never turns faster than this (about 65 degrees in 0.4 s). */
    public static final double MAX_TURN_RATE_RAD_PER_S = 2.8;
    /** Smoothing passes, the room (grid cells) a bend keeps from obstacles, and the point spacing. */
    public static final int RELAX_ROUNDS = 80;
    public static final int ARC_ROOM_CELLS = 4;
    public static final double WAYPOINT_SPACING_METERS = 0.5;
    /** A clear drive shorter than this to a start the robot is ahead of or beside goes straight there and stops. */
    /** Going straight to the start and stopping on it costs about this much extra, in metres of driving. */
    public static final double STOP_PENALTY_METERS = 2.0;
    /** A turn of more than this over a metre of route costs this many metres a degree over. */
    public static final double SHARP_FREE_DEGREES = 80;
    public static final double SHARP_METERS_PER_DEGREE = 0.08;
    public static final double SHORT_DRIVE_METERS = 3.0;
    /** Cells of open ground (0.3 m each) round a start and its lead-in for it to count as in the open. */
    public static final int OPEN_START_CELLS = 5;
    /** How far past the lead-in, and out to the side, the turn round to come back at the start swings. */
    public static final double SWING_BACK_METERS = 1.5;
    public static final double SWING_SIDE_METERS = 2.0;
    public static final double JOIN_SPEED_MPS = 3.8; // up to the path's top speed
    /** The part of the path just past the start that the drive to the start stays out of. */
    public static final double KEEP_OUT_NEAR_METERS = 0.2;
    public static final double KEEP_OUT_FAR_METERS = 1.8;
    public static final double KEEP_OUT_HALF_WIDTH_METERS = 0.7;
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
  public static final double QUICK_TURN_DOUBLE_PRESS_SECONDS = 0.3;
  // D-pad down quick turn: turns until it stops within QUICK_TURN_SETTLE_DEGREES of its target,
  // then holds still, and only corrects again if pushed more than QUICK_TURN_HOLD_DEGREES off.
  // Keep HOLD larger than SETTLE, or the robot twitches where it lands: stopping, then
  // correcting, over and over.
  public static final double QUICK_TURN_SETTLE_DEGREES = 1;
  public static final double QUICK_TURN_HOLD_DEGREES = 1.5;
  // After the quick turn stops asking to turn, the robot keeps turning for about this many
  // seconds' worth of its current rate (motor lag). It stops asking this early, so it ends
  // on the target instead of coasting past it.
  public static final double QUICK_TURN_COAST_SECONDS = 0.07;
  // Slowest the quick turn corrects near its target; slower than about 8 deg/s the swerve
  // modules don't move at all (YAGSL ignores module speeds under 1% of max).
  public static final double QUICK_TURN_MIN_DEGREES_PER_SECOND = 15;
  // Asking for 15 deg/s gives the drive motors only about 0.25 V, which wheel friction can use up,
  // so the real robot crept or stalled just short of its target. While it turns slower than
  // MIN_DEGREES_PER_SECOND near the target, the push grows: by STALL_GAIN deg/s, each second, per
  // deg/s it is too slow. MAX_PUSH stays under Blocked.MIN_TURN_DEG_PER_S, so this push alone
  // can't look like a blocked turn.
  public static final double QUICK_TURN_STALL_GAIN = 20;
  public static final double QUICK_TURN_MAX_PUSH_DEGREES_PER_SECOND = 28;
  // Quick turn: turn rate (rad/s) = the smaller of sqrt(2 * DECEL * error) and
  // KP * error (error in rad), minus KD * measured turn rate. Tuned in sim with the real
  // motors' ramp and 0 to 0.3 V of wheel friction
  // (AimTuningTest.quickTurnReachesTheTargetDespiteWheelFriction): hardly swings past, and
  // reaches the target 0.9 to 1.7 s after the turn starts. More KP beats friction near the target;
  // KD needs to be about KP / 6, or it swings past.
  // DECEL is high enough that it doesn't limit anything; lower it if the real robot
  // swings past.
  public static final double QUICK_TURN_KP = 8.5;
  public static final double QUICK_TURN_KD = 1.4;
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
    public static final double kArmMaxSpeed = 10; // mechanism rotations/second
    public static final double kArmMaxAcceleration = 15; // mechanism rotations/second squared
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
    // Where the headset sits on the robot, measured from the robot's center at floor level.
    // X forward, Y left, Z up, in meters. The rotation is which way the headset faces (yaw 0 =
    // facing the robot's front). The headset is mounted BACKWARD, so yaw is 180 deg. It is 26.5 in
    // off the floor. The Calibrate Mount spin (5 good runs) measured the headset 0.098 to 0.109 m
    // forward of the robot's center in the headset's own forward direction, which points to the
    // robot's rear, so X is -0.102 m; Y is within 8 mm of the centerline, so 0. Its roll -0.15 deg
    // and pitch -20.9 deg are tilts in the headset's own frame (it looks up 21 deg), unchanged by
    // which way it faces. The tilt matters: with the 26.5 in height, 21 deg of pitch moves the
    // computed robot pose ~24 cm. If the headset is moved, rerun the spin.
    public static final Transform3d ROBOT_TO_QUEST = new Transform3d(
        -0.102, 0.0, Units.inchesToMeters(26.5),
        new Rotation3d(Units.degreesToRadians(-0.15), Units.degreesToRadians(-20.9), Units.degreesToRadians(180)));
    // Trusted most to least: the headset's AprilTag readings, the Pigeon (with the wheels), the
    // headset's own tracking.
    // With no AprilTag in view its own tracking pulls the pose only slowly: about 1/10 of the
    // difference in position each second, and 1/60 of the difference in heading (the Pigeon measures
    // that itself). Set per second, not per reading: the headset sends many readings a second, and a
    // low trust in each one would still add up to following it.
    public static final double TRACKING_XY_SECONDS = 10;
    public static final double TRACKING_HEADING_SECONDS = 60;
    // During and just after a slide or quick turn the wheels have probably thrown the pose off a
    // little, so it pulls faster: about 2/3 of the difference in this many seconds. The heading only
    // once the robot turns slower than this (degrees per second): a headset reading that is a few ms
    // late is off by degrees in a fast turn.
    public static final double FAST_TRACKING_XY_SECONDS = 1;
    public static final double FAST_TRACKING_HEADING_SECONDS = 2;
    public static final double FAST_TRACKING_MAX_TURN_RATE = 90;
    // How much it is trusted when it stands in for a Pigeon that isn't responding (smaller = trusted
    // more; x and y in meters, heading in radians; wheel + Pigeon odometry is about 0.1 for each).
    public static final double STD_DEV_XY = 0.05;
    public static final double STD_DEV_HEADING = 0.05;
    // While the headset's position comes from an AprilTag it is trusted over everything else: position
    // like the QuestNav docs' 2 cm. Its heading corrects the Pigeon's smoothly, about 2% of the
    // difference with each reading: the pose estimator takes 0.1 / (0.1 + this).
    public static final double STD_DEV_XY_TAG = 0.02;
    public static final double STD_DEV_HEADING_TAG = 5;
    // Heading noise used only to decide whether the robot is far from what a tag says, in radians.
    public static final double TAG_HEADING_CHECK_STD_DEV = Math.toRadians(2);
    // With no tag in view, the Pigeon and headset disagree when their headings are this far apart
    // (degrees). It is flagged after DISAGREE_SECONDS. The wheels then decide: if the headset turned
    // like the wheels did and the Pigeon didn't, for PIGEON_WRONG_SECONDS, the robot takes the
    // headset's pose. Otherwise the Pigeon is kept, and after DISAGREE_REANCHOR_SECONDS the headset
    // is put back where the robot is.
    public static final double DISAGREE_DEGREES = 20;
    public static final double DISAGREE_SECONDS = 0.25;
    public static final double PIGEON_WRONG_SECONDS = 1.0;
    public static final double DISAGREE_REANCHOR_SECONDS = 2.0;
    // Closer than this (degrees) they agree, and the wheels' heading is compared from there on. (The
    // wheels slip, so their heading is only good for a short while.)
    public static final double AGREE_DEGREES = 3;
    // A jump this big (meters) between two consecutive headset poses is the headset snapping to
    // an AprilTag (robots move centimeters between frames).
    public static final double FRAME_JUMP_METERS = 0.5;
    // Resets sent to the headset (after it jumped on its own) are at least this far apart (seconds).
    public static final double REANCHOR_MIN_SECONDS = 0.5;
    // The headset's own MJPEG video (its QuestNav web page is http://10.12.8.200:5801). Shown as
    // the "QuestNav" camera on the dashboard. Change the IP if the headset's address changes;
    // empty = no camera.
    public static final String WEB_URL = "http://10.12.8.200:5801";
    public static final String CAMERA_STREAM_URL = WEB_URL + "/video";
    // "Seeing Tag" reads the end of the headset's web log every TAG_POLL_MILLIS (ms) and stays on this
    // long (seconds) after the last frame with a tag in it. The headset only writes its log about
    // every 0.35 s, so any shorter and it would blink.
    public static final long TAG_POLL_MILLIS = 100;
    public static final double TAG_SEEN_SECONDS = 0.5;
    // Whether headset readings correct the robot's pose. On, since the mount has been measured
    // (ROBOT_TO_QUEST above); without it the pose is only a guess from wherever the code started.
    // Turn it off from the dashboard (QuestNav/Use For Pose) if the headset gets bumped; that
    // lasts until the code restarts.
    public static final boolean USE_FOR_POSE = true;
    // After the code tells the headset where it is, readings sent before the headset
    // caught up are ignored for this long (seconds).
    // If the headset is gone this long (seconds) it has probably rebooted and lost the field,
    // so it must be aligned by AprilTags again before its pose is used.
    public static final double REINITIALIZE_AFTER_SECONDS = 3.0;
    public static final double RESET_SETTLE_SECONDS = 0.25;
    // A reading this far (meters) outside the field walls is ignored as bad.
    public static final double FIELD_MARGIN = 0.25;
    // A jump this much bigger (meters) than the robot could have driven between two headset poses
    // is the headset moving itself: onto a tag if it sees one, otherwise it lost its place.
    public static final double ALIGNMENT_JUMP_METERS = 1.0;
    // "Tag Aligned" comes on when a tag reading puts the headset this close (meters) to where it said it
    // was in the last TAG_READING_SECONDS, about how late a reading can be. If this many readings in a
    // row put it somewhere else, and at the same spot, the tag wins: the robot and headset both move
    // there. One reading alone could be a misread. It takes more once the headset is on a tag, since a
    // far tag's readings can be this far off by themselves.
    public static final double TAG_AGREES_METERS = 0.3;
    public static final double TAG_READING_SECONDS = 0.6;
    public static final int TAG_MOVES_AFTER = 2;
    public static final int TAG_MOVES_AFTER_ALIGNED = 3;
    // It goes off when the robot's own pose is further than that, or turned more than this (degrees),
    // from the headset's for this long (seconds; a fast spin briefly outruns the headset's data).
    public static final double TAG_AGREES_DEGREES = 5;
    public static final double TAG_DISAGREE_SECONDS = 0.25;
    // A warning is shown at or below this headset battery level (percent).
    public static final int LOW_BATTERY_PERCENT = 20;
    // Mount calibration (dashboard QuestNav tab, Test mode): the robot spins in place this
    // fast (degrees per second) for this many turns, and the headset's path gives its X/Y.
    public static final double CALIBRATION_SPIN_DEG_PER_SEC = 45;
    public static final double CALIBRATION_TURNS = 1.25;
    // Gives up if the spin takes this long (seconds), e.g. the robot isn't turning.
    public static final double CALIBRATION_TIMEOUT_SECONDS = 30;
    // A jump this big (meters) between two headset poses during the spin means the tags
    // re-aligned it; the spin can't be used.
    public static final double CALIBRATION_MAX_STEP_METERS = 0.1;
    // The headset's heading must have covered the full circle with no gap bigger than this (degrees).
    public static final double CALIBRATION_MAX_GAP_DEGREES = 45;
    // A fit this far off (meters, RMS) is reported as poor: re-run it.
    public static final double CALIBRATION_MAX_RMS_METERS = 0.02;
  }
}
