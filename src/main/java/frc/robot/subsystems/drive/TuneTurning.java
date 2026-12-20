// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.function.BooleanSupplier;

/**
 * Tuning tab buttons: finds KP and KD for auto aim or the quick turn by turning the robot in place with
 * different gains each time (see GainSearch: starts at a low KP and no KD, raises KP, adds KD when it
 * swings past). Quick turn: 90 degrees back and forth. Auto aim: turns to face away from the hub (a
 * gentle fixed turn, not part of the test), then aims at the hub with the real auto aim, so the Aim
 * tiles in Elastic (Aiming, Align Error, On Target) show each try. Keeps the fastest gains that settle
 * without swinging past, and shows them on the tab; copy them into Constants. Only runs in Test mode
 * (see TestModeOnly). The blocked-turn safety is off while tuning (bad gains on purpose would set it
 * off), so keep the space clear. Moving a driver or operator stick, the gyro disconnecting, or leaving
 * Test mode stops it and puts the gains back.
 */
final class TuneTurning extends Command {
  static final double PAUSE_SECONDS = 0.5; // still, between turns
  static final double TIMEOUT_SECONDS = 3.0; // a turn that hasn't settled by then is bad
  static final double SETTLED_SECONDS = 0.5; // settled: within settledDegrees for this long
  // Ends a trial early (as bad) once it has swung past the target this many times or this far, so gains
  // that are way off don't shake the robot for long.
  static final int MAX_CROSSINGS = 3;
  static final double MAX_SWING_PAST_DEGREES = 30;
  // Auto aim: before each try, turn to face this far from the hub (alternating sides, so it aims back
  // one way, then the other) with a gentle controller.
  static final double TURN_AWAY_DEGREES = 170;
  static final double TURN_AWAY_KP = 3.0, TURN_AWAY_KD = 0.3;
  static final double TURN_AWAY_DONE_DEGREES = 5;
  static final double TURN_AWAY_TIMEOUT_SECONDS = 4;

  private enum Step {
    PAUSE, TURN_AWAY, TRIAL
  }

  private final boolean quickTurn;
  private final String name;
  // Settled within, and most it may swing past, in degrees: 1 for the quick turn, 2 for auto aim. Auto
  // aim's On Target tile allows 5, but its minimum push (Aim.MIN_TURN_DEG_PER_S) brings it within
  // Aim.SETTLE_DEGREES, so 2 is a fair test.
  private final double settledDegrees, allowedSwingPast;
  private int crossings;
  private boolean oscillated;
  private double lastErrorSign;
  private GainSearch search;
  private double startKp, startKd;
  private int direction; // the way the trial turns: +1 counterclockwise, -1 clockwise
  private int awaySide;
  private Step step;
  private double phaseStart, lastOutside, swingPast;
  private String stopped;

  private final SwerveSubsystem drivebase;
  private final TurnController turns;
  private final TurnSettings settings;
  private final BooleanSupplier driverMoving;
  private final BooleanSupplier operatorMoving;

  TuneTurning(SwerveSubsystem drivebase, TurnController turns, boolean quickTurn,
      BooleanSupplier driverMoving, BooleanSupplier operatorMoving) {
    this.drivebase = drivebase;
    this.turns = turns;
    this.settings = turns.settings;
    this.driverMoving = driverMoving;
    this.operatorMoving = operatorMoving;
    this.quickTurn = quickTurn;
    this.name = quickTurn ? "Quick turn" : "Auto aim";
    this.settledDegrees = quickTurn ? 1.0 : 2.0;
    this.allowedSwingPast = quickTurn ? 1.0 : 2.0;
    addRequirements(drivebase);
    setName(quickTurn ? "Tune Quick Turn" : "Tune Auto Aim");
  }

  private void setGains(double kp, double kd) {
    if (quickTurn) {
      settings.quickTurnKp = kp;
      settings.quickTurnKd = kd;
    } else {
      settings.aimKp = kp;
      settings.aimKd = kd;
    }
  }

  @Override
  public void initialize() {
    startKp = quickTurn ? settings.quickTurnKp : settings.aimKp;
    startKd = quickTurn ? settings.quickTurnKd : settings.aimKd;
    search = new GainSearch(100, 20, allowedSwingPast);
    setGains(search.kp(), search.kd());
    direction = 1;
    awaySide = 1;
    step = quickTurn ? Step.PAUSE : Step.TURN_AWAY;
    stopped = null;
    turns.cancelQuickTurn();
    phaseStart = Timer.getFPGATimestamp();
    turns.tuning = true;
    status(name + ": starting. Safety is off: keep 1 m clear around the robot; move a stick to stop.");
  }

  @Override
  public void execute() {
    double now = Timer.getFPGATimestamp();
    if (driverMoving.getAsBoolean()) {
      stopped = "driver moved a stick";
      return;
    }
    if (operatorMoving.getAsBoolean()) {
      stopped = "operator moved a stick";
      return;
    }
    // Real robot only: the sim turns with maple-sim's simulated gyro, not the Pigeon 2.
    if (RobotBase.isReal() && drivebase.isGyroDisconnected()) {
      stopped = "gyro disconnected";
      return;
    }
    if (!DriverStation.isTest()) {
      stopped = "robot left Test mode";
      return;
    }
    if (step == Step.PAUSE) {
      drivebase.drive(new ChassisSpeeds());
      if (now - phaseStart >= PAUSE_SECONDS) {
        startTrial(now);
      }
      return;
    }
    if (step == Step.TURN_AWAY) {
      turnAway(now);
      return;
    }
    double error; // radians, target minus heading
    double rate;
    if (quickTurn) {
      rate = turns.quickTurnRate();
      error = turns.quickTurnError();
    } else {
      rate = turns.hubAimTurnRate(new ChassisSpeeds()); // the real auto aim, standing still
      error = turns.facingHub().minus(drivebase.getPose().getRotation()).getRadians();
    }
    drivebase.drive(new ChassisSpeeds(0, 0, rate));
    double errorDeg = Math.toDegrees(error);
    swingPast = Math.max(swingPast, -errorDeg * direction);
    if (Math.abs(errorDeg) > settledDegrees) {
      lastOutside = now;
      double sign = Math.signum(errorDeg);
      if (lastErrorSign != 0 && sign != lastErrorSign) {
        crossings++;
      }
      lastErrorSign = sign;
    }
    boolean settled = now - lastOutside >= SETTLED_SECONDS;
    boolean wild = crossings >= MAX_CROSSINGS || swingPast > MAX_SWING_PAST_DEGREES;
    oscillated = crossings >= MAX_CROSSINGS;
    if (settled || wild || now - phaseStart >= TIMEOUT_SECONDS) {
      finishTrial(now, settled);
    }
  }

  /**
   * Auto aim: turn to face TURN_AWAY_DEGREES from the hub, then pause, then the trial.
   */
  private void turnAway(double now) {
    Rotation2d heading = drivebase.getPose().getRotation();
    Rotation2d away = turns.facingHub().plus(Rotation2d.fromDegrees(awaySide * TURN_AWAY_DEGREES));
    double error = away.minus(heading).getRadians();
    double limit = Math.min(settings.aimMaxTurnRate, settings.maxAimTurnRate / 2);
    double rate = MathUtil.clamp(TURN_AWAY_KP * error - TURN_AWAY_KD * turns.gyroTurnRate, -limit, limit);
    drivebase.drive(new ChassisSpeeds(0, 0, rate));
    boolean there = Math.abs(Math.toDegrees(error)) < TURN_AWAY_DONE_DEGREES
        && Math.abs(Math.toDegrees(turns.gyroTurnRate)) < 10;
    if (there || now - phaseStart >= TURN_AWAY_TIMEOUT_SECONDS) {
      awaySide = -awaySide;
      step = Step.PAUSE;
      phaseStart = now;
    }
  }

  private void startTrial(double now) {
    Rotation2d h = drivebase.getPose().getRotation();
    if (quickTurn) {
      turns.startTrial(h, direction);
    } else {
      // Aims back at the hub: the way it turns is the sign of the aim error.
      direction = turns.facingHub().minus(h).getRadians() >= 0 ? 1 : -1;
      turns.tuningAimTrial = true; // shows as Aiming in Elastic
    }
    step = Step.TRIAL;
    phaseStart = now;
    lastOutside = now;
    swingPast = 0;
    crossings = 0;
    lastErrorSign = 0;
    oscillated = false;
  }

  private void finishTrial(double now, boolean settled) {
    double seconds = lastOutside - phaseStart;
    double kp = search.kp(), kd = search.kd();
    search.report(settled, seconds, swingPast, oscillated);
    String result = settled ? String.format("%.2f s, %.1f° past", seconds, swingPast)
        : String.format("didn't settle, %.1f° past", swingPast);
    String verdict = search.lastSwung() ? "swings past"
        : !settled ? "too slow"
            : search.lastBetter() ? "best so far" : "good";
    String next = switch (search.phase()) {
      case RAISE_KP -> "next: more KP";
      case ADD_KD -> "next: more KD";
      case TRIM_KD -> "next: less KD";
      default -> "finishing";
    };
    status(String.format("%s trial %d: KP %.2f KD %.2f → %s (%s; %s)", name, search.trials(), kp, kd, result,
        verdict, next));
    turns.cancelQuickTurn();
    turns.tuningAimTrial = false;
    if (quickTurn) {
      direction = -direction; // back the other way, so it stays facing about the same way
    }
    step = quickTurn ? Step.PAUSE : Step.TURN_AWAY;
    phaseStart = now;
    if (!search.done()) {
      setGains(search.kp(), search.kd());
    }
  }

  @Override
  public boolean isFinished() {
    return stopped != null || search.done();
  }

  @Override
  public void end(boolean interrupted) {
    drivebase.drive(new ChassisSpeeds());
    turns.tuning = false;
    turns.cancelQuickTurn();
    turns.tuningAimTrial = false;
    if (search.done() && search.found() && stopped == null && !interrupted) {
      setGains(search.bestKp(), search.bestKd());
      status(String.format("%s done: KP %.2f, KD %.2f (settles in %.2f s). In use now; copy into %s.",
          name, search.bestKp(), search.bestKd(), search.bestSeconds(),
          quickTurn ? "Constants QUICK_TURN_KP / QUICK_TURN_KD" : "Constants.Aim.KP / KD"));
    } else {
      setGains(startKp, startKd);
      String why = stopped != null ? stopped
          : interrupted ? "interrupted (disabled?)"
              : "no gains settled without swinging past; check the Turn Speed graph and the drive";
      status(String.format("%s stopped: %s. Gains put back to KP %.2f, KD %.2f.", name, why, startKp, startKd));
    }
  }

  private void status(String text) {
    SmartDashboard.putString("Tuning/Status", text);
    System.out.println("[Tuning] " + text);
  }
}
