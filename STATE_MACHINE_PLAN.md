# State machine plan

Base: main at `406cbeb`. Written by the design peer from all four peers' input. Agreement is recorded at the end.

## Goal

None of our own code uses WPILib's command framework, and the robot behaves the same. This is not a fix for the
roboRIO loop overruns: there is no robot data.

## Design

`Superstructure` (today's `RobotCoordinator`) reads the inputs each loop and asks the drivetrain, trapdoor and LEDs
for a state. The drivetrain does one thing at a time:

| Doing | Who |
| --- | --- |
| Driver control (normal, pose-only, quick turn, hub aim) | `DriveControl`, when no action runs |
| X-lock, auto, pather trip, tuning, mount calibration, Test mode buttons | one `DriveAction` |
| Stopped | disabled: no action and no driver control |

```java
interface DriveAction { String name(); void start(); void update(); boolean done(); void end(boolean interrupted); }

// DriveControl
boolean request(DriveAction action); // starts it at once; false if refused
void cancel(DriveAction action);     // nothing if it isn't the one running
void cancelAll();                    // the action, or driver control
boolean isRunning(DriveAction action);
String actionName();                 // null when the driver has the drive or nothing does
void setDriver(Supplier<ChassisSpeeds> sticks, DoubleSupplier headset, BooleanSupplier ready);
void update();                       // once per loop, after the buttons
```

There is one slot: no requirements, queues, groups or decorators. An action with steps holds an enum or an index and a
switch. It may own a path follower (also a `DriveAction`) and call it directly; only the outer one goes in the slot.

### Who replaces whom

| Running | New request | Result |
| --- | --- | --- |
| Anything, robot disabled | any | refused |
| X-lock | any | refused. Only B, a cancel or disabling ends it |
| An action | the same action | refused, it carries on |
| An action | a different one | the old one gets `end(true)`, then the new one starts |
| Driver control | any | driver control ends, the action starts |
| Anything but driver control, or pose-only | pather trip | refused by `DriverPather` with its message, as today |

`end(false)` only when `done()` was true. Cancelled, replaced and disabled are all `end(true)`. The action still counts as
running while its `end` runs. Requests come from buttons, mode changes and the dashboard, never from inside an action.

### Loop order, the same as the scheduler's

1. `periodic()`: drive, trapdoor, LEDs, QuestNav.
2. Buttons in today's binding order, ending with pather poll, driver update, operator status, LEDs.
3. `DriveControl.update()`. Disabled: the running action or driver control gets `end(true)`, no update. Otherwise update,
   then `done()`, then `end(false)`.
4. If the slot is empty and the robot is enabled, driver control starts. Its first output is one loop later.

Mode inits run before all of this, dashboard buttons after it. Inside a sequence, the next step starts in the loop the last
one finished and first updates one loop later. That includes X-lock: the wheels turn in the loop after the press.

Agitation runs next to the drive, held by `Superstructure`. Like an action it ends in step 3 when disabled, and a cancel-all
at `teleopInit` or `testInit` ends it too, closing the door unless a left trigger is held. When `teleopInit` cancels only the
auto, agitation carries on.

### Pather trips

`patherTrip(DriveAction)` puts a trip in the slot without wrapping it:

1. Refuse if disabled, X-locked or pose-only.
2. End the old action, another trip included. `enter(PATHER_TRIP)`, `stopPathAutoAim()`, then `action.start()`.
3. At the end: `action.end(interrupted)`, zero speed if interrupted, then `enter(stickMode())`. A state change away from the
   trip counts as interrupted.

`driveToPoint()` goes: only tests call it. `DRIVE_TO_POINT` stays as the settling state inside a trip.

### Kept on purpose

- Run Auto From Here takes the drive even when it only shows "Turn on Test Start Anywhere first", so it still ends a trip,
  and X-lock or disabled still refuses it.
- `teleopInit` cancels only the last auto started by enabling autonomous, else everything. That auto is remembered after it
  ends, so later teleop enables cancel nothing until autonomous is enabled again.
- Each autonomous enable is a new action and Run Auto From Here is a separate one, so the button restarts a running auto.
- A disabled X-lock comes back at teleop enable, even after the motors coast.
- The teleop and Test button sets are polled only in their own mode, so their last state goes stale across a switch.
- A press while disabled is used up and does nothing, and holding it through enable doesn't start it. These still act while
  disabled: closing the trapdoor on trigger release, the zero-speed request on disable, the tuning buttons' status text, and
  the plain per-loop callbacks (pose fallback, trapdoor trigger, alliance change, pather poll). Holding D-pad left or right
  stops stepping on disable or a cancel-all and needs a new press.
- The five suspected bugs in `REFACTOR_PLAN.md`, and a sixth: after an auto, holding Test mode's X while switching straight
  to teleop leaves the wheels locked after X is released. The Test buttons are no longer read, and `teleopInit` cancels only
  the auto. Calibrate Mount kept spinning the same way. Fixed after the rewrite: entering Test mode forgets the old auto.

### Intended differences

- Test mode X, Y and Back show readable names in `Drive/Input Source` (sim only): "Lock wheels", "Drive 1 m",
  "Center wheels", not "Repeat(InstantCommand)", "ParallelRaceGroup" and "RunCommand".
- The scheduler's own overrun printout and the `/LiveWindow` subsystem entries go. No layout uses them. `Loop/*` stays.
- `sysIdDriveMotorCommand` and `sysIdAngleMotorCommand` go: nothing calls them and YAGSL's SysId needs the framework.
- The tuning and calibration buttons, and the tuning LED, go off one loop earlier when the work ends. A dashboard press that
  only shows a message no longer shows as running for one loop.
- A refused pather trip leaves the running action alone. Today it has already ended it. `DriverPather` checks first, so no
  driver can reach this.
- Found when comparing afterwards, both inside one loop: holding D-pad left or right now always steps the top speed after
  the drive's turn in the loop, so if an action ended while it was held, the new speed reaches the wheels one loop (20 ms)
  later. Test mode's X first asks for the wheel lock at the end of the loop it is pressed in, not among the buttons.

Any other difference is a bug.

### Exception

BLine is a vendor jar, so it stays unchanged. `BLinePaths` calls `FollowPath`'s four methods directly and passes one
stand-in `new Subsystem() {}`, because its builder rejects null. The package rule allows that one import, in that file.

## Steps

The build and tests pass at every integration. Someone else reviews each commit.

| # | Step | Owner | Reviewer |
| --- | --- | --- | --- |
| 1 | `DriveAction`, and `ActionCommand`, a temporary adapter that runs one on the old scheduler | design | performance |
| 2 | `RobotHarness` and tests of buttons, interruption and modes, passing on the old code | behavior | change |
| 3 | Pose fingerprint of every auto, on the old code | performance | behavior |
| 4a | X-lock, Test mode drive actions, settling without a command | design | change |
| 4b | Path followers, auto | performance | design |
| 4c | Pather trip, tuning, calibration, dashboard buttons, agitation, LEDs | change | behavior |
| 5a | The slot in `DriveControl`; `SwerveSubsystem` stops being a `SubsystemBase` | design | performance |
| 5b | `Superstructure`, buttons, `Robot` calls everything in order | behavior | design |
| 6 | Port tests that name the scheduler, same assertions | each file's owner | another peer |
| 7 | Delete `ActionCommand`; package rule forbids the framework | change | design |
| 8 | Full checks, independent verification, branch `state-machines` | a peer who didn't write 5a or 5b | - |

Steps 4a to 4c run in parallel through the adapter. 5a and 5b land together. Settling becomes `beginSettling()`,
`settle(goal)` and `endSettling()` on `DriveControl`; the trip decides when to resume, before calling `settle`.

`TuneTurning` is in the drive package but belongs to change.

## Proof

- Harness tests pass unchanged before and after.
- Every auto, both alliances: same end loop and same pose fingerprint as `406cbeb`.
- Route digests `2f6eb2c0ef082db5` and `3ca8f2c516d00de5`.
- Trip digests on the harness: `SKIP_DIGEST=8ec22b89fcbf5e8a LEGS_DIGEST=bb803a130ba15a18`, the same with the old trip
  code. They differ from the refactor's values because the harness runs more loops before each test, so trips start from
  a slightly different place: 7 extra loops change the digests of `406cbeb` too.
- Full suite, training waves, loop benchmark before and after.
- Not provable here: real robot timing.

## Agreement

| Peer | Verdict |
| --- | --- |
| behavior | Agree `000bcab` |
| design | Agree `1d2bd7c` |
| performance | Agree `1d2bd7c` |
| change | Agree `1d2bd7c` with the edits now included |

## Outcome

Steps 1 to 7 are done. Final checks and measurements are in the handoff, not here.

- 1 `1d2bd7c`. 2 `2254b9b`, `9de01d2`, `22c4c5a`. 3 `eca2bce`, `fdbc83d`. 4a and 5a `2babef9`, `45b7e91`, `9076de6`.
  4b `046bd33`. 4c `6138bac`, `ef9679f`, `8a768dd`, `9a2dd82`, `f156104`. 5b `dfa9a8c`, `c04608d`. 6 with each part.
  7 `9076de6` and the commit with this section.
- Four tests of settling used made-up commands. They now settle through a real trip.
- Found on the way, in the old code too, not fixed: adding points while driving can slow the robot down. From 24 starts
  within 2.2 cm, `repeatedPointAdditionsWhileDriving` dropped to 2.5 m/s or less in 8, once to 1.67 m/s, exactly alike
  before and after. The planner swerves when it replans from a slightly different place.
