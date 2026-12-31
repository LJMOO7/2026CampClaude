# Refactor plan

Run `refactor-1798677852`, base `2bb3e1c`. Written by the change peer from all four peers' input. Status: `fbea6cc`
plus the edits behavior and design asked for. Agreement and the outcome are at the end.

## Decision

A small refactor, not a rewrite. The feature packages, `RobotCoordinator` wiring and input/output layers already fit
the product. The structural faults are two package cycles, some repeated rules and some unused code.

| | Small refactor (chosen) | Deeper redesign (state machines, split `Constants`, new layers) |
| --- | --- | --- |
| Correctness risk | Moves and one extraction, covered by tests | Rewrites tuned driving code that has only been tested in simulation |
| Coupling | Removes both package cycles | Could go further, but no change in the history needed it |
| Performance | No gain claimed | No robot timing exists to justify it |
| Cost to undo | Revert single commits | Large |

### Fixed constraints

- BLine follows every path. PathPlanner, the custom speed correction, and drive-to-start or corrections between auto
  paths stay removed. The state-machine rewrite waits for loop timing from the real robot. (Relayed by another of the
  user's sessions as the user's decisions; PathPlanner's removal is also in commit `5b7e4e4`.)
- No tuning value changes. No deploy to the robot, no push.
- `Constants.java` stays one file with its nested names. The team tunes there and the team guide cites them.

### Must not change

- Dashboard and page topic names, types and write behavior. `swerve/Max Speed (ft per s)`, `Tuning/*`, `Pather/X`, `Y`,
  `Set X Y` and `Clear` are written from both sides and must not go through `Dashboard`'s repeat filter.
- Persistent settings `Auto/Last Selected` and `Auto/Test Start Anywhere`.
- Controller bindings, joystick 0 = driver and 1 = operator, `ws://localhost:3300/wpilibws`.
- Loop order (buttons, pather, driver control, operator status, LEDs) and the order of pose reset listeners.
- Which resets clear a held heading or turn. `resetOdometry`, `poseWasReset` and `resetEstimator` never clear by themselves.
- Log roots `Drive`, `Gyro`, `QuestNav`, `TrapDoor`, `LEDs`, `Auto` and the `@AutoLog` field names (replay).
- Deploy paths `autos/`, `pather/`, `swerve/neo`, and auto file names. `elastic-layout.json` is robot input, since
  `FieldGame` reads it.
- For robot-sim-tools: the `TRAINING*`, `TRAIN_SHARDS` and `BEZIER_*` variables, `training/batch/` output, the
  `fetchFieldPicker` task, `gradle/field-picker.gradle`, and the test class name `RouteTrainingTest`.
- Tuning values, including the three slightly different field widths.

## What the product is

| Concept | Rule that must hold | Owner of the state |
| --- | --- | --- |
| Drive ownership | One of sticks, aim, quick turn, trip, pose-only or X lock moves the robot | `DriveControl` |
| Pose | A reset reaches the pather and the headset | `DriveOdometry` |
| Headset trust | Tags, then Pigeon and wheels, then headset tracking | `questnav` |
| Route planning | A driver path must pass the Bézier fit; planning never blocks the loop | `pathing` |
| A trip | Picking a point never moves the robot; stick, disable or lock stops it | `DriverPather`, `RouteDrive` |
| Autos | Read before enable, chosen by file name | `Autonomous` |
| Trap door, LEDs | Requests go through the coordinator | their subsystems |

## Pain points

| Priority | Problem | Evidence |
| --- | --- | --- |
| 1 | `subsystems.drive` and `pathing` import each other | Only `DriverPather` and `RouteDrive` import drive from `pathing` |
| 1 | `pathing` and `simulation` import each other | `NavigationGrid` uses `Traffic`, which uses `AvoidObstacles`. `Traffic` is on the live drive path |
| 1 | Page topics, Field Choice switching and stale-preview discard have no direct test | Behavior peer's inventory |
| 2 | Planning and trip driving are mixed | `RouteDrive.java` is 573 lines and does both |
| 2 | The red alliance rule is written 6 times | `NavigationGrid`, `DriverPather`, `DriveAlignment`, `DriveOdometry`, `BLinePaths`, `TurnController` |
| 2 | `Vision` imports `Robot` | `Vision.java:19` |
| 3 | Unused drivetrain methods and constants | Name search; the compiler must confirm |
| 3 | Test-only sim ramp and friction live in `SwerveSubsystem` | `8da022a` changed that file only to make them visible |

Commits that changed two files together (90 commits, leaving out any touching over 25 main classes): `Constants` +
`SwerveSubsystem` 17, `RobotContainer` + `SwerveSubsystem` 15, `Constants` + `RobotContainer` 15. These are the wiring and
tuning hubs, so this alone is not a reason to split them.

### Baseline

| Check | Result at `2bb3e1c` |
| --- | --- |
| `./gradlew --offline clean test --profile` | 294 tests, 0 failures, 1 skipped (`AimTuningTest.maxTurnSpeed`), 71 s. One run, so flaky tests can't be ruled out |
| Slowest test classes | `QuestNavClockTest` 16.6 s, `AutoRouteTest` 9.6, `AimTuningTest` 8.2, `RoutePlannerWaitTest` 5.0, `DriverPatherTest` 3.2 |
| Route benchmark, 40 fixed standing starts | Mean 13.4 and 14.1 ms per plan in 2 runs, p95 about 36 ms, about 17 MB per plan, route digest `2f6eb2c0ef082db5` in both |
| Route benchmark, 40 moving starts | Route digest `3ca8f2c516d00de5` in 3 runs |
| Robot loop benchmark, simulator, 2 runs | Medians 42 to 86 us and 75 to 123 kB per loop. Only good for spotting large regressions |
| `TRAINING=1` wave, 20 trips, 2 runs each | 3 robots: arrived 15 and 15, hits, contacts and timeouts 0. 1 robot: arrived 20 and 20, hits 0. Routes vary from run to run, so compare totals |

Measured by the performance peer on this Mac. Benchmark command, with `5349c00` and `e7fdd00` applied:
`BENCHMARK=1 ./gradlew test --rerun --tests '*RoutePlanningBenchmark' --max-workers=1`.

## Target

```
src/main/java/frc/robot/
  Robot, RobotContainer, RobotCoordinator, DriverInputs, Autonomous, ...   wiring and lifecycle
  Constants                 tuning values, one file
  pather/                   NEW: DriverPather, RouteDrive (a driver's trip)
  subsystems/drive/         moving the robot, pose, heading, path following
  subsystems/questnav, vision, leds, trapdoor/
  pathing/                  planning only, plus obstacles and Traffic; NEW: TripPlanner
  field/                    field choice, and the alliance helper
  simulation/               PageKeyboard
  util/
```

Allowed direction: wiring -> `pather` -> `subsystems.drive` -> `pathing` -> `field`. Any of them may use `Constants` and
`util`. Nothing outside the root package may use `Robot`, `RobotContainer` or `RobotCoordinator`. `Constants` keeps
its existing use of `FieldGame` and `LEDEffect`. Between subsystems, only today's edges are allowed: drive -> vision,
questnav -> drive, questnav -> vision. Drive must never use questnav. `frc.robot.lib.BLine` is the BLine library, not our code.

**One trip, end to end.** The page writes `Pather/Request`. `DriverPather` snaps the point and asks `TripPlanner` for a
preview. RB starts `RouteDrive`, which plans on its background thread through `TripPlanner`. `SwerveSubsystem.followPath`
drives the route with BLine, and `DriveControl.settleAt` finishes it. Status goes back out on `Pather/Status`.

### Where things go

| Now | New home | Why |
| --- | --- | --- |
| `pathing.DriverPather`, `pathing.RouteDrive` (trip part) | `pather` | They drive the robot |
| `RouteDrive.plan`, `routeOnce`, `fitRoute`, `passSpeed`, `planWhole` | `pathing.TripPlanner` | Planning needs only a velocity |
| `simulation.Traffic` | `pathing` | Works with obstacles, runs on the live path |
| 6 `isRed` copies | one helper in `field` | One rule |
| `AutoStart.offsetMeters`, `offsetDegrees`, `rememberedAuto` | `frc.robot`, next to `Autonomous` | Auto start rules, not planning |
| Rest of `AutoStart`, all other classes | stay | They fit. The `AutoStart` name stays because `Constants.AutoStart` and tests use it |

## Steps

Every step is its own local commit, reviewed by a peer who didn't write it. Unless noted, acceptance is: it compiles, the
affected test classes pass, and the full suite passes on the combined branch with no test removed or weakened. Rollback is
`git revert` of that commit, newest first.

| # | Step | Owner / reviewer | Needs | Files | Extra acceptance |
| --- | --- | --- | --- | --- | --- |
| 1 | Contract tests: Elastic and page topics, Field Choice switching, button-loop order | behavior / change | - | new tests | Pass on the unchanged base code |
| 1b | Land the route and loop benchmarks (`5349c00`, test files only) | performance / design | - | new tests | Skipped in a normal test run |
| 1c | Run the `TRAINING=1` wave at base | performance / change | - | none | Result kept, to compare with 2c |
| 2a | **Pilot.** Extract `TripPlanner` | change / behavior | 1, 1b | `RouteDrive`, `DriverPather`, new `TripPlanner`, tests calling `fitRoute` or `planWhole` | Same route digest. Moving starts, leg-by-leg speed and previews, which it doesn't cover, get tests that pass on the old code first |
| 2b | Move `DriverPather` and `RouteDrive` to `pather` | change / behavior | 2a | those two, `RobotCoordinator`, pathing visibility, pather tests | Move only, no logic change. Same route digest |
| 2c | Move `Traffic` to `pathing` | change / behavior | 2b, 1c | `Traffic`, `NavigationGrid`, `DrivePaths`, `DriveControl`, `RouteTrainer` | Same route digest. `TRAINING=1` wave compared with 1c |
| | **Checkpoint:** all peers confirm the pilot matches the plan, or revise it | all | 2c | | |
| 3 | One red alliance helper | design / change | 1; 2c for `DriverPather` and `NavigationGrid` | the 6 files | No alliance still means blue. May be two commits: the 4 drive files first |
| 4 | `Vision` uses `RobotBase` | design / performance | - | `Vision` | |
| 5 | Move the auto helpers out of `AutoStart` | design / behavior | 2c | `AutoStart`, `Autonomous`, their tests | |
| 6 | Delete uncalled methods and constants | design / change | 2c | `SwerveSubsystem`, `SwerveCommands`, `DrivePaths`, `DriveOdometry`, `DriveSimulation`, `Constants` | Compiles; each name also checked against the team guide |
| 7 | Import-rule JUnit test | behavior / design | 2c, 4 | new test | Also scans fully qualified names, since `Constants` uses `LEDEffect` without an import. Fails when a forbidden use is added on purpose |
| 8 | README: package table, where the next feature goes, how to test it | change / design | 1-7 | `README.md` | |
| 9 | Optional: sim ramp and friction to `DriveSimulation` | change / behavior | 6 | `SwerveSubsystem`, `DriveControl`, `DriveSimulation` | Keep the ramp clears in `drivePoseOnly` and `zeroSimVelocity`, and access to `simRampSeconds` |
| 10 | Optional: share `giveWayField` + `adjust` inside `DriveControl` | design / behavior | 2c | `DriveControl` | Drop it if it doesn't read better. `DrivePaths` is not touched |
| 11a | `QuestNavClockTest` picks a free port, so two suites can run at once | performance / change | - | that test | Passes with 25810 in use |
| 11b | Run test classes in up to 4 processes, only if repeats pass after 11a | performance / change | 11a | `build.gradle` | Repeated full runs pass. Fits the machine's processors. `TRAINING` settings unchanged |

### Pilot details

- `TripPlanner` takes a `Supplier<ChassisSpeeds>`, read on the planner thread each time `routeOnce` runs, up to twice per
  plan. That is when `RouteDrive` reads it today. A value captured earlier could change routes.
- One `TripPlanner` per `RouteDrive`, and a fresh one per preview. It holds the volatile preview and last-passed point,
  written and read when they are today.
- `RouteDrive` keeps the executor, the `PLANNING` counter, `planAsync` and the trip lifecycle.
- Pathing members become public only where the compiler requires it.
- `DriverPatherTest`, `RouteTrainer` and `RoutePlannerWait` use package-private pather members, and `FinalApproachTest` uses
  `DriverPatherTest` helpers, so they are expected to move too. `DrivenCurveHistory` is shared with `BezierRouteTest`.

### Step 6 candidates

- Methods: `driveCommand` (2), `getTargetSpeeds` (2), `postTrajectory`, `getPitch`, `replaceSwerveModuleFeedforward`,
  `getLastCommandedSpeed`, `getLastAvoidChange`, `setPoseKeepingSimRobot` and then `DriveSimulation.setOffset`.
- Constants: the 18 with no user outside `Constants.java`, except `ROBOT_MASS` (named in the guide) and `CHASSIS`.
- Kept although unused: SysId commands and `setupPhotonVision`, which are hardware tools.

## Two real changes, replayed

| | Today | In this design |
| --- | --- | --- |
| `8da022a` final approach | `Constants`, `RouteDrive`, `DriveControl`, `FinalApproach`, `SwerveSubsystem`, 2 tests | The same files, with `RouteDrive` in `pather`. Step 9 would likely remove `SwerveSubsystem` |
| `859633a` slide odometry and headset clock | drive and questnav files, `Constants`, one `RobotCoordinator` statement, `Robot` (a separate loop warning) | Unchanged. The two features already meet only through wiring |

The gain is a clear direction and a planner that can be tested without a drivetrain. It is not fewer files per feature.

## Performance

No speedup is claimed. The hypothesis is that planning time, loop work and suite time stay within the baseline's normal
variation. Any optimization needs a measured hot spot first and its own step.
Caching the parsed grid and the clearance map made no measurable difference in the performance peer's trial, so it is dropped.
Running test classes in up to 4 processes took 27 to 35 s against 69 s with 1, and passed every repeat after the port fix
(step 11). GitHub's CI hasn't run it. Mac and simulator timing can't show whether
roboRIO overruns are fixed.

## Risks

- **Threading in the pilot.** Covered by the supplier, fixed-pose routes and a review aimed at it.
- **Tests that move may silently stop running.** Compare test counts before and after.
- **Team guide paths** (`pathing/`, class paths) live in another repo. We flag them and don't edit it.
- **Real robot.** Everything here is checked in simulation only.

## Deferred

- `RouteSpline.END_SPEED` and `MOTION`, and `RouteGeometry.KEEP`: thread-local values that act as hidden arguments. Changing
  them touches tuned planner code for no visible gain.
- Splitting `DriverPather`: decide at the checkpoint; the default is no.
- One method for "reset the pose, then clear heading requests": the call sites differ on purpose.

## Suspected bugs, not fixed here

Found by reading the code, not reproduced.

- Test-mode Y measures its distance from the field origin, not from where the robot started. Reproduced, and
  fixed after the state machine rewrite.
- Test-mode Start zeroes the gyro without clearing heading requests.
- `LearnedRoutes` may keep the first field's corrections after a field switch in the simulator.
- The Heading Hold switch is read outside the replay log.
- The field width appears as 8.069, 8.052 and 8.07.
- Measured, not from reading: with 3 robots in simulator training, two robots touched in 1 of 20 waves, before and after the
  refactor alike.

## Agreement

All four peers agreed to `6d3d01c` before any application code changed. Later edits filled in measurements, added step 11
and recorded the outcome below.

## Outcome

| Step | Commit | State |
| --- | --- | --- |
| 1 Contract tests | `db27775` | Done, reviewed by change |
| 1b Benchmarks | `44573d2`, `5b650d4` | Done, reviewed by design |
| 1c Training wave at base | - | Done, see Baseline |
| 2a Extract `TripPlanner` | `83da1f1`, tests before it in `008a75f`, `8682286`, `edbccc1` | Done, reviewed by behavior |
| 2b `pather` package | `577308d`, `65c3d7b` | Done, reviewed by behavior |
| 2c `Traffic` to `pathing` | `4cc4387` | Done, reviewed by behavior. Training waves, 3 robots, 20 each, base and `3ae1e49`: arrived 14.8 and 14.9 of 20, missed points 11.1 and 10.9, hits and timeouts 0, one wave with robot contact on each side |
| Checkpoint | - | Pilot matches the plan: behavior, design and change. Performance approved 2c after the training waves. `DriverPather` stays whole |
| 3 Red alliance rule | `2429fc1`, `7bca0be` | Done, reviewed by change. `ManualPoseFallback` and `followAllianceChange` keep their own, since they need to know when the alliance is unknown |
| 4 `Vision` without `Robot` | `a3e27bf` | Done, reviewed by performance. Compile-checked only, since vision is switched off |
| 5 Auto helpers | `60aeba9` | Done, reviewed by behavior |
| 6 Unused code | `74f557c` | Done, reviewed by change |
| 7 Package rules | `6882785`, `b8f5b7d` | Done, reviewed by design. Known gap: code after a `//` inside a string on the same line isn't checked |
| 8 README | `899550f`, `d59a3f5` and the commit after `b8f5b7d` | Done, reviewed by design |
| 9 Sim ramp and friction | - | Skipped: only tidies test-only code, and touches the live drive path |
| 10 Shared avoidance helper | - | Dropped: one expression at two call sites, and a helper would hide the order that matters |
| 11a, 11b Test tooling | `89d95b7`, `3ae1e49` | Done, reviewed by change |

The replay of `8da022a` above assumed step 9 for its saving in `SwerveSubsystem`. With step 9 skipped, that change would still
touch the same files as before.

Final measurements and the independent check are in the handoff, not here, so this file doesn't change after verification.
