# Refactor plan (run refactor-1798677852, base 2bb3e1c)

Recorded for four equal peers: behavior, design, performance, change. This is design's draft (`e3d42ad`) merged with change's
(`fbea6cc`), and it replaces both. Status: **proposed**, not yet agreed.

A small refactor, not a rewrite. The packages mostly fit the product; a few dependencies point backwards. Everything a
driver, dashboard, log or the field pather page can see stays the same.

## The product

Robot code for a swerve demo robot and its simulator. Core concepts and who owns their state:

| Concept | Owner |
| --- | --- |
| Pose estimate, and telling others it was reset | `DriveOdometry` |
| Who drives the wheels (sticks, hub aim, quick turn, trip, pose-only, X lock) | `DriveControl` |
| Picked points, queue and page topics | `DriverPather` |
| One trip: plan, follow, extend, settle | `RouteDrive` |
| Route planning, a calculation from pose, points, field and limits | `pathing` |
| Chosen auto and its steps | `Autonomous`, `AutoSequence` |
| Which field is in use | `FieldGame` (`AvoidObstacles.refresh` must follow a change) |
| Headset trust and alignment | `QuestNavSubsystem`, `QuestPoseGate` |
| Tuning values | `Constants`, the file the team guide points to |

## Pain points, in priority order

1. **`pathing` and `subsystems/drive` depend on each other.** In `pathing`, only `DriverPather` and `RouteDrive` use the drive.
   Route planning can't be understood or changed apart from the drivetrain.
2. **`RouteDrive` (573 lines) mixes planning with running a trip.** `plan` runs on a background thread but reads the live drive.
3. **`pathing` and `simulation` depend on each other** through `Traffic`, which is on the live drive path, not just the simulator's.
4. **`Vision` imports `Robot`** only for `isSimulation()`/`isReal()`. That edge pulls `Robot` into a 22-class cycle.
5. **The red alliance check is copied six times:** `TurnController`, `DriveAlignment`, `DriveOdometry`, `BLinePaths`, `DriverPather`, `NavigationGrid`.
6. **Leftovers:** auto helpers in the route planner (`AutoStart`), drive methods nothing calls, constants nothing uses.
7. **No test** checks that dashboard and page topics exist, or that packages keep their direction.

Co-change, for context (90 commits, leaving out any touching over 25 main classes): `Constants` + `SwerveSubsystem` 17,
`RobotContainer` + `SwerveSubsystem` 15, `Constants` + `RobotContainer` 15. These are wiring and tuning hubs. That alone is no reason
to split them.

## Baseline

| Check | Result at 2bb3e1c |
| --- | --- |
| `./gradlew --offline clean test --profile` | 294 tests, 0 failures, 1 skipped, 71 s wall. One run, so flaky tests can't be ruled out |
| Slowest test classes | `QuestNavClockTest` 16.6 s, `AutoRouteTest` 9.6, `AimTuningTest` 8.2, `RoutePlannerWaitTest` 5.0, `DriverPatherTest` 3.2 |
| Route benchmark, 40 fixed standing starts (`5349c00`) | Mean 13.4 to 14.1 ms per plan, about 17 MB allocated, route digest `2f6eb2c0ef082db5` |
| Robot loop benchmark | NOT MEASURED yet |
| `TRAINING=1 ./gradlew test` | NOT RUN yet |

Measured by the performance peer on this Mac. Benchmark command:
`BENCHMARK=1 ./gradlew test --rerun --tests '*RoutePlanningBenchmark' --max-workers=1`.

Mac timings can't show whether roboRIO loop overruns are fixed. No robot data is available.

## Target

```
frc.robot               Robot, wiring, inputs, autos, ManualPoseFallback, Constants
  pather/       (new)   DriverPather, RouteDrive: picked points and the trip
  subsystems/drive/     wheels, pose, drive modes, BLine following
  subsystems/{questnav,vision,leds,trapdoor}/
  pathing/              TripPlanner (new), route planner, AvoidObstacles, Traffic
  field/                FieldGame, Alliance (new)
  simulation/           PageKeyboard
  util/
```

Allowed direction: `frc.robot` -> `pather` -> `subsystems/drive` -> `pathing` -> `field`. Any package may use `util` and
`Constants`. `Constants` is a named exception: it uses `FieldGame` and `LEDEffect` and stays one file. No package below
`frc.robot` may use `Robot`, `RobotContainer` or `RobotCoordinator`.

**One trip, end to end:** the page writes `Pather/Request` -> `DriverPather` queues the point -> RB starts a `RouteDrive` ->
`TripPlanner` plans on the background thread -> `SwerveSubsystem.followPath` follows it with BLine -> `DrivePaths` applies
`Traffic` and `AvoidObstacles` -> `DriveControl.settleAt` lands on the point.

### Compared with a full redesign

The strongest alternative: feature packages with their own constants, interfaces around the drive, autos in their own package.

| | Full redesign | This plan |
| --- | --- | --- |
| Correctness risk | High: tuned planner and drive code all moves | Low: two classes and `Traffic` move |
| Clarity, coupling | No cycles, more types to learn | Removes the package cycles above with one new class and one new package |
| Testability | Fakes possible for the drive | Planner testable without a drivetrain |
| Performance | No measured benefit | No measured benefit claimed |
| Migration cost | Most files and tests; team guide goes stale | About 10 main files plus the pather tests |

### Module mapping

| Now | Then | Why |
| --- | --- | --- |
| `RouteDrive` planning half | `pathing/TripPlanner` | Planning without the drive |
| `DriverPather`, rest of `RouteDrive` | `pather/` | Only pathing classes that use the drive |
| `simulation/Traffic` | `pathing/Traffic` | Used with `AvoidObstacles` on every path |
| `AutoStart.rememberedAuto`, `offsetMeters`, `offsetDegrees` | `frc.robot`, by `Autonomous` | Only `Autonomous` uses them |
| Everything else | Stays | Already fits |

## Steps

Each is its own commit (3 is three) and compiles alone. Reviewer is never the author.

| # | Step | Owner | Reviewer | Needs | Acceptance beyond a passing suite |
| --- | --- | --- | --- | --- | --- |
| 1 | `DashboardContractTest`: topics in both Elastic layouts, page topics and loop order, on a constructed robot | behavior | change | - | Fails when a topic is removed on purpose |
| 2 | Fixed-pose route benchmark and baseline | performance | design | - | Repeatable; saves route points for comparison |
| 3a | Extract `TripPlanner` | change | behavior | 1, 2 | Route digest identical. Tests for moving starts, leg-by-leg speed and previews, which the benchmark doesn't cover, written first and passing on the old code |
| 3b | Move `DriverPather`, `RouteDrive` to `pather` | change | behavior | 3a | Same test count; page topics unchanged |
| 3c | Move `Traffic` to `pathing` | change | behavior | 3b | `TRAINING=1` wave, before and after |
| 4 | `Alliance.isRed()` replaces six copies | design | change | 3b | Unknown alliance still counts as blue |
| 5 | `Vision` uses `RobotBase` | design | behavior | - | Compiles (vision is switched off, so no test runs it) |
| 6 | Auto helpers out of `AutoStart` | design | change | 3b | Their tests move with them |
| 7 | Delete uncalled drive methods and unused constants | design | behavior | 3b | No reference in code, team guide or tools |
| 8 | Import-rule test, including fully qualified names | change | design | 3c, 5 | Fails on a deliberate bad import |
| 9 | Run test classes in 2 to 4 processes, only if measured faster and stable | performance | change | - | Repeated full runs, no new failures; before and after times |
| 10 | README source map and "where the next feature goes" guide | behavior | performance | 3-8 | Paths exist |

**Checkpoint after 3c:** all four peers confirm that the pilot matches this plan, or revise the remaining steps, before 4, 6 and 7 start.

**Every step:** no test removed or weakened. Compare the test count before and after, since a moved test can silently stop running.

Optional, dropped if the result doesn't read better: share `giveWayField` + `AvoidObstacles.adjust` between `aimBetweenPaths`
and `settleAt` only; move test-only `simRamp`/`simFriction` to `DriveSimulation`, keeping the resets in `drivePoseOnly` and `zeroSimVelocity`.

**Step 3a details.** Moves `plan`, `routeOnce`, `fitRoute`, `passSpeed`, `planWhole`. One planner per `RouteDrive`, and a fresh one per
preview, as today. It takes a `Supplier<ChassisSpeeds>` read on the planner thread each time `routeOnce` runs; a value captured
earlier could change routes. The volatile preview and last-passed point keep today's timing. `RouteSpline.END_SPEED` and
`MOTION` are still cleared in `finally`. `RouteDrive` keeps the executor, `PLANNING`, `planAsync` and the trip lifecycle.

**Step 3b details.** `pathing` members become public only where the compiler requires it. `DriverPatherTest`, `RouteTrainer`, `RoutePlannerWait`
and its test use package-private pather members, `FinalApproachTest` uses `DriverPatherTest` helpers, and `DrivenCurveHistory` is shared
with `BezierRouteTest`. `RouteTrainingTest` keeps its class name, because `build.gradle` filters on it.

**Step 7 details.** Methods: `driveCommand` (2), `getTargetSpeeds` (2), `postTrajectory`, `getPitch`, `replaceSwerveModuleFeedforward`,
`getLastCommandedSpeed`, `getLastAvoidChange`, `setPoseKeepingSimRobot` and what only they use. Keep SysId (hardware calibration),
`setupPhotonVision`, `ROBOT_MASS` and `CHASSIS` (team guide). The other 16 constants with no user are checked against the guide first.

**Rollback.** `git revert` the step's commit, newest first. Step 3 reverts as 3c, 3b, 3a. The last passing combined commit is always kept.

## Must not change

- Dashboard and page topic names, types and write behavior. `swerve/Max Speed (ft per s)`, `Tuning/*`, `Pather/X`, `Y`, `Set X Y` and
  `Clear` are written from both sides and must not go through `Dashboard`'s repeat filter.
- AdvantageKit roots (`Drive`, `Gyro`, `QuestNav`, `TrapDoor`, `LEDs`, `Auto`) and their field names, or old logs stop replaying.
- Controller bindings, joystick 0 = driver and 1 = operator, `ws://localhost:3300/wpilibws`.
- Persistent settings `Auto/Last Selected` and `Auto/Test Start Anywhere`.
- For robot-sim-tools: the `TRAINING*`, `TRAIN_SHARDS` and `BEZIER_*` variables, `training/batch/` output, the `fetchFieldPicker` task and
  `gradle/field-picker.gradle`.
- Auto, path and deploy file names. `FieldGame` reads `elastic-layout.json`, so that file is robot input.
- Loop order (buttons, pather, driver control, operator status, LEDs) and the order of pose reset listeners.
- Which resets clear a held heading or turn. `resetOdometry`, `poseWasReset` and `resetEstimator` never clear by themselves.
- Tuning values, including three slightly different field widths (8.069, 8.052, 8.07 m).
- Decisions reported to us as the user's: BLine only; no custom speed correction; no drive-to-start or correction between
  auto paths; no state-machine rewrite until there is loop data from the real robot.

## Two real changes replayed

- **8da022a, final approach.** Touched `Constants`, `RouteDrive`, `DriveControl`, `FinalApproach`, `SwerveSubsystem` and 2 tests. In the target the
  same files change except that `RouteDrive` is in `pather`; the planner isn't touched. `SwerveSubsystem` changed only to expose
  `simRamp`/`simFriction`, so the optional move would likely spare it. Tests: `FinalApproachTest`, `DriverPatherTest`.
  No rule was duplicated. **No large saving claimed.**
- **859633a, slide correction and headset clock.** Several fixes in one commit. The drive and QuestNav parts meet through suppliers passed in
  `RobotCoordinator`, which stays. The target changes the same files. The new contract test would have checked its two rearranged layouts.

The gain is a clear direction, a planner that can be read and tested alone, and checks on contracts nothing tests today.

## Performance

| Hypothesis | Result |
| --- | --- |
| Parsing `navgrid.json` once and caching clearance makes planning faster | No measurable difference in performance's trial. Dropped |
| Running test classes in 2 to 4 processes shortens the 71 s suite | Not measured yet (step 9) |

No speedup of the robot code is claimed. The refactor should leave plan time within the benchmark's normal variation.

## Risks and open questions

- The page and simulator bridge aren't exercised by Java tests beyond their topics.
- The team guide is in another repository and names source paths. We flag it to the user and don't edit it.
- Deferred: replacing the planner's `ThreadLocal`s with arguments, splitting `DriverPather`, splitting `Constants`, and merging the reset + `headingWasReset()` pairs
  (the sites differ in order, and history shows no bug from them).

## Suspected bugs (for the user; from reading, not reproduced, not fixed here)

1. Test-mode Y (drive 1 m) measures from the field origin, not from the start, so it ends at once nearly everywhere.
2. Test-mode Start zeroes the gyro without clearing a held heading or turn, unlike the other reset buttons.
3. After the simulator switches fields, `LearnedRoutes` keeps the first field's hand-drawn corrections.
4. Heading Hold is read straight from the dashboard, so replay doesn't use the recorded setting.
5. Field width has three values: 8.069, 8.052 and 8.07 m.

## Agreement

| Peer | Revision reviewed | Verdict |
| --- | --- | --- |
| behavior | | |
| performance | | |
| change | | |
| design | | |
