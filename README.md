# Team 1208 robot code

This is the WPILib Java project for Team 1208’s demo robot and simulator.

## Where to work

| Area | Contents |
| --- | --- |
| [`frc.robot`](src/main/java/frc/robot) | Robot lifecycle, controller bindings, subsystem coordination, manual pose fallback, and shared constants |
| [`subsystems`](src/main/java/frc/robot/subsystems) | Drivetrain and its heading controls, PhotonVision, QuestNav, LEDs, and trap door |
| [`pather`](src/main/java/frc/robot/pather) | The driver’s field pather: picked points and the trip through them |
| [`pathing`](src/main/java/frc/robot/pathing) | Route planning, obstacle clearance and giving way to other robots. Nothing here moves the robot |
| [`field`](src/main/java/frc/robot/field) | Field selection and geometry |
| [`simulation`](src/main/java/frc/robot/simulation) | Simulator keyboard input |
| [`src/main/deploy`](src/main/deploy) | Autos and paths, swerve configs and Elastic layouts (the field pather page is downloaded here at deploy time) |
| [`src/test`](src/test) | Java tests by feature and whole robot integration tests |

The robot’s application and test source is Java. Gradle wrappers, vendor JSON, autos and paths, CI configuration, and license files stay here because the FRC project needs them. Companion app, web, and Python tool sources live in the related repositories below. GitHub’s language breakdown is configured in `.gitattributes` to count Java source; it may lag behind a push while GitHub recalculates its cached statistics.

Open the project in WPILib VS Code or use the Gradle wrapper with the WPILib JDK. Run `./gradlew test` for the Java suite.

The [team guide](https://github.com/LJMOO7/1208-robot-documentation) covers driver controls, the Elastic dashboard, autonomous setup, QuestNav calibration and fallback, and simulator tools, including the [CI and test guide](https://github.com/LJMOO7/1208-robot-documentation/blob/main/index.html#ci).

The route training scripts live in [LJMOO7/robot-sim-tools](https://github.com/LJMOO7/robot-sim-tools). Training waves write to `training/batch/`, which is ignored by Git. The Python field-picker deployment regression harness also lives in that tools repo (`tests/test_field_picker.py`). Robot CI checks out a pinned tools commit and runs it against this project; the robot checkout itself needs no Python source.

The Auto Chooser restores the last valid selection at startup. A fresh robot or a missing auto starts on `None`. Verify the selection in Elastic before enabling autonomous.

## Adding a feature

Packages depend in one direction: `frc.robot` → `pather` → `subsystems/drive` → `pathing` → `field`. Any of them may use `util` and `Constants`. `PackageRulesTest` fails when a class uses a package it shouldn’t, or WPILib’s command framework, which this robot doesn’t use.

| To change | Start in | Test with |
| --- | --- | --- |
| A button or trigger | `RobotContainer`, whose `periodic()` is the whole robot loop in order; read new inputs in `DriverInputs` | `ModesAndButtonsTest`, `DriverControlsTest` |
| Something new that takes the drive from the sticks | A `DriveAction`, started with `DriveControl.request`. Only one runs at a time. Give it an enum if it has steps, as `RouteDrive` does | `ModesAndButtonsTest`: what interrupts it, and what disabling does |
| How the robot turns, aims or holds its heading | `subsystems/drive`: `DriveControl` decides what drives, `TurnController` how it turns to a target, `HeadingHold` how it keeps its heading | `AimTuningTest`, `HeadingHoldTest`, `DriveStateTest` |
| Where a route goes | `pathing`; `TripPlanner` is the way in | `TripPlannerTest`, `AutoRouteTest`, and the route benchmark below |
| What happens during a driver’s trip | `pather/RouteDrive`, or `DriverPather` for picking points and the page | `DriverPatherTest`, `TripPlanningTest` |
| An auto | JSON in `src/main/deploy/autos`; new kinds of step in `AutoSequence` and `Autonomous` | `AutoSequenceTest`, `BLineAutoTest` |
| What one subsystem tells another | Pass it in `Superstructure`, as QuestNav gets the pose, instead of importing the other subsystem | That subsystem’s tests |
| A tuning value | `Constants` | The test for whatever uses it |

Dashboard and page topic names are used outside this code. `DashboardContractTest` fails when one on an Elastic layout or the field pather page goes missing.

After changing route planning, compare its routes and speed with the version before, on the same computer:

```sh
BENCHMARK=1 ./gradlew test --rerun --tests '*RoutePlanningBenchmark' --max-workers=1 -i
```

A change that shouldn’t alter routes must print the same `routes` values. Passing in the simulator doesn’t show that a change works on the robot.

## Related repositories

These used to live here and now have their own repos:

| Repo | What it holds |
| --- | --- |
| [sim-controller-bridge](https://github.com/LJMOO7/sim-controller-bridge) | macOS and Windows apps that feed controllers and the keyboard into the simulator |
| [field-pather](https://github.com/LJMOO7/field-pather) | The field pather page; deploys download the pinned commit into `src/main/deploy/` |
| [robot-sim-tools](https://github.com/LJMOO7/robot-sim-tools) | Route training scripts |
| [1208-robot-documentation](https://github.com/LJMOO7/1208-robot-documentation) | The team guide |

## Simulator controller bridge

The macOS and Windows apps live in [LJMOO7/sim-controller-bridge](https://github.com/LJMOO7/sim-controller-bridge). Clone that repository separately and follow its build instructions (`macos/build-app.sh` or `windows/build.sh`). Existing installed apps and saved settings continue to work.

Run `./gradlew simulateJava` here, turn off the simulator GUI’s Driver Station (**DS → Turn off DS**), then open the bridge. The endpoint remains `ws://localhost:3300/wpilibws`; driver and operator remain joystick 0 and 1. Keep sticks centered when enabling. A focused, idle Field Pather page leaves physical controller inputs available, including RB to start/skip points; holding driving keys takes keyboard control. The robot’s WebSocket server remains in this repository. Building or deploying the robot does not require the bridge checkout.

## Field Pather page

The field pather page lives in [LJMOO7/field-pather](https://github.com/LJMOO7/field-pather), with its browser keyboard tests, and isn't stored here. `gradle/field-picker.gradle` pins a field-picker commit (`fieldPickerCommit`). `./gradlew fetchFieldPather` downloads that commit into `src/main/deploy/` (`pather.html`, `pather.js`, `pather-fields/`, ignored by Git), and every deploy and simulator run does it first, so the robot keeps serving the page on port 5800.

Without internet, a deploy uses a complete existing copy or restores it from the validated archive cache. With `--offline`, no download is attempted. If neither is available, deployment or simulator startup fails with instructions to fetch the page online; it never silently deploys a missing page. Downloads have five-second connection and read timeouts, and invalid downloads preserve the working copy. Before an event, deploy, start the simulator or run `./gradlew fetchFieldPather` once with internet. To ship a newer page, push it to field-picker, then put its commit in `fieldPickerCommit` in `gradle/field-picker.gradle`. To try an unpushed change in the simulator, run `./sync-to-robot.sh ../2026CampClaude` from field-picker; delete `src/main/deploy/field-picker.version` to go back to the pinned commit.

The robot side of the page (`DriverPather`, `PageKeyboard`, the `Pather/` NetworkTables topics and `pather/corrections.json`) stays here.

## Autos and paths

All path following uses [BLine](https://docs.bline.dev/), both for autos and for the routes the field pather plans.

- `src/main/deploy/autos/paths/*.json`: paths, drawn for the blue alliance. Edit them in BLine Web.
- `src/main/deploy/autos/sequences/*.json`: autos. Each file becomes a choice on the dashboard. Its steps run in
  order: `{"path": "New Path"}`, `{"wait_seconds": 3}`, `{"event": "Auto Aim"}` or `{"event": "Stop Auto Aim"}`.
  With `"reset_pose": true` the pose is set to the first path's start as the auto begins.
- `src/main/deploy/autos/config.json`: default limits for paths that don't set their own.

BLine drives in a straight line from wherever the robot is to a path's first point, and doesn't know about
obstacles. Place the robot on the start, and draw paths so that each one begins where the last one ended.

BLine keeps to each segment's top speed but doesn't slow down ahead of a slower one, so give the segments before
a slow part or the end lower limits, as the existing paths do. Following gains are in `Constants.BLine`.

## Loop timing

Loops over 20 ms are counted in `Loop/20ms Overruns` on the dashboard. `Loop/Overrun Causes` says which part of the code took the longest in them, such as `Swerve 12, Memory cleanup 5`, and `Loop/Last Overrun` lists the time of every part in the latest one. The part called `Commands` is whatever has the drive: the driver, an auto or a trip. It keeps its old name so new logs compare with older ones. The average and longest time of each part, every second, are under `LoopTiming` in the log and in AdvantageScope. AdvantageKit's own logging runs outside these; see `LoggedRobot/LogPeriodicMS`.

Status values sent every loop go through `Dashboard`, which skips repeats. Use `SmartDashboard` for anything the dashboard can also change.

## Match logs and replay

On the roboRIO, AdvantageKit writes WPILOG files to a FAT32 USB drive at `/U/logs` and publishes live telemetry to NetworkTables. Normal simulation writes to `logs/` and keeps the simulator and controller bridge available. Logs include YAGSL module positions and states, robot-relative velocity, gyro yaw and turn rate, timestamped QuestNav frames and tracking status, trapdoor sensor/command data, and the LED state, effect, priority and RGB output.

Copy a match log to your computer and replay it with the WPILib JDK.

```sh
AKIT_LOG_PATH=/absolute/path/to/match.wpilog ./gradlew simulateJava
```

Replay uses the recorded Driver Station data, wheel positions, gyro readings, and QuestNav frames. It rebuilds the drive pose estimate and runs the QuestNav fusion decisions again. Trapdoor and LED IO avoid opening hardware during replay. Trapdoor inputs contain sensors only; its goal, states and profiled motor reference are recalculated as outputs. The trapdoor uses a trapezoid profile with speed in rotations/second and acceleration in rotations/second squared, including when a trigger changes or agitation reverses the goal. Open the resulting `*_replay.wpilog` in AdvantageScope and compare the `RealOutputs` and `ReplayOutputs` trees. The replay estimator runs at the logged robot-loop rate. YAGSL can sample odometry faster on the robot.
