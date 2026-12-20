# Team 1208 robot code

This is the WPILib Java project for Team 1208’s demo robot and simulator.

## Where to work

| Area | Contents |
| --- | --- |
| [`frc.robot`](src/main/java/frc/robot) | Robot lifecycle, controller bindings, subsystem coordination, manual pose fallback, and shared constants |
| [`subsystems`](src/main/java/frc/robot/subsystems) | Drivetrain and its heading controls, PhotonVision, QuestNav, LEDs, and trap door |
| [`pathing`](src/main/java/frc/robot/pathing) | Autonomous start correction, route generation and following, obstacle clearance, and the driver’s field picker |
| [`field`](src/main/java/frc/robot/field) | Field selection and geometry |
| [`simulation`](src/main/java/frc/robot/simulation) | Simulator keyboard input, autonomous scenarios, and simulated traffic |
| [`src/main/deploy`](src/main/deploy) | PathPlanner assets, swerve configs, Elastic layouts, and a synced copy of the field picker page served by the robot |
| [`src/test`](src/test) | Java tests by feature and whole robot integration tests |

Open the project in WPILib VS Code or use the Gradle wrapper with the WPILib JDK. Run `./gradlew test` for the Java suite.

The [team guide](https://github.com/LJMOO7/1208-robot-documentation) covers driver controls, the Elastic dashboard, autonomous setup, QuestNav calibration and fallback, and simulator tools, including the [CI and test guide](https://github.com/LJMOO7/1208-robot-documentation/blob/main/index.html#ci).

The scenario report page and route training scripts live in [LJMOO7/robot-sim-tools](https://github.com/LJMOO7/robot-sim-tools). **Run Scenarios** in the simulator writes its report to `logs/scenario-report/`, and training waves write to `training/batch/`; both are ignored by Git.

The Auto Chooser restores the last valid selection at startup. A fresh robot or a missing auto starts on `None`. Verify the selection in Elastic before enabling autonomous.

## Related repositories

These used to live here and now have their own repos:

| Repo | What it holds |
| --- | --- |
| [sim-controller-bridge](https://github.com/LJMOO7/sim-controller-bridge) | macOS and Windows apps that feed controllers and the keyboard into the simulator |
| [field-picker](https://github.com/LJMOO7/field-picker) | The field picker page; the robot serves a synced copy from `src/main/deploy/` |
| [robot-sim-tools](https://github.com/LJMOO7/robot-sim-tools) | The scenario report page and route training scripts |
| [1208-robot-documentation](https://github.com/LJMOO7/1208-robot-documentation) | The team guide |

## Simulator controller bridge

The macOS and Windows apps live in [LJMOO7/sim-controller-bridge](https://github.com/LJMOO7/sim-controller-bridge). Clone that repository separately and follow its build instructions (`macos/build-app.sh` or `windows/build.sh`). Existing installed apps and saved settings continue to work.

Run `./gradlew simulateJava` here, turn off the simulator GUI’s Driver Station (**DS → Turn off DS**), then open the bridge. The endpoint remains `ws://localhost:3300/wpilibws`; driver and operator remain joystick 0 and 1. Keep sticks centered when enabling. The robot’s WebSocket server remains in this repository. Building or deploying the robot does not require the bridge checkout.

## Field picker page

The field picker page lives in [LJMOO7/field-picker](https://github.com/LJMOO7/field-picker), with its browser keyboard tests. The robot serves a copy from `src/main/deploy/` (`pather.html`, `pather.js`, `pather-fields/`) on port 5800, so it still deploys without the other checkout. `field-picker.version` records which commit the copy came from.

Don't edit the copy here. Make changes in the field-picker repo, then run `./sync-to-robot.sh ../2026CampClaude` there and commit the result in this repo. `./sync-to-robot.sh --check ../2026CampClaude` reports whether the copy is out of date. The robot side of the page (`DriverPather`, `PageKeyboard`, the `Pather/` NetworkTables topics and `pather/corrections.json`) stays here.

## Match logs and replay

On the roboRIO, AdvantageKit writes WPILOG files to a FAT32 USB drive at `/U/logs` and publishes live telemetry to NetworkTables. Normal simulation writes to `logs/` and keeps the simulator and controller bridge available. Logs include YAGSL module positions and states, robot-relative velocity, gyro yaw and turn rate, timestamped QuestNav frames and tracking status, trapdoor sensor/command data, and the LED state, effect, priority and RGB output.

Copy a match log to your computer and replay it with the WPILib JDK.

```sh
AKIT_LOG_PATH=/absolute/path/to/match.wpilog ./gradlew simulateJava
```

Replay uses the recorded Driver Station data, wheel positions, gyro readings, and QuestNav frames. It rebuilds the drive pose estimate and runs the QuestNav fusion decisions again. Trapdoor and LED IO avoid opening hardware during replay. Trapdoor inputs contain sensors only; its goal, states and profiled motor reference are recalculated as outputs. The trapdoor uses a trapezoid profile with speed in rotations/second and acceleration in rotations/second squared, including when a trigger changes or agitation reverses the goal. Open the resulting `*_replay.wpilog` in AdvantageScope and compare the `RealOutputs` and `ReplayOutputs` trees. The replay estimator runs at the logged robot-loop rate. YAGSL can sample odometry faster on the robot.
