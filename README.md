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
| [`src/main/deploy`](src/main/deploy) | PathPlanner assets, swerve configs, Elastic layouts, and the field picker site served by the robot |
| [`src/test`](src/test) | Java tests by feature, whole robot integration tests, and browser keyboard tests |
| [`tools`](tools) | Route training and scenario reports |

Open the project in WPILib VS Code or use the Gradle wrapper with the WPILib JDK. Run `./gradlew test` for the Java suite and `node --test src/test/js/pather-keyboard.test.mjs` for the browser keyboard tests.

The [team guide](docs/1208-Demo-Bot-Documentation.html) covers driver controls, the Elastic dashboard, autonomous setup, QuestNav calibration and fallback, and simulator tools. See the [CI and test guide](docs/1208-Demo-Bot-Documentation.html#ci) for the full test suite.

The Auto Chooser restores the last valid selection at startup. A fresh robot or a missing auto starts on `None`. Verify the selection in Elastic before enabling autonomous.

## Simulator controller bridge

The macOS and Windows apps live in [LJMOO7/sim-controller-bridge](https://github.com/LJMOO7/sim-controller-bridge). Clone that repository separately and follow its build instructions (`macos/build-app.sh` or `windows/build.sh`). Existing installed apps and saved settings continue to work.

Run `./gradlew simulateJava` here, turn off the simulator GUI’s Driver Station (**DS → Turn off DS**), then open the bridge. The endpoint remains `ws://localhost:3300/wpilibws`; driver and operator remain joystick 0 and 1. Keep sticks centered when enabling. The robot’s WebSocket server and field picker remain in this repository. Building or deploying the robot does not require the bridge checkout.

## Match logs and replay

On the roboRIO, AdvantageKit writes WPILOG files to a FAT32 USB drive at `/U/logs` and publishes live telemetry to NetworkTables. Normal simulation writes to `logs/` and keeps the simulator and controller bridge available. Logs include YAGSL module positions and states, robot-relative velocity, gyro yaw and turn rate, timestamped QuestNav frames and tracking status, trapdoor sensor/command data, and the LED state, effect, priority and RGB output.

Copy a match log to your computer and replay it with the WPILib JDK.

```sh
AKIT_LOG_PATH=/absolute/path/to/match.wpilog ./gradlew simulateJava
```

Replay uses the recorded Driver Station data, wheel positions, gyro readings, and QuestNav frames. It rebuilds the drive pose estimate and runs the QuestNav fusion decisions again. Trapdoor and LED IO avoid opening hardware during replay. Trapdoor inputs contain sensors only; its goal, states and profiled motor reference are recalculated as outputs. The trapdoor uses a trapezoid profile with speed in rotations/second and acceleration in rotations/second squared, including when a trigger changes or agitation reverses the goal. Open the resulting `*_replay.wpilog` in AdvantageScope and compare the `RealOutputs` and `ReplayOutputs` trees. The replay estimator runs at the logged robot-loop rate. YAGSL can sample odometry faster on the robot.
