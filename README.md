# QELib

QELib provides a Java autonomous trajectory follower and a shared current-budget allocator for WPILib 2026.

## Run QELib with the Rebuilt robot simulator

Use a Java 17 JDK, such as the JDK installed with WPILib 2026. From this repository, build a local Java vendordep:

```sh
./gradlew -PreleaseMode -PqelibLocalVersion=0.0.12-sim publishJavaPublicationToMavenRepository vendordepJson
```

In a development checkout of the Rebuilt robot project, apply the [robot integration patch](examples/rebuilt-qelib-simulation.patch). The patch adds simulation-only autonomous options to the real robot's chooser. Replace the checkout's existing `vendordeps/QELib.json` with `build/repos/releases/QELib.json` from this library. The generated JSON points to the Maven repository on this machine, so regenerate it after moving the QELib checkout.

```sh
# Run from the Rebuilt checkout. Adjust the QELib path if the repos are not siblings.
git apply ../QELib/examples/rebuilt-qelib-simulation.patch
cp ../QELib/build/repos/releases/QELib.json vendordeps/QELib.json
./gradlew dependencyInsight --configuration runtimeClasspath --dependency qelib-java
./gradlew simulateJava -PqelibSimGui
```

Select **QELib straight-line test** or **QELib turn test** in Rebuilt's **Auto Choices** dashboard chooser, then enable Autonomous in the simulator. The straight-line command requests a one-meter move backward from the robot's starting pose. The turn commands a 45-degree rotation. Each run starts from the simulated chassis pose and aligns odometry with it. The existing robot drivetrain consumes QELib's robot-relative speed requests and supplies estimated pose and measured chassis speed.

In AdvantageScope, compare `QELib/RequestedSpeeds`, `QELib/MeasuredSpeeds`, and `AutoDrive/SetpointsOptimized` when the robot responds slowly. Compare `QELib/EstimatedPose` with `FieldSimulation/RobotPosition` to spot odometry drift. The full-path pass condition is `QELib/Outcome = SUCCEEDED` and a simulated physical pose near `QELib/Goal`. Both full-path trials timed out in the existing Rebuilt simulator, which also reported simulated brownouts. The drivetrain response still needs investigation before treating these examples as a hardware readiness check. [WPILib robot simulation guide](https://docs.wpilib.org/en/stable/docs/software/wpilib-tools/robot-simulation/introduction.html)

Run `./gradlew test --tests frc.robot.QELibSimulationTest` in Rebuilt for the automated wiring check. It starts the regular robot loop, selects the QELib auto through NetworkTables, verifies the chassis-speed request, and disables the robot to check interruption and the zero-speed request.

For another robot project, wire the same command to that drivetrain's field-pose estimator, measured robot-relative chassis speeds, and robot-relative velocity consumer. Let the project's real and simulated I/O implementations supply the measurements. The optional clock-rate cap supplied to `FollowGovernedTrajectoryCommand` slows or holds the reference while feedback stays active. Motion permission controls whether the command continues running.

The included Rebuilt options are only registered in physics simulation. For a hardware test, create an explicit low-speed auto based on a known field start pose, use the real estimator and drivetrain, and verify enable, cancellation, and stopping behavior. Deploy from the robot project with `./gradlew deploy`. Use a team-accessible Maven repository and a fresh release version when sharing the vendordep.

## Library tests

Run `python3 scripts/run_tests.py` with a Java 17 JDK for the Java unit tests and the independent chassis simulation. Those tests cover interpolation, clock-rate control, tracking and settling, motion permission and command lifecycle, event timing, current allocation, and known legacy behavior.

## Layout

The build is split into 3 libraries. A java library is built. This has access to all of wpilib, and also can JNI load the driver library.

A driver library is built. This should contain all low level code you want to access from both C++, Java and any other text based language. This will not work with LabVIEW. This library has access to the WPILib HAL and wpiutil. This library can only export C symbols. It cannot export C++ symbols at all, and all C symbols must be explicitly listed in the symbols.txt file in the driver folder. JNI symbols must be listed in this file as well. This library however can be written in C++. If you attempt to change this library to have access to all of wpilib, you will break JNI access and it will no longer work.

A native C++ library is built. This has access to all of wpilib, and access to the driver library. This should implment the standard wpilib interfaces.

## Customizing
For Java, the library name will be the folder name the build is started from, so rename the folder to the name of your choosing. 

For the native impl, you need to change the library name in the exportsConfigs block of build.gradle, the components block of build.gradle, and the taskList input array name in publish.gradle.

For the driver, change the library name in privateExportsConfigs, the driver name in components, and the driverTaskList input array name. In addition, you'll need to change the `lib library` in the native C++ impl component, and the JNI library name in the JNI java class.

For the maven artifact names, those are all in publish.gradle about 40 lines down.

## Building and editing
This uses gradle, and uses the same base setup as a standard GradleRIO robot project. This means you build with `./gradlew build`, and can install the native toolchain with `./gradlew installRoboRIOToolchain`. If you open this project in VS Code with the wpilib extension installed, you will get intellisense set up for both C++ and Java.

Use `./gradlew jar -PreleaseMode` for the Java JAR. The full `./gradlew build -PreleaseMode` also builds configured native targets. For normal publication, the top-level version in `QELib.json` controls the artifact and generated vendordep versions. The `qelibLocalVersion` property overrides that version for local testing and switches the generated vendordep to the local Maven repository.

## Checking Vendordep
After you've published your library to maven, you can use the [vendordep checker](https://github.com/wpilibsuite/vendor-json-repo/blob/main/check.py) to check for common errors, such as not publishing all dependencies, and ensuring that all architectures are correct.

## Listing Vendordep in VS Code Dependency Manager
Follow the directions at [WPILib Vendor JSON Repository](https://github.com/wpilibsuite/vendor-json-repo/blob/main/README.md) to get a Vendordep included in the [VS Code Dependency Manager](https://docs.wpilib.org/en/stable/docs/software/vscode-overview/3rd-party-libraries.html#installing-libraries)
