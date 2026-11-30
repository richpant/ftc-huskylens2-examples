# FTC HuskyLens 2 Examples

Two FTC Java examples for **HuskyLens 2**: identify AprilTags and track a taught pollen game piece. The project opens directly in Android Studio and includes a new I2C driver adapted from [DFRobot_HuskylensV2](https://github.com/DFRobot/DFRobot_HuskylensV2), built into the official [FTC Robot Controller](https://github.com/FIRST-Tech-Challenge/FtcRobotController) project.

**The project builds successfully, and all 20 automated checks pass. Physical camera, wiring, recognition, and motor behavior still need testing on your robot.**

## Examples

| Driver Station TeleOp name | What it does |
| --- | --- |
| **HuskyLens 2: AprilTags** | Displays decoded tag content, the camera's learned ID, center coordinates, size, and horizontal offset. No motors required. |
| **HuskyLens 2: Pollen Tracker** | Tracks a taught pollen game piece and reports left / center / right. Optional hold-A turning and forward approach are included; motors start disabled. |

The instructions below also appear in the [HTML setup guide](HUSKYLENS2_START_HERE.html). Download the project and open that file in a browser to view the formatted guide.

## 1. Connect the camera

1. Use a **HuskyLens 2** with firmware **1.4.2 or newer** implementing the current protocol's **14-byte fixed data area**. Let the camera finish booting.
2. In the camera's system settings, select **I2C**. The 7-bit address is **`0x50`**; the driver sets it automatically. Use the hub's normal **100 kHz** bus setting.
3. Connect camera data and clock to an available Control Hub or Expansion Hub I2C bus, with a common ground. Match signal labels and manufacturer pin diagrams: connector wire order can differ.

| Signal | Connection |
| --- | --- |
| SDA | Camera SDA to hub I2C SDA, using level conversion if required. |
| SCL | Camera SCL to hub I2C SCL, using level conversion if required. |
| GND | Camera, camera power supply, and hub share ground. |
| Camera power | Use the DFRobot power board or a properly regulated supply suitable for the camera. Keep external 5 V separate from the hub's I2C 3.3 V power pin. |

**Power and logic:** DFRobot specifies 3.3–5 V and 1.5–3 W for the camera. REV's I2C supply is 3.3 V with 500 mA shared, and its signal inputs allow up to 3.3 V. At 3 W the camera exceeds that power budget. Use suitable independent camera power and ensure SDA/SCL stay at 3.3 V on the hub side; use an I2C level converter for 5 V signals. The power board recommendation alone does not establish hub-side logic compatibility.

Manufacturer references: [camera specifications](https://www.dfrobot.com/huskylens/huskylens2/), [DFRobot power board](https://wiki.dfrobot.com/sen0638/docs/22601), [I2C settings](https://wiki.dfrobot.com/sen0638/docs/22600), [REV I2C wiring](https://docs.revrobotics.com/duo-control/sensors/i2c), and [hub specifications](https://docs.revrobotics.com/duo-control/control-system-overview/control-hub-basics).

## 2. Open, build, and configure the FTC robot

1. Clone or download this repository. Open its **root folder** in Android Studio and allow Gradle sync to finish. The project uses upstream **FTC SDK 12.0.0**. The upstream SDK requires **Android Studio Narwhal 3 Feature Drop or newer**.
2. If Android Studio asks for an Android SDK location, select your installed SDK. The project compiles against **Android API 30**. Local SDK paths are excluded from Git.
3. When ready for hardware testing, connect the robot controller and run the **TeamCode** application from Android Studio. This installs the Robot Controller app from this project. Use a compatible Driver Station version.
4. On the Driver Station, open **Configure Robot**, edit the hub, open the I2C bus connected to the camera, and add **DFRobot HuskyLens 2**.
5. Name the camera exactly **`huskylens2`**. Save and activate the robot configuration.
6. Select an example from the **TeleOp** list under **HuskyLens 2**. Tap **INIT**, check the connection message, then tap **START**.

The custom device type appears after installing the app containing this driver. The SDK's existing **HuskyLens** entry uses a different protocol. Choose **DFRobot HuskyLens 2** for these examples.

## 3. Identify AprilTags

Source: [HuskyLens2AprilTags.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/huskylens2/HuskyLens2AprilTags.java)

1. On the camera, open **Tag Recognition**. Set **Dict** to match the printed tag family. For tag36h11 prints, select **`APRIL_TAG36H11`**.
2. Run **HuskyLens 2: AprilTags** and place one or more printed tags in view.
3. Read **content** for the decoded tag information. **Learned ID** is a separate camera-assigned number used when you teach a tag. An unlearned tag can have learned ID **0** while still supplying decoded content.
4. To select a particular tag, copy its exact displayed content into **`TARGET_TAG_CONTENT`** in the source file. An empty string accepts all visible tags.

The example assumes a **640 × 480** image coordinate system with center **(320, 240)**:

```text
horizontal error = (x - 320) / 320
negative = left
zero     = centered
positive = right
```

The common result packets supply image coordinates and tag content. They do not supply the calibrated pose data needed for FTC field localization or distance in inches.

Reference: [DFRobot Tag Recognition guide](https://wiki.dfrobot.com/sen0638/docs/22625).

## 4. Teach and track pollen

Source: [HuskyLens2PollenTracker.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/huskylens2/HuskyLens2PollenTracker.java)

1. On the camera, select **Object Tracking**. Drag a box around the actual pollen game piece on the touchscreen; release to teach the target.
2. Confirm that the camera tracks the target and note its learned ID. The code defaults to **`POLLEN_LEARNED_ID = 1`**; change it to match your camera. Naming the target **Pollen** is optional.
3. Run **HuskyLens 2: Pollen Tracker**. Move the game piece left, center, and right. Telemetry shows its position, size, image region, raw confidence, and suggested movement.
4. Remove the piece from view. The display should report **NOT FOUND**, with suggested movement returning to zero.

Object Tracking follows one taught object. To detect several pieces by their shared color:

1. Teach the pollen color in the camera's **Color Recognition** mode.
2. Change **`ALGORITHM`** to **`HuskyLens2.COLOR_RECOGNITION`** in the pollen example.
3. Set **`POLLEN_LEARNED_ID`** to the learned color's ID.

The example selects the largest matching block. Other objects sharing that color can also be detected. This is a **taught-target example**, not a pretrained pollen detector. Test it with actual game pieces, background, lighting, and camera angle. Adjust the image constants if the camera reports a coordinate range other than 640 × 480.

References: [Object Tracking](https://wiki.dfrobot.com/sen0638/docs/22614) and [Color Recognition](https://wiki.dfrobot.com/sen0638/docs/22615).

## 5. Optional robot drive assistance

With **`ENABLE_DRIVE_ASSIST = false`**, the pollen example requires no motors in the robot configuration.

To enable movement:

1. Configure four drive motors as **`lf`**, **`rf`**, **`lb`**, and **`rb`**. The code assumes a forward-facing camera, conventional four-wheel drive, and reversed left motors. Check directions for your robot.
2. Set **`ENABLE_DRIVE_ASSIST = true`**. Keep **`STOP_WIDTH_PIXELS = 0`** for the first test; this permits turning only.
3. Support the robot with its wheels clear of the floor. Hold gamepad 1 **A** and place the target on the right. Confirm that the robot turns right; change **`TURN_SIGN`** to **`-1.0`** if necessary.
4. Verify that releasing **A**, losing the target, and pressing **STOP** all halt the motors.
5. For a slow forward approach, put pollen at your desired stopping position. Read its width in telemetry and set **`STOP_WIDTH_PIXELS`** to that measured value. Test again in a clear area at low speed.

| Setting / behavior | Default |
| --- | --- |
| Motor assistance | Disabled |
| Forward approach | Disabled until a positive stopping width is entered |
| Maximum forward power | 0.15 |
| Maximum turn power | 0.18 |
| Required camera request duration for assistance | Less than 250 ms |
| Movement control | Hold gamepad 1 A |
| Target loss / release A / STOP | Halt motors |

The robot stops before each camera request, so motion may pulse. This example includes no joystick driving or intake control. Apparent target width is a stopping cue, not a calibrated distance measurement or obstacle detector; angle and occlusion affect it.

## Files

| File | Purpose |
| --- | --- |
| [HuskyLens2.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/huskylens2/HuskyLens2.java) | FTC device registration, registerless I2C transport, handshake, algorithm switching, timeouts, and complete result reads. |
| [HuskyLens2Setup.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/huskylens2/HuskyLens2Setup.java) | Shared INIT connection retry and visible diagnostics. |
| [HuskyLens2Protocol.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/huskylens2/HuskyLens2Protocol.java) | Message encoding, checksum validation, stream decoding, and block/text parsing. |
| [HuskyLens2AprilTags.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/huskylens2/HuskyLens2AprilTags.java) | AprilTag identification example. |
| [HuskyLens2PollenTracker.java](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/huskylens2/HuskyLens2PollenTracker.java) | Pollen tracking and optional drive assistance. |
| [HuskyLens2Test.java](TeamCode/src/test/java/org/firstinspires/ftc/teamcode/huskylens2/HuskyLens2Test.java) | Automated protocol and simulated I2C checks. |
| [HTML setup guide](HUSKYLENS2_START_HERE.html) | Browser-friendly version of these setup instructions. |

To use these examples in another FTC project, copy the entire **`huskylens2`** folder from **`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`** into the corresponding source folder in that project. No additional runtime dependency is required. Copying the tests is optional; they use JUnit 4.13.2.

## Build and automated checks

From the project root on macOS or Linux:

```sh
bash ./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```

On Windows:

```bat
gradlew.bat :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```

**Verified:** successful debug APK build and **20 passing checks** covering request bytes, split frames, bad checksums, adjacent messages, little-endian values, UTF-8 strings, tag-content/learned-ID separation, malformed payloads, result counts, target filtering, raw I2C transfers, missing-block timeout, recovery, acknowledgements, and interruption. See the [validation record](docs/BUILD_VALIDATION.txt).

**Still to verify on hardware:** electrical compatibility, actual camera communication, camera training and recognition quality, and optional motor behavior. Simulated I2C checks do not establish physical compatibility.

The protocol has no transaction sequence number. Each transaction writes its command before reading a response. After a timeout, the driver resets its software decoder and skips unrelated response types. A severely delayed same-algorithm response cannot be uniquely identified.

## Initialization error fix

The first version could end during INIT when camera setup failed, causing the secondary FTC warning about not calling `waitForStart()`. Both examples now stay in INIT, show the failed step and Hub connection, and retry until the camera connects or you press STOP. Wait for **Camera connected** before START.

The driver also now sends the camera command before its first I2C read, matching DFRobot's reference sequence. It no longer requires an undocumented all-zero or all-FF idle response before a handshake or retry. Handshake and algorithm selection allow up to five seconds for a response; detection reads retain their shorter timeout.

If I2C errors continue after installing the update, check that the configured Hub bus matches the physical socket and confirm SDA, SCL, and ground against the connector pin diagrams. The software changes do not establish that the physical communication fault is resolved.

## Handshake reply diagnostics update

The driver version **ACK diagnostics 2** accepts setup acknowledgements from any algorithm, matching DFRobot's `wait(COMMAND_RETURN_ARGS)` behavior. Detection results still must match the requested algorithm, and command return codes are still checked. This corrects a restrictive assumption; it does not establish the cause of a particular physical timeout.

Rebuild and install the TeamCode app after downloading this update. If setup fails, telemetry now includes **Driver: ACK diagnostics 2** and an **I2C reply** line:

- `reads` counts read calls; `valid` counts checksum-valid protocol frames; `skipped` counts frames that do not match the awaited response.
- `last` shows the last decoded command and algorithm. `RX` shows the first 16-byte read containing bytes other than 00/FF, or the first read if none does.
- `valid=0` means no complete checksum-valid reply was decoded. All-zero/all-FF samples can include SDK placeholder data and do not prove that the camera acknowledged the bus.
- `valid>0` with a timeout means frames were decoded but the expected response was absent. Share the **Details** and **I2C reply** lines when diagnosing the failure.

After updating camera firmware, verify **Device Information → System Version** is **1.4.2 or newer** and reselect **Protocol Type → I2C**. Use [DFRobot's firmware update guide](https://wiki.dfrobot.com/sen0638/docs/22673); flashing erases camera storage, so back up needed files first. Keep the configured Hub bus matched to the physical socket.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| Custom device type is missing | Install this project's TeamCode app, then reopen robot configuration. |
| Handshake or read timeout | Read the failed step and Hub connection shown during INIT. Check the physical I2C socket against the configured bus, then power, ground, SDA/SCL, I2C mode, and firmware. |
| Tag is visible but the expected tag does not match | Check Dict, raw decoded content, learned ID, and the exact content filter separately. |
| Pollen is visible but no result is tracked | Teach it in the selected algorithm; check learned ID, minimum block area, lighting, and coordinate range. |
| Drive assistance does not move the robot | Check the enable flag, motor names, held A button, a matching target, and camera request time. Forward motion also requires a positive stopping width. |

## Sources and licenses

- FTC SDK base: [FIRST-Tech-Challenge/FtcRobotController](https://github.com/FIRST-Tech-Challenge/FtcRobotController), revision **`e14c2aeb33e84d4ea21697beeea9ac49557be870`**. The original [FTC license](LICENSE) is retained, and the original SDK README is preserved in [docs/FTC_SDK_README.md](docs/FTC_SDK_README.md).
- Protocol adaptation: [DFRobot/DFRobot_HuskylensV2](https://github.com/DFRobot/DFRobot_HuskylensV2), revision **`9ef080c9af7dc28df8319d05f7f711138576b5e9`**. The [DFRobot MIT license](docs/DFRobot-LICENSE.txt) is retained for the adapted driver.
- [Complete source references](docs/SOURCES.txt).

This FTC Java adaptation is an example project, not a vendor-certified driver. No Arduino runtime or additional camera library is required.
