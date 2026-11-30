package org.firstinspires.ftc.teamcode.huskylens2;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.io.IOException;

/** Keeps a failed connection visible during INIT instead of ending the OpMode early. */
public final class HuskyLens2Setup {
    private HuskyLens2Setup() { }

    public static boolean connectDuringInit(LinearOpMode opMode, HuskyLens2 camera, int algorithm)
            throws InterruptedException {
        int attempts = 0;
        while (!opMode.isStarted()) {
            if (opMode.isStopRequested()) throw new InterruptedException();
            String phase = "Handshake";
            try {
                attempts++;
                opMode.telemetry.addData("Camera", "Connecting, attempt %d", attempts);
                opMode.telemetry.update();
                camera.knock();
                phase = "Algorithm selection";
                camera.selectAlgorithm(algorithm);
                return true;
            } catch (IOException error) {
                opMode.telemetry.addData("Camera", "NOT CONNECTED - retrying during INIT");
                opMode.telemetry.addData("Failed step", phase);
                opMode.telemetry.addData("Details", error.getMessage());
                opMode.telemetry.addData("Driver", HuskyLens2.DRIVER_VERSION);
                opMode.telemetry.addData("I2C reply", camera.getDiagnostics());
                opMode.telemetry.addData("Hub connection", camera.getConnectionInfo());
                opMode.telemetry.addLine("Device: DFRobot HuskyLens 2, name: huskylens2, address: 0x50 (7-bit).");
                opMode.telemetry.addLine("Check the configured I2C bus matches the socket and SDA/SCL/GND wiring.");
                opMode.telemetry.addLine("Camera: firmware 1.4.2+, I2C mode (reselect after firmware update).");
                opMode.telemetry.addLine("Wait for Camera connected before START. Press STOP to cancel.");
                opMode.telemetry.update();
                opMode.sleep(1000);
            }
        }
        if (opMode.isStopRequested()) throw new InterruptedException();
        // START was pressed before a connection succeeded. No motors have been initialized.
        opMode.telemetry.addLine("Camera was not connected. Press STOP, check setup, and INIT again.");
        opMode.telemetry.update();
        return false;
    }
}
