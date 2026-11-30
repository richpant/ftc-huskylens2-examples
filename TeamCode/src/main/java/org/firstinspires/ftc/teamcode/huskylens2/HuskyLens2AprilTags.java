package org.firstinspires.ftc.teamcode.huskylens2;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.IOException;
import java.util.List;

/** Identify every visible AprilTag. No motors or webcam are required. */
@TeleOp(name = "HuskyLens 2: AprilTags", group = "HuskyLens 2")
public class HuskyLens2AprilTags extends LinearOpMode {
    private static final int IMAGE_WIDTH = 640;
    // Empty accepts every tag. Set to the EXACT content shown in telemetry to filter a tag.
    // Do not substitute the camera's learned ID for the decoded AprilTag content.
    private static final String TARGET_TAG_CONTENT = "";

    @Override public void runOpMode() throws InterruptedException {
        HuskyLens2 camera = hardwareMap.get(HuskyLens2.class, "huskylens2");
        telemetry.setMsTransmissionInterval(100);
        try {
            camera.knock();
            camera.selectAlgorithm(HuskyLens2.TAG_RECOGNITION);
        } catch (IOException error) {
            telemetry.addData("Camera setup failed", error.getMessage());
            telemetry.addLine("Check camera power, I2C mode, firmware 1.4.2+, and configuration.");
            telemetry.update();
            return;
        }

        telemetry.addLine("Camera connected. Set Tag Recognition > Dict to your tag family.");
        telemetry.addLine("For tag36h11 prints, choose APRIL_TAG36H11. Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            try {
                List<HuskyLens2Protocol.Block> tags = camera.getBlocks(HuskyLens2.TAG_RECOGNITION);
                if (isStopRequested()) break;
                telemetry.addData("Tags detected", tags.size());
                int matches = 0;
                for (int i = 0; i < tags.size(); i++) {
                    HuskyLens2Protocol.Block tag = tags.get(i);
                    boolean selected = TARGET_TAG_CONTENT.isEmpty()
                            || TARGET_TAG_CONTENT.equals(tag.content);
                    if (selected) matches++;
                    telemetry.addData("Tag " + i,
                            "content='%s' | learned ID=%d | name='%s' | selected=%s",
                            tag.content, tag.learnedId, tag.name, selected);
                    telemetry.addData("  position " + i, "center=(%d,%d), size=%dx%d px",
                            tag.x, tag.y, tag.width, tag.height);
                    telemetry.addData("  horizontal error " + i, "%.3f (+ = right)",
                            tag.horizontalError(IMAGE_WIDTH));
                }
                telemetry.addData("Matching tags", matches);
                telemetry.addLine("Content identifies the printed tag; learned ID is camera-assigned.");
                telemetry.addLine("This protocol supplies image coordinates, not FTC field pose.");
            } catch (IOException error) {
                telemetry.addData("Camera read failed", error.getMessage());
            }
            telemetry.update();
            sleep(100);
        }
    }
}
