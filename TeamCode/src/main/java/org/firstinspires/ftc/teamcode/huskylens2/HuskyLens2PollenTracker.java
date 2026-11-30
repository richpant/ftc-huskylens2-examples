package org.firstinspires.ftc.teamcode.huskylens2;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.io.IOException;
import java.util.List;

/** Track a pollen game piece taught on the camera; optional hold-A drive assistance. */
@TeleOp(name = "HuskyLens 2: Pollen Tracker", group = "HuskyLens 2")
public class HuskyLens2PollenTracker extends LinearOpMode {
    // Use OBJECT_TRACKING for one taught object. COLOR_RECOGNITION can find several
    // pieces sharing a taught color; it will also find other objects of that color.
    private static final int ALGORITHM = HuskyLens2.OBJECT_TRACKING;
    private static final int POLLEN_LEARNED_ID = 1;
    private static final int IMAGE_WIDTH = 640;
    private static final int IMAGE_HEIGHT = 480;
    private static final long MIN_AREA_PIXELS = 150;

    // Start with telemetry only. Enable motors after following HUSKYLENS2_START_HERE.html.
    private static final boolean ENABLE_DRIVE_ASSIST = false;
    // Leave at 0 until you measure pollen width at the desired stopping position.
    // 0 allows turning only; positive values enable a slow forward approach.
    private static final int STOP_WIDTH_PIXELS = 0;
    private static final double TURN_GAIN = 0.25;
    private static final double MAX_TURN = 0.18;
    private static final double MAX_FORWARD = 0.15;
    private static final double CENTER_DEADBAND = 0.04;
    // Flip if a target on the right makes your robot turn left in the wheels-up test.
    private static final double TURN_SIGN = 1.0;

    @Override public void runOpMode() throws InterruptedException {
        HuskyLens2 camera = hardwareMap.get(HuskyLens2.class, "huskylens2");
        telemetry.setMsTransmissionInterval(100);
        try {
            camera.knock();
            camera.selectAlgorithm(ALGORITHM);
        } catch (IOException error) {
            telemetry.addData("Camera setup failed", error.getMessage());
            telemetry.update();
            return;
        }

        Drive drive = ENABLE_DRIVE_ASSIST ? new Drive() : null;
        try {
            telemetry.addLine("Teach the pollen target on the HuskyLens 2 screen first.");
            telemetry.addData("Tracking algorithm", ALGORITHM);
            telemetry.addData("Pollen learned ID", POLLEN_LEARNED_ID);
            telemetry.addData("Motor assistance", drive == null ? "OFF - telemetry only" : "Hold A to assist");
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                // Never leave an old motor command active while an I2C transaction may block.
                if (drive != null) drive.stop();
                long requestStarted = System.nanoTime();
                HuskyLens2Protocol.Block target = null;
                try {
                    List<HuskyLens2Protocol.Block> blocks = camera.getBlocks(ALGORITHM);
                    target = choosePollen(blocks);
                    telemetry.addData("Detected blocks", blocks.size());
                } catch (IOException error) {
                    telemetry.addData("Camera read failed", error.getMessage());
                }
                boolean fresh = System.nanoTime() - requestStarted < 250_000_000L;
                if (isStopRequested()) break;
                double turn = 0;
                double forward = 0;
                if (target != null && fresh) {
                    double error = target.horizontalError(IMAGE_WIDTH);
                    turn = Math.abs(error) <= CENTER_DEADBAND ? 0
                            : clip(TURN_SIGN * TURN_GAIN * error, -MAX_TURN, MAX_TURN);
                    // Width is an apparent-size cue, not a measurement in inches.
                    if (STOP_WIDTH_PIXELS > 0 && Math.abs(error) < 0.15) {
                        forward = MAX_FORWARD * clip(
                                (STOP_WIDTH_PIXELS - target.width) / (double) STOP_WIDTH_PIXELS, 0, 1);
                    }
                    telemetry.addData("Pollen", "ID=%d, center=(%d,%d), size=%dx%d px",
                            target.learnedId, target.x, target.y, target.width, target.height);
                    telemetry.addData("Horizontal error", "%.3f (+ = right)", error);
                    telemetry.addData("Image region", error < -0.15 ? "LEFT"
                            : error > 0.15 ? "RIGHT" : "CENTER");
                    telemetry.addData("Raw confidence", target.confidence);
                } else {
                    telemetry.addData("Pollen", fresh ? "NOT FOUND" : "READ TOO SLOW - stopped");
                }
                boolean assist = drive != null && gamepad1.a && target != null && fresh;
                // Hold A to move; release A, lose the target, or press STOP to halt.
                if (assist && opModeIsActive()) drive.set(forward, turn);
                telemetry.addData("Suggested forward / turn", "%.2f / %.2f", forward, turn);
                telemetry.addData("Drive assistance", assist ? "ACTIVE" : "OFF");
                telemetry.update();
                // Check release and STOP frequently between camera reads.
                for (int i = 0; i < 10 && opModeIsActive(); i++) {
                    if (drive != null && !gamepad1.a) drive.stop();
                    sleep(10);
                }
            }
        } finally {
            if (drive != null) drive.stop();
        }
    }

    /** Largest matching learned target; ignores unlearned and off-image detections. */
    static HuskyLens2Protocol.Block choosePollen(List<HuskyLens2Protocol.Block> blocks) {
        HuskyLens2Protocol.Block best = null;
        for (HuskyLens2Protocol.Block block : blocks) {
            if (block.learnedId != POLLEN_LEARNED_ID || block.area() < MIN_AREA_PIXELS
                    || block.width <= 0 || block.height <= 0 || block.x < 0 || block.x >= IMAGE_WIDTH
                    || block.y < 0 || block.y >= IMAGE_HEIGHT) continue;
            if (best == null || block.area() > best.area()) best = block;
        }
        return best;
    }

    private static double clip(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }

    private final class Drive {
        private final DcMotor lf = hardwareMap.get(DcMotor.class, "lf");
        private final DcMotor rf = hardwareMap.get(DcMotor.class, "rf");
        private final DcMotor lb = hardwareMap.get(DcMotor.class, "lb");
        private final DcMotor rb = hardwareMap.get(DcMotor.class, "rb");

        Drive() {
            lf.setDirection(DcMotorSimple.Direction.REVERSE);
            lb.setDirection(DcMotorSimple.Direction.REVERSE);
            rf.setDirection(DcMotorSimple.Direction.FORWARD);
            rb.setDirection(DcMotorSimple.Direction.FORWARD);
            for (DcMotor motor : new DcMotor[] {lf, rf, lb, rb}) {
                motor.setPower(0);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
        }

        void set(double forward, double clockwiseTurn) {
            lf.setPower(forward + clockwiseTurn);
            lb.setPower(forward + clockwiseTurn);
            rf.setPower(forward - clockwiseTurn);
            rb.setPower(forward - clockwiseTurn);
        }

        void stop() { set(0, 0); }
    }
}
