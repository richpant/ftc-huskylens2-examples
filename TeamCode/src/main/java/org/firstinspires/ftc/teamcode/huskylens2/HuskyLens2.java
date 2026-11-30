/* FTC Java adaptation of DFRobot_HuskylensV2 (MIT); see docs/DFRobot-LICENSE.txt. */
package org.firstinspires.ftc.teamcode.huskylens2;

import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.I2cAddr;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchDevice;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.I2cWaitControl;
import com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties;
import com.qualcomm.robotcore.hardware.configuration.annotations.I2cDeviceType;

import java.io.IOException;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

/**
 * Raw, registerless I2C transport for HuskyLens 2, address 0x50 (7-bit).
 * The FTC SDK's existing HuskyLens class uses the first-generation protocol.
 */
@I2cDeviceType
@DeviceProperties(name = "DFRobot HuskyLens 2", xmlTag = "DFRobotHuskyLens2",
        description = "HuskyLens 2, V2 protocol, 7-bit I2C address 0x50")
public class HuskyLens2 extends I2cDeviceSynchDevice<I2cDeviceSynchSimple> {
    public static final int OBJECT_TRACKING = 3;
    public static final int COLOR_RECOGNITION = 4;
    public static final int TAG_RECOGNITION = 16;
    public static final String DRIVER_VERSION = "ACK diagnostics 2";
    private static final int ANY_REPLY_ALGORITHM = -1;
    private static final long TIMEOUT_NS = TimeUnit.MILLISECONDS.toNanos(700);
    private static final long SETUP_TIMEOUT_NS = TimeUnit.SECONDS.toNanos(5);
    private final HuskyLens2Protocol.Decoder decoder = new HuskyLens2Protocol.Decoder();
    private final ArrayDeque<HuskyLens2Protocol.Frame> frames = new ArrayDeque<>();
    private int readCount;
    private int decodedCount;
    private int skippedCount;
    private String sample = "none";
    private boolean sampleHasData;
    private String lastReply = "none";

    /** This constructor is discovered by the FTC hardware configuration system. */
    public HuskyLens2(I2cDeviceSynchSimple client, boolean clientIsOwned) {
        super(client, clientIsOwned);
        client.setI2cAddress(I2cAddr.create7bit(0x50));
        registerArmingStateCallback(false);
        engage();
    }

    @Override protected boolean doInitialize() {
        // Leave the potentially slow handshake to the OpMode after the camera has booted.
        return true;
    }

    @Override public HardwareDevice.Manufacturer getManufacturer() {
        return HardwareDevice.Manufacturer.Other;
    }

    @Override public String getDeviceName() { return "DFRobot HuskyLens 2"; }

    /** Raw read samples can include SDK placeholder bytes; they do not prove an I2C ACK. */
    public synchronized String getDiagnostics() {
        return "reads=" + readCount + ", valid=" + decodedCount + ", skipped=" + skippedCount
                + "; last=" + lastReply + "; RX=" + sample;
    }

    public synchronized void knock() throws IOException, InterruptedException {
        byte[] data = new byte[14];
        data[0] = 1; // BOARD_LARGE_RAM, matching the reference library.
        command(HuskyLens2Protocol.KNOCK, data);
    }

    public synchronized void selectAlgorithm(int algorithm) throws IOException, InterruptedException {
        if (algorithm < 1 || algorithm > 255) throw new IllegalArgumentException("Invalid algorithm");
        byte[] data = new byte[14];
        data[0] = (byte) algorithm;
        command(HuskyLens2Protocol.SET_ALGORITHM, data);
    }

    private void command(int command, byte[] data) throws IOException, InterruptedException {
        try {
            begin(command, 0, data);
            // DFRobot's wait(RETURN_ARGS) matches the command, not the algorithm field.
            HuskyLens2Protocol.Frame reply = await(HuskyLens2Protocol.RETURN_ARGS, ANY_REPLY_ALGORITHM,
                    System.nanoTime() + SETUP_TIMEOUT_NS);
            int code = HuskyLens2Protocol.returnCode(reply);
            if (code != 0) throw new IOException("Camera rejected command, code " + code);
        } catch (IOException | IllegalArgumentException exception) {
            throw new IOException(exception.getMessage(), exception);
        }
    }

    /** Returns only a complete response; an empty list means a successful read with no targets. */
    public synchronized List<HuskyLens2Protocol.Block> getBlocks(int algorithm)
            throws IOException, InterruptedException {
        try {
            begin(HuskyLens2Protocol.GET_RESULT, algorithm, new byte[0]);
            long deadline = System.nanoTime() + TIMEOUT_NS;
            HuskyLens2Protocol.ResultInfo info = new HuskyLens2Protocol.ResultInfo(
                    await(HuskyLens2Protocol.RETURN_INFO, algorithm, deadline));
            List<HuskyLens2Protocol.Block> blocks = new ArrayList<>();
            for (int i = 0; i < info.totalResults; i++) {
                int expected = i < info.totalBlocks ? HuskyLens2Protocol.RETURN_BLOCK
                        : HuskyLens2Protocol.RETURN_ARROW;
                HuskyLens2Protocol.Frame frame = await(expected, algorithm, deadline);
                if (expected == HuskyLens2Protocol.RETURN_BLOCK) {
                    blocks.add(new HuskyLens2Protocol.Block(frame));
                }
            }
            return blocks;
        } catch (IOException | IllegalArgumentException exception) {
            throw new IOException(exception.getMessage(), exception);
        }
    }

    private void begin(int command, int algorithm, byte[] data)
            throws IOException, InterruptedException {
        checkInterrupted();
        // Match DFRobot's transaction order: write a command before requesting data.
        // The protocol does not define an idle payload, so probing for zero/FF bytes
        // before the handshake or a retry can itself fail on an idle camera.
        decoder.reset();
        frames.clear();
        readCount = decodedCount = skippedCount = 0;
        sample = "none";
        sampleHasData = false;
        lastReply = "none";
        deviceClient.write(HuskyLens2Protocol.encode(command, algorithm, data), I2cWaitControl.WRITTEN);
        Thread.sleep(10); // Reference library allows the camera time to prepare its response.
    }

    private HuskyLens2Protocol.Frame await(int command, int algorithm, long deadline)
            throws IOException, InterruptedException {
        while (System.nanoTime() < deadline) {
            checkInterrupted();
            while (!frames.isEmpty()) {
                HuskyLens2Protocol.Frame frame = frames.removeFirst();
                lastReply = String.format(Locale.US, "cmd=0x%02X algo=%d", frame.command, frame.algorithm);
                if (frame.command == command
                        && (algorithm == ANY_REPLY_ALGORITHM || frame.algorithm == algorithm)) return frame;
                skippedCount++;
                // Like DFRobot's wait(), skip old response types until the expected one.
            }
            byte[] chunk = deviceClient.read(16); // Same chunk size as DFRobot's I2C reader.
            readCount++;
            if (chunk.length != 16) throw new IOException("Short I2C read");
            boolean hasData = false;
            for (byte value : chunk) {
                if (value != 0 && (value & 0xFF) != 0xFF) hasData = true;
            }
            if (readCount == 1 || (hasData && !sampleHasData)) {
                StringBuilder hex = new StringBuilder();
                for (byte value : chunk) hex.append(String.format(Locale.US, "%02X ", value & 0xFF));
                sample = hex.toString().trim();
                sampleHasData = hasData;
            }
            List<HuskyLens2Protocol.Frame> received = decoder.accept(chunk);
            decodedCount += received.size();
            frames.addAll(received);
            Thread.sleep(2);
        }
        throw new IOException(String.format(Locale.US, "Reply timed out, expected cmd=0x%02X; %s",
                command, decodedCount == 0 ? "no checksum-valid frames" : "no matching frame"));
    }

    private static void checkInterrupted() throws InterruptedException {
        if (Thread.currentThread().isInterrupted()) throw new InterruptedException();
    }
}
