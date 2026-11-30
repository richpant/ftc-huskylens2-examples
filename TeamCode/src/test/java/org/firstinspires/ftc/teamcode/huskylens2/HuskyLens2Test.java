package org.firstinspires.ftc.teamcode.huskylens2;

import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;

import org.junit.Test;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.lang.reflect.Proxy;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.List;

import static org.junit.Assert.*;

public class HuskyLens2Test {
    @Test public void goldenGetResultRequest() {
        // Independently specified wire bytes: 55 AA CMD ALGO LEN CHECKSUM.
        assertArrayEquals(new byte[] {0x55, (byte) 0xAA, 1, 16, 0, 0x10},
                HuskyLens2Protocol.encode(1, 16, new byte[0]));
    }

    @Test public void goldenKnockUsesFourteenByteDataArea() {
        byte[] data = new byte[14];
        data[0] = 1;
        byte[] encoded = HuskyLens2Protocol.encode(0, 0, data);
        assertEquals(20, encoded.length);
        assertEquals(14, encoded[4]);
        assertEquals(1, encoded[5]);
        assertEquals(14, encoded[19] & 0xFF);
    }

    @Test public void frameCanSplitAtEveryBoundary() {
        byte[] frame = blockFrame(16, 0, 400, "tag", "23");
        for (int split = 1; split < frame.length; split++) {
            HuskyLens2Protocol.Decoder decoder = new HuskyLens2Protocol.Decoder();
            assertTrue(decoder.accept(Arrays.copyOfRange(frame, 0, split)).isEmpty());
            List<HuskyLens2Protocol.Frame> decoded = decoder.accept(
                    Arrays.copyOfRange(frame, split, frame.length));
            assertEquals(1, decoded.size());
            assertEquals("23", new HuskyLens2Protocol.Block(decoded.get(0)).content);
        }
    }

    @Test public void corruptionPaddingAndAdjacentFramesResynchronize() throws Exception {
        byte[] damaged = blockFrame(16, 0, 320, "", "9");
        damaged[damaged.length - 1] ^= 1;
        ByteArrayOutputStream stream = new ByteArrayOutputStream();
        stream.write(new byte[] {0, (byte) 0xFF, 0x55});
        stream.write(damaged);
        stream.write(infoFrame(16, 0, 0));
        stream.write(blockFrame(16, 0, 320, "", "42"));
        List<HuskyLens2Protocol.Frame> frames = new HuskyLens2Protocol.Decoder().accept(stream.toByteArray());
        assertEquals(2, frames.size());
        assertEquals(HuskyLens2Protocol.RETURN_INFO, frames.get(0).command);
        assertEquals("42", new HuskyLens2Protocol.Block(frames.get(1)).content);
    }

    @Test public void littleEndianConfidenceUtf8AndTagIdSeparation() {
        HuskyLens2Protocol.Block block = decodeBlock(blockFrame(16, 0, 400, "花粉", "573"));
        assertEquals(0, block.learnedId); // Unlearned does not mean decoded tag 0.
        assertEquals("573", block.content);
        assertEquals("花粉", block.name);
        assertEquals(400, block.x);
        assertEquals(0.875f, block.confidence, 0.00001f);
        assertEquals(0.25, block.horizontalError(640), 0.00001);
    }

    @Test(expected = IllegalArgumentException.class) public void truncatedStringRejected() {
        byte[] data = new byte[16];
        data[14] = 10;
        decodeBlock(HuskyLens2Protocol.encode(0x1C, 3, data));
    }

    @Test(expected = IllegalArgumentException.class) public void invalidCountsRejected() {
        new HuskyLens2Protocol.ResultInfo(new HuskyLens2Protocol.Decoder()
                .accept(infoFrame(16, 1, 2)).get(0));
    }

    @Test public void pollenSelectionRejectsWrongIdAndChoosesLargest() {
        HuskyLens2Protocol.Block unrelated = decodeBlock(blockFrame(3, 2, 320, "", ""));
        HuskyLens2Protocol.Block pollen = decodeBlock(blockFrame(3, 1, 400, "Pollen", ""));
        HuskyLens2Protocol.Block outside = decodeBlock(blockFrame(3, 1, 700, "", ""));
        assertSame(pollen, HuskyLens2PollenTracker.choosePollen(Arrays.asList(unrelated, outside, pollen)));
        assertNull(HuskyLens2PollenTracker.choosePollen(Arrays.asList(unrelated, outside)));
    }

    @Test public void transportUsesRawI2cAndReadsCompleteMultiBlockResult() throws Exception {
        FakeWire wire = new FakeWire();
        wire.response = concat(infoFrame(16, 2, 2), blockFrame(16, 0, 100, "", "23"),
                blockFrame(16, 1, 500, "", "42"));
        HuskyLens2 camera = wire.camera();
        List<HuskyLens2Protocol.Block> blocks = camera.getBlocks(16);
        assertEquals(2, blocks.size());
        assertEquals("23", blocks.get(0).content);
        assertEquals("42", blocks.get(1).content);
        assertArrayEquals(new byte[] {0x55, (byte) 0xAA, 1, 16, 0, 0x10}, wire.lastWrite);
    }

    @Test public void successfulZeroResultIsEmpty() throws Exception {
        FakeWire wire = new FakeWire();
        wire.response = infoFrame(3, 0, 0);
        assertTrue(wire.camera().getBlocks(3).isEmpty());
    }

    @Test public void missingBlockTimesOutAndNextRequestRecovers() throws Exception {
        FakeWire wire = new FakeWire();
        wire.response = infoFrame(3, 1, 1);
        HuskyLens2 camera = wire.camera();
        try {
            camera.getBlocks(3);
            fail("Partial results must never be returned as a successful detection");
        } catch (IOException expected) {
            assertTrue(expected.getMessage().contains("timed out"));
        }
        wire.response = infoFrame(3, 0, 0);
        assertTrue(camera.getBlocks(3).isEmpty());
    }

    @Test public void acknowledgementAndAlgorithmSwitch() throws Exception {
        FakeWire wire = new FakeWire();
        wire.response = HuskyLens2Protocol.encode(0x1A, 0, new byte[14]);
        HuskyLens2 camera = wire.camera();
        camera.knock();
        assertEquals(1, wire.lastWrite[5]);
        camera.selectAlgorithm(16);
        assertEquals(0x0A, wire.lastWrite[2]);
        assertEquals(0, wire.lastWrite[3]);
        assertEquals(16, wire.lastWrite[5]);
    }

    @Test public void handshakeWritesBeforeReadingFromIdleCamera() throws Exception {
        FakeWire wire = new FakeWire();
        wire.refuseIdleReads = true;
        wire.response = HuskyLens2Protocol.encode(0x1A, 0, new byte[14]);
        wire.camera().knock();
        assertEquals(HuskyLens2Protocol.KNOCK, wire.lastWrite[2]);
    }

    @Test public void setupAcceptsAcknowledgementWithActiveAlgorithm() throws Exception {
        FakeWire wire = new FakeWire();
        wire.refuseIdleReads = true;
        wire.response = HuskyLens2Protocol.encode(0x1A, 16, new byte[14]);
        HuskyLens2 camera = wire.camera();
        camera.knock();
        assertTrue(camera.getDiagnostics().contains("last=cmd=0x1A algo=16"));
        wire.response = HuskyLens2Protocol.encode(0x1A, 3, new byte[14]);
        camera.selectAlgorithm(3);
        assertTrue(camera.getDiagnostics().contains("last=cmd=0x1A algo=3"));
    }

    @Test public void activeAlgorithmAcknowledgementStillChecksReturnCode() throws Exception {
        FakeWire wire = new FakeWire();
        byte[] rejected = new byte[14];
        rejected[1] = 1;
        wire.response = HuskyLens2Protocol.encode(0x1A, 16, rejected);
        try {
            wire.camera().knock();
            fail("Expected camera rejection, not a timeout");
        } catch (IOException expected) {
            assertEquals("Camera rejected command, code 1", expected.getMessage());
        }
    }

    @Test public void timeoutDiagnosticsDistinguishUnmatchedFramesFromEmptyReads() throws Exception {
        FakeWire wire = new FakeWire();
        // A different algorithm's results cannot satisfy this algorithm's request.
        wire.response = infoFrame(16, 0, 0);
        HuskyLens2 camera = wire.camera();
        try {
            camera.getBlocks(3);
            fail("Expected timeout on the wrong algorithm");
        } catch (IOException expected) {
            assertTrue(expected.getMessage().contains("no matching frame"));
            assertTrue(camera.getDiagnostics().contains("valid=1, skipped=1"));
            assertTrue(camera.getDiagnostics().contains("RX=55 AA 1B 10"));
        }
        wire.response = null;
        try {
            camera.getBlocks(3);
            fail("Expected timeout without a response");
        } catch (IOException expected) {
            assertTrue(expected.getMessage().contains("no checksum-valid frames"));
            assertTrue(camera.getDiagnostics().contains("valid=0, skipped=0"));
            assertTrue(camera.getDiagnostics().contains("last=none; RX=00 00"));
        }
    }

    @Test public void retryDoesNotRequireAnIdleCameraRead() throws Exception {
        FakeWire wire = new FakeWire();
        wire.refuseIdleReads = true;
        byte[] rejected = new byte[14];
        rejected[1] = 1;
        wire.response = HuskyLens2Protocol.encode(0x1A, 0, rejected);
        HuskyLens2 camera = wire.camera();
        try {
            camera.knock();
            fail("Expected camera command rejection");
        } catch (IOException expected) {
            // Next attempt must send a new command, even when the idle FIFO cannot be read.
        }
        wire.response = HuskyLens2Protocol.encode(0x1A, 0, new byte[14]);
        camera.knock();
    }

    @Test public void handshakeSkipsOldResponseTypes() throws Exception {
        FakeWire wire = new FakeWire();
        wire.response = concat(infoFrame(0, 0, 0),
                HuskyLens2Protocol.encode(0x1A, 0, new byte[14]));
        wire.camera().knock();
    }

    @Test(expected = IOException.class) public void rejectedCommandIsReported() throws Exception {
        FakeWire wire = new FakeWire();
        byte[] args = new byte[14];
        args[1] = 1;
        wire.response = HuskyLens2Protocol.encode(0x1A, 0, args);
        wire.camera().knock();
    }

    @Test public void interruptedReadStopsPromptly() throws Exception {
        FakeWire wire = new FakeWire();
        HuskyLens2 camera = wire.camera();
        Thread.currentThread().interrupt();
        try {
            camera.getBlocks(3);
            fail("Expected interruption");
        } catch (InterruptedException expected) {
            // The FTC OpMode thread can stop without waiting for a camera timeout.
        } finally {
            Thread.interrupted();
        }
    }

    private static byte[] blockFrame(int algorithm, int learnedId, int x, String name, String content) {
        byte[] nameBytes = name.getBytes(StandardCharsets.UTF_8);
        byte[] contentBytes = content.getBytes(StandardCharsets.UTF_8);
        ByteBuffer data = ByteBuffer.allocate(16 + nameBytes.length + contentBytes.length)
                .order(ByteOrder.LITTLE_ENDIAN);
        data.put((byte) learnedId).put((byte) algorithm).putShort((short) x).putShort((short) 240)
                .putShort((short) 80).putShort((short) 50).putFloat(0.875f)
                .put((byte) nameBytes.length).put(nameBytes).put((byte) contentBytes.length).put(contentBytes);
        return HuskyLens2Protocol.encode(0x1C, algorithm, data.array());
    }

    private static byte[] infoFrame(int algorithm, int total, int blocks) {
        ByteBuffer data = ByteBuffer.allocate(14).order(ByteOrder.LITTLE_ENDIAN);
        data.putShort((short) 0).putShort((short) total).putShort((short) 0).putShort((short) blocks);
        return HuskyLens2Protocol.encode(0x1B, algorithm, data.array());
    }

    private static HuskyLens2Protocol.Block decodeBlock(byte[] bytes) {
        return new HuskyLens2Protocol.Block(new HuskyLens2Protocol.Decoder().accept(bytes).get(0));
    }

    private static byte[] concat(byte[]... pieces) throws IOException {
        ByteArrayOutputStream output = new ByteArrayOutputStream();
        for (byte[] piece : pieces) output.write(piece);
        return output.toByteArray();
    }

    /** Queue-backed I2C simulation; rejects register-addressed reads and writes. */
    private static final class FakeWire {
        final ArrayDeque<Byte> bytes = new ArrayDeque<>();
        byte[] response;
        byte[] lastWrite;
        boolean refuseIdleReads;

        HuskyLens2 camera() {
            I2cDeviceSynchSimple client = (I2cDeviceSynchSimple) Proxy.newProxyInstance(
                    I2cDeviceSynchSimple.class.getClassLoader(), new Class[] {I2cDeviceSynchSimple.class},
                    (proxy, method, args) -> {
                        if (method.getName().equals("read")) {
                            if (refuseIdleReads && bytes.isEmpty()) {
                                throw new IllegalStateException("Idle camera has no requested response");
                            }
                            assertEquals("No register address may precede a stream read", 1, args.length);
                            int count = (Integer) args[0];
                            assertEquals(16, count);
                            byte[] chunk = new byte[count];
                            for (int i = 0; i < count && !bytes.isEmpty(); i++) chunk[i] = bytes.removeFirst();
                            return chunk;
                        }
                        if (method.getName().equals("write")) {
                            assertTrue("No register address may precede a command", args[0] instanceof byte[]);
                            lastWrite = (byte[]) args[0];
                            if (response != null) for (byte b : response) bytes.addLast(b);
                        }
                        if (method.getReturnType() == boolean.class) return false;
                        if (method.getReturnType() == int.class) return 0;
                        return null;
                    });
            return new HuskyLens2(client, false);
        }
    }
}
