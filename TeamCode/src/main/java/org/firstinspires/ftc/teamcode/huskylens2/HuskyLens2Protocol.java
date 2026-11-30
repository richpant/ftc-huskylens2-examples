/*
 * FTC Java adaptation of DFRobot_HuskylensV2 (MIT).
 * See docs/DFRobot-LICENSE.txt and docs/SOURCES.txt for upstream provenance.
 */
package org.firstinspires.ftc.teamcode.huskylens2;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** Pure Java codec for the HuskyLens 2 protocol with its 14-byte fixed data area. */
public final class HuskyLens2Protocol {
    public static final int KNOCK = 0x00;
    public static final int GET_RESULT = 0x01;
    public static final int SET_ALGORITHM = 0x0A;
    public static final int RETURN_ARGS = 0x1A;
    public static final int RETURN_INFO = 0x1B;
    public static final int RETURN_BLOCK = 0x1C;
    public static final int RETURN_ARROW = 0x1D;

    private HuskyLens2Protocol() { }

    public static byte[] encode(int command, int algorithm, byte[] data) {
        if (data.length > 255) throw new IllegalArgumentException("Data exceeds 255 bytes");
        byte[] frame = new byte[data.length + 6];
        frame[0] = 0x55;
        frame[1] = (byte) 0xAA;
        frame[2] = (byte) command;
        frame[3] = (byte) algorithm;
        frame[4] = (byte) data.length;
        System.arraycopy(data, 0, frame, 5, data.length);
        int sum = 0;
        for (int i = 0; i < frame.length - 1; i++) sum += frame[i] & 0xFF;
        frame[frame.length - 1] = (byte) sum;
        return frame;
    }

    public static final class Frame {
        public final int command;
        public final int algorithm;
        public final byte[] data;

        private Frame(byte[] bytes) {
            command = bytes[2] & 0xFF;
            algorithm = bytes[3] & 0xFF;
            data = Arrays.copyOfRange(bytes, 5, bytes.length - 1);
        }
    }

    /** Handles split frames, multiple frames per read, padding, and checksum resynchronization. */
    public static final class Decoder {
        private final byte[] pending = new byte[261];
        private int size;

        public void reset() { size = 0; }

        public List<Frame> accept(byte[] chunk) {
            List<Frame> frames = new ArrayList<>();
            for (byte next : chunk) {
                pending[size++] = next;
                while (size > 0) {
                    if ((pending[0] & 0xFF) != 0x55) { discard(1); continue; }
                    if (size < 2) break;
                    if ((pending[1] & 0xFF) != 0xAA) { discard(1); continue; }
                    if (size < 5) break;
                    int length = (pending[4] & 0xFF) + 6;
                    if (size < length) break;
                    int sum = 0;
                    for (int i = 0; i < length - 1; i++) sum += pending[i] & 0xFF;
                    if ((sum & 0xFF) == (pending[length - 1] & 0xFF)) {
                        frames.add(new Frame(Arrays.copyOf(pending, length)));
                        discard(length);
                    } else {
                        discard(1);
                    }
                }
            }
            return frames;
        }

        private void discard(int count) {
            System.arraycopy(pending, count, pending, 0, size - count);
            size -= count;
        }
    }

    public static final class ResultInfo {
        public final int totalResults;
        public final int totalBlocks;
        public final int learnedResults;

        public ResultInfo(Frame frame) {
            require(frame, RETURN_INFO, 14);
            totalResults = signed16(frame.data, 2);
            learnedResults = signed16(frame.data, 4);
            totalBlocks = signed16(frame.data, 6);
            if (totalResults < 0 || totalResults > 64 || totalBlocks < 0
                    || totalBlocks > totalResults || learnedResults < 0
                    || learnedResults > totalResults) {
                throw new IllegalArgumentException("Invalid result counts");
            }
        }
    }

    public static final class Block {
        /** Camera-assigned learned ID. This is NOT the decoded AprilTag number. */
        public final int learnedId;
        public final int x;
        public final int y;
        public final int width;
        public final int height;
        public final float confidence;
        public final String name;
        /** Raw decoded tag text, or an empty string when the algorithm supplies none. */
        public final String content;

        public Block(Frame frame) {
            require(frame, RETURN_BLOCK, 14);
            byte[] data = frame.data;
            learnedId = data[0] & 0xFF;
            x = signed16(data, 2);
            y = signed16(data, 4);
            width = signed16(data, 6);
            height = signed16(data, 8);
            confidence = ByteBuffer.wrap(data, 10, 4).order(ByteOrder.LITTLE_ENDIAN).getFloat();
            if (width < 0 || height < 0) throw new IllegalArgumentException("Negative block size");
            if (data.length == 14) {
                name = "";
                content = "";
            } else {
                int[] offset = {14};
                name = string(data, offset);
                content = string(data, offset);
                // Remaining bytes are algorithm-specific private data, if present.
            }
        }

        public long area() { return (long) width * height; }

        public double horizontalError(int imageWidth) {
            return (x - imageWidth / 2.0) / (imageWidth / 2.0);
        }
    }

    public static int returnCode(Frame frame) {
        require(frame, RETURN_ARGS, 14);
        return frame.data[1];
    }

    private static int signed16(byte[] data, int offset) {
        return (short) ((data[offset] & 0xFF) | ((data[offset + 1] & 0xFF) << 8));
    }

    private static String string(byte[] data, int[] offset) {
        if (offset[0] >= data.length) throw new IllegalArgumentException("Missing string length");
        int length = data[offset[0]++] & 0xFF;
        if (offset[0] + length > data.length) throw new IllegalArgumentException("Truncated string");
        String result = new String(data, offset[0], length, StandardCharsets.UTF_8);
        offset[0] += length;
        return result;
    }

    private static void require(Frame frame, int command, int size) {
        if (frame.command != command || frame.data.length < size) {
            throw new IllegalArgumentException("Unexpected command or short HuskyLens 2 payload");
        }
    }
}
