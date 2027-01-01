/*
 * Copyright (C) 2026 Windham Windup
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program. If
 * not, see <https://www.gnu.org/licenses/>.
 */

package frc.lib.physics;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.EOFException;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.zip.GZIPInputStream;
import java.util.zip.GZIPOutputStream;

/**
 * Saves how everything in a {@link PhysicsWorld} moves, so that it can be filmed later.
 *
 * <p>Create one to start recording, and close it to stop. A world without a recorder does no extra
 * work. {@code ./gradlew film} turns the file into a GIF; see physics/README.md.
 *
 * <p>The file is compressed. In it are the model's path, the number of joint positions, and then for
 * each frame the time and every joint position. Most fuel doesn't move most of the time, so only the
 * change since the previous frame is stored, which is nearly always zero and compresses to nothing.
 */
public final class PhysicsRecorder implements AutoCloseable {
    /** Enough for smooth films at a tenth of real speed. */
    public static final double DEFAULT_FRAMES_PER_SECOND = 100.0;

    private static final String FORMAT = "PhysicsRecording 1";
    // Positions are stored as whole numbers of these, in meters or radians
    private static final double RESOLUTION = 1e-5;
    private static final double SECONDS_BETWEEN_FLUSHES = 1.0;

    private final PhysicsWorld world;
    private final double secondsPerFrame;
    private final DataOutputStream file;
    private final long[] previous;
    // Disks can be slow, and physics must not wait for them
    private final ExecutorService writer = Executors.newSingleThreadExecutor(task -> {
        Thread thread = new Thread(task, "PhysicsRecorder");
        thread.setDaemon(true); // Don't keep the program running
        return thread;
    });

    private double nextFrameTime;
    private double nextFlushTime = 0.0; // Used only by the writer thread
    private boolean failed = false; // Used only by the writer thread
    private volatile boolean recording = true;

    /**
     * Starts recording at {@link #DEFAULT_FRAMES_PER_SECOND}.
     *
     * @param world what to record
     * @param path the file to write, replacing it if it exists
     */
    public PhysicsRecorder(PhysicsWorld world, Path path) {
        this(world, path, DEFAULT_FRAMES_PER_SECOND);
    }

    /**
     * Starts recording.
     *
     * @param world what to record
     * @param path the file to write, replacing it if it exists
     * @param framesPerSecond how often to save positions, in simulated time
     */
    public PhysicsRecorder(PhysicsWorld world, Path path, double framesPerSecond) {
        this.world = world;
        secondsPerFrame = 1.0 / framesPerSecond;
        nextFrameTime = world.getTime() + world.getTimestep();
        previous = new long[world.getJointPositions().length];
        try {
            Files.createDirectories(path.toAbsolutePath().getParent());
            // "true" makes flush() write everything so far, so the file is usable if the program is killed
            file = new DataOutputStream(
                    new BufferedOutputStream(new GZIPOutputStream(Files.newOutputStream(path), true)));
            file.writeUTF(FORMAT);
            file.writeUTF(world.getModel().toString().replace('\\', '/'));
            file.writeInt(previous.length);
        } catch (IOException e) {
            throw new UncheckedIOException("Can't record to " + path, e);
        }
        world.addStepListener(this::afterStep);
    }

    private void afterStep() {
        double time = world.getTime();
        // Half a step early is closer than half a step late
        if (!recording || time < nextFrameTime - world.getTimestep() / 2.0) {
            return;
        }
        nextFrameTime += secondsPerFrame;
        double[] positions = world.getJointPositions();
        writer.execute(() -> write(time, positions));
    }

    private void write(double time, double[] positions) {
        if (failed) {
            return;
        }
        try {
            file.writeDouble(time);
            for (int i = 0; i < positions.length; i++) {
                long position = Math.round(positions[i] / RESOLUTION);
                writeNumber(file, position - previous[i]);
                previous[i] = position;
            }
            if (time >= nextFlushTime) {
                file.flush();
                nextFlushTime = time + SECONDS_BETWEEN_FLUSHES;
            }
        } catch (IOException e) {
            failed = true; // Losing a film isn't worth stopping the simulation for
            System.err.println("Stopped recording physics: " + e);
        }
    }

    /** Stops recording and finishes the file. */
    @Override
    public void close() {
        // Takes the world's lock, so that no step is halfway through adding a frame
        world.runLocked(() -> recording = false);
        writer.shutdown();
        try {
            if (!writer.awaitTermination(10, TimeUnit.SECONDS)) {
                System.err.println("The physics recording is incomplete: the disk is too slow");
            }
            file.close();
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /**
     * A recording that has been read back.
     *
     * @param model path of the model that was simulated
     * @param times simulated time of each frame, in seconds
     * @param positions every joint position in each frame, in the order MuJoCo has them
     */
    @SuppressWarnings("ArrayRecordComponent") // Compared by nobody
    public record Recording(Path model, double[] times, float[][] positions) {}

    /**
     * Reads a recording.
     *
     * @param path a file written by this class. If its end is missing, everything before that is read.
     * @return the recording
     */
    public static Recording read(Path path) throws IOException {
        List<Double> times = new ArrayList<>();
        List<float[]> frames = new ArrayList<>();
        try (DataInputStream file = new DataInputStream(
                new BufferedInputStream(new GZIPInputStream(Files.newInputStream(path), 1 << 16)))) {
            if (!file.readUTF().equals(FORMAT)) {
                throw new IOException(path + " is not a physics recording");
            }
            Path model = Path.of(file.readUTF());
            long[] position = new long[file.readInt()];
            try {
                while (true) {
                    double time = file.readDouble();
                    float[] frame = new float[position.length];
                    for (int i = 0; i < frame.length; i++) {
                        position[i] += readNumber(file);
                        frame[i] = (float) (position[i] * RESOLUTION);
                    }
                    times.add(time);
                    frames.add(frame);
                }
            } catch (EOFException e) {
                // The normal end, or as far as the simulator got before it was stopped
            }
            return new Recording(
                    model, times.stream().mapToDouble(Double::doubleValue).toArray(), frames.toArray(float[][]::new));
        }
    }

    /**
     * Writes a whole number in as few bytes as possible: 7 bits per byte, and the top bit says whether
     * there are more. The sign goes in the lowest bit, so that small negative numbers are short too.
     */
    private static void writeNumber(DataOutputStream file, long number) throws IOException {
        long rest = (number << 1) ^ (number >> 63);
        while (rest >= 128) {
            file.writeByte((int) (rest & 127) | 128);
            rest >>>= 7;
        }
        file.writeByte((int) rest);
    }

    private static long readNumber(DataInputStream file) throws IOException {
        long number = 0;
        int bits = 0;
        int next;
        do {
            next = file.readUnsignedByte();
            number |= (long) (next & 127) << bits;
            bits += 7;
        } while (next >= 128);
        return (number >>> 1) ^ -(number & 1);
    }
}
