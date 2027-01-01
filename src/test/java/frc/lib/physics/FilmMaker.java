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

import frc.lib.physics.FilmCamera.RobotPosition;
import frc.lib.physics.FilmRenderer.View;
import frc.lib.physics.PhysicsRecorder.Recording;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeSet;

/**
 * Turns a {@link PhysicsRecorder}'s file into an animated GIF. This is what {@code ./gradlew film}
 * runs; see physics/README.md for the options.
 *
 * <p>It is among the tests so that it doesn't get deployed to the robot.
 */
public final class FilmMaker {
    private static final double DEFAULT_PICTURES_PER_SECOND = 20.0;
    private static final int DEFAULT_WIDTH = 800;
    private static final int DEFAULT_HEIGHT = 450;
    private static final int MAX_PICTURES = 3000;
    private static final int PALETTE_EXAMPLES = 16;
    // Game pieces that aren't on the field wait at negative x (see GamePieces). They would look odd
    private static final double PIECES_WAITING_X = -1.0;
    private static final double OUT_OF_SIGHT_Z = -50.0;

    private final Map<String, String> options;

    private FilmMaker(Map<String, String> options) {
        this.options = options;
    }

    /**
     * Makes a GIF from the command line.
     *
     * @param args options as name=value: library and recording, and those in physics/README.md
     */
    public static void main(String[] args) throws IOException {
        Map<String, String> options = new HashMap<>();
        for (String arg : args) {
            String[] parts = arg.split("=", 2);
            options.put(parts[0], parts.length == 2 ? parts[1] : "");
        }
        try {
            film(options);
        } catch (IllegalArgumentException e) {
            System.err.println("Can't make the film: " + e.getMessage());
            System.exit(1);
        }
    }

    /**
     * Makes a GIF.
     *
     * @param options library and recording, and those in physics/README.md
     * @return the GIF
     * @throws IllegalArgumentException if an option is wrong
     */
    static File film(Map<String, String> options) throws IOException {
        return new FilmMaker(new HashMap<>(options)).run();
    }

    private File run() throws IOException {
        long began = System.nanoTime();
        Path library = Path.of(require("library"));
        Path recordingFile = Path.of(require("recording"));
        if (!Files.exists(recordingFile)) {
            throw new IllegalArgumentException("There is no recording " + recordingFile.toAbsolutePath());
        }
        FilmCamera camera = FilmCamera.parse(text("camera", "follow"));
        String name = recordingFile.getFileName().toString().replaceFirst("\\.[^.]*$", "") + "-"
                + camera.name().toLowerCase(Locale.ROOT) + ".gif";
        File output = Path.of(text("out", recordingFile.resolveSibling(name).toString()))
                .toAbsolutePath()
                .toFile();
        double picturesPerSecond = number("fps", DEFAULT_PICTURES_PER_SECOND);
        double speed = number("speed", 1.0);
        int width = (int) number("width", DEFAULT_WIDTH);
        int height = (int) number("height", (double) width * DEFAULT_HEIGHT / DEFAULT_WIDTH);
        if (!(picturesPerSecond > 0.0 && picturesPerSecond <= 50.0)) {
            throw new IllegalArgumentException("fps must be at most 50. Most programs show faster GIFs too slowly");
        }
        if (!(speed > 0.0) || width < 16 || height < 16) {
            throw new IllegalArgumentException("speed must be positive, and width and height at least 16");
        }

        Recording recording = PhysicsRecorder.read(recordingFile);
        double secondsPerPicture = speed / picturesPerSecond; // Of simulated time
        float[][] pictures = choosePictures(recording, secondsPerPicture);

        MuJoCo mujoco = new MuJoCo(library, recording.model());
        if (mujoco.positions().length != pictures[0].length) {
            throw new IllegalArgumentException(
                    recording.model() + " has changed since this was recorded. Record it again");
        }
        List<RobotPosition> robot = new ArrayList<>();
        for (float[] picture : pictures) {
            pose(mujoco, picture);
            robot.add(robotPosition(mujoco));
        }
        View[] views = camera.plan(robot, secondsPerPicture, (double) width / height);
        Arrays.setAll(views, i -> withManualValues(views[i]));
        options.keySet().removeAll(List.of("lookat", "distance", "azimuth", "elevation"));
        if (!options.isEmpty()) {
            throw new IllegalArgumentException("Unknown options: " + new TreeSet<>(options.keySet()));
        }

        // Things must look the same in the whole film, so first find all that are ever in the way
        FilmGlass glass = new FilmGlass(library, mujoco);
        for (int i = 0; i < pictures.length; i++) {
            pose(mujoco, pictures[i]);
            glass.clear(views[i]);
        }

        FilmRenderer renderer = new FilmRenderer(library, mujoco, width, height);
        List<int[]> examples = new ArrayList<>();
        for (int i = 0; i < PALETTE_EXAMPLES; i++) {
            int picture = i * (pictures.length - 1) / (PALETTE_EXAMPLES - 1);
            pose(mujoco, pictures[picture]);
            examples.add(renderer.draw(views[picture]));
        }
        Files.createDirectories(output.toPath().getParent());
        try (GifWriter gif = new GifWriter(output, width, height, examples)) {
            for (int i = 0; i < pictures.length; i++) {
                pose(mujoco, pictures[i]);
                // Round the time since the start, not each delay, so that errors don't add up
                long shown = Math.round(100.0 * i / picturesPerSecond);
                long next = Math.round(100.0 * (i + 1) / picturesPerSecond);
                gif.add(renderer.draw(views[i]), (int) (next - shown));
            }
        }
        mujoco.close();
        System.out.printf(
                "Saved %s%n  %.1f s of simulation at %s speed, %d pictures, %.1f MB, made in %.1f s%n",
                output,
                pictures.length * secondsPerPicture,
                speed == 1.0 ? "real" : speed + "x",
                pictures.length,
                output.length() / 1e6,
                (System.nanoTime() - began) / 1e9);
        return output;
    }

    /** Picks the joint positions for each picture, using the options start and end. */
    private float[][] choosePictures(Recording recording, double secondsPerPicture) {
        double[] times = recording.times();
        if (times.length == 0) {
            throw new IllegalArgumentException("The recording is empty");
        }
        double length = times[times.length - 1] - times[0];
        double start = number("start", 0.0);
        double end = Math.min(number("end", length), length);
        if (start < 0.0 || start > end) {
            throw new IllegalArgumentException(
                    "start must be between 0 and end. The recording is %.1f seconds long".formatted(length));
        }
        int count = (int) Math.max(1, Math.round((end - start) / secondsPerPicture));
        if (count > MAX_PICTURES) {
            throw new IllegalArgumentException(
                    "That would be %d pictures. Use start and end to film part of the %.0f seconds"
                            .formatted(count, length));
        }
        float[][] pictures = new float[count][];
        for (int i = 0; i < count; i++) {
            pictures[i] = recording.positions()[closest(times, times[0] + start + i * secondsPerPicture)];
        }
        return pictures;
    }

    private static int closest(double[] times, double time) {
        int next = Arrays.binarySearch(times, time);
        if (next >= 0) {
            return next;
        }
        next = Math.clamp(-next - 1, 1, times.length - 1); // The first one after this time
        return times[next] - time < time - times[next - 1] ? next : next - 1;
    }

    /** Moves everything in the model to where it was. */
    private static void pose(MuJoCo mujoco, float[] positions) {
        for (int i = 0; i < positions.length; i++) {
            mujoco.setPosition(i, positions[i]);
        }
        for (int joint = 0; joint < mujoco.jointCount(); joint++) {
            int index = mujoco.positionIndex(joint);
            if (mujoco.isFreeJoint(joint) && positions[index] < PIECES_WAITING_X) {
                mujoco.setPosition(index + 2, OUT_OF_SIGHT_Z);
            }
        }
        mujoco.forward();
    }

    private static RobotPosition robotPosition(MuJoCo mujoco) {
        int body = mujoco.id(MuJoCo.BODY, PhysicsWorld.ROBOT_BODY);
        double w = mujoco.bodyQuaternion(body, 0);
        double x = mujoco.bodyQuaternion(body, 1);
        double y = mujoco.bodyQuaternion(body, 2);
        double z = mujoco.bodyQuaternion(body, 3);
        double heading = Math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
        return new RobotPosition(mujoco.bodyPosition(body, 0), mujoco.bodyPosition(body, 1), Math.toDegrees(heading));
    }

    /** Replaces the parts of a view that were given as options. */
    private View withManualValues(View view) {
        double[] lookAt = {view.x(), view.y(), view.z()};
        if (options.containsKey("lookat")) {
            String[] parts = options.get("lookat").split(",");
            if (parts.length != 3) {
                throw new IllegalArgumentException("lookat must be x,y,z in meters, for example 8,4,0.5");
            }
            Arrays.setAll(lookAt, axis -> parse("lookat", parts[axis]));
        }
        return new View(
                lookAt[0],
                lookAt[1],
                lookAt[2],
                manual("distance", view.distance()),
                manual("azimuth", view.azimuth()),
                manual("elevation", view.elevation()));
    }

    private double manual(String option, double preset) {
        return options.containsKey(option) ? parse(option, options.get(option)) : preset;
    }

    // These remove the options they use, so what is left in the end must be typing mistakes

    private String require(String option) {
        String value = options.remove(option);
        if (value == null || value.isBlank()) {
            throw new IllegalArgumentException("Use -Pscene=<name> or -Precording=<file>. Missing: " + option);
        }
        return value;
    }

    private String text(String option, String otherwise) {
        String value = options.remove(option);
        return value == null ? otherwise : value;
    }

    private double number(String option, double otherwise) {
        String value = options.remove(option);
        return value == null ? otherwise : parse(option, value);
    }

    private static double parse(String option, String value) {
        try {
            return Double.parseDouble(value.strip());
        } catch (NumberFormatException e) {
            throw new IllegalArgumentException(option + " must be a number, not " + value, e);
        }
    }
}
