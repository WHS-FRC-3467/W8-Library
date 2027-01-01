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

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.physics.PhysicsRecorder.Recording;
import java.awt.image.BufferedImage;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;
import javax.imageio.ImageIO;
import javax.imageio.ImageReader;
import javax.imageio.metadata.IIOMetadataNode;
import javax.imageio.stream.ImageInputStream;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Records a tiny world with {@link PhysicsRecorder}, films it with {@link FilmMaker}, and looks at the
 * result.
 *
 * <p>Only runs with -Pphysics, which provides the MuJoCo library. Needs a graphics card.
 */
@EnabledIfSystemProperty(named = "physics.library", matches = ".+")
class FilmTest {
    private static final Path LIBRARY = Path.of(System.getProperty("physics.library", ""));

    // The side camera looks from negative y, so the wall is between it and the robot
    private static final String MODEL = """
            <mujoco>
              <option timestep="0.002"/>
              <worldbody>
                <light type="directional" pos="0 0 10" dir="0.3 0.4 -1"/>
                <geom type="plane" size="20 20 0.1" rgba="0.4 0.4 0.4 1"/>
                <geom type="box" size="3 0.05 0.5" pos="1 0.8 0.5" rgba="0 0 1 1"/>
                <body name="robot" pos="1 2 0.1">
                  <freejoint name="robot"/>
                  <geom type="box" size="0.4 0.4 0.1" mass="50" rgba="1 0 0 1"/>
                  <body name="wheel" pos="0 0 0.2">
                    <joint name="wheel" axis="0 0 1"/>
                    <geom type="box" size="0.05 0.05 0.05" mass="1" contype="0" conaffinity="0"/>
                  </body>
                </body>
                <body name="ball" pos="-5 0 0.1"><freejoint name="ball"/><geom size="0.1" rgba="0.95 0.8 0.1 1"/></body>
              </worldbody>
              <actuator><motor name="Wheel" joint="wheel"/></actuator>
            </mujoco>
            """;

    @TempDir
    Path folder;

    private Path model;
    private Path file;

    @BeforeEach
    void saveModel() throws IOException {
        model = folder.resolve("model.xml");
        Files.writeString(model, MODEL);
        file = folder.resolve("test.physrec");
    }

    /** Records 1 s. The ball appears next to the robot halfway through. */
    private double[] record() {
        try (PhysicsWorld world = new PhysicsWorld(LIBRARY, model)) {
            try (PhysicsRecorder recorder = new PhysicsRecorder(world, file)) {
                world.setFreeBody(
                        "robot",
                        new Pose3d(new Translation3d(1.0, 2.0, 0.1), Rotation3d.ZERO),
                        new Translation3d(0.5, 0.0, 0.0));
                for (int step = 0; step < 501; step++) {
                    world.applyMotorImpulse("Wheel", 0.001);
                    if (step == 250) {
                        world.setFreeBody(
                                "ball",
                                new Pose3d(new Translation3d(1.7, 1.6, 0.3), Rotation3d.ZERO),
                                Translation3d.ZERO);
                    }
                    world.step();
                }
            }
            double[] end = world.getJointPositions();
            for (int step = 0; step < 100; step++) {
                world.step(); // The recorder is closed, so this must not be in the file
            }
            return end;
        }
    }

    @Test
    void recordingHasEveryPositionAndTheRightTimes() throws IOException {
        double[] end = record();
        Recording recording = PhysicsRecorder.read(file);
        assertEquals(
                model.toString().replace('\\', '/'),
                recording.model().toString().replace('\\', '/'));
        double[] times = recording.times();
        assertEquals(101, times.length);
        for (int i = 1; i < times.length; i++) {
            assertEquals(0.01, times[i] - times[i - 1], 1e-6);
        }
        double[] recorded = new double[end.length];
        Arrays.setAll(recorded, i -> recording.positions()[100][i]);
        assertTrue(Math.abs(end[7]) > 1.0, "the wheel should have turned: " + end[7]);
        assertArrayEquals(end, recorded, 1e-5);
        assertTrue(Files.size(file) < 20_000, Files.size(file) + " bytes");
    }

    @Test
    void recordingIsUsableIfTheSimulatorWasKilled() throws IOException {
        record();
        byte[] all = Files.readAllBytes(file);
        Files.write(file, Arrays.copyOf(all, all.length / 2));
        Recording recording = PhysicsRecorder.read(file);
        assertTrue(recording.times().length > 20 && recording.times().length < 101, recording.times().length + "");
        assertEquals(recording.times().length, recording.positions().length);
    }

    private File film(String... options) throws IOException {
        Map<String, String> all = new HashMap<>(
                Map.of("library", LIBRARY.toString(), "recording", file.toString(), "width", "320", "camera", "side"));
        for (String option : options) {
            String[] parts = option.split("=", 2);
            all.put(parts[0], parts[1]);
        }
        return FilmMaker.film(all);
    }

    /** Reads how long a GIF takes to play, in seconds. */
    private static double duration(File gif) throws IOException {
        int hundredths = 0;
        ImageReader reader = ImageIO.getImageReadersByFormatName("gif").next();
        try (ImageInputStream stream = ImageIO.createImageInputStream(gif)) {
            reader.setInput(stream);
            for (int i = 0; i < reader.getNumImages(true); i++) {
                IIOMetadataNode root =
                        (IIOMetadataNode) reader.getImageMetadata(i).getAsTree("javax_imageio_gif_image_1.0");
                IIOMetadataNode control = (IIOMetadataNode)
                        root.getElementsByTagName("GraphicControlExtension").item(0);
                hundredths += Integer.parseInt(control.getAttribute("delayTime"));
            }
        }
        return hundredths / 100.0;
    }

    /** Counts pixels of about this color in all of a GIF's pictures. Each has only what changed. */
    private static int[] countPixels(File gif, int red, int green, int blue) throws IOException {
        ImageReader reader = ImageIO.getImageReadersByFormatName("gif").next();
        try (ImageInputStream stream = ImageIO.createImageInputStream(gif)) {
            reader.setInput(stream);
            int[] counts = new int[reader.getNumImages(true)];
            for (int i = 0; i < counts.length; i++) {
                BufferedImage image = reader.read(i);
                for (int color : image.getRGB(0, 0, image.getWidth(), image.getHeight(), null, 0, image.getWidth())) {
                    boolean visible = color >>> 24 != 0;
                    if (visible
                            && Math.abs((color >> 16 & 255) - red) < 60
                            && Math.abs((color >> 8 & 255) - green) < 60
                            && Math.abs((color & 255) - blue) < 60) {
                        counts[i]++;
                    }
                }
            }
            return counts;
        }
    }

    @Test
    void filmsPlayInRealTimeUnlessToldOtherwise() throws IOException {
        record();
        assertEquals(1.0, duration(film()), 0.011);
        assertEquals(1.0, duration(film("fps=30")), 0.011); // 3.33 hundredths per picture
        assertEquals(2.0, duration(film("speed=0.5")), 0.011);
        assertEquals(0.4, duration(film("start=0.2", "end=0.6")), 0.011);
    }

    @Test
    void smallThingsThatAppearLateKeepTheirColor() throws IOException {
        record();
        int[] yellow = countPixels(film(), 240, 205, 30);
        assertEquals(20, yellow.length);
        assertEquals(0, yellow[5]); // The ball is still waiting
        assertTrue(Arrays.stream(yellow).sum() > 50, "the ball isn't yellow: " + Arrays.toString(yellow));
    }

    @Test
    void wallInFrontOfTheRobotTurnsToGlass() throws IOException {
        record();
        assertTrue(countPixels(film(), 220, 30, 30)[0] > 300, "can't see the red robot");
    }

    @Test
    void mistakesAreExplained() {
        record();
        assertTrue(assertThrows(IllegalArgumentException.class, () -> film("sped=2"))
                .getMessage()
                .contains("sped"));
        assertTrue(assertThrows(IllegalArgumentException.class, () -> film("camera=sideways"))
                .getMessage()
                .contains("follow, field, side, shoot"));
    }
}
