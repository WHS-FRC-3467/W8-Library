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

package frc.robot;

import static org.wpilib.units.Units.Seconds;

import frc.lib.io.vision.VisionIOPhysicsSim;
import frc.lib.physics.PhysicsWorld;
import frc.lib.sensors.AprilTagCamera;
import frc.lib.sensors.AprilTagCamera.CameraProperties;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionSubsystem;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.util.Nat;
import org.wpilib.units.measure.Time;

/**
 * The robot's cameras in the physics simulation, and the vision subsystem that uses them. Only exists with
 * -PphysicsVision. See physics/README.md.
 */
final class PhysicsVision extends VisionSubsystem {
    /**
     * How much later than the truth cameras say a frame was captured, on average and as a standard deviation between
     * matches. LOGS: when the headings from the cameras fit the gyro best, in five matches: 0.095, 0.085, 0.100, 0.097 and
     * 0.055 s. The vision subsystem subtracts 0.08 s from every timestamp, so a part of it is left.
     */
    private static final double TIMESTAMP_ERROR_SECONDS = 0.086;

    private static final double TIMESTAMP_ERROR_VARIATION_SECONDS = 0.018;

    // LOGS: all four cameras gave about 10 frames per second, not the 22 in VisionConstants
    private static final double FRAMES_PER_SECOND = 10.0;
    // LOGS: the robot got frames 0.105 to 0.128 s after the time they said they were captured. That time is
    // late itself, and about 0.01 s is spent waiting for the next robot loop
    private static final Time LATENCY = Seconds.of(0.19);
    private static final Time LATENCY_VARIATION = Seconds.of(0.014);

    // LOGS: all four cameras found tags up to 35 degrees to the side and 23 degrees up or down. That fits the
    // 1280 x 800 pixels in VisionConstants with this focal length, but not the calibrations there, which must be
    // for other pictures
    private static final double FOCAL_LENGTH_PIXELS = 880.0;

    private final List<VisionIOPhysicsSim> simulated;
    private boolean closed = false;

    /** How long the cameras and the vision subsystem took in the last robot loop. */
    @Getter
    private double lastLoopMilliseconds = 0.0;

    static PhysicsVision create(PhysicsWorld world) {
        List<AprilTagCamera> cameras = new ArrayList<>();
        List<VisionIOPhysicsSim> simulated = new ArrayList<>();
        for (CameraProperties properties : List.of(
                VisionConstants.FRONT_LEFT, VisionConstants.LEFT, VisionConstants.RIGHT, VisionConstants.FRONT_RIGHT)) {
            VisionIOPhysicsSim io = new VisionIOPhysicsSim(
                    world,
                    likeInMatches(properties),
                    VisionConstants.fieldLayout,
                    TIMESTAMP_ERROR_SECONDS,
                    cameras.size() + 1L);
            simulated.add(io);
            cameras.add(new AprilTagCamera(properties, io, VisionConstants.fieldLayout));
        }
        return new PhysicsVision(cameras.toArray(AprilTagCamera[]::new), simulated);
    }

    private PhysicsVision(AprilTagCamera[] cameras, List<VisionIOPhysicsSim> simulated) {
        super(cameras);
        this.simulated = simulated;
    }

    /** Makes the cameras' random errors different, but the same each time for the same seed. */
    void setRandomSeed(long seed) {
        Random random = new Random(seed);
        random.nextGaussian(); // The first number hardly depends on the seed
        // The same for all cameras, because their clocks are synchronized with the same robot controller
        double timestampError = TIMESTAMP_ERROR_SECONDS + TIMESTAMP_ERROR_VARIATION_SECONDS * random.nextGaussian();
        simulated.forEach(camera -> camera.startMatch(timestampError, random.nextLong()));
    }

    /** Replaces the values in VisionConstants that don't fit the real cameras. */
    static CameraProperties likeInMatches(CameraProperties p) {
        return new CameraProperties(
                p.name(),
                p.robotToCamera(),
                MatBuilder.fill(
                        Nat.N3(),
                        Nat.N3(),
                        FOCAL_LENGTH_PIXELS,
                        0.0,
                        p.resolutionWidth() / 2.0,
                        0.0,
                        FOCAL_LENGTH_PIXELS,
                        p.resolutionHeight() / 2.0,
                        0.0,
                        0.0,
                        1.0),
                p.distCoeffs(),
                p.resolutionWidth(),
                p.resolutionHeight(),
                p.stdDevFactor(),
                p.fov(),
                FRAMES_PER_SECOND,
                LATENCY,
                LATENCY_VARIATION);
    }

    @Override
    public void periodic() {
        if (closed) {
            return; // The scheduler keeps calling this
        }
        long start = System.nanoTime();
        super.periodic();
        lastLoopMilliseconds = (System.nanoTime() - start) / 1e6;
        Logger.recordOutput("Physics/VisionMilliseconds", lastLoopMilliseconds);
    }

    /** Stops the cameras. */
    void close() {
        closed = true;
    }
}
