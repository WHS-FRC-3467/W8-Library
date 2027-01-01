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

package frc.lib.io.vision;

import static org.wpilib.units.Units.Milliseconds;

import frc.lib.io.vision.CameraGeometry.Pixel;
import frc.lib.io.vision.CameraGeometry.Solution;
import frc.lib.physics.PhysicsWorld;
import frc.lib.sensors.AprilTagCamera.CameraProperties;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Queue;
import java.util.Random;
import java.util.stream.Stream;
import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.PnpResult;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.system.Timer;

/**
 * An AprilTag camera on the robot in the {@link PhysicsWorld}. It sees from where the robot really is,
 * including how far it tilts, so it can correct odometry that has drifted.
 *
 * <p>It works out where the corners of tags are in the picture, moves them by some noise, and calculates the
 * camera's pose from them like PhotonVision does. That is why far tags give worse poses, and why a single tag
 * can look like it is turned the other way. Results have the same form as real ones, so everything after this
 * class is the code that the real robot uses.
 *
 * <p>While the robot turns, some pictures are too blurred to find any tag in. Those that aren't are as sharp as when
 * it stands still, so that is still a little better than a real camera.
 */
public class VisionIOPhysicsSim implements VisionIO {
    private static final double HALF_TAG_METERS = 0.1651 / 2.0; // 6.5 in, without the white border

    // LOGS: with this, poses jump around about as much as the real ones did while the robot stood still.
    // Standard deviation, in each direction
    private static final double CORNER_ERROR_PIXELS = 0.07;
    // ESTIMATE: smaller tags aren't found. The real cameras used tags up to 8 m away, which are 18 pixels wide
    private static final double SMALLEST_TAG_PIXELS = 12.0;

    // LOGS: five matches in 2026. Fraction of pictures without any tag, between two pictures that did have tags
    private static final double BLURRED_WHEN_STILL = 0.003;
    private static final double BLURRED_PER_RADIAN_PER_SECOND = 0.03;
    private static final double MOST_BLURRED = 0.15;
    // LOGS: time between frames, as a fraction of the average. 8 of 10 are between 0.87 and 1.19
    private static final double FRAME_INTERVAL_ERROR = 0.12;

    // ESTIMATES: how precisely we know where the camera is on the robot, as standard deviations
    private static final double MOUNTING_METERS = 0.005;
    private static final double MOUNTING_RADIANS = Math.toRadians(0.25);

    // ESTIMATES: how precisely tags are placed on the field, and how precisely we know the lens's focal length, as
    // standard deviations. Without these, the simulated cameras would be right to a few millimeters. They fit how well
    // the corners of several tags matched in LOGS
    private static final double TAG_METERS = 0.003;
    private static final double TAG_RADIANS = Math.toRadians(0.3);
    private static final double FOCAL_LENGTH_FRACTION = 0.005;

    private static final long FIELD_SEED = 2026; // All cameras look at the same misplaced tags

    /** Tags are on surfaces. Looking for obstacles starts this far in front, so the surface isn't one. */
    private static final double IN_FRONT_OF_TAG_METERS = 0.05;

    /** Moving this far since the last robot loop means that the robot was picked up and put somewhere else. */
    private static final double PICKED_UP_METERS = 1.0;

    /** A tag that was placed almost where the layout says. */
    private record PlacedTag(int id, Pose3d layoutPose, Pose3d realPose) {}

    /** Where a tag and its corners should be according to the layout, and where they are in the picture. */
    private record SeenTag(int id, Pose3d pose, List<Translation3d> corners, List<Pixel> pixels) {}

    private record Frame(byte[] packet, double captured, double ready) {}

    private final PhysicsWorld world;
    private final CameraProperties properties;
    private final CameraGeometry calibration;
    private final CameraGeometry realLens;
    private final List<PlacedTag> tags = new ArrayList<>();
    private final Transform3d realMounting;
    private double timestampError;
    private final Random random;

    private final Queue<Frame> processing = new ArrayDeque<>();
    private long frameCount = 0;
    private double nextFrame;
    private Translation3d lastPosition;

    /**
     * Creates a camera.
     *
     * @param world the world to look at
     * @param properties the camera's position, calibration, frame rate and latency
     * @param tagLayout where the tags are
     * @param timestampErrorSeconds how much later than the truth this camera says that a frame was captured
     * @param seed makes the camera's errors the same each time
     */
    public VisionIOPhysicsSim(
            PhysicsWorld world, CameraProperties properties, Field tagLayout, double timestampErrorSeconds, long seed) {
        this.world = world;
        this.properties = properties;
        this.timestampError = timestampErrorSeconds;
        random = new Random(seed);
        random.nextGaussian(); // The first number hardly depends on the seed

        Random fieldRandom = new Random(FIELD_SEED);
        for (FieldTag tag : tagLayout.getTags()) {
            Pose3d pose = tag.getPose();
            tags.add(new PlacedTag(
                    tag.getID(), pose, pose.transformBy(misplacement(fieldRandom, TAG_METERS, TAG_RADIANS))));
        }
        var matrix = properties.cameraMatrix();
        calibration = new CameraGeometry(matrix.get(0, 0), matrix.get(1, 1), matrix.get(0, 2), matrix.get(1, 2));
        double focal = 1.0 + error(FOCAL_LENGTH_FRACTION);
        realLens = new CameraGeometry(
                focal * calibration.focalX(),
                focal * calibration.focalY(),
                calibration.centerX(),
                calibration.centerY());
        realMounting = properties.robotToCamera().plus(misplacement(random, MOUNTING_METERS, MOUNTING_RADIANS));
        // Real cameras don't take their pictures at the same moment
        nextFrame = Timer.getTimestamp() + random.nextDouble() / properties.fps();
        lastPosition = world.getRobotPose().getTranslation();
    }

    /**
     * Changes what is different from match to match. How the camera is mounted stays the same.
     *
     * @param timestampErrorSeconds how much later than the truth this camera says that a frame was captured
     * @param seed for the noise
     */
    public void startMatch(double timestampErrorSeconds, long seed) {
        timestampError = timestampErrorSeconds;
        random.setSeed(seed);
    }

    /** Returns a small random movement, given standard deviations for each direction. */
    private static Transform3d misplacement(Random random, double meters, double radians) {
        return new Transform3d(
                new Translation3d(
                        meters * random.nextGaussian(), meters * random.nextGaussian(), meters * random.nextGaussian()),
                new Rotation3d(
                        radians * random.nextGaussian(),
                        radians * random.nextGaussian(),
                        radians * random.nextGaussian()));
    }

    private double error(double standardDeviation) {
        return standardDeviation * random.nextGaussian();
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        double now = Timer.getTimestamp();
        Pose3d robot = world.getRobotPose();
        if (robot.getTranslation().getDistance(lastPosition) > PICKED_UP_METERS) {
            processing.clear(); // These show the old place, which would confuse the pose estimator
        }
        lastPosition = robot.getTranslation();

        if (now >= nextFrame) {
            // If the robot loop was late, frames are lost instead of all being taken now
            double interval = (1.0 + error(FRAME_INTERVAL_ERROR)) / properties.fps();
            nextFrame = Math.max(nextFrame + interval, now);
            processing.add(takeFrame(robot.transformBy(realMounting), now));
        }

        List<Frame> ready = new ArrayList<>();
        while (!processing.isEmpty() && processing.peek().ready() <= now) {
            ready.add(processing.remove());
        }
        inputs.connected = true;
        inputs.rawPacketType = NativePacketType.PHOTON;
        inputs.rawResults = ready.stream().map(Frame::packet).toArray(byte[][]::new);
        inputs.captureTimestampsUs = ready.stream()
                .mapToLong(frame -> Math.round((frame.captured() + timestampError) * 1e6))
                .toArray();
        inputs.publishTimestampsUs = ready.stream()
                .mapToLong(frame -> Math.round(frame.ready() * 1e6))
                .toArray();
    }

    private Frame takeFrame(Pose3d cameraPose, double now) {
        List<SeenTag> seen = isBlurred()
                ? List.of()
                : tags.stream().flatMap(tag -> look(tag, cameraPose).stream()).toList();
        List<PhotonTrackedTarget> targets =
                seen.stream().map(tag -> toTarget(tag, cameraPose)).toList();
        Optional<MultiTargetPNPResult> allTags =
                seen.size() < 2 ? Optional.empty() : Optional.of(solveTogether(seen, cameraPose));

        double latency = Math.max(
                0.0,
                properties.latency().in(Milliseconds)
                        + error(properties.latencyStdDev().in(Milliseconds)));
        double ready = now + latency / 1000.0;
        // Nothing uses the time since the last pong, which is about synchronizing clocks
        PhotonPipelineResult result = new PhotonPipelineResult(
                frameCount++, Math.round((now + timestampError) * 1e9), Math.round(ready * 1e9), 0, targets, allTags);
        Packet packet = new Packet(512);
        PhotonPipelineResult.photonStruct.pack(packet, result);
        return new Frame(packet.getWrittenDataCopy(), now, ready);
    }

    private boolean isBlurred() {
        double turning = world.getRobotAngularVelocity().getNorm();
        double chance = Math.min(BLURRED_WHEN_STILL + BLURRED_PER_RADIAN_PER_SECOND * turning, MOST_BLURRED);
        return random.nextDouble() < chance;
    }

    /** Returns the tag as it appears in the picture, or empty if the camera can't read it. */
    private Optional<SeenTag> look(PlacedTag tag, Pose3d cameraPose) {
        Pose3d pose = tag.realPose();
        // The camera must be on the side that the tag is printed on
        if (CameraGeometry.toCamera(pose, cameraPose.getTranslation()).getX() <= 0.0) {
            return Optional.empty();
        }
        List<Translation3d> corners = corners(pose);
        List<Pixel> pixels = new ArrayList<>();
        for (Translation3d corner : corners) {
            if (CameraGeometry.toCamera(cameraPose, corner).getX() <= 0.0) {
                return Optional.empty(); // Behind the camera
            }
            Pixel exact = realLens.project(cameraPose, corner);
            if (exact.x() < 0.0
                    || exact.y() < 0.0
                    || exact.x() > properties.resolutionWidth()
                    || exact.y() > properties.resolutionHeight()) {
                return Optional.empty();
            }
            pixels.add(new Pixel(exact.x() + error(CORNER_ERROR_PIXELS), exact.y() + error(CORNER_ERROR_PIXELS)));
        }
        if (Math.sqrt(area(pixels)) < SMALLEST_TAG_PIXELS) {
            return Optional.empty();
        }
        // Last, because it takes longest. A tag can't be read if even one corner is hidden
        for (int i = 0; i < 4; i++) {
            Translation3d inFront = corners.get(i)
                    .plus(new Translation3d(IN_FRONT_OF_TAG_METERS, 0.0, 0.0).rotateBy(pose.getRotation()));
            if (!world.canSee(inFront, cameraPose.getTranslation())) {
                return Optional.empty();
            }
        }
        return Optional.of(new SeenTag(tag.id(), tag.layoutPose(), corners(tag.layoutPose()), pixels));
    }

    /** Returns the corners in the order in which they go around the tag. */
    private static List<Translation3d> corners(Pose3d tag) {
        return Stream.of(
                        new Translation3d(0.0, -HALF_TAG_METERS, -HALF_TAG_METERS),
                        new Translation3d(0.0, HALF_TAG_METERS, -HALF_TAG_METERS),
                        new Translation3d(0.0, HALF_TAG_METERS, HALF_TAG_METERS),
                        new Translation3d(0.0, -HALF_TAG_METERS, HALF_TAG_METERS))
                .map(corner -> tag.getTranslation().plus(corner.rotateBy(tag.getRotation())))
                .toList();
    }

    /** Area of a shape with four corners, in square pixels. */
    private static double area(List<Pixel> p) {
        return 0.5
                * Math.abs(
                        (p.get(2).x() - p.get(0).x()) * (p.get(3).y() - p.get(1).y())
                                - (p.get(3).x() - p.get(1).x())
                                        * (p.get(2).y() - p.get(0).y()));
    }

    private PhotonTrackedTarget toTarget(SeenTag tag, Pose3d cameraPose) {
        Solution one = calibration.solve(cameraPose, tag.corners(), tag.pixels());
        Solution other = calibration.solve(mirrored(cameraPose, tag.pose()), tag.corners(), tag.pixels());
        // Real software doesn't know which is right either. It takes the one that fits better
        Solution best = one.errorPixels() <= other.errorPixels() ? one : other;
        Solution second = best == one ? other : one;
        double ambiguity = best.errorPixels() / Math.max(second.errorPixels(), 1e-9);

        Translation3d middle =
                CameraGeometry.toCamera(best.cameraPose(), tag.pose().getTranslation());
        List<TargetCorner> corners = tag.pixels().stream()
                .map(pixel -> new TargetCorner(pixel.x(), pixel.y()))
                .toList();
        return new PhotonTrackedTarget(
                -Math.toDegrees(Math.atan2(middle.getY(), middle.getX())), // Positive to the right
                Math.toDegrees(Math.atan2(middle.getZ(), Math.hypot(middle.getX(), middle.getY()))),
                100.0 * area(tag.pixels()) / (properties.resolutionWidth() * properties.resolutionHeight()),
                0.0,
                tag.id(),
                -1,
                -1.0f,
                new Transform3d(best.cameraPose(), tag.pose()),
                new Transform3d(second.cameraPose(), tag.pose()),
                ambiguity,
                corners,
                corners);
    }

    /**
     * Returns the other place from which a tag looks almost the same. In a small picture of a square that is turned
     * away, it is hard to tell which edge is farther away.
     */
    private static Pose3d mirrored(Pose3d cameraPose, Pose3d tag) {
        // Seen from the tag, the camera is just as far off its axis, but on the opposite side
        Pose3d cameraFromTag = cameraPose.relativeTo(tag);
        Rotation3d halfTurn = new Rotation3d(VecBuilder.fill(Math.PI, 0.0, 0.0));
        Translation3d position = cameraFromTag.getTranslation().rotateBy(halfTurn);

        // It has to be turned so that the tag is at the same place in the picture, and equally upright
        Translation3d toTag = cameraFromTag.getTranslation().unaryMinus();
        Rotation3d turn = new Rotation3d(toTag.toVector(), position.unaryMinus().toVector());
        Pose3d mirroredFromTag =
                new Pose3d(position, cameraFromTag.getRotation().rotateBy(turn));
        return tag.transformBy(new Transform3d(Pose3d.ZERO, mirroredFromTag));
    }

    private MultiTargetPNPResult solveTogether(List<SeenTag> seen, Pose3d cameraPose) {
        Solution solution = calibration.solve(
                cameraPose,
                seen.stream().flatMap(tag -> tag.corners().stream()).toList(),
                seen.stream().flatMap(tag -> tag.pixels().stream()).toList());
        return new MultiTargetPNPResult(
                new PnpResult(new Transform3d(Pose3d.ZERO, solution.cameraPose()), solution.errorPixels()),
                seen.stream().map(tag -> (short) tag.id()).toList());
    }
}
