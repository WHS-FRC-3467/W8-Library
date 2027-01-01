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

import static frc.robot.SimulatedRobot.x;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import frc.lib.io.vision.VisionIOInputsAutoLogged;
import frc.lib.io.vision.VisionIOPhotonVision;
import frc.lib.io.vision.VisionIOPhysicsSim;
import frc.lib.physics.PhysicsWorld;
import frc.lib.sensors.AprilTagCamera.CameraProperties;
import frc.robot.subsystems.vision.VisionConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.TreeMap;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.photonvision.common.dataflow.structures.Packet;
import org.photonvision.targeting.PhotonPipelineResult;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.system.Timer;

/**
 * Checks that the simulated cameras correct the pose estimate. {@code getOdometryPose()} gets the same wheel and gyro
 * readings but no vision, so it shows in the same run what the estimate would be without cameras.
 *
 * <p>Only runs with -Pphysics, which provides the MuJoCo library.
 */
@EnabledIfSystemProperty(named = PhysicsSim.LIBRARY_PROPERTY, matches = ".+")
class PhysicsVisionTest {
    private static final double BUMP_Y = -1.524;
    /** On the near ramp of the red bump, where a robot stands tilted, looking down at the tags on the alliance wall. */
    private static final Pose2d ON_RAMP = new Pose2d(x(4.25), BUMP_Y, Rotation2d.fromDegrees(160.0));

    /** Long enough for about 35 pictures. */
    private static final double LOOKING_SECONDS = 3.5;

    private static SimulatedRobot robot;
    private static PhysicsWorld world;

    private final GlobalPoseEstimator estimator = GlobalPoseEstimator.getInstance();

    @BeforeAll
    static void setUp() {
        System.setProperty(PhysicsSim.VISION_PROPERTY, "true"); // Each test class has its own process
        robot = new SimulatedRobot();
        world = robot.world;
    }

    @AfterAll
    static void tearDown() {
        robot.close();
    }

    @BeforeEach
    void stopEverything() {
        robot.stopEverything();
    }

    /** Distance from the truth in meters. */
    private static double error(Pose2d estimate) {
        return estimate.getTranslation()
                .getDistance(world.getRobotPose().toPose2d().getTranslation());
    }

    private static double degreesOff(Pose2d estimate) {
        return Math.abs(estimate.getRotation()
                .minus(world.getRobotPose().toPose2d().getRotation())
                .getDegrees());
    }

    private void report(String what, Pose2d withVision, Pose2d without) {
        System.out.printf(
                "%s: %.3f m %.1f deg off with vision, %.3f m %.1f deg without%n",
                what, error(withVision), degreesOff(withVision), error(without), degreesOff(without));
    }

    @Test
    void visionFixesWrongStart() {
        robot.startAt(x(2.0), 0.0, 0.0);
        estimator.resetPose(new Pose2d(x(1.6), 0.4, Rotation2d.fromDegrees(8.0)));
        robot.run(2.0);

        report("Wrong start", estimator.getEstimatedPose(), estimator.getOdometryPose());
        assertTrue(error(estimator.getOdometryPose()) > 0.5, "without vision, the estimate should stay wrong");
        assertTrue(error(estimator.getEstimatedPose()) < 0.15, "vision didn't fix the position");
        assertTrue(degreesOff(estimator.getEstimatedPose()) < 3.0, "vision didn't fix the heading");
    }

    @Test
    void visionFixesDriftFromTheBump() {
        // Over the bump and back a few times, fast enough to land hard and make the wheels slip
        robot.startAt(x(2.8), BUMP_Y, 0.0);
        for (int i = 0; i < 2; i++) {
            robot.rampTo(3.0, 0.0, 0.0);
            boolean over = robot.runUntil(() -> world.getRobotPose().getX() > x(6.2), 5.0);
            assertTrue(over, "stuck at " + world.getRobotPose());
            robot.rampTo(-3.0, 0.0, 0.0);
            boolean back = robot.runUntil(() -> world.getRobotPose().getX() < x(3.0), 5.0);
            assertTrue(back, "stuck at " + world.getRobotPose());
            robot.rampTo(0.0, 0.0, 0.0);
        }
        // Look at the hub, as when shooting
        robot.rampTo(0.0, 0.0, 1.0);
        robot.runUntil(() -> world.getRobotPose().toPose2d().getRotation().getDegrees() > 25.0, 2.0);
        robot.rampTo(0.0, 0.0, 0.0);
        List<Double> milliseconds = new ArrayList<>();
        robot.runUntil(
                () -> {
                    milliseconds.add(robot.sim.getVision().orElseThrow().getLastLoopMilliseconds());
                    return false;
                },
                1.0);
        System.out.printf(
                "Cost per robot loop: %.2f ms on average, %.2f ms at most%n",
                milliseconds.stream().mapToDouble(m -> m).average().orElseThrow(),
                milliseconds.stream().mapToDouble(m -> m).max().orElseThrow());

        report("Bump", estimator.getEstimatedPose(), estimator.getOdometryPose());
        assertTrue(error(estimator.getEstimatedPose()) < 0.15, "vision should have corrected the drift");
        assumeTrue(error(estimator.getOdometryPose()) > 0.15, "odometry hardly drifted, so there was nothing to fix");
    }

    @Test
    void cameraSeesTheTiltAndFartherIsWorse() {
        robot.startAt(ON_RAMP.getX(), ON_RAMP.getY(), ON_RAMP.getRotation().getDegrees());
        double tilt = Math.toDegrees(Math.acos(new Translation3d(0.0, 0.0, 1.0)
                .rotateBy(world.getRobotPose().getRotation())
                .getZ()));
        // More than the 1.5 degrees that the camera may be off below, or this would prove nothing
        assertTrue(tilt > 4.0, "should be tilted, but only by " + tilt);
        double off = directionError();
        System.out.printf("Tilted %.1f deg: tags seen %.2f deg from where they should be%n", tilt, off);
        assertTrue(off < 1.5, "the camera doesn't tilt with the robot: tags are " + off + " degrees off");

        robot.startAt(x(2.3), 0.0, 0.0);
        double near = cameraErrors("near")[2];
        robot.startAt(x(1.65), 0.0, 0.0); // Farther back, the tower is in the way
        double far = cameraErrors("far")[2];
        assertTrue(
                far > 1.5 * near,
                "poses from far tags should jump around more: %.4f m near, %.4f m far".formatted(near, far));
    }

    /** Average angle between where tags are and where the front right camera sees them. */
    private static double directionError() {
        CameraProperties properties = PhysicsVision.likeInMatches(VisionConstants.FRONT_RIGHT);
        List<Double> degrees = new ArrayList<>();
        // The robot slides down the ramp a little, and pictures arrive late
        TreeMap<Double, Pose3d> robotPoses = new TreeMap<>();
        VisionIOPhysicsSim camera = new VisionIOPhysicsSim(world, properties, VisionConstants.fieldLayout, 0.0, 5L);
        VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();
        robot.runUntil(
                () -> {
                    robotPoses.put(Timer.getTimestamp(), world.getRobotPose());
                    camera.updateInputs(inputs);
                    for (int i = 0; i < inputs.rawResults.length; i++) {
                        double captured = inputs.captureTimestampsUs[i] / 1e6 + 0.001; // Because of rounding
                        Pose3d real =
                                robotPoses.floorEntry(captured).getValue().transformBy(properties.robotToCamera());
                        for (var tag : PhotonPipelineResult.photonStruct
                                .unpack(new Packet(inputs.rawResults[i]))
                                .getTargets()) {
                            Translation3d shouldBe = VisionConstants.fieldLayout
                                    .getTagPose(tag.getFiducialId())
                                    .orElseThrow()
                                    .relativeTo(real)
                                    .getTranslation();
                            Translation3d seen = new Translation3d(1.0, 0.0, 0.0)
                                    .rotateBy(new Rotation3d(
                                            0.0, -Math.toRadians(tag.getPitch()), -Math.toRadians(tag.getYaw())));
                            degrees.add(
                                    Math.toDegrees(new Rotation3d(seen.toVector(), shouldBe.toVector()).getAngle()));
                        }
                    }
                    return false;
                },
                LOOKING_SECONDS);
        assertTrue(degrees.size() > 20, "saw only " + degrees.size() + " tags");
        return degrees.stream().mapToDouble(d -> d).average().orElseThrow();
    }

    /**
     * Compares where the front right camera is with where its tags say it is, while the robot stands still. Returns the
     * average distance in meters, the average angle in degrees, and how far poses are from their own average in meters.
     */
    private double[] cameraErrors(String what) {
        CameraProperties properties = PhysicsVision.likeInMatches(VisionConstants.FRONT_RIGHT);
        List<Pose3d> seen = new ArrayList<>();
        VisionIOPhysicsSim camera = new VisionIOPhysicsSim(world, properties, VisionConstants.fieldLayout, 0.0, 5L);
        VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();
        robot.runUntil(
                () -> {
                    camera.updateInputs(inputs);
                    for (var result : VisionIOPhotonVision.decodeResults(inputs, VisionConstants.fieldLayout)) {
                        result.multiTagObservation().ifPresent(tags -> seen.add(tags.fieldToCameraPose()));
                    }
                    return false;
                },
                LOOKING_SECONDS);
        assertTrue(seen.size() > 20, what + ": saw tags in only " + seen.size() + " frames");
        Pose3d real = world.getRobotPose().transformBy(properties.robotToCamera());
        double meters = seen.stream()
                .mapToDouble(pose -> pose.getTranslation().getDistance(real.getTranslation()))
                .average()
                .orElseThrow();
        double degrees = seen.stream()
                .mapToDouble(pose -> Math.toDegrees(
                        pose.getRotation().relativeTo(real.getRotation()).getAngle()))
                .average()
                .orElseThrow();
        Translation3d middle = seen.stream()
                .map(Pose3d::getTranslation)
                .reduce(Translation3d.ZERO, Translation3d::plus)
                .div(seen.size());
        double spread = seen.stream()
                .mapToDouble(pose -> pose.getTranslation().getDistance(middle))
                .average()
                .orElseThrow();
        System.out.printf(
                "Camera %s: %d frames, %.3f m and %.2f deg off, spread %.4f m%n",
                what, seen.size(), meters, degrees, spread);
        return new double[] {meters, degrees, spread};
    }

    @Test
    void fieldBlocksTheView() {
        robot.startAt(x(2.0), 0.0, 0.0);
        Translation3d camera = world.getRobotPose().getTranslation().plus(new Translation3d(0.3, 0.0, 0.33));
        Translation3d nearSide = tag(10, 0.05);
        Translation3d farSide = tag(4, 0.05);
        assertTrue(world.canSee(nearSide, camera), "nothing is in front of the hub");
        assertFalse(world.canSee(farSide, camera), "the hub is in the way");
    }

    private static Translation3d tag(int id, double inFront) {
        Pose3d pose = VisionConstants.fieldLayout.getTagPose(id).orElseThrow();
        return pose.getTranslation().plus(new Translation3d(inFront, 0.0, 0.0).rotateBy(pose.getRotation()));
    }
}
