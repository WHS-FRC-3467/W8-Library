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

import frc.lib.physics.OtherRobot.Behavior;
import java.util.List;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Things that an {@link OtherRobot} can do.
 *
 * <p>None of them know about obstacles, so they can get stuck behind a hub, as a careless driver would.
 * They remember what they were doing, so give each robot its own.
 */
public final class OtherRobotBehaviors {
    private static final double MAX_ROTATION = 6.0; // Radians per second
    private static final double POSITION_GAIN = 4.0; // Meters per second, for each meter away
    private static final double ROTATION_GAIN = 6.0; // Radians per second, for each radian away
    private static final double BRAKING = 6.0; // Meters per second squared
    private static final double CLOSE_ENOUGH = 0.15; // Meters

    // Two robots with their bumpers together are 0.9 m apart. Aiming for less makes a defender push
    private static final double PUSHING_DISTANCE = 0.7;
    private static final double GOING_AROUND_DISTANCE = 1.5;
    private static final double GOING_AROUND_STEP = Math.toRadians(45.0);

    private OtherRobotBehaviors() {}

    /** Stays put with its brakes on. It can still be pushed. */
    public static Behavior standStill() {
        return pose -> new ChassisVelocities();
    }

    /**
     * Drives to each pose in turn, then starts again.
     *
     * @param poses where to go, on the field
     * @param maxSpeed in meters per second
     */
    public static Behavior loop(List<Pose2d> poses, double maxSpeed) {
        return new Behavior() {
            private int next = 0;

            @Override
            public ChassisVelocities getVelocity(Pose2d pose) {
                if (pose.getTranslation().getDistance(poses.get(next).getTranslation()) < CLOSE_ENOUGH) {
                    next = (next + 1) % poses.size();
                }
                return driveTo(pose, poses.get(next), maxSpeed);
            }
        };
    }

    /**
     * Gets between a robot and what it wants to reach, facing the robot, and pushes it away.
     *
     * @param target the robot to stop, normally {@link PhysicsWorld#getRobotPose}
     * @param point what to keep it away from, e.g. the middle of the hub. Asked for again each time, so
     *     that it can depend on the alliance.
     * @param roomNeeded if the robot is closer than this to the point, there is no room between them,
     *     so push it from any side instead. In meters.
     * @param maxSpeed in meters per second
     */
    public static Behavior defend(
            Supplier<Pose2d> target, Supplier<Translation2d> point, double roomNeeded, double maxSpeed) {
        return new Behavior() {
            private Translation2d lastTarget = null;

            @Override
            public ChassisVelocities getVelocity(Pose2d pose) {
                Translation2d robot = target.get().getTranslation();
                Translation2d robotVelocity = lastTarget == null
                        ? Translation2d.ZERO
                        : robot.minus(lastTarget).div(OtherRobot.BEHAVIOR_PERIOD_SECONDS);
                lastTarget = robot;

                Translation2d toPoint = point.get().minus(robot);
                Rotation2d mySide = direction(pose.getTranslation().minus(robot));
                double wrongSideBy = direction(toPoint).minus(mySide).getRadians();
                Translation2d destination;
                if (toPoint.getNorm() < roomNeeded) {
                    destination = robot;
                } else if (Math.abs(wrongSideBy) > GOING_AROUND_STEP) {
                    // Circle around the robot, rather than pushing it toward the point
                    Rotation2d step = new Rotation2d(Math.copySign(GOING_AROUND_STEP, wrongSideBy));
                    destination = robot.plus(new Translation2d(GOING_AROUND_DISTANCE, mySide.plus(step)));
                } else {
                    destination = robot.plus(new Translation2d(PUSHING_DISTANCE, direction(toPoint)));
                }
                ChassisVelocities velocity =
                        driveTo(pose, new Pose2d(destination, mySide.plus(Rotation2d.PI)), maxSpeed);
                // Also move along with the robot; otherwise it could simply outrun the corrections
                return limitSpeed(
                        velocity.vx + robotVelocity.getX(),
                        velocity.vy + robotVelocity.getY(),
                        velocity.omega,
                        maxSpeed);
            }
        };
    }

    /** The direction of a vector. Like getAngle(), but works for zero too, because where it points doesn't matter then. */
    private static Rotation2d direction(Translation2d vector) {
        return new Rotation2d(Math.atan2(vector.getY(), vector.getX()));
    }

    private static ChassisVelocities driveTo(Pose2d from, Pose2d to, double maxSpeed) {
        Translation2d error = to.getTranslation().minus(from.getTranslation());
        double distance = error.getNorm();
        // The fastest it can go and still stop in time, but gently at the end
        double speed = Math.min(Math.sqrt(2.0 * BRAKING * distance), POSITION_GAIN * distance);
        double scale = distance > 0.0 ? speed / distance : 0.0;
        double omega =
                ROTATION_GAIN * to.getRotation().minus(from.getRotation()).getRadians();
        return limitSpeed(
                error.getX() * scale, error.getY() * scale, Math.clamp(omega, -MAX_ROTATION, MAX_ROTATION), maxSpeed);
    }

    private static ChassisVelocities limitSpeed(double x, double y, double omega, double maxSpeed) {
        double speed = Math.hypot(x, y);
        double scale = speed > maxSpeed ? maxSpeed / speed : 1.0;
        return new ChassisVelocities(x * scale, y * scale, omega);
    }
}
