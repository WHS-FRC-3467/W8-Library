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
package frc.robot.commands;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;

import frc.lib.util.LoggedTunableNumber;
import frc.lib.util.autopilot.APConstraints;
import frc.lib.util.autopilot.APProfile;
import frc.lib.util.autopilot.APTarget;
import frc.lib.util.autopilot.Autopilot;
import frc.lib.util.autopilot.Autopilot.APResult;
import frc.robot.Constants;
import frc.robot.GlobalPoseEstimator;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;
import java.util.function.Supplier;
import lombok.Builder;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.units.LinearAccelerationUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Velocity;

/**
 * Creates commands that drive the robot to a field pose, using Autopilot for translation and a profiled PID controller
 * for heading.
 */
public class DriveToPose {
    /**
     * The tolerances and motion limits of a drive to pose command.
     *
     * @param linearTolerance How close the robot must be to the target position
     * @param angularTolerance How close the robot must be to the target heading, not checked for a non-zero end
     *     velocity
     * @param maxLinearVelocity The maximum translational speed
     * @param maxAngularVelocity The maximum rotational speed
     * @param maxLinearAcceleration The maximum translational acceleration
     * @param maxAngularAcceleration The maximum rotational acceleration
     * @param maxLinearJerk The maximum translational jerk
     */
    @Builder(toBuilder = true)
    public record DriveToPoseConfig(
            Distance linearTolerance,
            Angle angularTolerance,
            LinearVelocity maxLinearVelocity,
            AngularVelocity maxAngularVelocity,
            LinearAcceleration maxLinearAcceleration,
            AngularAcceleration maxAngularAcceleration,
            Velocity<LinearAccelerationUnit> maxLinearJerk) {}

    /**
     * The direction the robot should be travelling as it reaches a target.
     *
     * @param beelineRadius Within this distance of the target, the robot stops curving and drives straight at it
     * @param entryAngle The field-relative direction of travel to approach the target from
     */
    public record EntryAngle(Distance beelineRadius, Rotation2d entryAngle) {}

    private static final LoggedTunableNumber ANGLE_P = new LoggedTunableNumber("DriveToPose/AnglePID/P", 4.0);
    private static final LoggedTunableNumber ANGLE_I = new LoggedTunableNumber("DriveToPose/AnglePID/I", 0.0);
    private static final LoggedTunableNumber ANGLE_D = new LoggedTunableNumber("DriveToPose/AnglePID/D", 0.0);

    private final GlobalPoseEstimator poseEstimator;
    private final Drive drive;
    private final Supplier<DriveToPoseConfig> defaultConfig;

    /**
     * @param drive The drive subsystem
     * @param defaultConfig Supplies the config for commands that aren't given one
     */
    public DriveToPose(Drive drive, Supplier<DriveToPoseConfig> defaultConfig) {
        poseEstimator = GlobalPoseEstimator.getInstance();
        this.drive = drive;
        this.defaultConfig = defaultConfig;
    }

    /**
     * Create a new drive to pose command.
     *
     * @param name The name of the command, used for logging
     * @param target The target pose to drive to
     * @param endVelocity The speed the robot should be moving at when it reaches the target. If this is not zero, the
     *     robot is left moving when the command ends, so another drive command should follow it.
     *     A non-zero end velocity is best effort: the command also ends once the robot passes the target,
     *     however far to the side it is. Use it for gentle transitions. For sharp turns, or where
     *     position matters, use a zero end velocity.
     * @param entryAngle The direction the robot should be travelling as it approaches the target, and the distance
     *     from the target within which it stops curving to match that direction and drives straight at it. If empty,
     *     the robot drives straight at the target the whole way
     * @param configSupplier Supplies the {@link DriveToPoseConfig} to use, read when the command starts
     * @return The drive to pose command
     */
    private Command driveToPose(
            String name,
            Pose2d target,
            LinearVelocity endVelocity,
            Optional<EntryAngle> entryAngle,
            Supplier<DriveToPoseConfig> configSupplier) {
        return drive.run(c -> {
                    DriveToPoseConfig config = configSupplier.get();
                    APConstraints constraints = new APConstraints(
                            config.maxLinearVelocity().in(MetersPerSecond),
                            config.maxLinearAcceleration().in(MetersPerSecondPerSecond),
                            config.maxLinearJerk().in(MetersPerSecondPerSecond.per(Second)));
                    APProfile profile = new APProfile(constraints)
                            .withErrorXY(config.linearTolerance())
                            .withErrorTheta(config.angularTolerance())
                            .withBeelineRadius(
                                    entryAngle.map(EntryAngle::beelineRadius).orElse(Meters.zero()));

                    APTarget apTarget = new APTarget(target).withVelocity(endVelocity.in(MetersPerSecond));
                    if (entryAngle.isPresent()) {
                        apTarget = apTarget.withEntryAngle(entryAngle.get().entryAngle());
                    }

                    Autopilot autopilot = new Autopilot(profile, Constants.LOOP_PERIOD);

                    TrapezoidProfile.Constraints angularConstraints = new TrapezoidProfile.Constraints(
                            config.maxAngularVelocity().in(RadiansPerSecond),
                            config.maxAngularAcceleration().in(RadiansPerSecondPerSecond));
                    ProfiledPIDController angleController = new ProfiledPIDController(
                            ANGLE_P.get(),
                            ANGLE_I.get(),
                            ANGLE_D.get(),
                            angularConstraints,
                            Constants.LOOP_PERIOD.in(Seconds));
                    angleController.enableContinuousInput(-Math.PI, Math.PI);

                    angleController.reset(
                            poseEstimator.getEstimatedPose().getRotation().getRadians(),
                            poseEstimator.getRobotRelativeVelocity().omega);

                    boolean passThrough = !endVelocity.isEquivalent(MetersPerSecond.zero());
                    // Fixed direction the robot approaches the target from, used to tell when a pass-through target
                    // has been passed. Taken once here so leftover momentum from a previous command can't affect it
                    Translation2d approach = entryAngle
                            .map(e -> new Translation2d(1.0, e.entryAngle()))
                            .orElseGet(() -> target.getTranslation()
                                    .minus(poseEstimator.getEstimatedPose().getTranslation()));

                    // Whether the robot has been on the approach side of the finish line yet. The line only counts as
                    // crossed after this, in case the robot starts past it and Autopilot loops it around
                    boolean seenApproachSide = false;

                    while (true) {
                        Pose2d pose = poseEstimator.getEstimatedPose();
                        if (passThrough) {
                            Translation2d toTarget = target.getTranslation().minus(pose.getTranslation());
                            double side = toTarget.dot(approach);
                            if (side > 0.0) {
                                seenApproachSide = true;
                            }

                            boolean withinTolerance = toTarget.getNorm()
                                    <= config.linearTolerance().in(Meters);
                            // Crossed the line through the target perpendicular to the approach
                            boolean crossedFinishLine = seenApproachSide && side <= 0.0;
                            if (withinTolerance || crossedFinishLine) {
                                break;
                            }
                        } else if (autopilot.atTarget(pose, apTarget)) {
                            break;
                        }

                        LoggedTunableNumber.ifChanged(
                                hashCode(),
                                () -> angleController.setPID(ANGLE_P.get(), ANGLE_I.get(), ANGLE_D.get()),
                                ANGLE_P,
                                ANGLE_I,
                                ANGLE_D);

                        APResult result = autopilot.calculate(pose, poseEstimator.getRobotRelativeVelocity(), apTarget);

                        LinearVelocity linearVelocityX = result.vx();
                        LinearVelocity linearVelocityY = result.vy();

                        double omega = angleController.calculate(
                                        pose.getRotation().getRadians(),
                                        result.targetAngle().getRadians())
                                + angleController.getSetpoint().velocity;
                        AngularVelocity angularVelocity = RadiansPerSecond.of(omega);

                        ChassisVelocities outputVelocities =
                                new ChassisVelocities(linearVelocityX, linearVelocityY, angularVelocity);

                        drive.runVelocity(outputVelocities.toRobotRelative(pose.getRotation()));

                        c.yield();
                    }

                    if (!passThrough) {
                        drive.stop();
                    }
                })
                .whenExited(() -> {
                    Pose2d endPose = poseEstimator.getEstimatedPose();
                    Logger.recordOutput(
                            "DriveToPose/" + name + "/LinearEndError",
                            Meters.of(target.getTranslation().getDistance(endPose.getTranslation())));
                    Logger.recordOutput(
                            "DriveToPose/" + name + "/AngularEndError",
                            Radians.of(target.getRotation()
                                    .minus(endPose.getRotation())
                                    .getRadians()));
                })
                .named(name);
    }

    /**
     * Create a new drive to pose command with an optional entry angle and a particular specified {@link
     * DriveToPoseConfig}.
     *
     * @param name The name of the command, used for logging
     * @param target The target pose to drive to
     * @param endVelocity The speed the robot should be moving at when it reaches the target. If this is not zero, the
     *     robot is left moving when the command ends, so another drive command should follow it.
     *     A non-zero end velocity is best effort: the command also ends once the robot passes the target,
     *     however far to the side it is. Use it for gentle transitions. For sharp turns, or where
     *     position matters, use a zero end velocity.
     * @param entryAngle The direction the robot should be travelling as it approaches the target, if any
     * @param config The {@link DriveToPoseConfig} to use
     * @return The drive to pose command
     */
    public Command driveToPose(
            String name,
            Pose2d target,
            LinearVelocity endVelocity,
            Optional<EntryAngle> entryAngle,
            DriveToPoseConfig config) {
        return driveToPose(name, target, endVelocity, entryAngle, () -> config);
    }

    /**
     * Create a new drive to pose command with an end velocity, an entry angle and the default {@link
     * DriveToPoseConfig}.
     *
     * @param name The name of the command, used for logging
     * @param target The target pose to drive to
     * @param endVelocity The speed the robot should be moving at when it reaches the target. If this is not zero, the
     *     robot is left moving when the command ends, so another drive command should follow it.
     *     A non-zero end velocity is best effort: the command also ends once the robot passes the target,
     *     however far to the side it is. Use it for gentle transitions. For sharp turns, or where
     *     position matters, use a zero end velocity.
     * @param entryAngle The direction the robot should be travelling as it approaches the target
     * @return The drive to pose command
     */
    public Command driveToPose(String name, Pose2d target, LinearVelocity endVelocity, EntryAngle entryAngle) {
        return driveToPose(name, target, endVelocity, Optional.of(entryAngle), defaultConfig);
    }

    /**
     * Create a new drive to pose command with an end velocity, an entry angle and a particular specified {@link
     * DriveToPoseConfig}.
     *
     * @param name The name of the command, used for logging
     * @param target The target pose to drive to
     * @param endVelocity The speed the robot should be moving at when it reaches the target. If this is not zero, the
     *     robot is left moving when the command ends, so another drive command should follow it
     * @param entryAngle The direction the robot should be travelling as it approaches the target
     * @param config The {@link DriveToPoseConfig} to use
     * @return The drive to pose command
     */
    public Command driveToPose(
            String name, Pose2d target, LinearVelocity endVelocity, EntryAngle entryAngle, DriveToPoseConfig config) {
        return driveToPose(name, target, endVelocity, Optional.of(entryAngle), () -> config);
    }

    /**
     * Create a new drive to pose command with an end velocity, no entry angle and the default {@link
     * DriveToPoseConfig}.
     *
     * @param name The name of the command, used for logging
     * @param target The target pose to drive to
     * @param endVelocity The speed the robot should be moving at when it reaches the target. If this is not zero, the
     *     robot is left moving when the command ends, so another drive command should follow it.
     *     A non-zero end velocity is best effort: the command also ends once the robot passes the target,
     *     however far to the side it is. Use it for gentle transitions. For sharp turns, or where
     *     position matters, use a zero end velocity.
     * @return The drive to pose command
     */
    public Command driveToPose(String name, Pose2d target, LinearVelocity endVelocity) {
        return driveToPose(name, target, endVelocity, Optional.empty(), defaultConfig);
    }

    /**
     * Create a new drive to pose command with an end velocity, no entry angle and a particular specified {@link
     * DriveToPoseConfig}.
     *
     * @param name The name of the command, used for logging
     * @param target The target pose to drive to
     * @param endVelocity The speed the robot should be moving at when it reaches the target. If this is not zero, the
     *     robot is left moving when the command ends, so another drive command should follow it
     * @param config The {@link DriveToPoseConfig} to use
     * @return The drive to pose command
     */
    public Command driveToPose(String name, Pose2d target, LinearVelocity endVelocity, DriveToPoseConfig config) {
        return driveToPose(name, target, endVelocity, Optional.empty(), () -> config);
    }

    /**
     * Create a new drive to pose command that stops at the target, with an entry angle and the default {@link
     * DriveToPoseConfig}.
     *
     * @param name The name of the command, used for logging
     * @param target The target pose to drive to
     * @param entryAngle The direction the robot should be travelling as it approaches the target
     * @return The drive to pose command
     */
    public Command driveToPose(String name, Pose2d target, EntryAngle entryAngle) {
        return driveToPose(name, target, MetersPerSecond.zero(), Optional.of(entryAngle), defaultConfig);
    }

    /**
     * Create a new drive to pose command that stops at the target, with an entry angle and a particular specified
     * {@link DriveToPoseConfig}.
     *
     * @param name The name of the command, used for logging
     * @param target The target pose to drive to
     * @param entryAngle The direction the robot should be travelling as it approaches the target
     * @param config The {@link DriveToPoseConfig} to use
     * @return The drive to pose command
     */
    public Command driveToPose(String name, Pose2d target, EntryAngle entryAngle, DriveToPoseConfig config) {
        return driveToPose(name, target, MetersPerSecond.zero(), Optional.of(entryAngle), () -> config);
    }

    /**
     * Create a new drive to pose command that stops at the target, with no entry angle and a particular specified
     * {@link DriveToPoseConfig}.
     *
     * @param name The name of the command, used for logging
     * @param target The target pose to drive to
     * @param config The {@link DriveToPoseConfig} to use
     * @return The drive to pose command
     */
    public Command driveToPose(String name, Pose2d target, DriveToPoseConfig config) {
        return driveToPose(name, target, MetersPerSecond.zero(), Optional.empty(), () -> config);
    }

    /**
     * Create a new drive to pose command that stops at the target, with no entry angle and the default {@link
     * DriveToPoseConfig}.
     *
     * @param name The name of the command, used for logging
     * @param target The target pose to drive to
     * @return The drive to pose command
     */
    public Command driveToPose(String name, Pose2d target) {
        return driveToPose(name, target, MetersPerSecond.zero(), Optional.empty(), defaultConfig);
    }
}
