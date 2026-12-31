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

import frc.lib.util.DriveToPoseBase;
import frc.lib.util.LoggedTunableNumber;
import frc.robot.GlobalPoseEstimator;
import frc.robot.subsystems.drive.Drive;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;

/**
 * Drives the robot in a straight line to a field pose.
 *
 * <p>Two profiled PID controllers run each loop: one on the remaining distance to the target and
 * one on the heading. Each controller's profile velocity is used as feedforward, so the robot
 * accelerates, cruises and decelerates within the limits of the {@link DriveToPoseConfig}. The
 * command finishes, and stops the drive, once both the distance and the heading are within the
 * configured tolerances.
 */
public class DriveToPose implements DriveToPoseBase {
    private static final LoggedTunableNumber LINEAR_KP = new LoggedTunableNumber("DriveToPose/LinearP", 3.0);
    private static final LoggedTunableNumber LINEAR_KD = new LoggedTunableNumber("DriveToPose/LinearD", 0.0);
    private static final LoggedTunableNumber ANGULAR_KP = new LoggedTunableNumber("DriveToPose/AngularP", 5.0);
    private static final LoggedTunableNumber ANGULAR_KD = new LoggedTunableNumber("DriveToPose/AngularD", 0.0);

    /** Below this distance the direction to the target is too noisy to steer by. */
    private static final double MIN_DIRECTION_DISTANCE_METERS = 1e-3;

    private final Drive drive;
    private final DriveToPoseConfig defaultConfig;

    /**
     * @param drive the drive to command
     * @param defaultConfig the limits and tolerances used when a call does not give its own
     */
    public DriveToPose(Drive drive, DriveToPoseConfig defaultConfig) {
        this.drive = drive;
        this.defaultConfig = defaultConfig;
    }

    @Override
    public Command driveToPose(Pose2d target, DriveToPoseConfig config) {
        GlobalPoseEstimator robotState = GlobalPoseEstimator.getInstance();

        return Command.requiring(drive)
                .executing(coroutine -> {
                    double linearTolerance = config.linearTolerance().in(Meters);
                    double angularTolerance = config.angularTolerance().in(Radians);

                    // The linear controller works on the distance to the target, driving it to zero
                    ProfiledPIDController linearController = new ProfiledPIDController(
                            LINEAR_KP.get(),
                            0.0,
                            LINEAR_KD.get(),
                            new TrapezoidProfile.Constraints(
                                    config.maxLinearVelocity().in(MetersPerSecond),
                                    config.maxLinearAcceleration().in(MetersPerSecondPerSecond)));
                    ProfiledPIDController angularController = new ProfiledPIDController(
                            ANGULAR_KP.get(),
                            0.0,
                            ANGULAR_KD.get(),
                            new TrapezoidProfile.Constraints(
                                    config.maxAngularVelocity().in(RadiansPerSecond),
                                    config.maxAngularAcceleration().in(RadiansPerSecondPerSecond)));
                    angularController.enableContinuousInput(-Math.PI, Math.PI);

                    // Start both profiles from the robot's current motion so there is no jump in
                    // the commanded velocity when this command takes over a moving robot
                    Pose2d startPose = robotState.getEstimatedPose();
                    ChassisVelocities startVelocity =
                            drive.getChassisVelocities().toFieldRelative(startPose.getRotation());
                    Translation2d startOffset = startPose.getTranslation().minus(target.getTranslation());
                    double startDistance = startOffset.getNorm();
                    double startDistanceRate = startDistance > MIN_DIRECTION_DISTANCE_METERS
                            ? (startVelocity.vx * startOffset.getX() + startVelocity.vy * startOffset.getY())
                                    / startDistance
                            : 0.0;
                    linearController.reset(startDistance, startDistanceRate);
                    angularController.reset(startPose.getRotation().getRadians(), startVelocity.omega);

                    Logger.recordOutput("DriveToPose/Target", target);

                    while (true) {
                        Pose2d pose = robotState.getEstimatedPose();
                        Translation2d offset = pose.getTranslation().minus(target.getTranslation());
                        double distance = offset.getNorm();
                        double headingError =
                                pose.getRotation().minus(target.getRotation()).getRadians();

                        Logger.recordOutput("DriveToPose/DistanceErrorMeters", distance);
                        Logger.recordOutput("DriveToPose/HeadingErrorRadians", headingError);

                        if (distance <= linearTolerance && Math.abs(headingError) <= angularTolerance) {
                            break;
                        }

                        // Rate of change of the distance: negative while closing on the target
                        double distanceRate =
                                linearController.calculate(distance, 0.0) + linearController.getSetpoint().velocity;
                        double omega = angularController.calculate(
                                        pose.getRotation().getRadians(),
                                        target.getRotation().getRadians())
                                + angularController.getSetpoint().velocity;

                        // The offset points from the target to the robot, so a negative distance
                        // rate along it moves the robot toward the target
                        Translation2d fieldVelocity = distance > MIN_DIRECTION_DISTANCE_METERS
                                ? new Translation2d(distanceRate, new Rotation2d(offset.getX(), offset.getY()))
                                : Translation2d.ZERO;

                        Logger.recordOutput(
                                "DriveToPose/Setpoint",
                                new Pose2d(
                                        target.getTranslation()
                                                .plus(
                                                        distance > MIN_DIRECTION_DISTANCE_METERS
                                                                ? offset.times(linearController.getSetpoint().position
                                                                        / distance)
                                                                : Translation2d.ZERO),
                                        new Rotation2d(angularController.getSetpoint().position)));

                        drive.runVelocity(new ChassisVelocities(fieldVelocity.getX(), fieldVelocity.getY(), omega)
                                .toRobotRelative(pose.getRotation()));
                        coroutine.yield();
                    }

                    drive.stop();
                })
                .named("DriveToPose");
    }

    @Override
    public Command driveToPose(Pose2d target) {
        return driveToPose(target, defaultConfig);
    }
}
