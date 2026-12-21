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
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import frc.lib.util.DriveToPoseBase;
import frc.lib.util.LoggedTunableProfiledPID;
import frc.robot.GlobalPoseEstimator;
import frc.robot.subsystems.drive.Drive;

import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public class DriveToPose implements DriveToPoseBase {

    private final LoggedTunableProfiledPID linearController =
            new LoggedTunableProfiledPID("DriveToPose/LinearController", 14.0, 0.0, 0.0, 4.0, 7.0);
    private final LoggedTunableProfiledPID angularController =
            new LoggedTunableProfiledPID("DriveToPose/AngularController", 8.0, 0.0, 0.1, 8.3, 20.0);

    private final Drive drive;

    public DriveToPose(Drive drive) {
        this.drive = drive;
    }

    @Override
    public Command driveToPose(DriveToPoseConfig config) {

        GlobalPoseEstimator poseEstimator = GlobalPoseEstimator.getInstance();
        angularController.enableContinuousInput(-Math.PI, Math.PI);

        double maxLinearVelocity = config.maxLinearVelocity.in(MetersPerSecond);
        double maxAngularVelocity = config.maxAngularVelocity.in(RadiansPerSecond);

        return Command.requiring(drive)
                .executing(c -> {
                    ChassisVelocities fieldVelocity =
                            drive.getChassisVelocities()
                                    .toFieldRelative(
                                            poseEstimator.getEstimatedPose().getRotation());
                    angularController.reset(
                            poseEstimator.getEstimatedPose().getRotation().getRadians(),
                            fieldVelocity.omega);

                    Transform2d transformToTarget =
                            config.target.minus(poseEstimator.getEstimatedPose());

                    boolean withinDistanceTolerance =
                            Math.abs(transformToTarget.getTranslation().getNorm())
                                    < config.linearTolerance.in(Meters);

                    boolean withinAngularTolerance =
                            Math.abs(transformToTarget.getRotation().getRadians())
                                    < config.angularTolerance.in(Radians);

                    while (!(withinDistanceTolerance && withinAngularTolerance)) {
                        linearController.updatePID();
                        angularController.updatePID();

                        Translation2d translationToTarget =
                                config.target
                                        .getTranslation()
                                        .minus(poseEstimator.getEstimatedPose().getTranslation());
                        Rotation2d directionToTarget =
                                translationToTarget.getAngle().orElse(Rotation2d.PI);
                        double linearOutput =
                                -linearController.calculate(translationToTarget.getNorm());
                        linearOutput =
                                Math.clamp(linearOutput, -maxLinearVelocity, maxLinearVelocity);
                        double angularOutput =
                                angularController.calculate(
                                        poseEstimator.getEstimatedPose().getRotation().getRadians(),
                                        config.target.getRotation().getRadians());

                        angularOutput =
                                Math.clamp(angularOutput, -maxAngularVelocity, maxAngularVelocity);

                        // Convert to robot-relative speeds and set request velocities
                        var fieldRelativeSpeed =
                                new ChassisVelocities(
                                        linearOutput * Math.cos(directionToTarget.getRadians()),
                                        linearOutput * Math.sin(directionToTarget.getRadians()),
                                        angularOutput);

                        drive.runVelocity(
                                fieldRelativeSpeed.toRobotRelative(
                                        poseEstimator.getEstimatedPose().getRotation()));

                        withinDistanceTolerance =
                                Math.abs(linearController.getPositionError())
                                        < config.linearTolerance.in(Meters);

                        withinAngularTolerance =
                                Math.abs(angularController.getPositionError())
                                        < config.angularTolerance.in(Radians);

                        c.yield();
                    }
                })
                .named("DriveToPose");
    }
}
