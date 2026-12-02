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

import frc.lib.util.DriveToPosePtr;
import frc.lib.util.LoggedTunableProfiledPID;
import frc.robot.GlobalPoseEstimator;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public class DriveToPose implements DriveToPosePtr {

    private static final LoggedTunableProfiledPID linearController =
            new LoggedTunableProfiledPID("DriveToPose/LinearController", 14.0, 0.0, 0.0, 4.0, 7.0);
    private static final LoggedTunableProfiledPID angularController =
            new LoggedTunableProfiledPID("DriveToPose/AngularController", 8.0, 0.0, 0.1, 8.3, 20.0);

    private final Drive drive;

    public DriveToPose(Drive drive) {
        this.drive = drive;
    }

    public Command driveToPose(
            String name,
            Supplier<Pose2d> target,
            Distance linearTolerance,
            Angle angularTolerance,
            LinearVelocity maxLinearVelocity,
            AngularVelocity maxAngularVelocity) {
        return driveToPose(
                name,
                target,
                Optional.of(linearTolerance),
                Optional.of(angularTolerance),
                Optional.of(maxLinearVelocity),
                Optional.of(maxAngularVelocity));
    }

    public Command driveToPose(
            String name,
            Supplier<Pose2d> target,
            Optional<Distance> linearTolerance,
            Optional<Angle> angularTolerance,
            Optional<LinearVelocity> maxLinearVelocityIn,
            Optional<AngularVelocity> maxAngularVelocityIn) {

        GlobalPoseEstimator poseEstimator = GlobalPoseEstimator.getInstance();
        angularController.enableContinuousInput(-Math.PI, Math.PI);

        double maxLinearVelocity =
                maxLinearVelocityIn.map(speed -> speed.in(MetersPerSecond)).orElse(1.0);
        double maxAngularVelocity =
                maxAngularVelocityIn.map(speed -> speed.in(RadiansPerSecond)).orElse(1.0);

        return Command.requiring(drive)
                .executing(c -> {
                    ChassisVelocities fieldVelocity = drive.getChassisVelocities()
                            .toFieldRelative(poseEstimator.getEstimatedPose().getRotation());
                    angularController.reset(
                            poseEstimator.getEstimatedPose().getRotation().getRadians(), fieldVelocity.omega);

                    boolean withinDistanceTolerance = false;

                    boolean withinAngularTolerance = false;

                    boolean bothTolerancesSupplied = angularTolerance.isPresent() && linearTolerance.isPresent();

                    do {

                        linearController.updatePID();
                        angularController.updatePID();

                        Translation2d translationToTarget = target.get()
                                .getTranslation()
                                .minus(poseEstimator.getEstimatedPose().getTranslation());
                        Rotation2d directionToTarget =
                                translationToTarget.getAngle().orElse(Rotation2d.PI);
                        double linearOutput = -linearController.calculate(translationToTarget.getNorm());
                        linearOutput = Math.clamp(linearOutput, -maxLinearVelocity, maxLinearVelocity);
                        linearOutput = maxLinearVelocity;
                        double angularOutput = angularController.calculate(
                                poseEstimator.getEstimatedPose().getRotation().getRadians(),
                                target.get().getRotation().getRadians());

                        angularOutput = Math.clamp(angularOutput, -maxAngularVelocity, maxAngularVelocity);

                        // Convert to robot-relative speeds and set request velocities
                        var fieldRelativeSpeed = new ChassisVelocities(
                                linearOutput * Math.cos(directionToTarget.getRadians()),
                                linearOutput * Math.sin(directionToTarget.getRadians()),
                                angularOutput);

                        drive.runVelocity(fieldRelativeSpeed.toRobotRelative(
                                poseEstimator.getEstimatedPose().getRotation()));

                        withinDistanceTolerance = linearTolerance
                                .map(tolerance -> Math.abs(linearController.getPositionError()) < tolerance.in(Meters))
                                .orElse(false);

                        withinAngularTolerance = angularTolerance
                                .map(tolerance ->
                                        Math.abs(angularController.getPositionError()) < tolerance.in(Radians))
                                .orElse(false);

                        bothTolerancesSupplied = angularTolerance.isPresent() && linearTolerance.isPresent();
                        c.yield();
                    } while (!(bothTolerancesSupplied
                            ? (withinDistanceTolerance && withinAngularTolerance)
                            : (withinDistanceTolerance || withinAngularTolerance)));
                })
                .whenExited(() -> {
                    //  drive.runVelocity(new ChassisVelocities());
                })
                .named("DriveToPose" + name);
    }
}
