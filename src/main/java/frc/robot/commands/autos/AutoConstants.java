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
package frc.robot.commands.autos;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Second;

import frc.robot.commands.DriveToPose.DriveToPoseConfig;
import frc.robot.subsystems.drive.DriveConstants;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.LinearAccelerationUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Velocity;

public class AutoConstants {
    public static final Distance DEFAULT_LINEAR_TOLERANCE = Meters.of(0.2);
    public static final Angle DEFAULT_ANGULAR_TOLERANCE = Degrees.of(90.0);
    public static final LinearVelocity DEFAULT_MAX_LINEAR_VELOCITY = DriveConstants.kSpeedAt12Volts;
    public static final AngularVelocity DEFAULT_MAX_ANGULAR_VELOCITY = RotationsPerSecond.of(3.0);
    public static final LinearAcceleration DEFAULT_MAX_LINEAR_ACCELERATION = MetersPerSecondPerSecond.of(10.0);
    public static final AngularAcceleration DEFAULT_MAX_ANGULAR_ACCELERATION = RotationsPerSecondPerSecond.of(20.0);
    public static final Velocity<LinearAccelerationUnit> DEFAULT_MAX_LINEAR_JERK =
            MetersPerSecondPerSecond.per(Second).of(10.0);

    public static final DriveToPoseConfig DEFAULT_DRIVE_TO_POSE_CONFIG = DriveToPoseConfig.builder()
            .linearTolerance(DEFAULT_LINEAR_TOLERANCE)
            .angularTolerance(DEFAULT_ANGULAR_TOLERANCE)
            .maxLinearVelocity(DEFAULT_MAX_LINEAR_VELOCITY)
            .maxAngularVelocity(DEFAULT_MAX_ANGULAR_VELOCITY)
            .maxLinearAcceleration(DEFAULT_MAX_LINEAR_ACCELERATION)
            .maxAngularAcceleration(DEFAULT_MAX_ANGULAR_ACCELERATION)
            .maxLinearJerk(DEFAULT_MAX_LINEAR_JERK)
            .build();

    public static final Rotation2d DEG_0 = new Rotation2d(Degrees.of(0.0));
    public static final Rotation2d DEG_90 = new Rotation2d(Degrees.of(90.0));
    public static final Rotation2d DEG_N90 = new Rotation2d(Degrees.of(-90.0));
    public static final Rotation2d DEG_180 = new Rotation2d(Degrees.of(180.0));

    public static final Pose2d TRENCH_START = new Pose2d(-3.8, 3.4, DEG_90);
    public static final Pose2d TRENCH_END = new Pose2d(-2.8, 3.4, DEG_90);

    public static final Pose2d BUMP_START = new Pose2d(-1.8, 1.4, DEG_180);
    public static final Pose2d BUMP_END = new Pose2d(-4.5, 1.4, DEG_180);

    public static final Pose2d SHOOT = new Pose2d(-6.0, 1.4, new Rotation2d(Radians.of(-0.68187)));
}
