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
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Second;

import frc.lib.util.LoggedTunableNumber;
import frc.robot.commands.DriveToPose.DriveToPoseConfig;
import frc.robot.subsystems.drive.DriveConstants;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class AutoConstants {
    private static final LoggedTunableNumber LINEAR_TOLERANCE =
            new LoggedTunableNumber("DriveToPose/LinearToleranceMeters", 0.05);
    private static final LoggedTunableNumber ANGULAR_TOLERANCE =
            new LoggedTunableNumber("DriveToPose/AngularToleranceDegrees", 2.0);
    private static final LoggedTunableNumber MAX_LINEAR_VELOCITY = new LoggedTunableNumber(
            "DriveToPose/MaxLinearVelocityMps", DriveConstants.kSpeedAt12Volts.in(MetersPerSecond));
    private static final LoggedTunableNumber MAX_ANGULAR_VELOCITY =
            new LoggedTunableNumber("DriveToPose/MaxAngularVelocityRotPerSec", 2.0);
    private static final LoggedTunableNumber MAX_LINEAR_ACCELERATION =
            new LoggedTunableNumber("DriveToPose/MaxLinearAccelerationMps2", 6.0);
    private static final LoggedTunableNumber MAX_ANGULAR_ACCELERATION =
            new LoggedTunableNumber("DriveToPose/MaxAngularAccelerationRotPerSec2", 6.0);
    private static final LoggedTunableNumber MAX_LINEAR_JERK =
            new LoggedTunableNumber("DriveToPose/MaxLinearJerkMps3", 12.0);

    /**
     * The default {@link DriveToPoseConfig}, built from the current tunable values. Call this each time a config is
     * needed so that dashboard edits are picked up.
     */
    public static DriveToPoseConfig defaultDriveToPoseConfig() {
        return DriveToPoseConfig.builder()
                .linearTolerance(Meters.of(LINEAR_TOLERANCE.get()))
                .angularTolerance(Degrees.of(ANGULAR_TOLERANCE.get()))
                .maxLinearVelocity(MetersPerSecond.of(MAX_LINEAR_VELOCITY.get()))
                .maxAngularVelocity(RotationsPerSecond.of(MAX_ANGULAR_VELOCITY.get()))
                .maxLinearAcceleration(MetersPerSecondPerSecond.of(MAX_LINEAR_ACCELERATION.get()))
                .maxAngularAcceleration(RotationsPerSecondPerSecond.of(MAX_ANGULAR_ACCELERATION.get()))
                .maxLinearJerk(MetersPerSecondPerSecond.per(Second).of(MAX_LINEAR_JERK.get()))
                .build();
    }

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
