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
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;

import frc.lib.util.DriveToPoseBase.DriveToPoseConfig;
import frc.robot.commands.DriveToPose;
import frc.robot.subsystems.drive.DriveConstants;
import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.tunable.Selectable;

public class AutoUtil {
    public static DriveToPose driveToPoseClass = null;
    public static DriveToPoseConfig driveToPoseConfig = new DriveToPoseConfig(
            new Pose2d(),
            Meters.of(0.2),
            Degrees.of(90.0),
            DriveConstants.kSpeedAt12Volts,
            RotationsPerSecond.of(3.0),
            MetersPerSecondPerSecond.of(10.0),
            RotationsPerSecondPerSecond.of(20.0));

    public static Command driveToPose(Pose2d pose2d) {
        if (driveToPoseClass == null) return Command.noRequirements(_ -> {}).named("Could not find drive to pose");
        var newConfig = driveToPoseConfig.dup();
        newConfig.target = pose2d;
        return driveToPoseClass.driveToPose(newConfig);
    }

    private static Pose2d transformPose(Pose2d pose, boolean mirrored) {
        return new Pose2d(
                        pose.getX(),
                        pose.getY() * (mirrored ? -1.0 : 1.0),
                        pose.getRotation().plus(mirrored ? pose.getRotation().times(-2.0) : Rotation2d.ZERO))
                .rotateAround(
                        Translation2d.ZERO,
                        MatchState.getAlliance()
                                .map(alliance -> alliance == Alliance.BLUE ? Rotation2d.k180deg : Rotation2d.ZERO)
                                .orElse(Rotation2d.ZERO));
    }

    public static List<Pose2d> flipPoses(List<Pose2d> poses, boolean mirrored) {
        return poses.stream().map(p -> transformPose(p, mirrored)).toList();
    }

    public static <A extends Auto> void addToChooser(Selectable<Auto> chooser, A auto) {
        chooser.add(auto.getName(), auto);
    }
}
