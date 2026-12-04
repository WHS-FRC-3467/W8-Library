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
import static org.wpilib.units.Units.Radians;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class AutoConstants {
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
