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

import frc.lib.util.DriveToPoseBase;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;

/** Incomplete {@link DriveToPoseBase} implementation for now */
public class DriveToPose implements DriveToPoseBase {
    private final DriveToPoseConfig defaultConfig;

    public DriveToPose(DriveToPoseConfig defaultConfig) {
        this.defaultConfig = defaultConfig;
    }

    @Override
    public Command driveToPose(Pose2d target, DriveToPoseConfig config) {
        return Command.noRequirements(c -> {}).named("DriveToPose");
    }

    @Override
    public Command driveToPose(Pose2d target) {
        return driveToPose(target, defaultConfig);
    }
}
