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
package frc.lib.util;

import lombok.Builder;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;

/**
 * Interface containing the implementation necessities for a DriveToPose command factory of any kind.
 */
public interface DriveToPoseBase {
    @Builder(toBuilder = true)
    public record DriveToPoseConfig(
            Distance linearTolerance,
            Angle angularTolerance,
            LinearVelocity maxLinearVelocity,
            AngularVelocity maxAngularVelocity,
            LinearAcceleration maxLinearAcceleration,
            AngularAcceleration maxAngularAcceleration) {}

    /**
     * Create a new drive to pose command with the default {@link DriveToPoseConfig}
     *
     * @param target The target to drive to
     * @return The drive to pose command
     */
    public Command driveToPose(Pose2d target);

    /**
     * Create a new drive to pose command with a particular specified {@link DriveToPoseConfig}
     *
     * @param target The target to drive to
     * @param config The particular {@link DriveToPoseConfig} to use
     * @return The drive to pose command
     */
    public Command driveToPose(Pose2d target, DriveToPoseConfig config);
}
