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

import lombok.AccessLevel;
import lombok.AllArgsConstructor;
import lombok.Builder;
import lombok.ToString;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;

@FunctionalInterface
public interface DriveToPoseBase {
    @AllArgsConstructor(access = AccessLevel.PRIVATE)
    @Builder(toBuilder = true)
    @ToString
    public class DriveToPoseConfig {
        public Pose2d target;
        public Distance linearTolerance;
        public Angle angularTolerance;
        public LinearVelocity maxLinearVelocity;
        public AngularVelocity maxAngularVelocity;
        public LinearAcceleration maxLinearAcceleration;
        public AngularAcceleration maxAngularAcceleration;

        @Override
        public DriveToPoseConfig clone() {
            return new DriveToPoseConfig(
                    target,
                    linearTolerance,
                    angularTolerance,
                    maxLinearVelocity,
                    maxAngularVelocity,
                    maxLinearAcceleration,
                    maxAngularAcceleration);
        }
    }

    public Command driveToPose(DriveToPoseConfig config);
}
