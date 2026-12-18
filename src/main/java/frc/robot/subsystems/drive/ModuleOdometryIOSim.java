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

package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.Radians;

import java.util.function.Supplier;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;

/** One odometry sample per robot loop, read from the simulated actuators. */
public class ModuleOdometryIOSim implements ModuleOdometryIO {
    private final Supplier<Angle> drivePosition;
    private final Supplier<Angle> steerPosition;

    /**
     * @param drivePosition the drive actuator's position (wheel rotation)
     * @param steerPosition the steer actuator's position (module rotation)
     */
    public ModuleOdometryIOSim(Supplier<Angle> drivePosition, Supplier<Angle> steerPosition) {
        this.drivePosition = drivePosition;
        this.steerPosition = steerPosition;
    }

    @Override
    public void updateInputs(ModuleOdometryIOInputs inputs) {
        // High-frequency odometry doesn't matter in sim, so a single sample per loop is enough.
        inputs.timestamps = new double[] {Timer.getTimestamp()};
        inputs.drivePositionsRad = new double[] {drivePosition.get().in(Radians)};
        inputs.turnPositions =
                new Rotation2d[] {new Rotation2d(steerPosition.get().in(Radians))};
    }
}
