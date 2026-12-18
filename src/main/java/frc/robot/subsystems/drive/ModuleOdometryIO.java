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

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Supplies a module's high-frequency odometry samples. Everything else about a module goes through
 * its drive and steer actuators; this exists only because odometry needs timestamped sample
 * batches rather than one reading per loop.
 */
public interface ModuleOdometryIO {
    @AutoLog
    public static class ModuleOdometryIOInputs {
        public double[] timestamps = new double[] {};
        public double[] drivePositionsRad = new double[] {};
        public Rotation2d[] turnPositions = new Rotation2d[] {};
    }

    /** Fills {@code inputs} with every sample taken since the last call. */
    public default void updateInputs(ModuleOdometryIOInputs inputs) {}
}
