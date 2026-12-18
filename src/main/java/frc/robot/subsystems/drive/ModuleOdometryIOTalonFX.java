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

import com.ctre.phoenix6.StatusSignal;
import frc.lib.io.motor.MotorIOTalonFX;
import java.util.Queue;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;

/**
 * Samples a module's drive and steer position at {@link Drive#ODOMETRY_FREQUENCY} through the
 * {@link PhoenixOdometryThread}. The motors themselves are owned by the module's actuators.
 */
public class ModuleOdometryIOTalonFX implements ModuleOdometryIO {
    private final Queue<Double> timestampQueue;
    private final Queue<Double> drivePositionQueue;
    private final Queue<Double> turnPositionQueue;

    /**
     * @param drive the drive motor, reporting wheel rotations
     * @param steer the steer motor, reporting module rotations
     */
    public ModuleOdometryIOTalonFX(MotorIOTalonFX drive, MotorIOTalonFX steer) {
        PhoenixOdometryThread thread = PhoenixOdometryThread.getInstance();
        StatusSignal<Angle> drivePosition = drive.getOdometryPositionSignal();
        StatusSignal<Angle> turnPosition = steer.getOdometryPositionSignal();

        timestampQueue = thread.makeTimestampQueue();
        drivePositionQueue = thread.registerSignal(drivePosition);
        turnPositionQueue = thread.registerSignal(turnPosition);

        drive.setPositionUpdateFrequency(Drive.ODOMETRY_FREQUENCY);
        steer.setPositionUpdateFrequency(Drive.ODOMETRY_FREQUENCY);
    }

    @Override
    public void updateInputs(ModuleOdometryIOInputs inputs) {
        inputs.timestamps =
                timestampQueue.stream().mapToDouble((Double value) -> value).toArray();
        inputs.drivePositionsRad = drivePositionQueue.stream()
                .mapToDouble((Double value) -> Units.rotationsToRadians(value))
                .toArray();
        inputs.turnPositions = turnPositionQueue.stream()
                .map((Double value) -> Rotation2d.fromRotations(value))
                .toArray(Rotation2d[]::new);
        timestampQueue.clear();
        drivePositionQueue.clear();
        turnPositionQueue.clear();
    }
}
